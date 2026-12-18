/* The INFILL_PATTERN probe plugin "test.pattern.probe" shared by tests of steps
   that call patterns through payload callbacks (test_infill_pattern_init.cpp for
   STEP_INFILL).

   The probe is registered once by ensure_plugin_test_runtime_initialized() (plugin_test_helpers.cpp) and is
   inactive outside the tests that activate it. It writes three horizontal lines across the object bounding box of the
   recipe, in a sortable child group of the output. The tests drive it through the inline state below, which they must
   reset themselves when they start and finish:
   - pattern_setup_count counts the setup() calls; pattern_fail_setup makes setup() throw;
   - pattern_observe_prepare and pattern_observe_fill borrow typed inputs for one callback;
     install and clear them outside the step and synchronize observations of parallel fills;
   - pattern_fail_run makes run() throw after a partial write: 1 writes a group in a child of the output first, 2 writes
     a path directly on the output (which turns it into a leaf) first; pattern_wrote_before_failure tells that the
     partial write happened;
   - pattern_cancel_print, when set, makes run() cancel that print as a user would, then return without writing;
   - pattern_rendezvous makes each run wait (wait_limit at most) until two runs are seen at the same time, to force an
     overlap of callers; rendezvous_timed_out is set when a bounded wait ran out.
   The C++ exceptions of the probe are turned into plugin errors by the *_safe wrappers of PluginBase, as for any plugin. */
#ifndef probe_pattern_plugin_hpp_
#define probe_pattern_plugin_hpp_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <thread>
#include <vector>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/cpp/ExtrusionViews.hpp"
#include "libslic3r/Api/plugin/cpp/InfillPattern.hpp"
#include "libslic3r/Plugins/Infill/PatternPluginHelpers.hpp"
#include "libslic3r/Print.hpp"

namespace Slic3r::Test::ProbePatternPlugin {

// Plugin id of the probe pattern.
inline constexpr const char *probe_pattern_id = "test.pattern.probe";

// State of the probe pattern, set by the tests.
inline std::atomic<int> pattern_setup_count { 0 };
inline std::function<void(const run_ctx_infill_pattern_init &)> pattern_observe_prepare;
inline std::function<void(const run_ctx_infill_pattern &)> pattern_observe_fill;
inline std::atomic<int> pattern_empty_batch_count { 0 };
inline std::atomic<int> pattern_finish_count { 0 };
inline std::atomic_bool pattern_fail_finish { false };
// Run after the failing test output has been written and before throwing.
inline void (*after_pattern_partial_write)() = nullptr;
inline std::atomic<int> pattern_active_runs { 0 };
inline std::atomic<int> pattern_max_active_runs { 0 };
// Each run waits until another run is seen, so that the overlap of two callers is forced.
inline std::atomic_bool pattern_rendezvous { false };
inline std::atomic_bool pattern_fail_setup { false };
// Optional synchronization before a failing setup returns to the host.
inline void (*before_pattern_setup_failure)() = nullptr;
// How the run fails: 0 never; 1 after writing a group of paths in a child of the output; 2 after writing a path
// directly on the output, which makes it a leaf.
inline std::atomic<int> pattern_fail_run { 0 };
inline std::atomic_bool pattern_wrote_before_failure { false };
// The print the run cancels instead of generating (null: none).
inline std::atomic<Print *> pattern_cancel_print { nullptr };
// Set when a bounded wait of the probes ran out, so that the tests fail with a diagnosable message.
inline std::atomic_bool rendezvous_timed_out { false };
// Longest wait of a probe for another caller.
inline constexpr std::chrono::seconds wait_limit { 10 };

// The pattern the tests control: it counts its setup() calls, writes three lines across the bounding box of the
// recipe, and can observe overlapping runs, fail, or cancel the print.
class ProbePattern final : public slic3r_api::InfillPattern
{
public:
    // Create the pattern; it joins no user option list.
    explicit ProbePattern(orchestrator_handle *orchestrator) : InfillPattern(orchestrator, true) {}

private:
    // This provider's plugin id.
    const char *id_impl() const noexcept override { return probe_pattern_id; }
    // The step of the service this plugin implements.
    slicing_step_t step_impl() const noexcept override { return INFILL_PATTERN; }
    // No dependencies on other plugin ids.
    const char *const *dependencies_impl() const noexcept override { return nullptr; }
    // Last of the patterns, so that it is never the fallback of an unknown id.
    int32_t priority_impl() const noexcept override { return 10000; }

    // Count and observe the borrowed batch. Throw when pattern_fail_setup is set.
    void *prepare_pattern(slic3r_api::PluginCall, const run_ctx_infill_pattern_init &batch) const override
    {
        ++pattern_setup_count;
        if (pattern_observe_prepare)
            pattern_observe_prepare(batch);
        if (batch.print != nullptr && batch.objects == nullptr && batch.object_count == 0)
            ++pattern_empty_batch_count;
        if (pattern_fail_setup) {
            if (before_pattern_setup_failure != nullptr)
                before_pattern_setup_failure();
            throw std::runtime_error("probe pattern setup failure");
        }
        return new int(1);
    }
    // Release the test state and record that finishing ran.
    void finish_pattern(slic3r_api::PluginCall call, void *state) const noexcept override
    {
        delete static_cast<int *>(state);
        ++pattern_finish_count;
        if (pattern_fail_finish)
            call.error("probe pattern finish failure");
    }

    // Record the highest number of runs seen at the same time and wait (wait_limit at most) until it is two.
    static void rendezvous_with_another_run()
    {
        const int active = ++pattern_active_runs;
        int max_seen = pattern_max_active_runs.load();
        while (active > max_seen && !pattern_max_active_runs.compare_exchange_weak(max_seen, active)) {}
        const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + wait_limit;
        while (pattern_max_active_runs.load() < 2 && std::chrono::steady_clock::now() < deadline)
            std::this_thread::yield();
        if (pattern_max_active_runs.load() < 2)
            rendezvous_timed_out = true;
        --pattern_active_runs;
    }

    // Observe the borrowed input, then write three lines (after the rendezvous when asked), cancel, or fail after
    // a partial write as pattern_fail_run says.
    void fill(slic3r_api::PluginCall call, const run_ctx_infill_pattern &surface, const void *) const override
    {
        if (pattern_observe_fill)
            pattern_observe_fill(surface);
        storage_handle *storage = call.storage();
        if (surface.params == nullptr || surface.output == nullptr || storage == nullptr)
            return;
        if (Print *print = pattern_cancel_print.load()) {
            print->cancel();
            return;
        }
        if (pattern_rendezvous)
            rendezvous_with_another_run();

        // Three lines across the bounding box of the recipe.
        // The lines are published as a sortable group, like the real patterns do.
        const c_bounding_box &box = surface.params->object_bounding_box;
        slic3r_api::StoredExtrusionEntity group(storage);
        group.set_flags(group.flags() | RAW_EXTRUSION_FLAG_SORTABLE | RAW_EXTRUSION_FLAG_REVERSIBLE);
        for (int line = 1; line <= 3; ++line) {
            const coord_t y = box.min.y + (box.max.y - box.min.y) * line / 4;
            slic3r_api::Infill::PatternHelpers::append_polyline(group.mutable_view(), storage,
                                                                std::vector<c_point>{{box.min.x, y}, {box.max.x, y}}, *surface.params);
            if (line == 1 && pattern_fail_run == 1) {
                // Fail after a partial write: the first line is already in the output, in a child.
                slic3r_api::MutableExtrusionEntity(surface.output).append_child_move(group.mutable_view());
                pattern_wrote_before_failure = true;
                if (after_pattern_partial_write != nullptr)
                    after_pattern_partial_write();
                throw std::runtime_error("probe pattern run failure");
            }
            if (line == 1 && pattern_fail_run == 2) {
                // Write a leaf without replacing the root identity the caller is testing.
                const c_point points[] = {{box.min.x, y}, {box.max.x, y}};
                if (!extrusion_clear_content(surface.output) || !extrusion_polyline_set_points(surface.output, points, 2))
                    throw std::runtime_error("Cannot write the failing pattern's test path");
                pattern_wrote_before_failure = true;
                throw std::runtime_error("probe pattern run failure");
            }
        }
        slic3r_api::MutableExtrusionEntity(surface.output).append_child_move(group.mutable_view());
    }
};

// The process-lifetime probe shared by registration and activation.
inline ProbePattern &pattern_probe()
{
    static ProbePattern probe(reinterpret_cast<orchestrator_handle *>(&Orchestrator::instance()));
    return probe;
}

} // namespace Slic3r::Test::ProbePatternPlugin

#endif // probe_pattern_plugin_hpp_
