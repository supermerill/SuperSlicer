///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/* Host side of the INFILL_PATTERN service.

   INFILL_PATTERN plugins are not slicing steps: another step plugin asks the
   host to run one of them on one surface. STEP_INFILL generators do this
   through the C callbacks resolve_pattern_id() and generate_pattern() of their
   payload (other steps may offer the same callbacks). Those callbacks
   forward to one InfillPatternService owned by the step run.

   Bind the Print's run before construction and keep it bound until destruction.
   Translate the configured string with resolve_pattern_id(), then pass each
   surface and its output to generate_pattern(). Infill prepares each used
   pattern with its discovered groups before generation. Support prepares
   eligible patterns with an empty batch at construction, which STEP_SUPPORT
   defers until first use. Required preparation is unavailable
   in support. A pattern not requiring preparation can also run in discovery.

   Join all generation before destroying the service. Lookups and generation
   read the registry and provider states; preparation does not overlap those
   calls. The execution serializes storage bookkeeping and diagnostic writes.
   Catch failures from the service at step callbacks before returning to C. */
#ifndef steps_infillpatternservice_hpp_
#define steps_infillpatternservice_hpp_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_infill.h"

namespace Slic3r {
class Plugin;
class Print;

namespace Steps {

class InfillPatternService
{
public:
    // Allow uses the infill discovery batch. Refuse prepares non-required
    // patterns with an empty batch and never generates required patterns.
    enum class SetupPatterns { Allow, Refuse };

    // Build the registry and, in Refuse mode, prepare eligible patterns with an empty batch.
    InfillPatternService(Orchestrator &orchestrator, Print &print, SetupPatterns setup_patterns);
    InfillPatternService(const InfillPatternService &) = delete;
    InfillPatternService &operator=(const InfillPatternService &) = delete;

    // True when no pattern plugin is active, so every resolve fails.
    bool empty() const { return m_patterns.empty(); }

    // Translate a configured pattern plugin id into its runtime id. An inactive
    // id falls back to the first active pattern with a warning; with no active
    // pattern it returns INFILL_PATTERN_RUNTIME_ID_INVALID.
    infill_pattern_runtime_id resolve_pattern_id(const char *pattern_plugin_id) const;

    // Return the stable plugin id; never NULL, and "" for an unknown id.
    const char *pattern_plugin_id(infill_pattern_runtime_id pattern_id) const noexcept;

    // Prepare one pattern for subsequent generation. Ignore unknown ids.
    // When requested, record a failure of this pattern before propagating the stop.
    void initialize_pattern(infill_pattern_runtime_id pattern_id,
                            const run_ctx_infill_pattern_init &payload, bool *prepare_failed = nullptr);

    // Invoke the selected pattern on one surface. Returns
    // 0 without generating anything for an unknown id or a refused pattern,
    // and 1 otherwise. Throws when the pattern reports an error or the print is
    // cancelled, like every guarded plugin phase.
    int32_t generate_pattern(infill_pattern_runtime_id pattern_id, run_ctx_infill_pattern payload);
    // After all generation has joined, close every session and propagate any stop.
    void finish();

private:
    // Own the execution and any provider state until the service is destroyed.
    struct Pattern
    {
        // Release provider state even when construction or generation failed.
        ~Pattern() noexcept;
        // Release an opened state once, consuming it even when finish fails.
        void close() noexcept;
        Plugin *plugin = nullptr;
        const struct raw_infill_pattern_interface *table = nullptr;
        std::unique_ptr<PluginExecution> execution;
        void *state = nullptr;
        bool prepared = false;
    };

    // Look up a runtime id for generation, warning when it is unknown.
    Pattern *pattern_for_generation(infill_pattern_runtime_id pattern_id);

    Orchestrator &m_orchestrator;
    Print &m_print;
    SetupPatterns m_setup_patterns;
    std::atomic_bool m_first_error {false};
    std::map<std::string, infill_pattern_runtime_id> m_runtime_ids_by_plugin_id;
    std::map<infill_pattern_runtime_id, Pattern> m_patterns;
};

// Contain the exception being handled by the calling catch block at a pattern callback boundary (it
// rethrows it internally, so it must only be called from an active catch block): a print cancellation is
// left to the runner; a PluginStopped (a stop already requested, see Detail::PluginStopped) adds no message; any
// other exception is logged and added as an error message of the step, and the plugin stop is requested as
// a host failure on the supplied Print (or the bound run when null). A non-null output is
// then left as an empty collection. Never throws.
void contain_pattern_callback_failure(Orchestrator &orchestrator,
                                      slicing_step_t step,
                                      extrusion_entity_handle *output,
                                      const Print *print = nullptr) noexcept;

// Remove children and any direct path without allocating or changing the root identity.
// The borrowed output becomes an empty collection. Never throws.
void empty_output(extrusion_entity_handle *output) noexcept;

} // namespace Steps
} // namespace Slic3r

#endif // steps_infillpatternservice_hpp_
