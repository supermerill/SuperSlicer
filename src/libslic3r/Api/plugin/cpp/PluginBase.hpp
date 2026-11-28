///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Api_plugin_cpp_PluginBase_hpp_
#define slic3r_Api_plugin_cpp_PluginBase_hpp_

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"
#include "libslic3r/Api/plugin/cpp/PluginContext.hpp"

/*
PluginBase publishes a C descriptor and function table for a C++ provider.
Derive from it for metadata and initialization; use PluginPipeline.hpp or a
service adapter for an executable provider. For example, construct a
long-lived provider with the host handle and register provider.c_instance()
with orchestrator_register_plugin(). The host borrows the object and its code,
which must remain stable until unregistered. Build the descriptor on one
thread before registration; its strings must stay valid while registered. initialize_impl() can register
settings and throw a diagnostic that the wrapper stores before returning to C.

PluginCallProgress counts work for one borrowed typed call. Keep this counter
alive for the whole session, or at least until all workers finish. Set phase
formats before sharing it, register totals with add_max(), then call
increment() after each unit. Use finish_run(phase) when a run ends before its
maximum and before moving to another phase. The host displays each new phase
without lowering progress.
*/

namespace slic3r_api {

namespace detail {

// Return the first unfinished phase index, or -1 when none remain.
template<class IsFinished>
int32_t first_progress_phase(uint32_t phase_count, IsFinished is_finished)
{
    for (uint32_t phase = 0; phase < phase_count; ++phase)
        if (!is_finished(phase))
            return int32_t(phase);
    return -1;
}

// Limit the reported completed units to the range of the phase.
inline uint32_t progress_units(int64_t done, uint32_t max)
{
    return uint32_t(std::clamp<int64_t>(done, 0, int64_t(max)));
}

// Compute the whole percentage of the completed units. An empty phase starts at zero.
inline int progress_percent(uint32_t done, uint32_t max)
{
    return max == 0 ? 0 : int(uint64_t(done) * 100u / max);
}

// Format transient status text. Return empty text for an absent or invalid format.
template<class... Args>
std::string format_progress_message(const char *format, Args... args)
{
    if (format == nullptr)
        return {};

    const int needed = std::snprintf(nullptr, 0, format, args...);
    if (needed <= 0)
        return {};

    std::vector<char> buffer(size_t(needed) + 1);
    std::snprintf(buffer.data(), buffer.size(), format, args...);
    return std::string(buffer.data(), size_t(needed));
}

} // namespace detail

// Counts work for one pipeline call without sharing a C++ object with the host.
// Set each phase's total before it becomes visible. Within a phase only
// strictly increasing whole percentages are published. Finish each run's
// phases in order so that every phase can be announced.
class PluginCallProgress
{
public:
    static constexpr uint32_t DefaultPhase = 0;
    static constexpr uint32_t MaxPhases = 16;

    // Borrow the call until all workers have joined. Each phase expects
    // run_count finish calls, one per object or other planned run.
    explicit PluginCallProgress(PluginCall call, uint32_t run_count = 1) noexcept
        : m_call(call), m_run_count(run_count)
    {
        m_phases[DefaultPhase].active.store(true);
    }

    // Activate the phase and borrow its printf format (completed units and total;
    // null uses the default). Configure before workers start and keep the string
    // alive until workers join; phases >= MaxPhases are ignored.
    void set_phase_format(uint32_t phase, const char *format) noexcept
    {
        if (phase < MaxPhases) {
            m_phases[phase].format = format != nullptr ? format : "Plugin progress: %u / %u";
            m_phases[phase].active.store(true);
        }
    }

    // Atomically register work for the default phase without publishing.
    void add_max(uint32_t count) noexcept { add_max(DefaultPhase, count); }

    // Atomically register work and activate the phase without publishing.
    void add_max(uint32_t phase, uint32_t count) noexcept
    {
        if (phase < MaxPhases) {
            m_phases[phase].max.fetch_add(count);
            m_phases[phase].active.store(true);
        }
    }

    // Count one completed unit and publish if the visible phase or whole percentage advances.
    void increment(uint32_t phase = DefaultPhase) noexcept { increment_by(phase, 1); }

    // Count completed units in the default phase and publish if the visible phase or whole percentage advances.
    void increment_by(uint32_t count) noexcept { increment_by(DefaultPhase, count); }

    // Count completed units and publish if the phase or whole percentage advances.
    void increment_by(uint32_t phase, uint32_t count) noexcept
    {
        if (phase >= MaxPhases)
            return;
        m_phases[phase].done.fetch_add(count);
        publish_if_advanced();
    }

    // Finish one planned run. The final run fills missing units and shows the
    // next phase, or the last phase's completion when no phase remains. Ignored
    // for inactive or out-of-range phases.
    void finish_run(uint32_t phase = DefaultPhase) noexcept
    {
        if (phase >= MaxPhases || !m_phases[phase].active.load())
            return;
        Phase &work = m_phases[phase];
        if (work.finished_runs.fetch_add(1) + 1 != m_run_count)
            return;
        const uint32_t total = work.max.load();
        uint32_t done = work.done.load();
        while (done < total && !work.done.compare_exchange_weak(done, total)) {}
        publish_if_advanced(int32_t(phase));
    }

    // Read the number of completed units in a phase without waiting for publication.
    uint32_t done(uint32_t phase = DefaultPhase) const noexcept
    {
        return phase < MaxPhases ? m_phases[phase].done.load() : 0;
    }

    // Read the number of expected units in a phase.
    uint32_t max(uint32_t phase = DefaultPhase) const noexcept
    {
        return phase < MaxPhases ? m_phases[phase].max.load() : 0;
    }

private:
    struct Phase {
        std::atomic<uint32_t> done {0};
        std::atomic<uint32_t> max {0};
        std::atomic<uint32_t> finished_runs {0};
        std::atomic<bool> active {false};
        const char *format = "Plugin progress: %u / %u";
    };

    struct Update {
        int32_t phase = -1;
        uint32_t done = 0;
        uint32_t max = 0;
        int percent = 0;

        // Sort first by phase, then by its whole percentage, with -1 for no update.
        int key() const noexcept { return phase < 0 ? -1 : phase * 101 + percent; }
    };

    // Read the text counts and percentage for the phase that should be displayed.
    // A new empty phase can announce itself, but empty initial work stays silent.
    Update visible_update(int32_t completed_phase) const noexcept
    {
        int32_t phase = detail::first_progress_phase(MaxPhases, [this](uint32_t index) {
            const Phase &work = m_phases[index];
            return !work.active.load() ||
                (work.finished_runs.load() >= m_run_count && work.done.load() >= work.max.load());
        });
        if (phase < 0)
            phase = completed_phase;
        if (phase < 0)
            return {};
        const uint32_t total = max(uint32_t(phase));
        if (total == 0 && phase == int32_t(DefaultPhase))
            return {};
        const uint32_t count = detail::progress_units(done(uint32_t(phase)), total);
        return {phase, count, total, detail::progress_percent(count, total)};
    }

    // Skip unchanged updates without locking. Under the publication lock,
    // recheck the visible phase and never publish a stale phase or percentage.
    // Formatting and status delivery are best effort and cannot stop the work.
    void publish_if_advanced(int32_t completed_phase = -1) noexcept
    {
        if (visible_update(completed_phase).key() <= m_last_update.load())
            return;
        try {
            const std::lock_guard<std::mutex> lock(m_publish_mutex);
            const Update update = visible_update(completed_phase);
            if (update.key() <= m_last_update.load())
                return;
            // Format on the stack first; fall back to heap allocation if truncated.
            char buffer[128];
            const char *format = m_phases[uint32_t(update.phase)].format;
            const int length = std::snprintf(buffer, sizeof(buffer), format, update.done, update.max);
            const double fraction = double(update.percent) / 100.0;
            if (length >= int(sizeof(buffer))) {
                const std::string message = detail::format_progress_message(format, update.done, update.max);
                m_call.progress(fraction, message.c_str());
            } else {
                m_call.progress(fraction, length > 0 ? buffer : nullptr);
            }
            m_last_update.store(update.key());
        } catch (...) {
            // A formatting or locking failure must not interrupt the plugin.
        }
    }

    PluginCall m_call;
    const uint32_t m_run_count;
    std::array<Phase, MaxPhases> m_phases;
    std::atomic<int> m_last_update {-1};
    std::mutex m_publish_mutex;
};

// Base class for C++ plugins exposed through the C ABI.
//
// Implement the metadata methods, and use initialize_impl() to register settings.
class PluginBase
{
public:
    virtual ~PluginBase() = default;

    // Start definition with raw_exclusive_group_def_init(); this member supplies its own id.
    // Return true when added, or false when already present or when this member's metadata could not be prepared.
    // Throw std::invalid_argument when the application rejects the description with a negative C result.
    bool register_exclusive_group(slicing_step_t step, raw_exclusive_group_def definition) const
    {
        if (m_descriptor_failed)
            return false;
        definition.declaring_plugin_id = id_impl();
        const int32_t result = orchestrator_register_exclusive_group(m_orchestrator, step, &definition);
        if (result < 0)
            throw std::invalid_argument("Cannot register exclusive group definition");
        return result == 1;
    }

    // Return the C ABI instance registered with orchestrator_register_plugin().
    // Capture the descriptor on the first call. Log any failure and expose no descriptor for the host to reject.
    // Built-in plugins usually expose this through a register_*_plugin()
    // function; external plugin DLLs usually call it from register_plugin().
    plugin_instance c_instance() const noexcept
    {
        plugin_instance instance = {};
        instance.ctx = const_cast<PluginBase *>(this);
        if (m_descriptor.struct_size == 0 && !m_descriptor_failed) {
            try {
                materialize_descriptor();
            } catch (const std::exception &error) {
                log_descriptor_failure(error.what());
            } catch (...) {
                log_descriptor_failure("Unknown C++ exception");
            }
        }
        // The table is copied because the execution interface depends on the provider.
        m_instance_vtable = vtable();
        m_instance_vtable.get_interface = get_interface_impl();
        instance.vt = &m_instance_vtable;
        return instance;
    }

private:
    // Fill the descriptor and instance-owned arrays, borrowing strings from the plugin.
    // Invalid counts and allocation failures throw before publishing the descriptor.
    void materialize_descriptor() const
    {
        const char *const *deps = dependencies_impl();
        for (uint32_t i = 0; deps != nullptr && deps[i] != nullptr; ++i) {
            if (i == RAW_PLUGIN_MAX_DEPENDENCIES)
                throw std::runtime_error("Plugin returned an invalid dependencies count.");
            m_dependencies.push_back(deps[i]);
        }

        const int32_t used_count = used_config_keys(nullptr);
        const int32_t defined_count = defined_config_keys(nullptr);
        if (used_count < 0 || used_count > RAW_PLUGIN_MAX_CONFIG_KEYS)
            throw std::runtime_error("Plugin returned an invalid used_config_keys count.");
        if (defined_count < 0 || defined_count > RAW_PLUGIN_MAX_CONFIG_KEYS)
            throw std::runtime_error("Plugin returned an invalid defined_config_keys count.");
        m_used_keys.assign(size_t(used_count), raw_used_config_key{});
        m_defined_keys.assign(size_t(defined_count), nullptr);
        const int32_t used_written = used_count == 0 ? 0 : used_config_keys(m_used_keys.data());
        const int32_t defined_written = defined_count == 0 ? 0 : defined_config_keys(m_defined_keys.data());
        if (used_written < 0 || used_written > used_count)
            throw std::runtime_error("Plugin wrote an invalid used_config_keys count.");
        if (defined_written < 0 || defined_written > defined_count)
            throw std::runtime_error("Plugin wrote an invalid defined_config_keys count.");

        m_descriptor = {
            sizeof(raw_plugin_descriptor), step_impl(), id_impl(), name_impl(), description_impl(),
            exclusive_group_impl(), priority_impl(), exclusive_group_priority_impl(),
            {m_dependencies.data(), uint32_t(m_dependencies.size())},
            uint32_t(used_written), uint32_t(defined_written), m_used_keys.data(), m_defined_keys.data()
        };
    }

    // Mark materialization failed and log the reason through a fixed buffer, which may truncate it, without allocating.
    void log_descriptor_failure(const char *reason) const noexcept
    {
        m_descriptor_failed = true;
        const char *id = id_impl();
        char message[1024];
        std::snprintf(message, sizeof(message), "Cannot prepare plugin metadata for '%s': %s",
                      id != nullptr && id[0] != '\0' ? id : "(unknown)", reason);
        orchestrator_send_log(m_orchestrator, RAW_PLUGIN_LOG_ERROR, message);
    }

protected:
    // Constructor: please give the orchestrator that register you so you can reuse it afterwards.
    PluginBase(orchestrator_handle *orch) : m_orchestrator(orch) {
        assert(m_orchestrator);
    }

    // Stable plugin identifier. It must be unique among registered plugins.
    virtual const char *id_impl() const noexcept = 0;

    // Return a C interface lookup callback, or nullptr; the host may call it before initialization.
    virtual plugin_get_interface_fn get_interface_impl() const noexcept { return nullptr; }

    // Short user-facing plugin name. It is used in plugin selectors while
    // id_impl() remains the stable serialized value. Override when the id is
    // too technical for end users.
    virtual const char *name_impl() const noexcept { return id_impl(); }

    // Longer user-facing description. Dialogs may show this as helper text.
    virtual const char *description_impl() const noexcept { return ""; }

    // Exclusive group id. Plugins sharing the same group are mutually
    // exclusive: the host creates one selector and runs only the selected
    // active plugin. A plugin that has no alternatives should use its own id as
    // a singleton group; this makes it possible for a future alternative to
    // target the old plugin without modifying the old implementation.
    virtual const char *exclusive_group_impl() const noexcept { return id_impl(); }

    // Pipeline step where the plugin runs, for example STEP_POST_SLICING.
    virtual slicing_step_t step_impl() const noexcept = 0;

    // Return nullptr or a list terminated by nullptr. The list must include
    // the terminator even at RAW_PLUGIN_MAX_DEPENDENCIES; the count limit
    // cannot protect an unterminated array. Strings remain valid while registered.
    virtual const char *const *dependencies_impl() const noexcept = 0;

    // Lower priority runs first inside a step.
    virtual int32_t priority_impl() const noexcept = 0;
    // Return this member's preference rank among alternatives.
    virtual int32_t exclusive_group_priority_impl() const noexcept { return RAW_PLUGIN_DEFAULT_EXCLUSIVE_GROUP_PRIORITY; }

    // Configuration options read or defined by this plugin. The default is
    // empty; every key returned by defined_config_keys() must also be present.
    // Return the required count with keys == nullptr. Otherwise fill at most
    // that many entries and return the number written, from zero to the capacity.
    // The plugin owns the key strings and keeps them valid while registered.
    virtual int32_t used_config_keys(raw_used_config_key *keys) const noexcept
    {
        (void)keys;
        return 0;
    }

    // Configuration option keys created by this plugin. The host uses this
    // declaration for early activation checks; orchestrator_create_option_def()
    // still performs the full definition compatibility validation. The host
    // obtains each defined key's type from used_config_keys(). With keys == nullptr,
    // return the required count; otherwise write at most that many borrowed keys
    // and return the number written. Keep their strings valid while registered.
    virtual int32_t defined_config_keys(const char **keys) const noexcept
    {
        (void)keys;
        return 0;
    }

    // Register settings once; an exception becomes a diagnostic to the host.
    virtual void initialize_impl() const {}

private:
    // Return success or store the diagnostic without unwinding through C.
    int32_t initialize_safe() const noexcept {
        try {
            initialize_impl();
            return PLUGIN_ERROR_OK;
        } catch (const std::exception &error) {
            return orchestrator_set_error_message(m_orchestrator, error.what());
        } catch (...) {
            return orchestrator_set_error_message(m_orchestrator, "Unknown C++ exception in plugin initialization");
        }
    }


    // Borrow the plugin's descriptor, or return nullptr after failed materialization, without changing state.
    static const raw_plugin_descriptor *get_plugin_data_bridge(void *plugin_ctx) noexcept
    {
        const PluginBase &plugin = *static_cast<const PluginBase *>(plugin_ctx);
        return plugin.m_descriptor_failed ? nullptr : &plugin.m_descriptor;
    }

    // Borrow and initialize the provider, returning a diagnostic id on failure.
    static int32_t initialize_bridge(void *plugin_ctx) noexcept
    {
        return static_cast<PluginBase *>(plugin_ctx)->initialize_safe();
    }

    // Borrow the shared function table, which carries the API version this header was compiled with.
    static const plugin_vtable &vtable() noexcept
    {
        static const plugin_vtable vt = {
            sizeof(plugin_vtable),
            {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR},
            &PluginBase::get_plugin_data_bridge,
            &PluginBase::initialize_bridge,
            nullptr
        };
        return vt;
    }

    // Per-instance function table with the selected interface lookup.
    mutable plugin_vtable m_instance_vtable = {};
    // This instance owns the descriptor and its arrays, which borrow the plugin's strings.
    mutable raw_plugin_descriptor m_descriptor = {};
    // Set once when materialization fails: no retry, get_plugin_data() returns nullptr and
    // register_exclusive_group() returns false.
    mutable bool m_descriptor_failed = false;
    mutable std::vector<const char *> m_dependencies;
    mutable std::vector<raw_used_config_key> m_used_keys;
    mutable std::vector<const char *> m_defined_keys;

protected:
    orchestrator_handle *m_orchestrator;
};

} // namespace slic3r_api


#endif // slic3r_Api_plugin_cpp_PluginBase_hpp_
