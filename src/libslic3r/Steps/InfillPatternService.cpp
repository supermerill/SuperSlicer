///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/* Implementation of the shared INFILL_PATTERN service (see the header for the
   usage sequence and the concurrency rules).

   The constructor assigns compact runtime IDs to the active typed providers.
   Each entry owns an execution for diagnostics and allocations, and an
   optional state returned by prepare. Generation reads that state without
   modifying the entry, so different surfaces may generate at once. Destruction
   finishes any opened state after generation, including a partial preparation.

       InfillPatternService()
           `-- initialize_pattern() [empty support batch if eligible]
               `-- table.prepare() [open provider state]
       generate_pattern()
           |-- pattern_for_generation() [resolve the runtime ID]
           |-- Plugin::generate_infill_pattern() [borrow state and output]
           `-- check_result() [attribute failure; clear failed output]
       Pattern::~Pattern()
           `-- close() -> table.finish() [fallback during unwinding]
       finish() -> close() [release all states before checking for a stop]

   The file also holds failure containment for the host payload callbacks of
   steps that offer the pattern callbacks, and for the STEP_INFILL assignment,
   recipe-modifier and extrusion publication callbacks, which use it even
   though they do not forward to the service. These callbacks cross the C ABI,
   so no C++ exception escapes them. */
#include "InfillPatternService.hpp"

#include <cassert>
#include <string>
#include <utility>

#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepRunner.hpp"

namespace Slic3r::Steps {
namespace {

// Attribute a zero result to its provider unless an earlier failure or stop won.
void check_result(Orchestrator &host, Print &print, const Plugin &plugin,
                  PluginExecution &execution, int32_t result, const char *phase);

void check_result(Orchestrator &host, Print &print, const Plugin &plugin,
                  PluginExecution &execution, int32_t result, const char *phase)
{
    if (result == 0 && !execution.stopped())
        plugin_call_report_error(execution.handle(), "Infill pattern failed without a diagnostic.");
    const std::atomic_bool failed {execution.failed()};
    Detail::throw_if_plugin_stopped(host, print, INFILL_PATTERN, plugin, failed, phase);
}

} // namespace

InfillPatternService::Pattern::~Pattern() noexcept
{
    close();
}

void InfillPatternService::Pattern::close() noexcept
{
    if (state != nullptr) {
        void *owned = std::exchange(state, nullptr);
        try {
            const auto scope = execution->bind_run();
            table->finish(table->header.ctx, execution->handle(), owned);
        } catch (...) {
            if (!execution->stopped())
                plugin_call_report_error(execution->handle(), "Infill pattern finish threw an exception.");
        }
    }
}

void InfillPatternService::finish()
{
    for (auto &[id, pattern] : m_patterns)
        pattern.close();
    m_print.throw_if_canceled();
    if (!m_orchestrator.is_plugin_cancelled(&m_print))
        return;
    const auto cause = m_orchestrator.plugin_stop_cause(&m_print);
    for (const auto &[id, pattern] : m_patterns)
        if (pattern.execution->failed() || cause.plugin == pattern.plugin)
            check_result(m_orchestrator, m_print, *pattern.plugin, *pattern.execution, 1, "finish");
    throw Detail::PluginStopped("Infill pattern service stopped during finish.");
}

InfillPatternService::InfillPatternService(Orchestrator &orchestrator,
                                           Print &print,
                                           SetupPatterns setup_patterns)
    : m_orchestrator(orchestrator), m_print(print), m_setup_patterns(setup_patterns)
{
    // Runtime ids are one-based so 0 can remain the invalid value exposed by
    // the C ABI. They are rebuilt for each run; plugin config and UI keep using
    // plugin->get_id().
    infill_pattern_runtime_id next_runtime_id = 1;
    Orchestrator::RunContext *run = orchestrator.find_run_context(&print);
    for (Plugin *plugin : orchestrator.get_active_plugins_for_step(INFILL_PATTERN)) {
        if (plugin == nullptr || plugin->infill_pattern_interface() == nullptr)
            continue;
        if (run == nullptr)
            throw std::logic_error("Infill patterns require a Print run scope.");

        const infill_pattern_runtime_id runtime_id = next_runtime_id++;
        m_runtime_ids_by_plugin_id.emplace(plugin->get_id(), runtime_id);
        Pattern &pattern = m_patterns[runtime_id];
        pattern.plugin = plugin;
        pattern.table = plugin->infill_pattern_interface();
        pattern.execution = std::make_unique<PluginExecution>(orchestrator, *plugin, print, INFILL_PATTERN, *run,
                                                              &m_first_error);
    }

    // Support has no discovery batch, but may open Print-local optional state.
    if (setup_patterns == SetupPatterns::Refuse) {
        run_ctx_infill_pattern_init payload = {};
        payload.print = reinterpret_cast<const print_handle *>(&print);
        for (const std::pair<const infill_pattern_runtime_id, Pattern> &entry : m_patterns)
            if (!entry.second.table->requires_preparation)
                this->initialize_pattern(entry.first, payload);
    }
}

infill_pattern_runtime_id InfillPatternService::resolve_pattern_id(const char *pattern_plugin_id) const
{
    const std::string requested_id = pattern_plugin_id != nullptr ? pattern_plugin_id : "";
    const std::map<std::string, infill_pattern_runtime_id>::const_iterator selected =
        m_runtime_ids_by_plugin_id.find(requested_id);
    if (selected != m_runtime_ids_by_plugin_id.end())
        return selected->second;

    // The monotoniclines pattern was removed because it was identical to
    // monotonic. Presets may still store its id; resolve it to monotonic so
    // they keep slicing with the same result instead of the generic fallback.
    if (requested_id == "monotoniclines")
        return resolve_pattern_id("monotonic");

    // Presets can outlive plugin activation changes. Falling back keeps the
    // slice usable, while the warning tells the user that the selected pattern
    // id is no longer available in the active plugin set.
    if (!m_patterns.empty()) {
        const std::map<infill_pattern_runtime_id, Pattern>::const_iterator fallback = m_patterns.begin();
        const std::string message = "Infill pattern '" + requested_id + "' is not active; using '" +
                                    fallback->second.plugin->get_id() + "' instead.";
        m_orchestrator.add_plugin_message(Orchestrator::PluginMessageLevel::Warning,
                                          fallback->second.plugin,
                                          INFILL_PATTERN,
                                          message.c_str());
        return fallback->first;
    }

    return INFILL_PATTERN_RUNTIME_ID_INVALID;
}

// Look up the stable plugin id by runtime id. The map lookup and c_str() do not allocate; the returned pointer is
// borrowed from the registered Plugin, never NULL, and empty for an unknown id.
const char *InfillPatternService::pattern_plugin_id(infill_pattern_runtime_id pattern_id) const noexcept
{
    // The returned string is owned by Plugin and stays valid while the plugin
    // registry exists; callers treat it as borrowed.
    const std::map<infill_pattern_runtime_id, Pattern>::const_iterator found = m_patterns.find(pattern_id);
    if (found == m_patterns.end())
        return "";
    return found->second.plugin->get_id().c_str();
}

void InfillPatternService::initialize_pattern(infill_pattern_runtime_id pattern_id,
                                             const run_ctx_infill_pattern_init &payload, bool *prepare_failed)
{
    const std::map<infill_pattern_runtime_id, Pattern>::iterator found = m_patterns.find(pattern_id);
    if (found == m_patterns.end())
        return;

    Pattern &pattern = found->second;
    if (pattern.prepared || pattern.table->prepare == nullptr ||
        (m_setup_patterns == SetupPatterns::Refuse && pattern.table->requires_preparation))
        return;
    const auto scope = pattern.execution->bind_run();
    int32_t result = 0;
    if (!pattern.execution->stopped()) {
        try {
            result = pattern.table->prepare(pattern.table->header.ctx, pattern.execution->handle(), &payload, &pattern.state);
        } catch (const std::exception &error) {
            plugin_call_report_error(pattern.execution->handle(), error.what());
        } catch (...) {
            plugin_call_report_error(pattern.execution->handle(), "Infill pattern prepare threw an exception.");
        }
    }
    try {
        check_result(m_orchestrator, m_print, *pattern.plugin, *pattern.execution, result, "initialize_object");
    } catch (...) {
        if (prepare_failed != nullptr)
            *prepare_failed = pattern.execution->failed();
        throw;
    }
    pattern.prepared = true;
}

int32_t InfillPatternService::generate_pattern(infill_pattern_runtime_id pattern_id, run_ctx_infill_pattern payload)
{
    Pattern *pattern = this->pattern_for_generation(pattern_id);
    if (pattern == nullptr)
        return 0;

    // Refuse required preparation that has not completed, without dispatching generation.
    if (pattern->table->requires_preparation && !pattern->prepared) {
        const std::string message = "Infill pattern '" + pattern->plugin->get_id() +
            (m_setup_patterns == SetupPatterns::Refuse ?
                "' needs the STEP_INFILL initialization pass and cannot be called from this step; no path was generated." :
                "' needs preparation before generation; no path was generated.");
        m_orchestrator.add_plugin_message(Orchestrator::PluginMessageLevel::Error,
                                          pattern->plugin,
                                          INFILL_PATTERN,
                                          message.c_str());
        return 0;
    }

    // The pattern plugin receives the exact surface recipe and an empty output
    // extrusion root. It does not know how it was selected; that remains the
    // responsibility of the calling step and the runtime registry above.
    const auto scope = pattern->execution->bind_run();
    try {
        int32_t result = 0;
        if (!pattern->execution->stopped()) {
            try {
                result = pattern->plugin->generate_infill_pattern(pattern->execution->handle(), pattern->state, payload);
            } catch (const std::exception &error) {
                plugin_call_report_error(pattern->execution->handle(), error.what());
            } catch (...) {
                plugin_call_report_error(pattern->execution->handle(), "Infill pattern generate threw an exception.");
            }
        }
        if (result == 0 && payload.output != nullptr)
            empty_output(payload.output);
        check_result(m_orchestrator, m_print, *pattern->plugin, *pattern->execution, result, "run");
        return result != 0;
    } catch (...) {
        if (payload.output != nullptr)
            empty_output(payload.output);
        throw;
    }
}

InfillPatternService::Pattern *InfillPatternService::pattern_for_generation(infill_pattern_runtime_id pattern_id)
{
    if (pattern_id == INFILL_PATTERN_RUNTIME_ID_INVALID)
        return nullptr;

    const std::map<infill_pattern_runtime_id, Pattern>::iterator selected = m_patterns.find(pattern_id);
    if (selected != m_patterns.end())
        return &selected->second;

    // A runtime id is created only by this service for the current run. If it
    // cannot be found here, a caller kept an id past its valid lifetime or wrote
    // an arbitrary value. Do not guess a pattern: emitting no extrusion is
    // safer than silently using the wrong algorithm.
    const std::string message = "Unknown runtime infill pattern id '" + std::to_string(pattern_id) + "'.";
    m_orchestrator.add_plugin_message(Orchestrator::PluginMessageLevel::Warning,
                                      nullptr,
                                      INFILL_PATTERN,
                                      message.c_str());
    return nullptr;
}

// Called from a catch block of a step callback. The failure is handled by Detail::contain_callback_failure
// (StepRunner.hpp), which rethrows the active exception internally: a CanceledException is left to the
// runner; a PluginStopped only requests the stop again and adds no message; any other exception is logged,
// added as an error message of the step, and the plugin stop is requested as a host failure. output is then emptied in all cases, because a failed fill may have written part of its
// result into it. Nothing escapes.
void contain_pattern_callback_failure(Orchestrator &orchestrator,
                                      slicing_step_t step,
                                      extrusion_entity_handle *output, const Print *print) noexcept
{
    Detail::contain_callback_failure(orchestrator, step, print);
    if (output != nullptr)
        empty_output(output);
}

void empty_output(extrusion_entity_handle *output) noexcept
{
    ExtrusionEntity &entity = *reinterpret_cast<ExtrusionEntity *>(output);
    // Clear a direct path first so mutable child access cannot allocate a child to preserve it.
    if (ArcPolyline *path = entity.polyline_or_null())
        path->clear();
    entity.children().clear();
}

} // namespace Slic3r::Steps
