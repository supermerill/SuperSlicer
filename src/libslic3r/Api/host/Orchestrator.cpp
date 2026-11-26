///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "Orchestrator.hpp"
#include "PluginCallContext.hpp"
#include "GCodeExportMetadata.hpp"
#include "GCodeReaderService.hpp"
#include "GCodeThumbnailRenderer.hpp"
#include "GCodeThumbnailEncoder.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include <boost/algorithm/string/predicate.hpp>
#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>
#include <boost/nowide/iostream.hpp>

#include "libslic3r/Api/plugin/c/slic3r_config_def.h"
#include "libslic3r/Api/plugin/c/slic3r_gcode_reader.h"
#include "libslic3r/Api/plugin/c/slic3r_gcode_script.h"
#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_export.h"
#include "libslic3r/Api/plugin/cpp/PluginBase.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeFilePublisher.hpp"
#include "libslic3r/Config/ConfigDef.hpp"
#include "libslic3r/Config/FFFPrintConfig.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/FilesystemTransaction.hpp"
#include "libslic3r/GCode.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Plugins/BridgeDetector.hpp"
#include "libslic3r/Plugins/GCode/Exporter/DefaultGCodeExporter.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepReadGeneratedGcode.hpp"
#include "libslic3r/SurfaceCollection.hpp"
#include "libslic3r/Thread.hpp"
#include "libslic3r/UiLayoutMerger.hpp"
#include "libslic3r/Utils.hpp"

#include "ApiHostUtils.hpp"
#include "ClipperShapes.hpp"
#include "Plugin.hpp"

/*
This file registers plugins, creates their selection settings and runs their jobs.
The host is the slicer application that loads plugins. Orchestrator is its
process-wide manager; a plugin is a component that performs a slicing job.

Use instance(), then plugin_registration_scope() to identify an installed
package directory while register_plugin() introduces its instances.
PluginRegistrationScope ends that directory association when destroyed.
PluginPackageLoadReport stores load errors and non-fatal internal warnings.

An exclusive group contains alternative plugins for one processing step.
Its selector is a setting naming the member to use. ExclusiveGroupDefinition
stores text, source package and StepSelectorTraits, its placement and selection
rules. Register built-in or member descriptions, enable members, then call
elect_exclusive_group_definitions(), create_selector_print_config() and
finalize_selector_option() to retain descriptions, create settings and filter
unavailable choices. The retained description also controls text translation.

RunContext holds progress counters and stop state for one independent print.
enter_run() associates it with the calling thread and, when supplied, a Print.
prepare_plugin_host_context() copies the pointer for worker callbacks.
Plugin::setup/setup_run/run and the C parallel loops install this association
on each calling thread. The owner keeps RunContext alive until all calls finish.

PluginStorage is still shared by the plugin's executions. Print tracks which
plugins prepared data so it can ask clear(print, storage) to release that data.
Cleanup happens when recomputing from a saved pipeline boundary or destroying Print.

initialize_plugins() interprets each initialization return code, disables
failures and preserves an already-recorded rejection. execute_plugin() runs
a service, a directly callable job, with borrowed data valid for that call.
User intent is separate from executable membership. Registration observes module
properties; resolution combines host/built-in seeds and package declarations.
See doc/plugins/package-abi.md for resolution and doc/plugins/properties.md for
registry ownership, reuse and replacement rules.
Per-call preparations and executions may run in parallel.
Invalidation means recomputing affected results; service steps resolve to
the processing stages that produce those results.

For file export, the host first asks the selected exporter whether it accepts
the configuration and firmware. That QUERY returns compatibility information
without writing output. EXPORT then uses a completed G-code reference and an
export-specific configuration. The reference belongs to the print; it is not
the destination file and must remain unchanged by the exporter.

The host calls the admitted export table directly. QUERY runs alone and does
not borrow the Print's stop state. EXPORT describes the form, copies validated
answers, then lends the renderer for publication. A form refusal stops only
this attempt and any call that borrows it, not the Print or other exports.

Operation notes:
- elect_exclusive_group_definitions
- create_selector_print_config
- create_print_config_impl
- record_plugin_initialization_failure
- finalize_plugin_option_defs
- enter_run: associate state with the driving thread and optional Print
- prepare_plugin_host_context: pass that association to callbacks
- prepare_plugin_run_context: supply progress counters and shared storage
- Plugin::setup / setup_run / run: install the association while calling the plugin
- clear_plugin_participants: release Print-specific caches at a later cleanup boundary

Representative direct calls (branches are not a timeline):

    Orchestrator::initialize_plugins()
        |-- this->is_plugin_active()
        |-- plugin_ptr->initialize()
        |-- error_message()
        |-- record_plugin_initialization_failure()
        |-- retain requested IDs when removing failed executable plugins
        |-- validate_used_config_key_definition()
        `-- resolve_active_plugin_contracts() [host/built-in seeds, then package maxima; includes failed requested IDs]

    Orchestrator::execute_plugin()
        |-- this->prepare_plugin_host_context()
        |-- this->prepare_plugin_run_context()
        |-- plugin.setup()
        `-- parallel_for()

    Orchestrator::select_gcode_exporter()
        `-- table.query [copy one compatibility answer]

    Orchestrator::export_print()
        |-- table.describe_inputs [copy form definitions, if any]
        |-- ExportInputsReceiver::ask [validate and commit answers]
        `-- table.export_gcode [publish, optionally encode using the typed parent]
*/

namespace Slic3r {

// Progress and stop diagnostics belong to an execution, while plugin allocations keep their checkpoint lifetime.
struct Orchestrator::RunContext::State
{
    std::atomic_bool plugin_cancel_requested { false };
    mutable std::mutex mutex;
    PluginStopCause stop_cause;
    std::map<Plugin *, std::unique_ptr<slic3r_api::PluginProgress>> progress_by_plugin;
};

namespace {
// RunScope borrows and restores this thread's innermost run binding.
thread_local Orchestrator::RunContext *g_active_run_context = nullptr;
}

// Return whether every field of the two selector declarations is equal.
static bool same_selector_traits(const StepSelectorTraits &lhs, const StepSelectorTraits &rhs);
// Compare copied text, package identity and setting rules without calling plugins or changing stored data; comparison cannot fail.
static bool same_group_definition(const Orchestrator::ExclusiveGroupDefinition &lhs,
                                  const Orchestrator::ExclusiveGroupDefinition &rhs);
// Check stage, key, window placement and recomputation rules without reserving a key; invalid descriptions return false.
static bool valid_selector_traits(const Orchestrator &host, slicing_step_t step, const StepSelectorTraits &traits);
// Compare the kind, stage and group named by two selector settings without changing them; comparison cannot fail.
static bool same_selector_identity(const Orchestrator::SelectorIdentity &lhs, const Orchestrator::SelectorIdentity &rhs);

// Compare normalized definitions and report the first differing field.
static bool config_option_def_compatible(const ConfigOptionDef &existing, const ConfigOptionDef &candidate, std::string *reason);
// Copy validated raw metadata and deserialize its default into a native definition.
static void populate_config_option_def_from_raw(ConfigOptionDef &out, const raw_config_option_def *def, const std::string &translation_domain);

// Reject an incompatible complete destination name with a user-facing suffix diagnostic.
static void require_exporter_extension(const Orchestrator::GCodeExporterSelection &selection,
                                       const std::string &destination);

namespace {

struct GCodeExportQueryCapture
{
    std::mutex mutex;
    uint32_t result_count = 0;
    raw_gcode_export_query_status status = RAW_GCODE_EXPORT_QUERY_UNSET;
    std::string extension;
    std::string message;
    std::string action_label;
    bool supports_removable_media = true;
    std::exception_ptr callback_exception;
};

// Validate one borrowed callback answer and copy its text into call-owned state; record validation or allocation exceptions for the caller without throwing across the C callback.
void capture_gcode_export_query(void *callback_context,
                                const raw_gcode_export_query_result *result) noexcept;

// Receives the outcome that an exporter reports and records it in the Print as soon as it arrives. It accepts one report
// and copies the borrowed strings during the call. It lives on the stack of Orchestrator::export_print(), so the
// callback cannot outlive the Print it updates.
class ExportResultReceiver
{
public:
    // Borrow the Print that owns the publication result.
    explicit ExportResultReceiver(Print &print) : m_print(print) {}
    // C callback given to the exporter; return 1 when the report was recorded, 0 when it was refused. Never throws.
    static int32_t report_callback(void *context, const char *local_path, const char *label) noexcept;

private:
    // Record the first report in the Print; refuse any other.
    int32_t report(const char *local_path, const char *label) noexcept;

    Print &m_print;
    std::mutex m_mutex;
    bool   m_reported = false;
};

// Own the stop state and diagnostic of one synchronous QUERY or EXPORT. EXPORT shares the
// state between description, publication and thumbnail children. The optional
// Print is read for cancellation only; this run does not replace its registration.
struct ExportAttempt {
    Orchestrator::RunContext run;
    std::string error;
    PluginExecution execution;

    // Bind the call to this attempt and optionally to a cancellable Print.
    ExportAttempt(Orchestrator &host, Plugin &plugin, Print *print)
        : execution(host, plugin, print, STEP_EXPORT, run, ServiceFailurePolicy::Local, nullptr, nullptr, &error) {}
};

// Request a stop only on this attempt's call and any children borrowing it.
void stop_export_attempt(ExportAttempt &attempt) noexcept { attempt.execution.request_stop(); }

// Copy one definition list, ask the requester after the provider joins, and
// commit only validated values. Refusal stops the attempt before publication.
class ExportInputsReceiver
{
public:
    // Borrow the attempt, provider and configuration, and own the requester callback.
    ExportInputsReceiver(Orchestrator &orchestrator, ExportAttempt &attempt, DynamicPrintConfig &config, const Plugin &plugin,
                         ExportInputsCallback callback) :
        m_orchestrator(orchestrator), m_attempt(attempt), m_config(config), m_plugin(plugin), m_callback(std::move(callback)) {}
    ExportInputsReceiver(const ExportInputsReceiver &) = delete;
    ExportInputsReceiver &operator=(const ExportInputsReceiver &) = delete;
    // Copy the borrowed form definitions without opening a form. Return 0 on refusal.
    static int32_t emit_callback(void *context, const raw_config_option_def *definitions, size_t count) noexcept;
    // Open the copied form and apply validated answers before publication.
    void ask();
    // Whether the requester cancelled the export.
    bool               canceled() const { return m_canceled; }
    // Borrow the first diagnostic, which may be empty if allocation failed.
    const std::string &error() const { return m_error; }
    // Record whether the receiver refused a definition or an answer.
    bool failed() const noexcept { return m_failed; }

private:
    // Copy definitions at most once and reject an invalid array.
    int32_t emit(const raw_config_option_def *definitions, size_t count);
    // Convert the definitions and propose a value for each; throw when a definition is refused.
    ExportInputForm make_form(const raw_config_option_def *definitions, size_t count) const;
    // Copy the answers of a validated form into the configuration; throw when an answer is missing or of another type.
    void copy_answers(const ExportInputForm &form);
    // Record the cause of a failure (the first one is kept) and ask the plugin to stop; return 0.
    int32_t fail(const char *message) noexcept;

    Orchestrator       &m_orchestrator;
    ExportAttempt      &m_attempt;
    DynamicPrintConfig &m_config;
    const Plugin       &m_plugin;
    ExportInputsCallback m_callback;
    std::mutex          m_mutex;
    bool                m_asked    = false;
    bool                m_canceled = false;
    bool                m_failed   = false;
    std::string         m_error;
    ExportInputForm     m_form;
};

// Translate a provider's status after checking the attempt's own diagnostic.
// The caller first checks user cancellation and form errors for EXPORT.
void check_export_provider(const ExportAttempt &attempt, raw_gcode_export_status status, const char *failure)
{
    if (attempt.execution.failed())
        throw RuntimeError(attempt.error.empty() ? failure : attempt.error);
    if (status == RAW_GCODE_EXPORT_CANCELLED || attempt.execution.stopped_externally()) {
        const Print *print = attempt.execution.print_or_null();
        throw ExportCanceledException(print != nullptr && print->canceled());
    }
    if (status != RAW_GCODE_EXPORT_OK)
        throw RuntimeError(failure);
}

// Call an admitted operation synchronously and contain foreign exceptions.
template<class Callback, class Record>
raw_gcode_export_status invoke_export_operation(ExportAttempt &attempt, Callback callback, void *ctx, const Record &record)
{
    try {
        return callback(ctx, attempt.execution.handle(), &record);
    } catch (const slic3r_api::PluginCancelled &) {
        return RAW_GCODE_EXPORT_CANCELLED;
    } catch (const std::exception &error) {
        attempt.execution.report_error(error.what());
    } catch (...) {
        attempt.execution.report_error("Unknown G-code exporter exception.");
    }
    return RAW_GCODE_EXPORT_ERROR;
}

// Lend a host renderer and a typed parent to each synchronous encode of the attempt.
struct ExportThumbnailLoan {
    Orchestrator &host;
    const Print &print;
    const raw_gcode_thumbnail_renderer *renderer;
    const PluginExecution &parent;

    // Use this export's fixed renderer and parent, never data supplied by the exporter.
    static raw_plugin_execution_status encode(void *context, const orchestrator_plugin_handle *provider,
        const raw_gcode_thumbnail_render_request *request, int32_t raw_image,
        void *result_context, gcode_exporter_emit_thumbnail_fn emit_result)
    {
        const auto &loan = *static_cast<const ExportThumbnailLoan *>(context);
        return encode_export_thumbnail(loan.host, provider, loan.print, loan.renderer, loan.parent,
                                       request, raw_image, result_context, emit_result);
    }
};
} // namespace

static bool graph_coordinate_equal(double lhs, double rhs);
static bool graph_enforced_values_equal(const GraphSettings &lhs, const GraphSettings &rhs);

// Derive the public report state from registrations and issues after every
// mutation. A package may register useful plugins before a later registration
// fails, which is reported as LoadedWithErrors instead of hiding those plugins.
static void update_plugin_package_load_state(PluginPackageLoadReport &report)
{
    if (report.issues.empty()) {
        report.state = PluginPackageLoadState::Loaded;
    } else if (report.registered_plugin_ids.empty()) {
        report.state = PluginPackageLoadState::Failed;
    } else {
        report.state = PluginPackageLoadState::LoadedWithErrors;
    }
}

Orchestrator *orchestrator_from_handle(orchestrator_handle *me) {
    return me == nullptr ? &Orchestrator::instance() : reinterpret_cast<Orchestrator *>(me);
}

const Orchestrator *orchestrator_from_handle(const orchestrator_handle *me) {
    return me == nullptr ? &Orchestrator::instance() : reinterpret_cast<const Orchestrator *>(me);
}

static ConfigOptionContainerType config_option_container_type(raw_container_type type)
{
    switch (type) {
    case RAW_CONTAINER_TYPE_PROJECT: return ConfigOptionContainerType::Project;
    case RAW_CONTAINER_TYPE_PLATER:  return ConfigOptionContainerType::Plater;
    case RAW_CONTAINER_TYPE_OBJECT:  return ConfigOptionContainerType::Object;
    case RAW_CONTAINER_TYPE_LAYER:   return ConfigOptionContainerType::Layer;
    case RAW_CONTAINER_TYPE_REGION:  return ConfigOptionContainerType::Region;
    case RAW_CONTAINER_TYPE_NONE:
    default:                         return ConfigOptionContainerType::None;
    }
}

static ConfigOptionType config_option_type(raw_config_option_type type)
{
    switch (type) {
    case RAW_CO_NONE:                    return coNone;
    case RAW_CO_BOOL:                    return coBool;
    case RAW_CO_INT:                     return coInt;
    case RAW_CO_FLOAT:                   return coFloat;
    case RAW_CO_FLOAT_OR_PERCENT:        return coFloatOrPercent;
    case RAW_CO_PERCENT:                 return coPercent;
    case RAW_CO_STRING:                  return coString;
    case RAW_CO_POINT:                   return coPoint;
    case RAW_CO_ENUM:                    return coEnum;
    case RAW_CO_GRAPH:                   return coGraph;
    case RAW_CO_VECTOR_BOOL:             return coBools;
    case RAW_CO_VECTOR_INT:              return coInts;
    case RAW_CO_VECTOR_FLOAT:            return coFloats;
    case RAW_CO_VECTOR_PERCENT:          return coPercents;
    case RAW_CO_VECTOR_FLOAT_OR_PERCENT: return coFloatsOrPercents;
    case RAW_CO_VECTOR_STRING:           return coStrings;
    case RAW_CO_VECTOR_POINT:            return coPoints;
    case RAW_CO_VECTOR_GRAPH:            return coGraphs;
    case RAW_CO_POINT3:                  return coPoint3;
    case RAW_CO_VECTOR_ENUM:
    default:                             return coNone;
    }
}

static bool raw_graph_type_valid(raw_graph_type type) noexcept
{
    return type == RAW_GRAPH_TYPE_SQUARE ||
           type == RAW_GRAPH_TYPE_LINEAR ||
           type == RAW_GRAPH_TYPE_SPLINE;
}

static GraphData::GraphType graph_type_from_raw(raw_graph_type type)
{
    switch (type) {
    case RAW_GRAPH_TYPE_SQUARE: return GraphData::GraphType::SQUARE;
    case RAW_GRAPH_TYPE_SPLINE: return GraphData::GraphType::SPLINE;
    case RAW_GRAPH_TYPE_NONE:
    case RAW_GRAPH_TYPE_LINEAR:
    default:                    return GraphData::GraphType::LINEAR;
    }
}

/* Validate pointer/count pairs and graph ranges before copying plugin memory. */
static bool raw_graph_settings_valid(const raw_config_option_def &def)
{
    const raw_graph_settings *settings = def.graph_settings;
    if (settings == nullptr)
        return true;
    if (def.type != RAW_CO_GRAPH && def.type != RAW_CO_VECTOR_GRAPH)
        return false;
    if ((settings->allowed_type_count > 0 && settings->allowed_types == nullptr) ||
        (settings->reset_values.point_count > 0 && settings->reset_values.points == nullptr) ||
        (settings->enforced_value_count > 0 && settings->enforced_values == nullptr) ||
        settings->enforced_value_count > 2)
        return false;

    // GraphDialog constructs bounded spin controls and divides by each step
    // while editing. Both axes therefore need finite, non-empty ranges and
    // finite positive increments before the definition reaches the GUI.
    if (!std::isfinite(settings->min_x) || !std::isfinite(settings->max_x) ||
        !std::isfinite(settings->step_x) || settings->min_x >= settings->max_x ||
        settings->step_x <= 0.0 ||
        !std::isfinite(settings->min_y) || !std::isfinite(settings->max_y) ||
        !std::isfinite(settings->step_y) || settings->min_y >= settings->max_y ||
        settings->step_y <= 0.0)
        return false;

    std::set<raw_graph_type> unique_types;
    for (uint32_t idx = 0; idx < settings->allowed_type_count; ++idx) {
        const raw_graph_type type = settings->allowed_types[idx];
        if (!raw_graph_type_valid(type) || !unique_types.insert(type).second)
            return false;
    }

    const raw_graph_data &reset = settings->reset_values;
    if (reset.begin_index > reset.end_index || reset.end_index > reset.point_count)
        return false;
    if (reset.point_count == 0) {
        if (reset.begin_index != 0 || reset.end_index != 0 ||
            (reset.type != RAW_GRAPH_TYPE_NONE && !raw_graph_type_valid(reset.type)))
            return false;
    } else if (!raw_graph_type_valid(reset.type)) {
        return false;
    }
    for (uint32_t idx = 0; idx < reset.point_count; ++idx) {
        const c_vec2d &point = reset.points[idx];
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            (idx > 0 && reset.points[idx - 1].x > point.x))
            return false;
    }
    for (uint32_t idx = 0; idx < settings->enforced_value_count; ++idx) {
        const c_vec2d &point = settings->enforced_values[idx];
        if ((!std::isfinite(point.x) && !std::isnan(point.x)) || !std::isfinite(point.y))
            return false;
    }
    return true;
}

/* Copy graph editor metadata into the host-owned ConfigOptionDef. */
static void populate_graph_settings_from_raw(ConfigOptionDef &out, const raw_graph_settings &source)
{
    out.graph_settings = std::make_shared<GraphSettings>();
    GraphSettings &destination = *out.graph_settings;
    destination.title = source.title == nullptr ? std::string() : std::string(source.title);
    destination.description = source.description == nullptr ? std::string() : std::string(source.description);
    destination.y_label = source.y_label == nullptr ? std::string() : std::string(source.y_label);
    destination.x_label = source.x_label == nullptr ? std::string() : std::string(source.x_label);
    destination.null_label = source.null_label == nullptr ? std::string() : std::string(source.null_label);
    destination.min_x = source.min_x;
    destination.max_x = source.max_x;
    destination.step_x = source.step_x;
    destination.min_y = source.min_y;
    destination.max_y = source.max_y;
    destination.step_y = source.step_y;
    destination.label_min_x = source.label_min_x == nullptr ? std::string() : std::string(source.label_min_x);
    destination.label_max_x = source.label_max_x == nullptr ? std::string() : std::string(source.label_max_x);
    destination.label_min_y = source.label_min_y == nullptr ? std::string() : std::string(source.label_min_y);
    destination.label_max_y = source.label_max_y == nullptr ? std::string() : std::string(source.label_max_y);

    destination.allowed_types.reserve(source.allowed_type_count);
    for (uint32_t idx = 0; idx < source.allowed_type_count; ++idx)
        destination.allowed_types.push_back(graph_type_from_raw(source.allowed_types[idx]));

    const raw_graph_data &reset = source.reset_values;
    destination.has_reset_vals = reset.type != RAW_GRAPH_TYPE_NONE;
    destination.reset_vals.begin_idx = reset.begin_index;
    destination.reset_vals.end_idx = reset.end_index;
    destination.reset_vals.type = graph_type_from_raw(reset.type);
    destination.reset_vals.graph_points.reserve(reset.point_count);
    for (uint32_t idx = 0; idx < reset.point_count; ++idx)
        destination.reset_vals.graph_points.emplace_back(reset.points[idx].x, reset.points[idx].y);

    destination.enforced_values.reserve(source.enforced_value_count);
    for (uint32_t idx = 0; idx < source.enforced_value_count; ++idx)
        destination.enforced_values.emplace_back(source.enforced_values[idx].x, source.enforced_values[idx].y);
}

static bool string_vector_equal(const std::vector<std::string> &lhs, const std::vector<std::string> &rhs)
{
    return lhs == rhs;
}

static bool optional_double_equal(const double lhs, const double rhs)
{
    return std::abs(lhs - rhs) < 1e-12;
}

static std::string config_option_def_default_serialized(const ConfigOptionDef &def)
{
    return def.default_value ? def.default_value->serialize() : std::string();
}

static bool enum_def_equal(const ConfigOptionDef &lhs, const ConfigOptionDef &rhs)
{
    if (lhs.enum_def.get() == nullptr || rhs.enum_def.get() == nullptr)
        return lhs.enum_def.get() == nullptr && rhs.enum_def.get() == nullptr;

    return lhs.enum_def->values() == rhs.enum_def->values() &&
           lhs.enum_def->labels() == rhs.enum_def->labels();
}

/* Treat matching NaN graph endpoint sentinels as the same coordinate. */
static bool graph_coordinate_equal(double lhs, double rhs)
{
    return lhs == rhs || (std::isnan(lhs) && std::isnan(rhs));
}

/* Compare enforced graph endpoints without applying NaN's IEEE inequality. */
static bool graph_enforced_values_equal(const GraphSettings &lhs, const GraphSettings &rhs)
{
    if (lhs.enforced_values.size() != rhs.enforced_values.size())
        return false;

    for (size_t idx = 0; idx < lhs.enforced_values.size(); ++idx) {
        const Vec2d &left = lhs.enforced_values[idx];
        const Vec2d &right = rhs.enforced_values[idx];
        if (!graph_coordinate_equal(left.x(), right.x()) ||
            !graph_coordinate_equal(left.y(), right.y()))
            return false;
    }
    return true;
}

static bool graph_settings_equal(const ConfigOptionDef &lhs, const ConfigOptionDef &rhs)
{
    if (!lhs.graph_settings || !rhs.graph_settings)
        return !lhs.graph_settings && !rhs.graph_settings;

    const GraphSettings &left = *lhs.graph_settings;
    const GraphSettings &right = *rhs.graph_settings;
    return left.title == right.title && left.description == right.description &&
           left.y_label == right.y_label && left.x_label == right.x_label &&
           left.null_label == right.null_label &&
           optional_double_equal(left.min_x, right.min_x) &&
           optional_double_equal(left.max_x, right.max_x) &&
           optional_double_equal(left.step_x, right.step_x) &&
           optional_double_equal(left.min_y, right.min_y) &&
           optional_double_equal(left.max_y, right.max_y) &&
           optional_double_equal(left.step_y, right.step_y) &&
           left.label_min_x == right.label_min_x && left.label_max_x == right.label_max_x &&
           left.label_min_y == right.label_min_y && left.label_max_y == right.label_max_y &&
           left.allowed_types == right.allowed_types &&
           left.has_reset_vals == right.has_reset_vals &&
           (!left.has_reset_vals || left.reset_vals == right.reset_vals) &&
           graph_enforced_values_equal(left, right);
}

// Compare borrowed normalized definitions without changing them; return false and optionally copy the first divergent field into reason, with allocation failures propagated.
static bool config_option_def_compatible(const ConfigOptionDef &existing,
                                         const ConfigOptionDef &candidate,
                                         std::string *reason)
{
    const auto fail = [reason](const char *field) {
        if (reason != nullptr)
            *reason = field;
        return false;
    };

    if (existing.type != candidate.type) return fail("type");
    if (existing.plugin_api_level != candidate.plugin_api_level) return fail("level");
    if (existing.plugin_api_flags != candidate.plugin_api_flags) return fail("flags");
    if (existing.contains_plugin_id != candidate.contains_plugin_id) return fail("contains_plugin_id");
    if (existing.nature != candidate.nature) return fail("nature");
    if (existing.category != candidate.category) return fail("category");
    if (existing.gui_type != candidate.gui_type) return fail("gui_type");
    if (existing.printer_technology != candidate.printer_technology) return fail("printer_technology");
    if (existing.container_type != candidate.container_type) return fail("container_type");
    if (existing.option_preset_type != candidate.option_preset_type) return fail("option_preset_type");
    if (existing.invalidates_step != candidate.invalidates_step) return fail("invalidates_step");
    if (existing.is_optional != candidate.is_optional) return fail("is_optional");
    if (existing.can_be_disabled != candidate.can_be_disabled) return fail("can_be_disabled");
    if (existing.multiline != candidate.multiline) return fail("multiline");
    if (existing.full_width != candidate.full_width) return fail("full_width");
    if (existing.is_code != candidate.is_code) return fail("is_code");
    if (existing.is_vector_extruder != candidate.is_vector_extruder) return fail("is_vector_extruder");
    if (existing.readonly != candidate.readonly) return fail("readonly");
    if (existing.can_phony != candidate.can_phony) return fail("can_phony");
    if (existing.aligned_label_left != candidate.aligned_label_left) return fail("aligned_label_left");
    if (existing.gui_flags != candidate.gui_flags) return fail("gui_flags");
    if (existing.label != candidate.label) return fail("label");
    if (existing.full_label != candidate.full_label) return fail("full_label");
    if (existing.tooltip != candidate.tooltip) return fail("tooltip");
    if (existing.translation_domain != candidate.translation_domain) return fail("translation_domain");
    if (existing.sidetext != candidate.sidetext) return fail("sidetext");
    if (existing.cli != candidate.cli) return fail("cli");
    if (existing.ratio_over != candidate.ratio_over) return fail("ratio_over");
    if (existing.height != candidate.height) return fail("height");
    if (existing.width != candidate.width) return fail("width");
    if (existing.label_width != candidate.label_width) return fail("label_width");
    if (existing.sidetext_width != candidate.sidetext_width) return fail("sidetext_width");
    if (!optional_double_equal(existing.min, candidate.min)) return fail("min");
    if (!optional_double_equal(existing.max, candidate.max)) return fail("max");
    if (!optional_double_equal(existing.max_literal.value, candidate.max_literal.value) ||
        existing.max_literal.percent != candidate.max_literal.percent) return fail("max_literal");
    if (existing.precision != candidate.precision) return fail("precision");
    if (existing.mode != candidate.mode) return fail("mode");
    if (!string_vector_equal(existing.aliases, candidate.aliases)) return fail("aliases");
    if (!string_vector_equal(existing.shortcut, candidate.shortcut)) return fail("shortcut");
    if (!string_vector_equal(existing.depends_on, candidate.depends_on)) return fail("depends_on");
    if (!enum_def_equal(existing, candidate)) return fail("enum_def");
    if (!graph_settings_equal(existing, candidate)) return fail("graph_settings");
    if (config_option_def_default_serialized(existing) != config_option_def_default_serialized(candidate))
        return fail("default_value");

    return true;
}

static bool same_option_ownership_scope(const Orchestrator::ConfigOptionOwner &existing,
                                        const Plugin &candidate)
{
    // Dynamic config keys are global once they enter PrintConfigDef. Without a
    // small ownership rule, two unrelated plugins could accidentally share a
    // key and then disagree about its type, default value, GUI placement or
    // invalidation behavior.
    //
    // The one intentional exception is an exclusive group: those plugins are
    // alternatives for the same job, so sharing a compatible key is how they
    // expose a stable setting regardless of which implementation is selected.
    if (existing.plugin_id == candidate.get_id())
        return true;

    return !existing.exclusive_group.empty() &&
           existing.exclusive_group == candidate.get_exclusive_group();
}

static bool is_valid_translation_domain(const std::string &domain)
{
    if (domain.empty())
        return false;

    for (const unsigned char character : domain)
        if (!std::isalnum(character) && character != '.' && character != '_' && character != '-')
            return false;
    return true;
}

static bool is_path_inside(const boost::filesystem::path &directory,
                           const boost::filesystem::path &package_root)
{
    // Compare canonical path components instead of string prefixes. A prefix
    // would incorrectly accept a sibling such as "plugin-extra", and cannot
    // detect a locale directory reached through a junction outside the package.
    boost::filesystem::path::iterator directory_part = directory.begin();
    boost::filesystem::path::iterator root_part = package_root.begin();
    for (; root_part != package_root.end(); ++root_part, ++directory_part) {
        if (directory_part == directory.end() || *directory_part != *root_part)
            return false;
    }
    return true;
}

// Copy a non-null validated borrowed raw definition into out and install its newly allocated default; exceptions propagate, while the default deserializer's boolean status is not checked.
static void populate_config_option_def_from_raw(ConfigOptionDef &out,
                                                const raw_config_option_def *def,
                                                const std::string &translation_domain)
{
    out.opt_key = def->opt_key;
    out.type = config_option_type(def->type);
    out.plugin_api_level = uint32_t(def->level);
    out.plugin_api_flags = def->flags;
    out.contains_plugin_id = def->contains_plugin_id != 0;
    out.nature = static_cast<ConfigOptionNature>(def->nature);
    out.category = static_cast<OptionCategory>(def->category);
    out.gui_type = static_cast<ConfigOptionDef::GUIType>(def->gui_type);
    out.printer_technology = static_cast<PrinterTechnology>(def->printer_technology);
    out.container_type = config_option_container_type(def->container_type);
    out.option_preset_type = static_cast<uint32_t>(def->option_preset_type);
    out.invalidates_step = def->invalidates_step;

    out.is_optional = def->is_optional != 0;
    out.multiline = def->multiline != 0;
    out.full_width = def->full_width != 0;
    out.is_code = def->is_code != 0;
    out.is_vector_extruder = def->is_vector_extruder != 0;
    out.readonly = def->readonly != 0;
    out.can_phony = def->can_phony != 0;
    out.can_be_disabled = def->can_be_disabled != 0;
    out.aligned_label_left = def->aligned_label_left != 0;
    out.is_script = false;

    if (def->gui_flags)
        out.gui_flags = def->gui_flags;
    if (def->label)
        out.label = def->label;
    if (def->full_label)
        out.full_label = def->full_label;
    if (def->tooltip)
        out.tooltip = def->tooltip;
    out.translation_domain = translation_domain;
    if (def->sidetext)
        out.sidetext = def->sidetext;
    if (def->cli)
        out.cli = def->cli;
    if (def->ratio_over)
        out.ratio_over = def->ratio_over;

    out.height = def->height;
    out.width = def->width;
    out.label_width = def->label_width;
    out.sidetext_width = def->sidetext_width;

    out.min = def->has_min ? def->min_value : -FLT_MAX;
    out.max = def->has_max ? def->max_value : FLT_MAX;
    out.max_literal = def->has_max_literal
        ? FloatOrPercent{def->max_literal_value, def->max_literal_is_percent != 0}
        : FloatOrPercent{0., false};

    out.precision = def->precision;
    out.mode = static_cast<ConfigOptionMode>(def->mode);

    for (size_t i = 0; i < def->aliases.size; ++i) {
        const char *s = def->aliases.items[i];
        if (s)
            out.aliases.emplace_back(s);
    }

    for (size_t i = 0; i < def->shortcut.size; ++i) {
        const char *s = def->shortcut.items[i];
        if (s)
            out.shortcut.emplace_back(s);
    }

    for (size_t i = 0; i < def->depends_on.size; ++i) {
        const char *s = def->depends_on.items[i];
        if (s)
            out.depends_on.emplace_back(s);
    }

    const bool has_pair_enum = def->enum_def.value_label_pairs.items != nullptr &&
        def->enum_def.value_label_pairs.count > 0;

    if (has_pair_enum) {
        std::vector<std::string> values;
        std::vector<std::pair<std::string, std::string>> values_labels;

        values.reserve(def->enum_def.value_label_pairs.count);
        values_labels.reserve(def->enum_def.value_label_pairs.count);
        for (size_t i = 0; i < def->enum_def.value_label_pairs.count; ++i) {
            const key_value_string_pair_t &p = def->enum_def.value_label_pairs.items[i];
            values.emplace_back(p.value ? p.value : "");
            values_labels.emplace_back(values.back(), p.label ? p.label : "");
        }

        if (!values.empty()) {
            // Plugin-provided enums may omit gui_type. In that case, keep the
            // old GUI behavior by exposing them as a closed combo box.
            const ConfigOptionDef::GUIType enum_gui_type = out.gui_type == ConfigOptionDef::GUIType::undefined ?
                ConfigOptionDef::GUIType::select_close :
                out.gui_type;
            if (enum_gui_type == ConfigOptionDef::GUIType::select_close) {
                // Closed scripted enums need the string -> int map before the
                // default value is deserialized below. This is especially
                // important for exclusive-step plugin selectors: GUI rules read
                // the enum as its integer index.
                out.set_enum_as_closed_for_scripted_enum(values_labels);
                out.gui_type = ConfigOptionDef::GUIType::select_close;
            } else if (!values_labels.empty()) {
                // Open enums can keep their string values directly; labels are
                // used only for display when provided.
                out.set_enum_values(enum_gui_type, values_labels);
            } else {
                out.set_enum_values(enum_gui_type, values);
            }
        }
    }

    if (def->graph_settings != nullptr)
        populate_graph_settings_from_raw(out, *def->graph_settings);

    ConfigOption *temp_default_option = out.create_empty_option();
    if (def->default_serialized_value != nullptr)
        temp_default_option->deserialize(def->default_serialized_value);
    // ConfigOptionDef has distinct ownership setters because vector defaults
    // also carry their extruder-sized marker. Select the matching overload
    // after deserialization instead of routing every option through the scalar
    // assertion.
    if (temp_default_option->is_vector())
        out.set_default_value(static_cast<ConfigOptionVectorBase *>(temp_default_option));
    else
        out.set_default_value(temp_default_option);
}

// Map a borrowed plugin's service step to its executable producer for invalidation; unknown steps return STEP_NONE.
slicing_step_t plan_owner_step(const Plugin &plugin)
{
    const slicing_step_t step = plugin.get_step();
    switch (step) {
    case INFILL_PATTERN:
    case INFILL_SURFACE_RECIPE_MODIFIER:
        return STEP_INFILL;
    case BRIDGE_DETECTOR:
    case PERIMETER_GENERATION_MODULE:
        return STEP_PERIMETER;
    case SEAM_PLACER:
        return STEP_ORDERING;
    case WIPE_TOWER_WIPE:
        return STEP_WIPETOWER;
    case GCODE_FIRMWARE:
    case GCODE_READER:
        return STEP_GCODE;
    // Delivery services run when a file is written, not while the G-code reference is generated. STEP_EXPORT is queued only by an
    // export request, so its plugins own no step that a setting could invalidate (and it is the last step: tightening a setting
    // to it would be meaningless).
    case GCODE_THUMBNAIL:
    case STEP_EXPORT:
        return STEP_NONE;
    default:
        return Steps::execution_index(step) < Steps::execution_order().size() ?
            step : STEP_NONE;
    }
}

// Resolve a plugin option's invalidation step; STEP_EXPORT and GCODE_THUMBNAIL options keep STEP_NONE while other services follow their owning producer.
// STEP_EXPORT is queued only by an export request, so an option that named it would never replay anything by itself: through the
// full-configuration diff of Print::apply() it would replay STEP_GCODE instead.
static raw_config_option_def config_option_def_with_resolved_invalidation(const raw_config_option_def &def,
                                                                          const Plugin *plugin)
{
    raw_config_option_def resolved = def;

    if (plugin != nullptr && (plugin->get_step() == STEP_EXPORT || plugin->get_step() == GCODE_THUMBNAIL)) {
        resolved.invalidates_step = STEP_NONE;
        return resolved;
    }

    // A service plugin runs inside its owning pipeline producer. Resolve the
    // default there so config changes never schedule a non-executable service.
    if (plugin != nullptr && resolved.invalidates_step == STEP_NONE) {
        const slicing_step_t owner_step = plan_owner_step(*plugin);
        resolved.invalidates_step = owner_step == STEP_NONE ? STEP_ANY : owner_step;
    }

    return resolved;
}

namespace {

// Copy one borrowed QUERY answer into call-owned strings, reading optional action fields only within struct_size and otherwise keeping empty text and removable suitability; reject short prefixes, repeated or malformed answers by saving an exception for the caller.
void capture_gcode_export_query(void *callback_context,
                                const raw_gcode_export_query_result *result) noexcept
{
    if (callback_context == nullptr)
        return;

    GCodeExportQueryCapture &capture = *static_cast<GCodeExportQueryCapture *>(callback_context);
    std::unique_lock<std::mutex> lock(capture.mutex, std::defer_lock);
    try {
        lock.lock();
        if (capture.result_count != 0)
            throw std::invalid_argument("G-code exporter QUERY returned more than one result.");
        capture.result_count = 1;
        if (result == nullptr)
            throw std::invalid_argument("G-code exporter QUERY returned a null result.");

        const size_t minimum_size = offsetof(raw_gcode_export_query_result, message) +
            sizeof(result->message);
        if (result->struct_size < minimum_size)
            throw std::invalid_argument("G-code exporter QUERY result is smaller than the minimum prefix (through message).");

        if (result->status == RAW_GCODE_EXPORT_QUERY_COMPATIBLE) {
            // The extension is optional: an exporter that writes no local file has none.
            if (result->extension != nullptr)
                capture.extension = result->extension;
            if (!capture.extension.empty() && (capture.extension.front() != '.' ||
                capture.extension.find('/') != std::string::npos ||
                capture.extension.find('\\') != std::string::npos))
                throw std::invalid_argument("G-code exporter QUERY returned an invalid extension.");
            capture.status = result->status;
            if (result->struct_size >= offsetof(raw_gcode_export_query_result, action_label) + sizeof(result->action_label) &&
                result->action_label != nullptr)
                capture.action_label = result->action_label;
            if (result->struct_size >= offsetof(raw_gcode_export_query_result, supports_removable_media) + sizeof(result->supports_removable_media))
                capture.supports_removable_media = result->supports_removable_media != 0;
            if (result->message != nullptr)
                capture.message = result->message;
            return;
        }
        if (result->status == RAW_GCODE_EXPORT_QUERY_INCOMPATIBLE) {
            if (result->message == nullptr)
                throw std::invalid_argument("G-code exporter QUERY incompatibility has no message.");
            capture.status = result->status;
            capture.message = result->message;
            return;
        }
        throw std::invalid_argument("G-code exporter QUERY returned an unknown status.");
    } catch (...) {
        if (lock.owns_lock() && !capture.callback_exception)
            capture.callback_exception = std::current_exception();
    }
}

// Forward to the receiver in the context; a missing context refuses the report.
int32_t ExportResultReceiver::report_callback(void *context, const char *local_path, const char *label) noexcept
{
    ExportResultReceiver *receiver = static_cast<ExportResultReceiver *>(context);
    return receiver == nullptr ? 0 : receiver->report(local_path, label);
}

// Copy the strings into the Print under its own lock; an allocation failure refuses the report instead of crossing the C ABI.
int32_t ExportResultReceiver::report(const char *local_path, const char *label) noexcept
{
    try {
        const std::lock_guard<std::mutex> lock(m_mutex);
        if (m_reported)
            return 0;
        Print::ExportResult result;
        if (local_path != nullptr)
            result.local_path = local_path;
        if (label != nullptr)
            result.label = label;
        m_print.set_export_result(std::move(result));
        m_reported = true;
        return 1;
    } catch (...) {
        return 0;
    }
}

// Forward to the receiver in the context; a missing context refuses the request.
int32_t ExportInputsReceiver::emit_callback(void *context, const raw_config_option_def *definitions, size_t count) noexcept
{
    ExportInputsReceiver *receiver = static_cast<ExportInputsReceiver *>(context);
    if (receiver == nullptr)
        return 0;
    std::unique_lock<std::mutex> lock(receiver->m_mutex, std::defer_lock);
    try {
        lock.lock();
        return receiver->emit(definitions, count);
    } catch (const std::exception &error) {
        return lock.owns_lock() ? receiver->fail(error.what()) : 0;
    } catch (...) {
        return lock.owns_lock() ? receiver->fail("The request for the inputs of the export failed with an unknown exception.") : 0;
    }
}

// Copy borrowed definitions while the emitter still owns their strings.
int32_t ExportInputsReceiver::emit(const raw_config_option_def *definitions, size_t count)
{
    if (m_asked)
        return this->fail("The exporter asked for its inputs more than once: an export asks once.");
    m_asked = true;
    if (count == 0)
        return 1;
    if (definitions == nullptr)
        return this->fail("The exporter asked for inputs without giving definitions.");

    m_form = this->make_form(definitions, count);
    return 1;
}

// Apply the requester's answers, or keep the failure in the attempt without touching the Print.
void ExportInputsReceiver::ask()
{
    if (m_form.definitions.empty() || m_failed)
        return;
    if (!m_callback) {
        this->fail("This export needs inputs, but no input form is available.");
        return;
    }
    try {
        ExportInputForm presented = m_form;
        for (ConfigOptionDef &definition : presented.definitions)
            if (definition.graph_settings)
                definition.graph_settings = std::make_shared<GraphSettings>(*definition.graph_settings);
        if (m_callback(presented)) {
            this->copy_answers(presented);
            return;
        }
    } catch (const CanceledException &) {
        // Treat a thrown requester cancellation like a rejected form.
    } catch (const std::exception &error) {
        this->fail(error.what());
        return;
    } catch (...) {
        this->fail("The request for the inputs of the export failed with an unknown exception.");
        return;
    }
    m_canceled = true;
    stop_export_attempt(m_attempt);
}

ExportInputForm ExportInputsReceiver::make_form(const raw_config_option_def *definitions, size_t count) const
{
    ExportInputForm form;
    form.definitions.reserve(count);
    for (size_t idx = 0; idx < count; ++idx) {
        form.definitions.push_back(m_orchestrator.export_input_definition(m_plugin, definitions[idx]));
        const ConfigOptionDef &definition = form.definitions.back();
        // One field per key: a repeated key would give two fields for one value.
        if (form.values.has(definition.opt_key))
            throw std::invalid_argument("The input '" + definition.opt_key + "' is asked more than once.");

        // A key that the export already holds is proposed with its value, unless that value is empty.
        const ConfigOption *existing = m_config.option(definition.opt_key);
        if (existing != nullptr && existing->type() != definition.type)
            throw std::invalid_argument("The input '" + definition.opt_key +
                                        "' is asked with another type than the setting the export already holds.");
        std::unique_ptr<ConfigOption> proposed(existing != nullptr && !existing->serialize().empty() ?
            existing->clone() : definition.create_default_option());
        form.values.set_key_value(definition.opt_key, proposed.release());
    }
    return form;
}

// Validate with the provider's private definitions. Clone into a temporary
// config and exchange it only after every answer was copied.
void ExportInputsReceiver::copy_answers(const ExportInputForm &form)
{
    // A dynamic enum borrows its name map. Keep this export-local map alive
    // even if the caller copies the answer after the form has gone away.
    class EnumAnswer final : public ConfigOptionEnumGeneric {
    public:
        // Copy the authoritative map and preserve the requester's selected value and flags.
        EnumAnswer(const ConfigOptionEnumGeneric &definition, const ConfigOption &answer)
            : m_names(std::make_shared<const t_config_enum_values>(*definition.keys_map))
        {
            keys_map = m_names.get();
            set(answer);
        }
        // Share the immutable name map with the copied value.
        ConfigOption *clone() const override { return new EnumAnswer(*this); }
    private:
        std::shared_ptr<const t_config_enum_values> m_names;
    };
    DynamicPrintConfig updated(m_config);
    for (const ConfigOptionDef &definition : m_form.definitions) {
        const ConfigOption *answer = form.values.option(definition.opt_key);
        if (answer == nullptr || answer->type() != definition.type)
            throw std::invalid_argument("The answer for the input '" + definition.opt_key + "' is missing or has the wrong type.");
        const auto in_range = [&](double number) {
            return std::isfinite(number) && number >= definition.min && number <= definition.max;
        };
        bool valid = true;
        switch (definition.type) {
        case coInt: valid = in_range(answer->get_int()); break;
        case coFloat:
        case coPercent:
        case coFloatOrPercent: valid = in_range(static_cast<const ConfigOptionFloat &>(*answer).value); break;
        case coPoint: {
            const Vec2d &point = static_cast<const ConfigOptionPoint &>(*answer).value;
            valid = in_range(point.x()) && in_range(point.y());
            break;
        }
        case coEnum:
            valid = definition.enum_def && definition.enum_def->is_valid_closed_enum() && answer->get_int() >= 0 &&
                size_t(answer->get_int()) < definition.enum_def->values().size();
            break;
        case coString:
            if (definition.gui_type == ConfigOptionDef::GUIType::select_close)
                valid = definition.enum_def && std::find(definition.enum_def->values().begin(),
                    definition.enum_def->values().end(), static_cast<const ConfigOptionString &>(*answer).value) !=
                    definition.enum_def->values().end();
            break;
        case coGraph: {
            const GraphData &graph = static_cast<const ConfigOptionGraph &>(*answer).value;
            valid = graph.type < GraphData::GraphType::COUNT && graph.validate();
            if (const GraphSettings *settings = definition.graph_settings.get(); valid && settings != nullptr)
                valid = settings->allowed_types.empty() ||
                    std::find(settings->allowed_types.begin(), settings->allowed_types.end(), graph.type) != settings->allowed_types.end();
            break;
        }
        default: break;
        }
        if (!valid)
            throw std::invalid_argument("The answer for the input '" + definition.opt_key + "' is outside the allowed values.");
        std::unique_ptr<ConfigOption> owned;
        if (definition.type == coEnum) {
            const std::unique_ptr<ConfigOption> option(definition.create_empty_option());
            owned = std::make_unique<EnumAnswer>(static_cast<const ConfigOptionEnumGeneric &>(*option), *answer);
        } else {
            owned.reset(answer->clone());
        }
        updated.set_key_value(definition.opt_key, owned.get());
        owned.release();
    }
    m_config.swap(updated);
}

// Preserve the first form error and stop only this export, even if copying the diagnostic fails.
int32_t ExportInputsReceiver::fail(const char *message) noexcept
{
    if (!m_failed) {
        m_failed = true;
        try {
            m_error = message;
        } catch (...) {
            // The failure flag remains authoritative without a diagnostic.
        }
    }
    stop_export_attempt(m_attempt);
    return 0;
}
} // namespace

static bool validate_used_config_key_definition(const Plugin &,
                                                const Plugin::UsedConfigKey &used_key,
                                                std::string &error_message)
{
    // used_config_keys() is the plugin's read-side contract. The plugin may
    // read a built-in option or an option created by a dependency, but it must
    // describe the value representation it expects. This catches stale plugins
    // before they run with a ConfigOption subclass they do not understand.
    if (used_key.key.empty()) {
        error_message = "declares an empty used config key.";
        return false;
    }

    const ConfigOptionType expected_type = config_option_type(used_key.type);
    if (expected_type == coNone) {
        error_message = "declares used option '" + used_key.key +
                        "' without a supported value type.";
        return false;
    }

    const ConfigOptionDef *def = PrintConfigDef::instance().get(used_key.key);
    if (def == nullptr) {
        error_message = "uses option '" + used_key.key +
                        "', but no active plugin or built-in config defines it.";
        return false;
    }

    if (def->type != expected_type) {
        error_message = "expects option '" + used_key.key +
                        "' to have a different value type.";
        return false;
    }

    if (used_key.container_type != RAW_CONTAINER_TYPE_NONE &&
        def->container_type != config_option_container_type(used_key.container_type)) {
        error_message = "expects option '" + used_key.key +
                        "' to live in a different config container.";
        return false;
    }

    if (used_key.option_preset_type != RAW_PRESET_TYPE_NONE &&
        def->option_preset_type != uint32_t(used_key.option_preset_type)) {
        error_message = "expects option '" + used_key.key +
                        "' to belong to a different preset type.";
        return false;
    }

    return true;
}

// A setting read by a plugin contributes to that plugin's output, so changing
// it must replay the pipeline step that runs the plugin, even when the setting
// definition predates the plugin pipeline and still points at a later legacy
// step. Service plugins use the executable step that owns them. A key without
// a definition is skipped; this only happens for a plugin activated after
// initialize_plugins() validated the used keys.
// This rewrites the definitions. A bookkeeping key left at STEP_ANY is not changed here, because
// tightening keeps STEP_ANY; Steps::config_option_replay_checkpoint() reads the active plugins
// again to give such a key its reader's step. A bookkeeping key declared STEP_ANY explicitly
// cannot be told from the default and is treated the same way.
static void tighten_used_config_key_invalidations(ConfigDef &definition, const Plugin &plugin)
{
    const slicing_step_t owner_step = plan_owner_step(plugin);
    if (owner_step == STEP_NONE)
        return;

    for (const Plugin::UsedConfigKey &used_key : plugin.get_used_config_keys()) {
        const t_optiondef_map::iterator option = definition.options.find(used_key.key);
        if (option != definition.options.end())
            option->second.invalidates_step = Steps::tightened_invalidation_step(
                option->second.invalidates_step, owner_step);
    }
}

static std::chrono::milliseconds elapsed_ms(const std::chrono::steady_clock::time_point &start)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
}

} // namespace Slic3r

extern "C" {

option_def_error_code orchestrator_create_option_def(orchestrator_handle *me, const raw_config_option_def *def) {
    if (def == nullptr)
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    // removed for now
    // if (def->struct_size < offsetof(raw_config_option_def, reserved_u64))
    //    return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    if (def->opt_key == nullptr || def->default_serialized_value == nullptr ||
        def->container_type == RAW_CONTAINER_TYPE_NONE || def->option_preset_type == RAW_PRESET_TYPE_NONE ||
        def->printer_technology == RAW_PT_NONE || !Slic3r::raw_graph_settings_valid(*def))
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    try {
        return Slic3r::orchestrator_from_handle(me)->create_new_print_config(def);
    } catch (...) { return OPTION_DEF_ERROR_INTERNAL; }
}

option_def_error_code orchestrator_modify_option_def(orchestrator_handle *me, const raw_option_def_patch *patch) {
    if (patch == nullptr)
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    try {
        return Slic3r::orchestrator_from_handle(me)->modify_print_config(patch);
    } catch (...) { return OPTION_DEF_ERROR_INTERNAL; }
}

int32_t orchestrator_selected_plugin_used_config_keys(orchestrator_handle *me,
                                                      const config_handle *config,
                                                      slicing_step_t step,
                                                      raw_used_config_key *keys)
{
    Slic3r::Orchestrator *orchestrator = Slic3r::orchestrator_from_handle(me);
    const Slic3r::ConfigBase *config_base = Slic3r::ApiHost::to_config(config);
    const std::vector<Slic3r::Plugin *> plugins =
        Slic3r::Steps::selected_or_active_plugins_for_step(*orchestrator, step, config_base);

    // Exclusive steps yield one selected plugin; non-exclusive steps yield all
    // active plugins. Build one stable union so callers do not have to care
    // which execution model the queried step uses.
    std::vector<const Slic3r::Plugin::UsedConfigKey *> used_keys;
    for (const Slic3r::Plugin *plugin : plugins) {
        if (plugin == nullptr)
            continue;

        const std::vector<Slic3r::Plugin::UsedConfigKey> &plugin_keys = plugin->get_used_config_keys();
        for (const Slic3r::Plugin::UsedConfigKey &candidate : plugin_keys) {
            const std::vector<const Slic3r::Plugin::UsedConfigKey *>::const_iterator found =
                std::find_if(used_keys.begin(),
                             used_keys.end(),
                             [&candidate](const Slic3r::Plugin::UsedConfigKey *existing) {
                                 return existing != nullptr &&
                                        existing->key == candidate.key &&
                                        existing->type == candidate.type &&
                                        existing->container_type == candidate.container_type &&
                                        existing->option_preset_type == candidate.option_preset_type;
                             });
            if (found == used_keys.end())
                used_keys.push_back(&candidate);
        }
    }

    if (keys != nullptr) {
        for (size_t idx = 0; idx < used_keys.size(); ++idx) {
            keys[idx].key = used_keys[idx]->key.c_str();
            keys[idx].type = used_keys[idx]->type;
            keys[idx].container_type = used_keys[idx]->container_type;
            keys[idx].option_preset_type = used_keys[idx]->option_preset_type;
        }
    }
    return int32_t(used_keys.size());
}
}

namespace Slic3r {

// Initialize the host registries and reserve built-in runtime identities.
Orchestrator::Orchestrator()
{
    Steps::register_builtin_step_selectors(*this);
    link_config_definition_api();
    link_plugin_call_context_api();
    // Zero is a real schema identity, not an allocation failure. Registering it
    // here lets generic callers resolve the portable Reader schema by name
    // while keeping the complete lower half unavailable to plugin allocation.
    const bool portable_reader_registered = this->register_static_runtime_id(
        GCODE_READER_STATE_ID_TYPE, "slic3r.portable", GCODE_READER_STATE_ID_PORTABLE);
    assert(portable_reader_registered);
    (void) portable_reader_registered;

    const std::pair<const char *, orchestrator_runtime_id> builtin_fan_modes[] = {
        {FAN_REQUEST_MODE_NAME_UNSPECIFIED, FAN_REQUEST_MODE_UNSPECIFIED},
        {FAN_REQUEST_MODE_NAME_AUTOMATIC, FAN_REQUEST_MODE_AUTOMATIC},
        {FAN_REQUEST_MODE_NAME_OVERRIDE, FAN_REQUEST_MODE_OVERRIDE},
    };
    bool builtin_fan_modes_registered = true;
    for (const auto &mode : builtin_fan_modes)
        builtin_fan_modes_registered = this->register_static_runtime_id(
            FAN_REQUEST_MODE_ID_TYPE, mode.first, mode.second) && builtin_fan_modes_registered;
    assert(builtin_fan_modes_registered);
    (void) builtin_fan_modes_registered;

    // Script events keep their compact historical values in PrintingPlan.
    // Reserving every stable name in the generic registry gives built-in and
    // plugin-defined scripts the same lookup path without making the numeric
    // value persistent outside this process.
    const std::pair<const char *, orchestrator_runtime_id> builtin_scripts[] = {
        {"start_gcode", GCODE_SCRIPT_TYPE_START_GCODE},
        {"end_gcode", GCODE_SCRIPT_TYPE_END_GCODE},
        {"extrusion_custom_gcode_script", GCODE_SCRIPT_TYPE_EXTRUSION_CUSTOM},
        {"start_filament_gcode", GCODE_SCRIPT_TYPE_START_FILAMENT_GCODE},
        {"end_filament_gcode", GCODE_SCRIPT_TYPE_END_FILAMENT_GCODE},
        {"before_layer_gcode", GCODE_SCRIPT_TYPE_BEFORE_LAYER_GCODE},
        {"layer_gcode", GCODE_SCRIPT_TYPE_LAYER_GCODE},
        {"toolchange_gcode", GCODE_SCRIPT_TYPE_TOOLCHANGE_GCODE},
        {"between_objects_gcode", GCODE_SCRIPT_TYPE_BETWEEN_OBJECTS_GCODE},
        {"feature_gcode", GCODE_SCRIPT_TYPE_FEATURE_GCODE},
        {"color_change_gcode", GCODE_SCRIPT_TYPE_COLOR_CHANGE_GCODE},
        {"pause_print_gcode", GCODE_SCRIPT_TYPE_PAUSE_PRINT_GCODE},
        {"template_custom_gcode", GCODE_SCRIPT_TYPE_TEMPLATE_CUSTOM_GCODE},
    };
    bool builtin_scripts_registered = true;
    for (const std::pair<const char *, orchestrator_runtime_id> &script : builtin_scripts)
        builtin_scripts_registered = this->register_static_runtime_id(
            GCODE_SCRIPT_ID_TYPE, script.first, script.second) && builtin_scripts_registered;
    assert(builtin_scripts_registered);
    (void) builtin_scripts_registered;
    // Built-in seam painting is registered in the same table as plugin generic
    // facet annotations. The GUI still creates a fixed toolbar button for seam
    // today, but using the registry keeps the storage key and future plugin
    // path identical from the model's point of view.
    m_generic_facets_annotations.emplace_back(builtin_seam_facets_annotation_definition());
}

static bool same_selector_traits(const StepSelectorTraits &lhs, const StepSelectorTraits &rhs)
{
    return std::tie(lhs.exclusive_group, lhs.container_type, lhs.invalidates_step, lhs.category,
                    lhs.option_preset_type, lhs.ui_target_file, lhs.ui_page, lhs.ui_group, lhs.option_key,
                    lhs.strict_selection, lhs.read_with_one_provider, lhs.show_with_one_provider,
                    lhs.value_when_absent, lhs.provider_settings_rules, lhs.auto_value, lhs.mode) ==
           std::tie(rhs.exclusive_group, rhs.container_type, rhs.invalidates_step, rhs.category,
                    rhs.option_preset_type, rhs.ui_target_file, rhs.ui_page, rhs.ui_group, rhs.option_key,
                    rhs.strict_selection, rhs.read_with_one_provider, rhs.show_with_one_provider,
                    rhs.value_when_absent, rhs.provider_settings_rules, rhs.auto_value, rhs.mode);
}

static bool same_group_definition(const Orchestrator::ExclusiveGroupDefinition &lhs,
                                  const Orchestrator::ExclusiveGroupDefinition &rhs)
{
    return same_selector_traits(lhs.traits, rhs.traits) &&
        std::tie(lhs.label, lhs.tooltip, lhs.translation_domain, lhs.plugin_id, lhs.package_id, lhs.package_root, lhs.line_label) ==
        std::tie(rhs.label, rhs.tooltip, rhs.translation_domain, rhs.plugin_id, rhs.package_id, rhs.package_root, rhs.line_label);
}

static bool valid_selector_traits(const Orchestrator &host, slicing_step_t step, const StepSelectorTraits &traits)
{
    if (!Steps::selector_step_is_registered(host, step)) return false;
    if (traits.container_type != RAW_CONTAINER_TYPE_PROJECT && traits.container_type != RAW_CONTAINER_TYPE_OBJECT &&
        traits.container_type != RAW_CONTAINER_TYPE_REGION) return false;
    if (traits.category < RAW_OPTION_CATEGORY_PERIMETER || traits.category > RAW_OPTION_CATEGORY_MILLING) return false;
    if (traits.option_preset_type == RAW_PRESET_TYPE_NONE || traits.option_preset_type >= RAW_PRESET_TYPE_COUNT) return false;
    const std::vector<std::string> &files = Orchestrator::ui_layout_files();
    if (std::find(files.begin(), files.end(), traits.ui_target_file) == files.end()) return false;
    if (traits.ui_page.empty() != traits.ui_group.empty()) return false;
    if (!traits.option_key.empty() && traits.exclusive_group.empty()) return false;
    for (size_t i = 0; i < traits.option_key.size(); ++i) {
        const char ch = traits.option_key[i];
        if (!(ch == '_' || (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
              (i != 0 && ch >= '0' && ch <= '9'))) return false;
    }
    return !traits.invalidates_step || *traits.invalidates_step == STEP_NONE ||
        Steps::execution_index(*traits.invalidates_step) != Steps::execution_order().size();
}

static bool same_selector_identity(const Orchestrator::SelectorIdentity &lhs, const Orchestrator::SelectorIdentity &rhs)
{
    return lhs.kind == rhs.kind && lhs.step == rhs.step && lhs.group == rhs.group;
}

const std::vector<std::string> &Orchestrator::ui_layout_files()
{
    static const std::vector<std::string> files {"print.ui", "printer_fff.ui", "filament.ui", "printer_sla.ui"};
    return files;
}

int32_t Orchestrator::register_builtin_step_selector(slicing_step_t step, StepSelectorTraits traits)
{
    if (!valid_selector_traits(*this, step, traits)) return -1;
    const std::pair<slicing_step_t, std::string> key {step, traits.exclusive_group};
    const std::map<std::pair<slicing_step_t, std::string>, StepSelectorTraits>::const_iterator found = m_step_selectors.find(key);
    if (found != m_step_selectors.end()) {
        if (same_selector_traits(found->second, traits)) return 0;
        BOOST_LOG_TRIVIAL(warning) << "Selector traits already declared; keeping the first declaration.";
        return -2;
    }
    m_step_selectors.emplace(key, traits);
    try {
        const int32_t reserved = reserve_selector_key(step, traits, false);
        if (reserved < 0) { m_step_selectors.erase(key); return reserved; }
    } catch (...) { m_step_selectors.erase(key); throw; }
    return 1;
}

const StepSelectorTraits *Orchestrator::step_selector(slicing_step_t step, const std::string &exclusive_group) const
{
    if (!exclusive_group.empty()) {
        const ExclusiveGroupDefinition *definition = exclusive_group_definition(step, exclusive_group);
        if (definition != nullptr) return &definition->traits;
    }
    std::map<std::pair<slicing_step_t, std::string>, StepSelectorTraits>::const_iterator found =
        m_step_selectors.find({step, exclusive_group});
    if (found == m_step_selectors.end() && !exclusive_group.empty()) found = m_step_selectors.find({step, std::string()});
    return found == m_step_selectors.end() ? nullptr : &found->second;
}

int32_t Orchestrator::reserve_selector_key(slicing_step_t step, const StepSelectorTraits &traits, bool public_declaration)
{
    if (traits.exclusive_group.empty()) return 0;
    SelectorIdentity identity {SelectorIdentityKind::PluginGroup, step, traits.exclusive_group};
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity> &whole = Steps::get_exclusive_steps();
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity>::const_iterator whole_it = whole.find(step);
    if (whole_it != whole.end()) identity = {SelectorIdentityKind::WholeStep, step, {}};
    const std::string key = whole_it != whole.end() ? whole_it->second.key :
        !traits.option_key.empty() ? traits.option_key :
        Steps::generated_plugin_exclusive_group_option_key(*this, step, traits.exclusive_group);
    const std::map<std::string, SelectorIdentity>::const_iterator existing = m_selector_key_owners.find(key);
    if (existing != m_selector_key_owners.end() && !same_selector_identity(existing->second, identity)) return -2;
    if (public_declaration && PrintConfigDef::instance().get(key) != nullptr && existing == m_selector_key_owners.end()) return -2;
    // Registered groups without declarations also own their neutral generated identities.
    if (public_declaration) {
        for (const Plugin *plugin : registered_plugins()) {
            if (whole.find(plugin->get_step()) != whole.end() || plugin->get_exclusive_group().empty()) continue;
            const SelectorIdentity other {SelectorIdentityKind::PluginGroup, plugin->get_step(), plugin->get_exclusive_group()};
            if (!same_selector_identity(identity, other) && key ==
                Steps::generated_plugin_exclusive_group_option_key(*this, other.step, other.group)) return -2;
        }
    }
    if (existing == m_selector_key_owners.end()) m_selector_key_owners.emplace(key, std::move(identity));
    return 1;
}

int32_t Orchestrator::register_builtin_exclusive_group(slicing_step_t step, ExclusiveGroupDefinition definition)
{
    if (definition.traits.exclusive_group.empty() || !definition.plugin_id.empty() ||
        definition.translation_domain != "Slic3r" || !valid_selector_traits(*this, step, definition.traits)) return -1;
    const std::pair<slicing_step_t, std::string> key {step, definition.traits.exclusive_group};
    const std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition>::const_iterator found = m_host_groups.find(key);
    if (found != m_host_groups.end()) return same_group_definition(found->second, definition) ? 0 : -2;
    const std::map<std::pair<slicing_step_t, std::string>, StepSelectorTraits>::const_iterator traits = m_step_selectors.find(key);
    if (traits != m_step_selectors.end() && !same_selector_traits(traits->second, definition.traits)) return -2;
    std::map<std::pair<slicing_step_t, std::string>, StepSelectorTraits> staged_traits = m_step_selectors;
    std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition> staged_groups = m_host_groups;
    staged_traits.emplace(key, definition.traits);
    staged_groups.emplace(key, definition);
    const int32_t reserved = reserve_selector_key(step, definition.traits, false);
    if (reserved < 0) return reserved;
    m_step_selectors.swap(staged_traits);
    m_host_groups.swap(staged_groups);
    return 1;
}

int32_t Orchestrator::record_exclusive_group_declaration(slicing_step_t step, ExclusiveGroupDefinition definition)
{
    const Plugin *owner = get_plugin(definition.plugin_id);
    const std::map<std::string, PluginRegistrationSource>::const_iterator registered_source = m_plugin_sources.find(definition.plugin_id);
    const std::string &group = definition.traits.exclusive_group;
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity> &whole = Steps::get_exclusive_steps();
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity>::const_iterator whole_it = whole.find(step);
    const std::string effective_group = owner == nullptr ? std::string() :
        whole_it != whole.end() ? whole_it->second.key : owner->get_exclusive_group();
    const char *rejection = nullptr;
    if (definition.plugin_id.empty()) rejection = "missing declaring plugin id";
    else if (group.empty()) rejection = "missing exclusive group";
    else if (owner == nullptr) rejection = "unknown declaring plugin";
    else if (owner->get_step() != step) rejection = "declaring plugin belongs to a different step";
    else if (group != effective_group) rejection = "declaring plugin is not a member of this group";
    else if (m_plugin_registration_sources.empty() || registered_source == m_plugin_sources.end())
        rejection = "missing authenticated registration provenance";
    else if (registered_source->second.package_root != m_plugin_registration_sources.back().package_root ||
             registered_source->second.package_id != m_plugin_registration_sources.back().package_id ||
             registered_source->second.external_plugin != m_plugin_registration_sources.back().external_plugin)
        rejection = "declaring plugin belongs to a different package";
    if (rejection != nullptr) {
        BOOST_LOG_TRIVIAL(error) << "Cannot declare exclusive group '" << group << "' on step " << int(step)
            << " for plugin '" << definition.plugin_id << "': " << rejection << ".";
        return -1;
    }
    if (!valid_selector_traits(*this, step, definition.traits)) return -1;
    definition.translation_domain = owner->get_translation_domain();
    definition.package_root = registered_source->second.package_root;
    definition.package_id = registered_source->second.package_id;
    const std::pair<slicing_step_t, std::string> key {step, group};
    const std::map<std::pair<slicing_step_t, std::string>, std::map<std::string, ExclusiveGroupDefinition>>::const_iterator members =
        m_group_declarations.find(key);
    if (members != m_group_declarations.end()) {
        const std::map<std::string, ExclusiveGroupDefinition>::const_iterator previous = members->second.find(definition.plugin_id);
        if (previous != members->second.end()) return same_group_definition(previous->second, definition) ? 0 : -2;
    }
    std::map<std::pair<slicing_step_t, std::string>, std::map<std::string, ExclusiveGroupDefinition>> staged = m_group_declarations;
    staged[key].emplace(definition.plugin_id, definition);
    // A member's description cannot reserve another key for an application-supplied group.
    if (m_host_groups.find(key) == m_host_groups.end()) {
        const int32_t reserved = reserve_selector_key(step, definition.traits, true);
        if (reserved < 0) return reserved;
    }
    m_group_declarations.swap(staged);
    return 1;
}

const Orchestrator::ExclusiveGroupDefinition *Orchestrator::exclusive_group_definition(slicing_step_t step, const std::string &group) const
{
    const std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition>::const_iterator host = m_host_groups.find({step, group});
    if (host != m_host_groups.end()) return &host->second;
    const std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition>::const_iterator elected =
        m_elected_group_definitions.find({step, group});
    return elected == m_elected_group_definitions.end() ? nullptr : &elected->second;
}

Orchestrator::ExclusiveGroupDefinition Orchestrator::exclusive_group_definition_or_default(slicing_step_t step, const std::string &group) const
{
    ExclusiveGroupDefinition result;
    const ExclusiveGroupDefinition *retained = exclusive_group_definition(step, group);
    if (retained != nullptr) result = *retained;
    else {
        const StepSelectorTraits *traits = step_selector(step, group);
        if (traits != nullptr) result.traits = *traits;
        result.traits.exclusive_group = group;
        result.translation_domain = "Slic3r";
    }
    if (result.label.empty()) result.label = group;
    return result;
}

void Orchestrator::elect_exclusive_group_definitions()
{
    std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition> elected;
    for (const std::pair<const std::pair<slicing_step_t, std::string>, std::map<std::string, ExclusiveGroupDefinition>> &group : m_group_declarations) {
        const ExclusiveGroupDefinition *definition = active_member_group_definition(group.first.first, group.first.second);
        if (definition != nullptr) {
            ExclusiveGroupDefinition copy = *definition;
            copy.untranslated = !is_translation_domain_available(copy.translation_domain, copy.package_root);
            elected.emplace(group.first, std::move(copy));
        }
    }
    m_elected_group_definitions.swap(elected);
}

void Orchestrator::elect_exclusive_group_definition(slicing_step_t step, const std::string &group)
{
    std::map<std::pair<slicing_step_t, std::string>, ExclusiveGroupDefinition> elected = m_elected_group_definitions;
    const std::pair<slicing_step_t, std::string> key {step, group};
    elected.erase(key);
    const ExclusiveGroupDefinition *definition = active_member_group_definition(step, group);
    if (definition != nullptr) {
        ExclusiveGroupDefinition copy = *definition;
        copy.untranslated = !is_translation_domain_available(copy.translation_domain, copy.package_root);
        elected.emplace(key, std::move(copy));
    }
    m_elected_group_definitions.swap(elected);
}

const Orchestrator::ExclusiveGroupDefinition *Orchestrator::active_member_group_definition(slicing_step_t step, const std::string &group) const
{
    const std::pair<slicing_step_t, std::string> key {step, group};
    if (m_step_selectors.find(key) != m_step_selectors.end()) return nullptr;
    const std::map<std::pair<slicing_step_t, std::string>, std::map<std::string, ExclusiveGroupDefinition>>::const_iterator definitions =
        m_group_declarations.find(key);
    if (definitions == m_group_declarations.end()) return nullptr;
    std::vector<Plugin *> candidates;
    for (Plugin *plugin : get_active_plugins_for_step(step))
        if (plugin->get_exclusive_group() == group && definitions->second.find(plugin->get_id()) != definitions->second.end())
            candidates.push_back(plugin);
    if (candidates.empty())
        for (Plugin *plugin : registered_plugins())
            if (plugin->execution_interface_error() == nullptr &&
                plugin->get_step() == step && plugin->get_exclusive_group() == group &&
                definitions->second.find(plugin->get_id()) != definitions->second.end())
                candidates.push_back(plugin);
    const Plugin *best = Steps::default_provider_from_group(candidates);
    return best != nullptr ? &definitions->second.find(best->get_id())->second : nullptr;
}

void Orchestrator::register_selector_option(const std::string &key, const SelectorIdentity &identity, bool auto_enabled)
{
    if (key.empty() || identity.step == STEP_NONE || identity.step == STEP_ANY ||
        (identity.kind == SelectorIdentityKind::WholeStep && !identity.group.empty()) ||
        (identity.kind == SelectorIdentityKind::PluginGroup && identity.group.empty()) ||
        (identity.kind != SelectorIdentityKind::WholeStep && identity.kind != SelectorIdentityKind::PluginGroup))
        throw std::invalid_argument("Invalid selector identity");
    const std::map<std::string, SelectorIdentity>::const_iterator found = m_selector_key_owners.find(key);
    if (found != m_selector_key_owners.end() && !same_selector_identity(found->second, identity))
        throw std::invalid_argument("Selector key belongs to another identity");
    const bool added = found == m_selector_key_owners.end();
    if (added) m_selector_key_owners.emplace(key, identity);
    try {
        if (auto_enabled) m_auto_selector_keys.insert(key);
        else m_auto_selector_keys.erase(key);
    } catch (...) { if (added) m_selector_key_owners.erase(key); throw; }
}

bool Orchestrator::selector_auto_enabled(const std::string &key) const
{
    return m_auto_selector_keys.find(key) != m_auto_selector_keys.end();
}

void Orchestrator::record_plugin_initialization_failure(const char *reason) noexcept
{
    if (m_initializing_plugin == nullptr || m_initializing_plugin_failed) return;
    m_initializing_plugin_failed = true;
    try {
        if (m_initializing_plugin_failure.empty())
            m_initializing_plugin_failure = reason != nullptr && *reason ? reason : "Plugin initialization failed";
        add_plugin_message(PluginMessageLevel::Error, m_initializing_plugin, m_initializing_plugin->get_step(),
                           m_initializing_plugin_failure.c_str());
    } catch (...) {
        try { BOOST_LOG_TRIVIAL(error) << "Cannot allocate plugin initialization diagnostic."; } catch (...) {}
    }
}

int32_t Orchestrator::register_selector_auto_choice(SelectorAutoChoice choice)
{
    if (choice.step == STEP_NONE || choice.step == STEP_ANY || choice.exclusive_group.empty() ||
        choice.condition_key.empty() || choice.condition_value.empty() || choice.provider_id.empty()) {
        const std::string reason = "Invalid automatic selector preference: step " + std::to_string(int(choice.step)) +
            ", group '" + choice.exclusive_group + "', condition '" + choice.condition_key + "=" + choice.condition_value +
            "', provider '" + choice.provider_id + "'";
        record_plugin_initialization_failure(reason.c_str());
        return -1;
    }
    for (const SelectorAutoChoice &existing : m_selector_auto_choices) {
        if (std::tie(existing.step, existing.exclusive_group, existing.condition_key, existing.condition_value) !=
            std::tie(choice.step, choice.exclusive_group, choice.condition_key, choice.condition_value)) continue;
        if (existing.provider_id == choice.provider_id) return 0;
        const std::string reason = "Conflicting automatic selector preference: step " + std::to_string(int(choice.step)) +
            ", group '" + choice.exclusive_group + "', condition '" + choice.condition_key + "=" + choice.condition_value +
            "', provider '" + choice.provider_id + "'";
        record_plugin_initialization_failure(reason.c_str());
        return -2;
    }
    m_selector_auto_choices.push_back(std::move(choice));
    return 1;
}

const std::vector<SelectorAutoChoice> &Orchestrator::selector_auto_choices() const
{
    return m_selector_auto_choices;
}

bool Orchestrator::step_selector_is_builtin(slicing_step_t step, const std::string &exclusive_group) const
{
    return m_step_selectors.find({step, exclusive_group}) != m_step_selectors.end();
}

// Return the function-local singleton; its plugin objects remain valid until shutdown.
Orchestrator &Orchestrator::instance() {
    static Orchestrator s_instance;
    static bool s_default_bridge_detector_registered = []() {
        slic3r_api::BridgeDetectorPlugin::register_bridge_detector_plugin(
            reinterpret_cast<orchestrator_handle *>(&s_instance));
        return true;
    }();
    (void) s_default_bridge_detector_registered;
    return s_instance;
}

Orchestrator::RunContext::RunContext() : state_(std::make_unique<State>()) {}

Orchestrator::RunContext::~RunContext() = default;

void Orchestrator::RunContext::request_plugin_cancel(const Plugin *failed_plugin) noexcept
{
    try {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (failed_plugin != nullptr && state_->stop_cause.kind == PluginStopCause::Kind::Unknown) {
            state_->stop_cause.kind = PluginStopCause::Kind::Plugin;
            state_->stop_cause.plugin = failed_plugin;
        }
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
    } catch (...) {
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
    }
}

bool Orchestrator::RunContext::try_stop_on_plugin_error(const Plugin *plugin, std::atomic_bool *execution_error) noexcept
{
    try {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->plugin_cancel_requested.load(std::memory_order_relaxed))
            return false;
        if (plugin != nullptr)
            state_->stop_cause = {PluginStopCause::Kind::Plugin, plugin};
        if (execution_error != nullptr)
            execution_error->store(true, std::memory_order_relaxed);
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
        return true;
    } catch (...) {
        // Even a failure to lock must prevent the run from continuing.
        return !state_->plugin_cancel_requested.exchange(true, std::memory_order_acq_rel);
    }
}

bool Orchestrator::RunContext::try_stop_on_host_error() noexcept
{
    try {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->plugin_cancel_requested.load(std::memory_order_relaxed))
            return false;
        state_->stop_cause = {PluginStopCause::Kind::Host, nullptr};
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
        return true;
    } catch (...) {
        return !state_->plugin_cancel_requested.exchange(true, std::memory_order_acq_rel);
    }
}

void Orchestrator::RunContext::request_plugin_cancel_after_host_failure() noexcept
{
    try {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (state_->stop_cause.kind == PluginStopCause::Kind::Unknown)
            state_->stop_cause.kind = PluginStopCause::Kind::Host;
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
    } catch (...) {
        state_->plugin_cancel_requested.store(true, std::memory_order_release);
    }
}

bool Orchestrator::RunContext::plugin_cancel_requested() const noexcept
{
    return state_->plugin_cancel_requested.load(std::memory_order_acquire);
}

Orchestrator::PluginStopCause Orchestrator::RunContext::plugin_stop_cause() const
{
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->stop_cause;
}

void Orchestrator::RunContext::reset_plugin_cancel()
{
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->stop_cause = PluginStopCause();
    state_->plugin_cancel_requested.store(false, std::memory_order_release);
}

Orchestrator::RunScope::RunScope(Orchestrator &orchestrator, RunContext *context, Print *print, bool register_print)
    : orchestrator_(&orchestrator), context_(context), previous_context_(g_active_run_context),
      print_(print)
{
    if (register_print && print_ != nullptr) {
        std::lock_guard<std::mutex> lock(orchestrator_->m_run_contexts_mutex);
        const std::pair<std::map<const Print *, RunContext *>::iterator, bool> inserted =
            orchestrator_->m_run_contexts.emplace(print_, context_);
        if (!inserted.second && inserted.first->second != context_)
            throw std::invalid_argument("A Print already belongs to another plugin execution.");
        owns_registration_ = inserted.second;
    }
    g_active_run_context = context_;
}

Orchestrator::RunScope::~RunScope()
{
    if (owns_registration_) {
        std::lock_guard<std::mutex> lock(orchestrator_->m_run_contexts_mutex);
        orchestrator_->m_run_contexts.erase(print_);
    }
    g_active_run_context = previous_context_;
}

Orchestrator::RunScope Orchestrator::enter_run(RunContext &context, Print *print)
{
    return RunScope(*this, &context, print, true);
}

Orchestrator::RunScope Orchestrator::bind_run(const plugin_host_context *host_context)
{
    return RunScope(*this, host_context != nullptr ? static_cast<RunContext *>(host_context->run_context) : nullptr,
                    host_context != nullptr ? host_context->print : nullptr, false);
}

Orchestrator::RunContext *Orchestrator::find_run_context(const Print *print) const
{
    if (print == nullptr)
        return g_active_run_context;
    std::lock_guard<std::mutex> lock(m_run_contexts_mutex);
    const std::map<const Print *, RunContext *>::const_iterator found = m_run_contexts.find(print);
    return found != m_run_contexts.end() ? found->second : nullptr;
}

bool Orchestrator::register_plugin(plugin_instance plugin) {
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    std::unique_ptr<Plugin> new_plugin;
    try {
        const PluginRegistrationSource *source = m_plugin_registration_sources.empty() ?
            nullptr : &m_plugin_registration_sources.back();
        new_plugin.reset(new Plugin(plugin,
                                    source != nullptr && source->external_plugin ? std::string() : "Slic3r",
                                    source != nullptr ? source->package_root : std::string(),
                                    source != nullptr ? source->declared_abi : host_plugin_api_contracts()));
    } catch (const std::exception &error) {
        BOOST_LOG_TRIVIAL(error) << "Cannot register plugin: " << error.what() << std::endl;
        if (!m_plugin_registration_sources.empty() &&
            m_plugin_registration_sources.back().external_plugin) {
            PluginPackageLoadIssue issue;
            issue.code = PluginPackageLoadErrorCode::RegistrationFailed;
            issue.detail = error.what();
            report_plugin_package_load_issue(m_plugin_registration_sources.back().package_id, std::move(issue));
        }
        return false;
    }

    const std::string new_id = new_plugin->get_id();
    const Plugin *check_exists = get_plugin(new_id);
    if (check_exists) {
        BOOST_LOG_TRIVIAL(error) << "Plugin with id " << new_id << " already exists, cannot register plugin"
                                 << std::endl;
        if (!m_plugin_registration_sources.empty() &&
            m_plugin_registration_sources.back().external_plugin) {
            PluginPackageLoadIssue issue;
            issue.code = PluginPackageLoadErrorCode::RegistrationFailed;
            issue.plugin_id = new_id;
            issue.detail = "A plugin with this id is already registered.";
            report_plugin_package_load_issue(m_plugin_registration_sources.back().package_id, std::move(issue));
        }
        return false;
    }
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity> &whole = Steps::get_exclusive_steps();
    const std::map<slicing_step_t, Steps::StepExclusiveIdentity>::const_iterator whole_it = whole.find(new_plugin->get_step());
    const std::string effective_group = whole_it != whole.end() ? whole_it->second.key : new_plugin->get_exclusive_group();
    for (const std::unique_ptr<Plugin> &member : m_registered_plugins) {
        if (member->get_step() != new_plugin->get_step() || effective_group.empty()) continue;
        const std::string member_group = whole_it != whole.end() ? whole_it->second.key : member->get_exclusive_group();
        if (member_group == effective_group && member->get_priority() != new_plugin->get_priority()) {
            const std::string reason = "Exclusive group '" + effective_group + "' has incompatible execution priorities: '" +
                member->get_id() + "'=" + std::to_string(member->get_priority()) + ", '" + new_id + "'=" +
                std::to_string(new_plugin->get_priority());
            BOOST_LOG_TRIVIAL(error) << reason;
            if (!m_plugin_registration_sources.empty() && m_plugin_registration_sources.back().external_plugin) {
                PluginPackageLoadIssue issue;
                issue.code = PluginPackageLoadErrorCode::RegistrationFailed;
                issue.plugin_id = new_id;
                issue.detail = reason;
                report_plugin_package_load_issue(m_plugin_registration_sources.back().package_id, std::move(issue));
            }
            return false;
        }
    }
    const bool has_source = !m_plugin_registration_sources.empty();
    if (has_source) m_plugin_sources.emplace(new_id, m_plugin_registration_sources.back());
    try { m_registered_plugins.emplace_back(std::move(new_plugin)); }
    catch (...) { if (has_source) m_plugin_sources.erase(new_id); throw; }
    if (has_source && !m_plugin_registration_sources.back().external_plugin &&
        m_plugin_registration_sources.back().package_id.empty())
        m_plugin_registration_sources.back().registered_plugin_ids.push_back(new_id);
    if (!m_plugin_registration_sources.empty() &&
        m_plugin_registration_sources.back().external_plugin) {
        PluginPackageLoadReport &report = m_plugin_package_load_reports[
            m_plugin_registration_sources.back().package_id];
        if (std::find(report.registered_plugin_ids.begin(), report.registered_plugin_ids.end(), new_id) ==
            report.registered_plugin_ids.end())
            report.registered_plugin_ids.push_back(new_id);
    }
    BOOST_LOG_TRIVIAL(debug) << "Registered plugin '" << new_id << "' in " << elapsed_ms(start).count() << " ms.";
    return true;
}

// Replace the previous report and drop the superseded ABI for this package root.
void Orchestrator::begin_plugin_package_load(const std::string &package_id,
                                             const std::string &package_path,
                                             bool allows_no_plugins,
                                             const std::map<std::string, uint32_t> &contracts)
{
    if (package_id.empty())
        return;
    if (!package_path.empty())
        m_package_abi_by_root.erase(boost::filesystem::absolute(boost::filesystem::path(package_path))
                                        .lexically_normal().generic_string());
    PluginPackageLoadReport report;
    report.package_id = package_id;
    report.package_path = package_path;
    report.allows_no_plugins = allows_no_plugins;
    m_plugin_package_load_reports[package_id] = std::move(report);
    m_package_contract_declarations[package_id] = {package_id, contracts, std::nullopt, false};
}

// Append one diagnostic and update the package state without unloading plugins.
void Orchestrator::report_plugin_package_load_issue(const std::string &package_id,
                                                    PluginPackageLoadIssue issue)
{
    if (package_id.empty())
        return;
    PluginPackageLoadReport &report = m_plugin_package_load_reports[package_id];
    report.package_id = package_id;
    report.issues.push_back(std::move(issue));
    update_plugin_package_load_state(report);
}

void Orchestrator::report_internal_plugin_warning(const std::string &plugin_id, const std::string &message)
{
    const Plugin *plugin = get_plugin(plugin_id);
    if (plugin == nullptr || message.empty()) return;
    const std::map<std::string, PluginRegistrationSource>::const_iterator source = m_plugin_sources.find(plugin_id);
    if (source != m_plugin_sources.end() && !source->second.package_id.empty()) {
        PluginPackageLoadReport &report = m_plugin_package_load_reports[source->second.package_id];
        if (std::find(report.warnings.begin(), report.warnings.end(), message) != report.warnings.end()) return;
        report.package_id = source->second.package_id;
        report.package_path = source->second.package_root;
        report.warnings.push_back(message);
        update_plugin_package_load_state(report);
    }
    add_plugin_message(PluginMessageLevel::Warning, plugin, plugin->get_step(), message.c_str());
    BOOST_LOG_TRIVIAL(warning) << message;
}

// Complete a report and synthesize the no-plugin error when the package is not allowed to be empty.
void Orchestrator::finish_plugin_package_load(const std::string &package_id)
{
    const std::map<std::string, PluginPackageLoadReport>::iterator found =
        m_plugin_package_load_reports.find(package_id);
    if (found == m_plugin_package_load_reports.end())
        return;

    PluginPackageLoadReport &report = found->second;
    if (report.issues.empty() && report.registered_plugin_ids.empty() && !report.allows_no_plugins) {
        PluginPackageLoadIssue issue;
        issue.code = PluginPackageLoadErrorCode::NoPluginsRegistered;
        issue.detail = "The package completed registration without registering a plugin instance.";
        report.issues.push_back(std::move(issue));
    }
    update_plugin_package_load_state(report);
}

// Discard reports only; registered plugin objects and activation state are preserved.
void Orchestrator::clear_plugin_package_load_reports()
{
    m_plugin_package_load_reports.clear();
}

// Return a borrowed report pointer; it is invalidated when reports are cleared.
const PluginPackageLoadReport *Orchestrator::plugin_package_load_report(const std::string &package_id) const
{
    const std::map<std::string, PluginPackageLoadReport>::const_iterator found =
        m_plugin_package_load_reports.find(package_id);
    return found == m_plugin_package_load_reports.end() ? nullptr : &found->second;
}

// Transfer the scope token so only one object can close the registration scope.
Orchestrator::PluginRegistrationScope::PluginRegistrationScope(PluginRegistrationScope &&other) noexcept
    : m_orchestrator(std::exchange(other.m_orchestrator, nullptr))
{
}

// Close this scope before taking the source token, preserving one active owner.
Orchestrator::PluginRegistrationScope &Orchestrator::PluginRegistrationScope::operator=(PluginRegistrationScope &&other) noexcept
{
    if (this != &other) {
        if (m_orchestrator != nullptr)
            m_orchestrator->end_plugin_registration_scope();
        m_orchestrator = std::exchange(other.m_orchestrator, nullptr);
    }
    return *this;
}

// Close the registration scope when its owning token is destroyed.
Orchestrator::PluginRegistrationScope::~PluginRegistrationScope()
{
    if (m_orchestrator != nullptr)
        m_orchestrator->end_plugin_registration_scope();
}

// Record the package context until the returned scope is destroyed.
Orchestrator::PluginRegistrationScope Orchestrator::plugin_registration_scope(std::string package_root,
                                                                                bool external_plugin,
                                                                                const std::vector<PluginApiRequirement> *declared_abi)
{
    PluginRegistrationSource source;
    if (!package_root.empty()) {
        source.package_root = boost::filesystem::absolute(boost::filesystem::path(package_root))
                                  .lexically_normal()
                                  .generic_string();
        source.package_id = boost::filesystem::path(source.package_root).filename().string();
    }
    source.external_plugin = external_plugin;
    if (declared_abi != nullptr) {
        source.declared_abi = *declared_abi;
        if (external_plugin && !source.package_root.empty())
            m_package_abi_by_root[source.package_root] = source.declared_abi;
    } else if (!external_plugin) {
        source.declared_abi = host_plugin_api_contracts();
    } else {
        const auto package = m_package_abi_by_root.find(source.package_root);
        if (package != m_package_abi_by_root.end())
            source.declared_abi = package->second;
    }
    m_plugin_registration_sources.emplace_back(std::move(source));
    return PluginRegistrationScope(this);
}

// Attribute the module's complete observed property set to every built-in
// registered in this scope, then remove its registration context.
void Orchestrator::end_plugin_registration_scope()
{
    assert(!m_plugin_registration_sources.empty());
    const PluginRegistrationSource &scope = m_plugin_registration_sources.back();
    if (!scope.external_plugin && scope.package_id.empty()) {
        for (const std::string &id : scope.registered_plugin_ids) {
            std::map<std::string, uint32_t> &contracts = m_builtin_plugin_contracts[id];
            contracts.insert(scope.property_contracts.begin(), scope.property_contracts.end());
            for (PropertyInfo &info : m_custom_property_infos) {
                if (scope.property_types.count(info.type) == 0) continue;
                info.builtin_holders.insert(id);
                if (info.source.kind == ContractSourceKind::Host)
                    info.source = {id, ContractSourceKind::Builtin};
            }
        }
    }
    m_plugin_registration_sources.pop_back();
}

// Validate a package-relative catalog path and retain one catalog per domain.
// Return -1 for invalid input, -2 for a conflicting domain, 0 for a duplicate, and 1 when added.
int32_t Orchestrator::register_translation_catalog(const char *domain, const char *locale_directory)
{
    if (domain == nullptr || locale_directory == nullptr || m_plugin_registration_sources.empty())
        return -1;

    const std::string domain_value(domain);
    const boost::filesystem::path locale_path(locale_directory);
    const PluginRegistrationSource &source = m_plugin_registration_sources.back();
    if (!is_valid_translation_domain(domain_value) || locale_path.empty() || locale_path.is_absolute() ||
        source.package_root.empty())
        return -1;

    for (boost::filesystem::path::iterator it = locale_path.begin(); it != locale_path.end(); ++it)
        if (*it == "..")
            return -1;

    boost::system::error_code error;
    const boost::filesystem::path package_root =
        boost::filesystem::canonical(boost::filesystem::path(source.package_root), error);
    if (error)
        return -1;

    const boost::filesystem::path absolute_directory =
        boost::filesystem::canonical(package_root / locale_path, error);
    if (error || !is_path_inside(absolute_directory, package_root))
        return -1;

    const std::string directory_value = absolute_directory.generic_string();
    for (const TranslationCatalog &existing : m_translation_catalogs) {
        if (existing.domain != domain_value)
            continue;
        return existing.locale_directory == directory_value ? 0 : -2;
    }

    m_translation_catalogs.push_back(TranslationCatalog{domain_value, directory_value, package_root.generic_string()});
    return 1;
}

// Use the explicit domain when present, otherwise inherit the initializing plugin's domain.
std::string Orchestrator::resolved_translation_domain(const char *requested_domain) const
{
    if (requested_domain != nullptr && requested_domain[0] != '\0')
        return requested_domain;
    return m_initializing_plugin != nullptr ? m_initializing_plugin->get_translation_domain() : std::string();
}

// Treat the host domain as available and require a registered catalog for other domains.
bool Orchestrator::is_translation_domain_available(const std::string &domain, const std::string &package_root) const
{
    if (domain.empty() || domain == "Slic3r")
        return true;

    for (const TranslationCatalog &catalog : m_translation_catalogs)
        if (catalog.domain == domain && catalog.package_root == package_root)
            return true;
    return false;
}

// Copy borrowed plugin pointers into a snapshot so callers cannot alter the owning vector.
std::vector<Plugin *> Orchestrator::registered_plugins() const
{
    std::vector<Plugin *> plugins;
    plugins.reserve(m_registered_plugins.size());
    for (const std::unique_ptr<Plugin> &plugin : m_registered_plugins)
        plugins.push_back(plugin.get());
    return plugins;
}

// Allocate one compact id for a namespaced service step. The stable name is
// kept in a map-backed record so pointers returned by the C API remain valid
// when later steps are registered.
slicing_step_t Orchestrator::register_step(const char *namespaced_name,
                                           slicing_step_t invalidates_step)
{
    if (namespaced_name == nullptr || namespaced_name[0] == '\0' ||
        invalidates_step == STEP_NONE ||
        uint32_t(invalidates_step) >= uint32_t(SLICING_STEP_CUSTOM_BEGIN))
        return STEP_NONE;

    if (const DynamicStepInfo *existing = this->step_info(namespaced_name))
        return existing->invalidates_step == invalidates_step ? existing->id : STEP_NONE;

    if (m_next_dynamic_step > uint32_t(SLICING_STEP_CUSTOM_END))
        return STEP_NONE;

    DynamicStepInfo info;
    info.id = static_cast<slicing_step_t>(m_next_dynamic_step++);
    info.name = namespaced_name;
    info.invalidates_step = invalidates_step;
    const slicing_step_t id = info.id;
    m_dynamic_step_infos.emplace(id, std::move(info));
    return id;
}

// Intern one name in the registry selected by id_type. Dynamic counters are
// independent per type, therefore a numeric id is meaningful only together
// with the type supplied here.
orchestrator_runtime_id Orchestrator::register_runtime_id(
    const char *id_type, const char *namespaced_name)
{
    if (id_type == nullptr || id_type[0] == '\0' ||
        namespaced_name == nullptr || namespaced_name[0] == '\0')
        return ORCHESTRATOR_RUNTIME_ID_INVALID;

    RuntimeIdRegistry &registry = m_runtime_id_registries[id_type];
    const std::map<std::string, orchestrator_runtime_id>::const_iterator existing =
        registry.ids_by_name.find(namespaced_name);
    if (existing != registry.ids_by_name.end())
        return existing->second;
    if (registry.next_dynamic_id == ORCHESTRATOR_RUNTIME_ID_INVALID)
        return ORCHESTRATOR_RUNTIME_ID_INVALID;

    const orchestrator_runtime_id id = registry.next_dynamic_id++;
    registry.ids_by_name.emplace(namespaced_name, id);
    registry.names_by_id.emplace(id, namespaced_name);
    return id;
}

// Resolve an id without creating either its type registry or a new name.
const std::string *Orchestrator::runtime_id_name(
    const char *id_type, orchestrator_runtime_id id) const
{
    if (id_type == nullptr || id_type[0] == '\0')
        return nullptr;
    const std::map<std::string, RuntimeIdRegistry>::const_iterator registry =
        m_runtime_id_registries.find(id_type);
    if (registry == m_runtime_id_registries.end())
        return nullptr;
    const std::map<orchestrator_runtime_id, std::string>::const_iterator name =
        registry->second.names_by_id.find(id);
    return name == registry->second.names_by_id.end() ? nullptr : &name->second;
}

// Reserve a host-defined id in the lower half. Both directions are checked so
// a duplicate is accepted only when it describes exactly the same mapping.
bool Orchestrator::register_static_runtime_id(
    const char *id_type, const char *namespaced_name, orchestrator_runtime_id id)
{
    if (id_type == nullptr || id_type[0] == '\0' ||
        namespaced_name == nullptr || namespaced_name[0] == '\0' ||
        id >= ORCHESTRATOR_RUNTIME_ID_DYNAMIC_BEGIN)
        return false;

    RuntimeIdRegistry &registry = m_runtime_id_registries[id_type];
    const std::map<std::string, orchestrator_runtime_id>::const_iterator existing_id =
        registry.ids_by_name.find(namespaced_name);
    const std::map<orchestrator_runtime_id, std::string>::const_iterator existing_name =
        registry.names_by_id.find(id);
    if (existing_id != registry.ids_by_name.end() || existing_name != registry.names_by_id.end())
        return existing_id != registry.ids_by_name.end() && existing_id->second == id &&
               existing_name != registry.names_by_id.end() && existing_name->second == namespaced_name;

    registry.ids_by_name.emplace(namespaced_name, id);
    registry.names_by_id.emplace(id, namespaced_name);
    return true;
}

// Resolve runtime step metadata by its compact id.
const Orchestrator::DynamicStepInfo *Orchestrator::step_info(slicing_step_t step) const
{
    const std::map<slicing_step_t, DynamicStepInfo>::const_iterator found =
        m_dynamic_step_infos.find(step);
    return found == m_dynamic_step_infos.end() ? nullptr : &found->second;
}

// Resolve runtime step metadata by the stable name shared by providers and
// consumers. Registration is infrequent, so a small linear lookup avoids a
// second ownership map for the same strings.
const Orchestrator::DynamicStepInfo *Orchestrator::step_info(const char *namespaced_name) const
{
    if (namespaced_name == nullptr)
        return nullptr;
    for (const std::pair<const slicing_step_t, DynamicStepInfo> &entry : m_dynamic_step_infos)
        if (entry.second.name == namespaced_name)
            return &entry.second;
    return nullptr;
}

// Validate and retain one fragment; duplicate IDs are rejected to keep the logical slot unique.
bool Orchestrator::add_ui_fragment(const char *target_file,
                                   const char *fragment_id,
                                   const char *content,
                                   int32_t priority)
{
    if (target_file == nullptr || target_file[0] == '\0' ||
        fragment_id == nullptr || fragment_id[0] == '\0' ||
        content == nullptr || content[0] == '\0')
        return false;

    for (const PluginUiFragment &fragment : m_ui_fragments)
        if (fragment.target_file == target_file && fragment.fragment_id == fragment_id) {
            // The fragment id names the logical UI slot, not the plugin that
            // registered it. This lets a built-in layout or one plugin say "the
            // controls for this feature are already present" and suppress later
            // copies. If the second copy is different, the application can still
            // run with the first fragment, but developers need a warning: two
            // providers now disagree on the controls hidden behind one id.
            if (fragment.content != content) {
                std::ostringstream message;
                message << "UI fragment '" << fragment_id << "' for '" << target_file
                        << "' was already registered with different content";
                if (!fragment.plugin_id.empty())
                    message << " by plugin '" << fragment.plugin_id << "'";
                if (m_initializing_plugin != nullptr)
                    message << "; plugin '" << m_initializing_plugin->get_id()
                            << "' attempted to register another version";
                if (m_initializing_plugin != nullptr && !m_initializing_plugin->get_exclusive_group().empty())
                    message << " from exclusive group '" << m_initializing_plugin->get_exclusive_group() << "'";
                if (!fragment.exclusive_group.empty())
                    message << " while the kept fragment belongs to exclusive group '" << fragment.exclusive_group << "'";
                message << ". The first fragment is kept.";
                const std::string message_text = message.str();
                BOOST_LOG_TRIVIAL(warning) << message_text;
                if (m_initializing_plugin != nullptr)
                    this->add_plugin_message(PluginMessageLevel::Warning,
                                             m_initializing_plugin,
                                             STEP_NONE,
                                             message_text.c_str());
            }
            return false;
        }

    PluginUiFragment fragment;
    fragment.target_file = target_file;
    fragment.fragment_id = fragment_id;
    fragment.content = content;
    if (m_initializing_plugin != nullptr) {
        fragment.plugin_id = m_initializing_plugin->get_id();
        fragment.exclusive_group = m_initializing_plugin->get_exclusive_group();
    }
    fragment.priority = priority;
    fragment.order = m_next_ui_fragment_order++;
    m_ui_fragments.emplace_back(std::move(fragment));
    return true;
}

std::vector<Orchestrator::PluginUiFragment>
Orchestrator::ui_fragments_for_file(const std::string &target_file) const
{
    // Return copies because sorting and later registry changes must not mutate caller-visible storage.
    std::vector<PluginUiFragment> out;
    for (const PluginUiFragment &fragment : m_ui_fragments)
        if (fragment.target_file == target_file)
            out.emplace_back(fragment);

    std::sort(out.begin(), out.end(), [](const PluginUiFragment &lhs, const PluginUiFragment &rhs) {
        if (lhs.priority != rhs.priority)
            return lhs.priority < rhs.priority;
        if (lhs.order != rhs.order)
            return lhs.order < rhs.order;
        return lhs.fragment_id < rhs.fragment_id;
    });
    return out;
}

// Merge the registered fragments into a base layout without excluding any fragment ID.
std::string Orchestrator::merged_ui_layout(const std::string &target_file, const std::string &base_content) const
{
    static const std::unordered_set<std::string> empty_implemented_fragment_ids;
    return this->merged_ui_layout(target_file, base_content, empty_implemented_fragment_ids);
}

std::string Orchestrator::merged_ui_layout(const std::string &target_file,
                                           const std::string &base_content,
                                           const std::unordered_set<std::string> &implemented_fragment_ids) const
{
    // Skip IDs already implemented by the base layout or another provider.
    const std::vector<PluginUiFragment> fragments = this->ui_fragments_for_file(target_file);
    if (fragments.empty())
        return base_content;

    UiLayoutMerger merger(target_file);
    merger.set_base(base_content);
    for (const PluginUiFragment &fragment : fragments) {
        if (implemented_fragment_ids.find(fragment.fragment_id) != implemented_fragment_ids.end())
            continue;
        merger.add_fragment(fragment.fragment_id, fragment.content, fragment.priority, fragment.order);
    }
    return merger.merged();
}

// Owner attributed to rules registered through the C API while a plugin is
// initializing; "core" outside plugin initialization.
std::string Orchestrator::current_gui_rule_owner() const
{
    return m_initializing_plugin != nullptr ? m_initializing_plugin->get_id() : std::string(CORE_GUI_RULE_OWNER);
}

// Assign or reuse a type ID after validating the descriptor. Only initializing
// callers can replace entries held exclusively by unrequested built-ins.
slic3r_property_type Orchestrator::register_property(const char *namespaced_name,
                                                     uint32_t contract_version,
                                                     uint32_t byte_count,
                                                     uint32_t alignment)
{
    if (namespaced_name == nullptr || namespaced_name[0] == '\0' || contract_version == 0 || byte_count == 0 || alignment == 0)
        return SLIC3R_PROPERTY_TYPE_INVALID;
    // Check existing ownership and conflicts, then the package declaration,
    // before reusing the matching ID or creating a new descriptor.
    const PropertyInfo *existing = this->property_info(namespaced_name);
    if (existing != nullptr && (existing->version != contract_version || existing->byte_count != byte_count || existing->alignment != alignment)) {
        const bool inactive_builtin_only = existing->type >= SLIC3R_PROPERTY_TYPE_CUSTOM_BEGIN &&
            !existing->package_owned && !existing->builtin_holders.empty() &&
            std::none_of(existing->builtin_holders.begin(), existing->builtin_holders.end(),
                [this](const std::string &id) { return m_requested_plugin_ids.count(id) != 0; });
        if (m_initializing_plugin == nullptr || !inactive_builtin_only) {
            report_property_conflict(*existing, contract_version, byte_count, alignment);
            return SLIC3R_PROPERTY_TYPE_INVALID;
        }
        // Keep the old ID valid for disabled holders. They never execute in
        // this process: activation changes require a restart. Name lookup uses
        // the newest descriptor only after its declaration check succeeds.
        existing = nullptr;
    }
    if (!property_contract_declared(namespaced_name, contract_version)) {
        const std::string error = "Property contract '" + std::string(namespaced_name) + "' version " +
            std::to_string(contract_version) + " does not match this package's [contracts]; include the header that declares it.";
        BOOST_LOG_TRIVIAL(error) << error;
        if (m_initializing_plugin != nullptr) record_plugin_initialization_failure(error.c_str());
        return SLIC3R_PROPERTY_TYPE_INVALID;
    }

    /*
    The orchestrator owns the string-to-id mapping for custom properties. The
    numeric id is only a compact runtime handle; callers must register by name
    again for each orchestrator so parallel plugin configurations do not share
    mutable global state.
    */
    if (existing != nullptr) {
        record_property_registration(namespaced_name, contract_version, existing->type);
        return existing->type;
    }

    PropertyInfo info;
    info.type = m_next_custom_property_type++;
    if (info.type == SLIC3R_PROPERTY_TYPE_INVALID)
        info.type = m_next_custom_property_type++;
    info.name = namespaced_name;
    info.byte_count = byte_count;
    info.alignment = alignment;
    info.version = contract_version;
    info.source = m_initializing_plugin != nullptr ?
        ContractSource{m_initializing_plugin->get_id(), ContractSourceKind::Runtime} :
        ContractSource{"", ContractSourceKind::Host};
    if (!m_plugin_registration_sources.empty() && !m_plugin_registration_sources.back().package_id.empty())
        info.source = {m_plugin_registration_sources.back().package_id, ContractSourceKind::Runtime};
    m_custom_property_infos.emplace_back(std::move(info));
    record_property_registration(namespaced_name, contract_version, m_custom_property_infos.back().type);
    return m_custom_property_infos.back().type;
}

// Observe successful new and reused properties in the active registration
// scope or initializer. Package ownership persists even when a package is disabled.
void Orchestrator::record_property_registration(const char *name, uint32_t version, slic3r_property_type type)
{
    bool package_owned = false;
    std::string builtin_id;
    if (m_initializing_plugin != nullptr) {
        const std::string &id = m_initializing_plugin->get_id();
        const std::map<std::string, PluginRegistrationSource>::const_iterator source = m_plugin_sources.find(id);
        package_owned = source != m_plugin_sources.end() &&
            (source->second.external_plugin || !source->second.package_id.empty());
        if (!package_owned) {
            builtin_id = id;
            m_builtin_plugin_contracts[id][name] = version;
        }
    } else if (!m_plugin_registration_sources.empty()) {
        PluginRegistrationSource &scope = m_plugin_registration_sources.back();
        package_owned = scope.external_plugin || !scope.package_id.empty();
        if (!scope.external_plugin && scope.package_id.empty()) {
            scope.property_contracts[name] = version;
            scope.property_types.insert(type);
        }
    }
    for (PropertyInfo &info : m_custom_property_infos) {
        if (info.type != type) continue;
        info.package_owned = info.package_owned || package_owned;
        if (!builtin_id.empty()) {
            info.builtin_holders.insert(builtin_id);
            if (info.source.kind == ContractSourceKind::Host ||
                (!info.package_owned && info.source.kind == ContractSourceKind::Runtime))
                info.source = {builtin_id, ContractSourceKind::Builtin};
        }
        break;
    }
}

// Format fixed-ID and dynamic conflicts identically and retain attributed
// initialization failures without changing either registered descriptor.
void Orchestrator::report_property_conflict(const PropertyInfo &existing, uint32_t requested_version,
                                          uint32_t byte_count, uint32_t alignment)
{
    // Attribute the request to the initializing plugin, the loading package,
    // or the host when neither registration context is present.
    const std::string registrant = m_initializing_plugin != nullptr ? m_initializing_plugin->get_id() :
        (!m_plugin_registration_sources.empty() && m_plugin_registration_sources.back().external_plugin ?
            m_plugin_registration_sources.back().package_id : "host");
    std::string source = existing.source.kind == ContractSourceKind::Host ? "host" :
        "plugin/package '" + existing.source.plugin_id + "'";
    if (existing.source.kind == ContractSourceKind::Builtin) {
        source = "built-in plugin(s)";
        for (const std::string &id : existing.builtin_holders) source += " '" + id + "'";
    }
    const std::string error = "Property contract '" + existing.name + "' already has version " +
        std::to_string(existing.version) + " from " + source + " (size " + std::to_string(existing.byte_count) +
        ", alignment " + std::to_string(existing.alignment) + "); registrant '" + registrant + "' requests version " +
        std::to_string(requested_version) + " (size " + std::to_string(byte_count) + ", alignment " + std::to_string(alignment) + ").";
    BOOST_LOG_TRIVIAL(error) << error;
    if (m_initializing_plugin != nullptr) record_plugin_initialization_failure(error.c_str());
}

// Reuse the generic property registry for the extrusion-property ABI type.
extrusion_property_type Orchestrator::register_custom_extrusion_property(const char *namespaced_name,
                                                                         uint32_t byte_count,
                                                                         uint32_t alignment)
{
    // The unversioned extrusion API uses this version for private payloads.
    // Known shared names still require a matching package declaration.
    constexpr uint32_t private_extrusion_property_version = 1;
    return static_cast<extrusion_property_type>(this->register_property(namespaced_name,
        private_extrusion_property_version, byte_count, alignment));
}

// Validate and retain one annotation definition; conflicting duplicate keys are rejected.
bool Orchestrator::register_generic_facets_annotation(GenericFacetsAnnotationDefinition def)
{
    if (def.key.empty() || def.label.empty() || def.enforce_label.empty() || def.block_label.empty())
        return false;

    if (def.icon_filename.empty() && def.icon_svg.empty())
        return false;

    const bool has_explicit_translation_domain = !def.translation_domain.empty();
    def.translation_domain = this->resolved_translation_domain(def.translation_domain.c_str());
    if (has_explicit_translation_domain &&
        !this->is_translation_domain_available(
            def.translation_domain,
            m_initializing_plugin != nullptr ? m_initializing_plugin->get_package_root() : std::string()))
        return false;

    // Duplicate keys are allowed only when they describe the same painting, so
    // a plugin can call registration more than once without changing the GUI or
    // model storage associated with that stable key.
    for (const GenericFacetsAnnotationDefinition &existing : m_generic_facets_annotations) {
        if (existing.key != def.key)
            continue;

        if (existing.label == def.label &&
            existing.enforce_label == def.enforce_label &&
            existing.block_label == def.block_label &&
            existing.translation_domain == def.translation_domain &&
            existing.icon_filename == def.icon_filename &&
            existing.icon_svg == def.icon_svg)
            return true;

        if (m_initializing_plugin != nullptr) {
            m_initializing_plugin_failed = true;
            m_initializing_plugin_failure = "Generic facet annotation '" + def.key +
                "' was already registered with different labels.";
        }
        return false;
    }

    m_generic_facets_annotations.emplace_back(std::move(def));
    return true;
}

const Orchestrator::CustomExtrusionPropertyInfo*
Orchestrator::custom_extrusion_property_info(extrusion_property_type type) const
{
    // The property APIs share one descriptor table.
    return this->property_info(type);
}

const Orchestrator::PropertyInfo*
Orchestrator::property_info(slic3r_property_type type) const
{
    for (const PropertyInfo &info : m_custom_property_infos)
        if (info.type == type)
            return &info;
    return nullptr;
}

const Orchestrator::CustomExtrusionPropertyInfo*
Orchestrator::custom_extrusion_property_info(const char *namespaced_name) const
{
    // Name lookup selects the latest descriptor; old numeric IDs stay valid.
    return this->property_info(namespaced_name);
}

const Orchestrator::PropertyInfo*
Orchestrator::property_info(const char *namespaced_name) const
{
    if (namespaced_name == nullptr)
        return nullptr;

    for (std::vector<PropertyInfo>::const_reverse_iterator info = m_custom_property_infos.rbegin(); info != m_custom_property_infos.rend(); ++info)
        if (info->name == namespaced_name)
            return &*info;
    return nullptr;
}

plugin_host_context Orchestrator::prepare_plugin_host_context(slicing_step_t step,
                                                              Plugin *plugin,
                                                              Print *print)
{
    // These handles are borrowed; the caller must keep the plugin and print alive for the run.
    plugin_host_context context = {};
    context.orchestrator = this;
    context.print = print;
    context.plugin = plugin;
    context.step = step;
    context.run_context = this->find_run_context(print);
    return context;
}

plugin_run_context Orchestrator::prepare_plugin_run_context(slicing_step_t step,
                                                            Plugin *plugin,
                                                            plugin_host_context *host_context) {
    // Plugin storage stays owned by this orchestrator; host_context is optional and borrowed.
    plugin_run_context context = {};
    context.step = step;
    context.print = host_context != nullptr && host_context->print != nullptr ?
        reinterpret_cast<const print_handle *>(host_context->print) : nullptr;
    // Only entry lookup/insertion needs this lock; the storage protects its own allocations after it is released.
    {
        std::lock_guard<std::mutex> lock(m_plugin_storage_map_mutex);
        context.plugin_storage = reinterpret_cast<storage_handle *>(&m_plugin_storage[plugin]);
    }
    RunContext *run = host_context != nullptr ? static_cast<RunContext *>(host_context->run_context) : g_active_run_context;
    if (run != nullptr) {
        std::lock_guard<std::mutex> lock(run->state_->mutex);
        std::unique_ptr<slic3r_api::PluginProgress> &progress = run->state_->progress_by_plugin[plugin];
        if (progress == nullptr)
            progress = std::make_unique<slic3r_api::PluginProgress>();
        context.progress_context = progress.get();
    }
    context.host_context = host_context;
    context.is_cancelled = orchestrator_plugin_is_cancelled;
    context.report_warning = orchestrator_plugin_report_warning;
    context.report_error = orchestrator_plugin_report_error;
    context.report_progress = orchestrator_plugin_report_progress;
    return context;
}

void Orchestrator::track_plugin_setup(Plugin &plugin, Print &print, const slicing_step_t step)
{
    print.track_plugin_setup(plugin, step);
}

bool Orchestrator::clear_plugin_participants(Print &print, const slicing_step_t first_invalid_step)
{
    const size_t first_invalid_index = Steps::execution_index(first_invalid_step);
    assert(first_invalid_index < Steps::execution_order().size());
    if (first_invalid_index >= Steps::execution_order().size())
        return false;

    // Cleanup removes successful entries from Print, so iterate a copy rather than that changing list.
    std::vector<Print::PluginCleanupParticipant> participants =
        print.plugin_cleanup_participants();
    bool all_clear_succeeded = true;
    // Consumers may retain producer-owned handles, so unwind steps and setup order in reverse.
    std::stable_sort(
        participants.begin(), participants.end(), [](const Print::PluginCleanupParticipant &lhs,
                                                      const Print::PluginCleanupParticipant &rhs) {
            const size_t lhs_index = Steps::execution_index(lhs.step);
            const size_t rhs_index = Steps::execution_index(rhs.step);
            if (lhs_index != rhs_index)
                return lhs_index > rhs_index;
            return lhs.setup_order > rhs.setup_order;
        });

    for (const Print::PluginCleanupParticipant &participant : participants) {
        if (participant.plugin == nullptr ||
            Steps::execution_index(participant.step) < first_invalid_index)
            continue;

        PluginStorage *storage = nullptr;
        {
            std::lock_guard<std::mutex> lock(m_plugin_storage_map_mutex);
            const std::map<Plugin *, PluginStorage>::iterator found = m_plugin_storage.find(participant.plugin);
            if (found != m_plugin_storage.end())
                storage = &found->second;
        }
        if (storage == nullptr) {
            this->add_plugin_message(PluginMessageLevel::Error, participant.plugin, participant.step,
                                     "Cannot clear Print state: plugin storage is missing.");
            all_clear_succeeded = false;
            continue;
        }

        int32_t clear_code = PLUGIN_ERROR_OK;
        try {
            clear_code = participant.plugin->clear(
                reinterpret_cast<const print_handle *>(&print),
                reinterpret_cast<storage_handle *>(storage));
        } catch (const std::exception &error) {
            clear_code = this->store_error_message(error.what());
        } catch (...) {
            clear_code = this->store_error_message("Unknown exception while clearing Print state");
        }
        // Failed entries stay tracked for retry instead of being mistaken for released caches.
        if (clear_code == PLUGIN_ERROR_OK) {
            print.erase_plugin_cleanup_participant(participant.plugin, participant.step);
        } else {
            all_clear_succeeded = false;
            // The registry owns the text: reserved, unknown or negative codes
            // resolve to a generic message instead of an empty diagnostic.
            const std::string message = this->error_message(clear_code);
            BOOST_LOG_TRIVIAL(error) << "Plugin '" << participant.plugin->get_id()
                                     << "' failed to clear Print state (code " << clear_code
                                     << "): " << message;
            this->add_plugin_message(PluginMessageLevel::Error, participant.plugin, participant.step, message.c_str());
        }
    }
    return all_clear_succeeded;
}

namespace {

// Per-thread answer of c_api_executions_cancel_on_error(); true outside of any plugin run.
thread_local bool t_c_api_cancel_on_error = true;

// Scope only the stop-flag policy for nested C API calls on this worker; messages still reach the log and GUI queue.
class CApiErrorPolicyGuard
{
public:
    // Save the worker's policy and install the supplied value without changing the global stop flag or owning host state.
    explicit CApiErrorPolicyGuard(bool cancel_on_error) : m_previous(t_c_api_cancel_on_error)
    {
        t_c_api_cancel_on_error = cancel_on_error;
    }
    // Restore this worker's saved policy without changing the global stop flag; destruction cannot fail.
    ~CApiErrorPolicyGuard() { t_c_api_cancel_on_error = m_previous; }
    // Keep restoration tied to the original scope rather than a copy.
    CApiErrorPolicyGuard(const CApiErrorPolicyGuard &) = delete;
    // Keep the saved policy unchanged for the lifetime of its scope.
    CApiErrorPolicyGuard &operator=(const CApiErrorPolicyGuard &) = delete;

private:
    bool m_previous;
};

} // namespace

// Read this worker's nested-call stop-flag policy without modifying host state or transferring ownership; cannot fail.
bool c_api_executions_cancel_on_error() { return t_c_api_cancel_on_error; }

// Run setup, setup_run, and run for caller-owned payloads; return status, write at most one call-local diagnostic, and retain no context or payload ownership.
raw_plugin_execution_status Orchestrator::execute_plugin(
    Plugin &plugin,
    Print *print,
    const raw_plugin_run_payload *payloads,
    uint32_t run_count,
    bool cancel_on_error,
    std::string *reported_error)
{
    if (reported_error != nullptr)
        reported_error->clear();
    if (!this->owns_plugin(&plugin) || plugin.get_step() == STEP_EXPORT || plugin.get_step() == STEP_FINALIZE_SLICING ||
        (run_count != 0 && payloads == nullptr) ||
        (reported_error != nullptr && run_count > 1) || !plugin.has_legacy_lifecycle())
        return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
    if (plugin.has_clear() && print == nullptr)
        return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
    if (!this->is_plugin_active(&plugin))
        return RAW_PLUGIN_EXECUTION_INACTIVE;
    if (this->is_plugin_cancelled(print) ||
        (print != nullptr && print->canceled()))
        return RAW_PLUGIN_EXECUTION_CANCELLED;

    std::atomic_bool execution_error { false };
    plugin_host_context host_context = this->prepare_plugin_host_context(plugin.get_step(), &plugin, print);
    host_context.object_count = run_count;
    host_context.execution_error = &execution_error;
    host_context.cancel_on_error = cancel_on_error;
    host_context.reported_error = reported_error;
    plugin_run_context run_context = this->prepare_plugin_run_context(
        plugin.get_step(), &plugin, &host_context);

    {
        const CApiErrorPolicyGuard error_policy(cancel_on_error);
        plugin.setup(run_context, run_count);
    }
    if (execution_error.load(std::memory_order_relaxed))
        return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
    if (this->is_plugin_cancelled(print) ||
        (print != nullptr && print->canceled()))
        return RAW_PLUGIN_EXECUTION_CANCELLED;

    parallel_for(size_t(0), size_t(run_count),
        [&plugin, &payloads, &run_context, &host_context](size_t idx) {
            plugin_run_context context_copy = run_context;
            plugin_host_context host_context_copy = host_context;
            host_context_copy.object_idx = idx;
            context_copy.host_context = &host_context_copy;
            if (context_copy.is_cancelled != nullptr &&
                context_copy.is_cancelled(context_copy.host_context))
                return;
            context_copy.data = payloads[idx].data;
            // This is the thread that runs the plugin, which may not be the caller's.
            const CApiErrorPolicyGuard error_policy(host_context.cancel_on_error);
            plugin.setup_run(context_copy);
        });

    if (execution_error.load(std::memory_order_relaxed))
        return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
    if (this->is_plugin_cancelled(print) ||
        (print != nullptr && print->canceled()))
        return RAW_PLUGIN_EXECUTION_CANCELLED;

    parallel_for(size_t(0), size_t(run_count),
        [&plugin, &payloads, &run_context, &host_context](size_t idx) {
            plugin_run_context context_copy = run_context;
            plugin_host_context host_context_copy = host_context;
            host_context_copy.object_idx = idx;
            context_copy.host_context = &host_context_copy;
            if (context_copy.is_cancelled != nullptr &&
                context_copy.is_cancelled(context_copy.host_context))
                return;
            context_copy.data = payloads[idx].data;
            const CApiErrorPolicyGuard error_policy(host_context.cancel_on_error);
            plugin.run(context_copy);
        });

    if (execution_error.load(std::memory_order_relaxed))
        return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
    return this->is_plugin_cancelled(print) ||
                   (print != nullptr && print->canceled()) ?
        RAW_PLUGIN_EXECUTION_CANCELLED : RAW_PLUGIN_EXECUTION_SUCCESS;
}

void Orchestrator::add_plugin_message(PluginMessageLevel level,
                                      const Plugin *plugin,
                                      slicing_step_t step,
                                      const char *message,
                                      int32_t diagnostic_id)
{
    // Plugins can report messages while slicing runs on a worker thread, while
    // the Plater consumes them later from the UI thread. The queue keeps only
    // copied strings, so plugin-owned buffers may disappear immediately after
    // the callback returns.
    PluginMessage plugin_message;
    plugin_message.level = level;
    // Idle diagnostics without a plugin belong to the host; a real step remains unattributed.
    plugin_message.plugin_id = plugin != nullptr ? plugin->get_id() :
        (step == STEP_NONE ? "<host>" : "<unknown>");
    plugin_message.step = step;
    plugin_message.diagnostic_id = diagnostic_id;
    plugin_message.message = message != nullptr && message[0] != '\0' ?
        message :
        "(empty plugin message)";

    std::lock_guard<std::mutex> lock(m_plugin_messages_mutex);
    m_plugin_messages.emplace_back(std::move(plugin_message));
}

std::vector<Orchestrator::PluginMessage> Orchestrator::consume_plugin_messages()
{
    // The GUI drains the queue instead of peeking at it so each plugin message
    // is displayed exactly once, even if several status updates arrive for the
    // same slicing step.
    std::lock_guard<std::mutex> lock(m_plugin_messages_mutex);
    std::vector<PluginMessage> messages;
    messages.swap(m_plugin_messages);
    return messages;
}

int32_t Orchestrator::store_error_message(const char *message)
{
    if (message == nullptr || message[0] == '\0')
        return PLUGIN_ERROR_GENERAL;

    try {
        std::lock_guard<std::mutex> lock(m_error_messages_mutex);
        // Ids are append-only and never reused, so two concurrent callbacks keep
        // distinct messages. Saturation falls back to the generic failure code.
        if (m_next_error_message_id <= 0 ||
            m_next_error_message_id == (std::numeric_limits<int32_t>::max)())
            return PLUGIN_ERROR_GENERAL;
        m_error_messages.emplace_back(message);
        return m_next_error_message_id++;
    } catch (...) {
        // Diagnostic storage must not throw across the C ABI.
        return PLUGIN_ERROR_GENERAL;
    }
}

std::string Orchestrator::error_message(int32_t id) const
{
    if (id == PLUGIN_ERROR_GENERAL)
        return "Plugin reported an error without a diagnostic.";
    if (id < PLUGIN_ERROR_FIRST_DYNAMIC)
        // Reserved but unused ids, and anything below zero, use the generic text.
        return "Plugin reported an unknown error code.";

    std::lock_guard<std::mutex> lock(m_error_messages_mutex);
    const size_t index = size_t(id) - size_t(PLUGIN_ERROR_FIRST_DYNAMIC);
    if (index >= m_error_messages.size())
        return "Plugin reported an unknown diagnostic id.";
    return m_error_messages[index];
}

bool Orchestrator::is_plugin_cancelled(const Print *print) const
{
    if (RunContext *context = this->find_run_context(print))
        return context->plugin_cancel_requested();
    return m_plugin_cancel_requested.load(std::memory_order_relaxed);
}

void Orchestrator::request_plugin_cancel(const Print *print) noexcept
{
    // Locking can in theory throw; the flag must be set in every case, so the fallback sets it without the lock.
    try {
        if (RunContext *context = this->find_run_context(print)) {
            context->request_plugin_cancel();
            return;
        }
        std::lock_guard<std::mutex> lock(m_plugin_stop_cause_mutex);
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    } catch (...) {
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    }
}

void Orchestrator::request_plugin_cancel(const Plugin &failed_plugin, const Print *print) noexcept
{
    // If the lock fails, the flag is still set and the cause stays unrecorded.
    try {
        if (RunContext *context = this->find_run_context(print)) {
            context->request_plugin_cancel(&failed_plugin);
            return;
        }
        std::lock_guard<std::mutex> lock(m_plugin_stop_cause_mutex);
        if (m_plugin_stop_cause.kind == PluginStopCause::Kind::Unknown) {
            m_plugin_stop_cause.kind   = PluginStopCause::Kind::Plugin;
            m_plugin_stop_cause.plugin = &failed_plugin;
        }
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    } catch (...) {
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    }
}

void Orchestrator::request_plugin_cancel_after_host_failure(const Print *print) noexcept
{
    // If the lock fails, the flag is still set and the cause stays unrecorded.
    try {
        if (RunContext *context = this->find_run_context(print)) {
            context->request_plugin_cancel_after_host_failure();
            return;
        }
        std::lock_guard<std::mutex> lock(m_plugin_stop_cause_mutex);
        if (m_plugin_stop_cause.kind == PluginStopCause::Kind::Unknown)
            m_plugin_stop_cause.kind = PluginStopCause::Kind::Host;
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    } catch (...) {
        m_plugin_cancel_requested.store(true, std::memory_order_relaxed);
    }
}

Orchestrator::PluginStopCause Orchestrator::plugin_stop_cause(const Print *print) const
{
    if (RunContext *context = this->find_run_context(print))
        return context->plugin_stop_cause();
    std::lock_guard<std::mutex> lock(m_plugin_stop_cause_mutex);
    return m_plugin_stop_cause;
}

void Orchestrator::reset_plugin_cancel(const Print *print)
{
    if (RunContext *context = this->find_run_context(print)) {
        context->reset_plugin_cancel();
        return;
    }
    std::lock_guard<std::mutex> lock(m_plugin_stop_cause_mutex);
    m_plugin_stop_cause = PluginStopCause();
    m_plugin_cancel_requested.store(false, std::memory_order_relaxed);
}

bool Orchestrator::validate_plugin_activation(const std::vector<std::string> &plugin_ids,
                                              std::string &error_message) const
{
    // The plugin dialog needs to reject a bad activation set before it writes
    // activated.ini and asks the user to restart. At that moment the plugins
    // are loaded but not initialized, so their real raw_config_option_def
    // objects may not exist yet. The only contract available cheaply is the
    // declared list of keys returned by defined_config_keys().
    //
    // This preflight checks dependencies and declared configuration ownership:
    // - it verifies that every requested plugin is loaded;
    // - it requires every dependency to belong to the complete requested set;
    // - it rejects a key already owned by an unrelated plugin;
    // - it rejects a key already present in the built-in/global config unless
    //   it was introduced by the same compatible exclusive group.
    //
    // It does not decide whether the definitions are byte-for-byte compatible.
    // That stricter validation still happens in create_new_print_config() while
    // the active plugin initializes and publishes the actual option definition.
    std::set<std::string> selected_ids(plugin_ids.begin(), plugin_ids.end());
    const std::map<std::string, std::string> activation_errors = plugin_activation_errors(selected_ids);
    if (!activation_errors.empty()) {
        error_message.clear();
        for (const auto &[id, reason] : activation_errors) {
            if (!error_message.empty()) error_message += "\n";
            error_message += reason;
        }
        return false;
    }
    std::map<std::string, ConfigOptionOwner> future_owners = m_config_option_owners;

    for (const std::string &plugin_id : selected_ids) {
        const Plugin *plugin = this->get_plugin(plugin_id);
        if (plugin == nullptr) {
            error_message = "Plugin '" + plugin_id + "' is not loaded.";
            return false;
        }

        for (const Plugin::DefinedConfigKey &defined_key : plugin->get_defined_config_keys()) {
            const std::string &key = defined_key.key;
            const std::map<std::string, ConfigOptionOwner>::const_iterator existing_owner = future_owners.find(key);
            if (existing_owner != future_owners.end()) {
                if (same_option_ownership_scope(existing_owner->second, *plugin))
                    continue;

                error_message = "Plugin '" + plugin->get_id() + "' defines option '" + key +
                    "', but that option is already owned by plugin '" + existing_owner->second.plugin_id + "'.";
                return false;
            }

            if (PrintConfigDef::instance().get(key) != nullptr) {
                error_message = "Plugin '" + plugin->get_id() + "' defines option '" + key +
                    "', but that option already exists outside its exclusive group.";
                return false;
            }

            future_owners.emplace(key, ConfigOptionOwner{plugin->get_id(), plugin->get_exclusive_group()});
        }
    }

    return true;
}

// Convert one definition that a running exporter sent, without registering it anywhere. A definition is refused (std::invalid_argument
// naming its key) when its key or default value is missing, when the default does not deserialize, when its type or GUI type
// is unknown, when its type is a list or cannot be edited by the form (3D point), or when its graph settings are invalid. The translation domain is the explicit domain of the definition, which must
// be available for the package of the plugin, or else the default domain of the plugin.
ConfigOptionDef Orchestrator::export_input_definition(const Plugin &plugin, const raw_config_option_def &raw) const
{
    if (raw.opt_key == nullptr || raw.opt_key[0] == '\0')
        throw std::invalid_argument("An input definition of the exporter '" + plugin.get_id() + "' has no key.");
    const std::string key = raw.opt_key;
    if (raw.default_serialized_value == nullptr)
        throw std::invalid_argument("The input '" + key + "' has no default value.");
    if (config_option_type(raw.type) == coNone)
        throw std::invalid_argument("The input '" + key + "' has an unknown type.");
    if (!ConfigOptionDef::is_gui_type_valid(static_cast<ConfigOptionDef::GUIType>(raw.gui_type)))
        throw std::invalid_argument("The input '" + key + "' has an unknown GUI type.");
    if (!raw_graph_settings_valid(raw))
        throw std::invalid_argument("The input '" + key + "' has invalid graph settings.");

    std::string translation_domain = plugin.get_translation_domain();
    if (raw.translation_domain != nullptr && raw.translation_domain[0] != '\0') {
        translation_domain = raw.translation_domain;
        if (!this->is_translation_domain_available(translation_domain, plugin.get_package_root()))
            throw std::invalid_argument("The input '" + key + "' uses the translation domain '" + translation_domain +
                                        "', which the plugin did not register.");
    }

    ConfigOptionDef definition;
    populate_config_option_def_from_raw(definition, &raw, translation_domain);
    // An input is one value; the fields of the requester do not edit the elements of a list.
    if (!definition.is_scalar())
        throw std::invalid_argument("The input '" + key + "' is a list; an input must be a single setting.");
    // Follows OptionsGroup::build_field (GUI), which has no field for this single type. Remove this check if a coPoint3 field
    // is added there.
    if (definition.type == coPoint3)
        throw std::invalid_argument("The input '" + key + "' has a type that the form of the requester cannot show.");
    // populate_config_option_def_from_raw() ignores a default that does not deserialize; an input needs a usable proposal.
    std::unique_ptr<ConfigOption> probe(definition.create_empty_option());
    if (!probe->deserialize(raw.default_serialized_value))
        throw std::invalid_argument("The default value of the input '" + key + "' is not valid for its type.");
    return definition;
}
// Validate a non-null borrowed definition before copying it into the global catalogue; reject invalid metadata or incompatible ownership with an error code and diagnose conflicting definitions, while allocation failures propagate.
option_def_error_code Orchestrator::create_new_print_config(const raw_config_option_def *def) {
    if (def == nullptr || def->opt_key == nullptr) return OPTION_DEF_ERROR_INVALID_ARGUMENT;
    if (m_initializing_plugin != nullptr && m_selector_key_owners.find(def->opt_key) != m_selector_key_owners.end()) {
        const SelectorIdentity &identity = m_selector_key_owners.find(def->opt_key)->second;
        const std::string reason = "Option '" + std::string(def->opt_key) + "' belongs to selector step " +
            std::to_string(int(identity.step)) + ", group '" + identity.group + "'";
        record_plugin_initialization_failure(reason.c_str());
        return OPTION_DEF_ERROR_ALREADY_EXISTS;
    }
    return create_print_config_impl(def, m_initializing_plugin != nullptr ? m_initializing_plugin->get_package_root() : std::string());
}

option_def_error_code Orchestrator::create_selector_print_config(const raw_config_option_def &def,
    const SelectorIdentity &identity, bool auto_enabled)
{
    if (def.opt_key == nullptr || !*def.opt_key) return OPTION_DEF_ERROR_INVALID_ARGUMENT;
    if (m_selector_key_owners.find(def.opt_key) == m_selector_key_owners.end() && PrintConfigDef::instance().get(def.opt_key) != nullptr)
        return OPTION_DEF_ERROR_ALREADY_EXISTS;
    const std::string group = identity.kind == SelectorIdentityKind::WholeStep ? def.opt_key : identity.group;
    const ExclusiveGroupDefinition *retained = exclusive_group_definition(identity.step, group);
    const std::string root = retained != nullptr ? retained->package_root : std::string();
    std::string domain = retained != nullptr ? retained->translation_domain : "Slic3r";
    if (retained != nullptr && !retained->plugin_id.empty() && retained->untranslated) {
        report_internal_plugin_warning(retained->plugin_id,
            "Package '" + retained->package_id + "', plugin '" + retained->plugin_id + "', group '" + group +
            "': translation domain '" + domain + "' has no catalogue for this package; selector texts remain untranslated.");
        domain.clear();
    }
    raw_config_option_def resolved = def;
    resolved.translation_domain = domain.c_str();
    std::map<std::string, SelectorIdentity> saved_owners = m_selector_key_owners;
    std::set<std::string> saved_auto = m_auto_selector_keys;
    register_selector_option(def.opt_key, identity, auto_enabled);
    try {
        const option_def_error_code result = create_print_config_impl(&resolved, root, true,
            retained != nullptr && retained->untranslated);
        if (result != OPTION_DEF_ERROR_OK) { m_selector_key_owners.swap(saved_owners); m_auto_selector_keys.swap(saved_auto); }
        return result;
    } catch (...) { m_selector_key_owners.swap(saved_owners); m_auto_selector_keys.swap(saved_auto); throw; }
}

option_def_error_code Orchestrator::create_print_config_impl(const raw_config_option_def *def, const std::string &package_root, bool explicit_domain, bool untranslated) {
    // VOLATILE contains all four withdrawal bits, so this bound rejects exactly the unknown bits.
    if (def->nature > RAW_CONFIG_NATURE_VOLATILE)
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    const raw_config_option_def resolved_def =
        config_option_def_with_resolved_invalidation(*def, m_initializing_plugin);
    def = &resolved_def;

    const bool has_explicit_translation_domain =
        def->translation_domain != nullptr && def->translation_domain[0] != '\0';
    const std::string translation_domain = explicit_domain ?
        (def->translation_domain != nullptr ? def->translation_domain : "") : this->resolved_translation_domain(def->translation_domain);
    if (has_explicit_translation_domain &&
        !this->is_translation_domain_available(
            translation_domain,
            package_root))
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    //PrintOptionPresetType preset_type = static_cast<PrintOptionPresetType>(def->option_preset_type);
    //PrintOptionContainer container = static_cast<PrintOptionContainer>(def->container_type);
    const ConfigOptionType type = config_option_type(def->type);
    assert(type != coNone);

    // This function is the definitive validation point for plugin settings.
    // Unlike validate_plugin_activation(), it sees the whole raw_config_option_def
    // and can compare every user-visible and serialization-relevant field.
    //
    // Several alternative plugins may publish the same setting, but only when
    // they are explicit alternatives in the same exclusive group. A compatible
    // duplicate from another group is still an error: a plugin may depend on
    // an option owned by another plugin, but it must not re-declare that
    // option. The dependency should provide the option definition; the
    // dependent plugin should only read the already-owned key.
    if (const ConfigOptionDef *existing = PrintConfigDef::instance().get(def->opt_key)) {
        ConfigOptionDef candidate;
        populate_config_option_def_from_raw(candidate, def, translation_domain);
        candidate.untranslated = untranslated;

        std::string reason;
        if (config_option_def_compatible(*existing, candidate, &reason)) {
            if (m_initializing_plugin == nullptr)
                return OPTION_DEF_ERROR_OK;

            const std::map<std::string, ConfigOptionOwner>::const_iterator owner_it =
                m_config_option_owners.find(def->opt_key);
            if (owner_it != m_config_option_owners.end() &&
                same_option_ownership_scope(owner_it->second, *m_initializing_plugin))
                return OPTION_DEF_ERROR_OK;

            std::ostringstream message;
            message << "Plugin config option '" << def->opt_key
                    << "' is already defined outside exclusive group '"
                    << m_initializing_plugin->get_exclusive_group() << "'.";
            if (owner_it != m_config_option_owners.end())
                message << " Existing owner is plugin '" << owner_it->second.plugin_id << "'.";
            else
                message << " Existing definition is not owned by a plugin in this group.";
            message << " Plugin '" << m_initializing_plugin->get_id() << "' will be disabled.";
            const std::string message_text = message.str();
            BOOST_LOG_TRIVIAL(error) << message_text;
            this->add_plugin_message(PluginMessageLevel::Error,
                                     m_initializing_plugin,
                                     STEP_NONE,
                                     message_text.c_str());
            m_initializing_plugin_failed = true;
            m_initializing_plugin_failure = message_text;
            return OPTION_DEF_ERROR_ALREADY_EXISTS;
        }

        std::ostringstream message;
        message << "Plugin config option '" << def->opt_key
                << "' is already defined with incompatible " << reason << ".";
        if (m_initializing_plugin != nullptr)
            message << " Plugin '" << m_initializing_plugin->get_id() << "' will be disabled.";
        const std::string message_text = message.str();
        BOOST_LOG_TRIVIAL(error) << message_text;
        if (m_initializing_plugin != nullptr) {
            this->add_plugin_message(PluginMessageLevel::Error,
                                     m_initializing_plugin,
                                     STEP_NONE,
                                     message_text.c_str());
            m_initializing_plugin_failed = true;
            m_initializing_plugin_failure = message_text;
        }
        return OPTION_DEF_ERROR_ALREADY_EXISTS;
    }

    ConfigOptionDef &out = *PrintConfigDef::instance_mutable().add(def->opt_key, type);
    populate_config_option_def_from_raw(out, def, translation_domain);
    out.untranslated = untranslated;

    // GUI activation rules may have been registered before this definition.
    // Attach the queued rules now that the setting exists.
    m_gui_rule_registry.attach_pending_for_setting(out.opt_key);

    // A plugin option that is not declared in used_config_keys never receives a
    // generated activation rule: it would stay editable whatever the selected
    // implementation is. Only plugins that already participate in the used-key
    // contract are reported, so host-created group selectors stay silent.
    if (m_initializing_plugin != nullptr) {
        const std::vector<Plugin::UsedConfigKey> &used_keys = m_initializing_plugin->get_used_config_keys();
        if (!used_keys.empty()) {
            const bool declared = std::any_of(used_keys.begin(), used_keys.end(),
                [&out](const Plugin::UsedConfigKey &used_key) { return used_key.key == out.opt_key; });
            if (!declared)
                BOOST_LOG_TRIVIAL(warning)
                    << "Plugin '" << m_initializing_plugin->get_id() << "' created option '"
                    << out.opt_key << "' without declaring it in used_config_keys; no activation rule "
                    << "will be generated for it.";
        }
    }

    // publish it?
    PrintConfigDef::instance_mutable().option_keys(def->option_preset_type).insert(out.opt_key);
    if(def->option_preset_type == RAW_PRESET_TYPE_FFF_FILAMENT_OVERRIDE) {
        assert(false); // please do'nt yet, not made for that
    }
    if(def->option_preset_type == RAW_PRESET_TYPE_SLA_MATERIAL_OVERRIDE) {
        assert(false); // please do'nt yet, not made for that
    }
    if(def->option_preset_type == RAW_PRESET_TYPE_FFF_TOOL_EXTRUDER
        || def->option_preset_type == RAW_PRESET_TYPE_FFF_PRINTER_MACHINE_LIMITS
        || def->option_preset_type == RAW_PRESET_TYPE_FFF_TOOL_MILLING) {
        PrintConfigDef::instance_mutable().option_keys(RAW_PRESET_TYPE_FFF_PRINTER).insert(out.opt_key);
    }
    if(def->option_preset_type == RAW_PRESET_TYPE_FFF_TOOL_EXTRUDER_RETRACTION) {
        PrintConfigDef::instance_mutable().option_keys(RAW_PRESET_TYPE_FFF_TOOL_EXTRUDER).insert(out.opt_key);
        PrintConfigDef::instance_mutable().option_keys(RAW_PRESET_TYPE_FFF_PRINTER).insert(out.opt_key);
    }
    // Keep plugin options marked comPrusa in Metadata/Slic3r_PE.config, the file read by PrusaSlicer.
    // Destination rules still exclude local settings from this embedded configuration.
    if ((out.mode & comPrusa) == 0)
        add_to_prusa_export_to_remove_keys(out.opt_key);
    if (m_initializing_plugin != nullptr)
        m_config_option_owners[out.opt_key] = ConfigOptionOwner{
            m_initializing_plugin->get_id(),
            m_initializing_plugin->get_exclusive_group()
        };
    return OPTION_DEF_ERROR_OK;
}

namespace {

using PluginEnumValues = std::vector<std::pair<std::string, std::string>>;

bool plugin_enum_has_value(const PluginEnumValues &values, const std::string &value)
{
    return std::any_of(values.begin(), values.end(),
                       [&value](const std::pair<std::string, std::string> &entry) {
                           return entry.first == value;
                       });
}

// Snapshot the visible value/label pairs of one enum definition.
PluginEnumValues option_def_enum_values(const ConfigOptionDef &def)
{
    PluginEnumValues out;
    if (def.enum_def.get() == nullptr)
        return out;

    const std::vector<std::string> &values = def.enum_def->values();
    const std::vector<std::string> &labels = def.enum_def->labels();
    out.reserve(values.size());
    for (size_t index = 0; index < values.size(); ++index)
        out.emplace_back(values[index], index < labels.size() ? labels[index] : values[index]);
    return out;
}

} // namespace

void Orchestrator::finalize_selector_option(ConfigOptionDef &definition, const SelectorIdentity &identity, bool auto_enabled) const
{
    if (identity.step == STEP_NONE || identity.step == STEP_ANY ||
        (identity.kind == SelectorIdentityKind::WholeStep && !identity.group.empty()) ||
        (identity.kind == SelectorIdentityKind::PluginGroup && identity.group.empty()) ||
        (identity.kind != SelectorIdentityKind::WholeStep && identity.kind != SelectorIdentityKind::PluginGroup))
        throw std::invalid_argument("Invalid selector identity");
    const StepSelectorTraits *traits = step_selector(identity.step, identity.group);
    const std::optional<std::string> fixed_default = traits != nullptr && traits->strict_selection ?
        traits->value_when_absent : std::nullopt;
    PluginEnumValues values = option_def_enum_values(definition);
    values.erase(std::remove_if(values.begin(), values.end(),
        [this, auto_enabled, &fixed_default](const std::pair<std::string, std::string> &entry) {
            if (entry.first == SLIC3R_SELECTOR_AUTO_VALUE && auto_enabled) return false;
            if (fixed_default && entry.first == *fixed_default) return false;
            const Plugin *plugin = get_plugin(entry.first);
            return plugin == nullptr || !is_plugin_active(plugin);
        }), values.end());
    std::vector<Plugin *> candidates;
    for (Plugin *plugin : get_active_plugins_for_step(identity.step)) {
        if (identity.kind == SelectorIdentityKind::PluginGroup && plugin->get_exclusive_group() != identity.group) continue;
        if (plugin_enum_has_value(values, plugin->get_id())) candidates.push_back(plugin);
    }
    const Plugin *preferred = Steps::default_provider_from_group(candidates);
    if (fixed_default && !plugin_enum_has_value(values, *fixed_default)) {
        const Plugin *plugin = get_plugin(*fixed_default);
        values.emplace_back(*fixed_default, plugin != nullptr ? plugin->get_name() : *fixed_default);
    }
    const std::string desired = auto_enabled ? SLIC3R_SELECTOR_AUTO_VALUE : fixed_default ? *fixed_default :
        preferred != nullptr ? preferred->get_id() : std::string();
    definition.set_enum_as_closed_for_scripted_enum(values);
    std::unique_ptr<ConfigOption> value(definition.create_empty_option());
    if (!desired.empty() && !value->deserialize(desired))
        throw std::invalid_argument("Selector default is absent from its enum");
    definition.set_default_value(value.release());
}

// Record one deferred option definition patch. Nothing is applied until
// finalize_plugin_option_defs() runs, so patches stay valid when a target key is
// created by a later plugin.
option_def_error_code Orchestrator::modify_print_config(const raw_option_def_patch *patch)
{
    if (patch == nullptr || patch->opt_key == nullptr || patch->opt_key[0] == '\0')
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;

    OptionDefPatch stored;
    stored.kind = patch->kind;
    stored.opt_key = patch->opt_key;
    stored.plugin_id = m_initializing_plugin != nullptr ? m_initializing_plugin->get_id() : std::string();

    switch (patch->kind) {
    case RAW_OPTION_DEF_PATCH_ADD_ENUM_VALUES: {
        if (patch->enum_values.items == nullptr || patch->enum_values.count == 0)
            return OPTION_DEF_ERROR_INVALID_ARGUMENT;
        for (uint32_t index = 0; index < patch->enum_values.count; ++index) {
            const key_value_string_pair_t &pair = patch->enum_values.items[index];
            if (pair.value == nullptr || pair.value[0] == '\0')
                return OPTION_DEF_ERROR_INVALID_ARGUMENT;
            stored.enum_values.emplace_back(pair.value, pair.label != nullptr ? pair.label : pair.value);
        }
        stored.prepend = patch->prepend != 0;
        break;
    }
    case RAW_OPTION_DEF_PATCH_REMOVE_ENUM_VALUES: {
        if (patch->remove_values.items == nullptr || patch->remove_values.size == 0)
            return OPTION_DEF_ERROR_INVALID_ARGUMENT;
        for (size_t index = 0; index < patch->remove_values.size; ++index) {
            const char *value = patch->remove_values.items[index];
            if (value == nullptr || value[0] == '\0')
                return OPTION_DEF_ERROR_INVALID_ARGUMENT;
            stored.remove_values.emplace_back(value);
        }
        break;
    }
    case RAW_OPTION_DEF_PATCH_SET_DEFAULT:
        if (patch->default_serialized_value == nullptr)
            return OPTION_DEF_ERROR_INVALID_ARGUMENT;
        stored.default_serialized_value = patch->default_serialized_value;
        break;
    case RAW_OPTION_DEF_PATCH_REPLICATE_ENUM:
        if (patch->source_option_key == nullptr || patch->source_option_key[0] == '\0')
            return OPTION_DEF_ERROR_INVALID_ARGUMENT;
        stored.source_option_key = patch->source_option_key;
        break;
    default:
        return OPTION_DEF_ERROR_INVALID_ARGUMENT;
    }

    m_option_def_patches[stored.opt_key].emplace_back(std::move(stored));
    return OPTION_DEF_ERROR_OK;
}

void Orchestrator::finalize_plugin_option_defs()
{
    ConfigDef &definition = PrintConfigDef::instance_mutable();

    // initialize_plugins() has already disabled every plugin whose used-key
    // contract failed, so only real consumers move a definition. This must run
    // before the early return below, which only concerns enum patches.
    for (const std::unique_ptr<Plugin> &plugin : m_registered_plugins)
        if (this->is_plugin_active(plugin.get()))
            tighten_used_config_key_invalidations(definition, *plugin);

    // Resolve a key after its dependencies: replication patches create edges to
    // the source option, so the source is finalized first (leaves first in the
    // dependency tree). A key already on the current path breaks the cycle
    // softly: the edge is ignored and each option still resolves once.
    std::map<std::string, PluginEnumValues> base_values;
    std::set<std::string> target_keys;
    for (const std::pair<const std::string, ConfigOptionDef> &entry : definition.options) {
        if (!entry.second.contains_plugin_id)
            continue;
        target_keys.insert(entry.first);
        base_values[entry.first] = option_def_enum_values(entry.second);
    }
    for (const std::pair<const std::string, std::vector<OptionDefPatch>> &entry : m_option_def_patches) {
        target_keys.insert(entry.first);
        const std::map<std::string, PluginEnumValues>::iterator base = base_values.find(entry.first);
        if (base == base_values.end()) {
            const ConfigOptionDef *def = definition.get(entry.first);
            if (def != nullptr)
                base_values[entry.first] = option_def_enum_values(*def);
        }
    }
    if (target_keys.empty())
        return;

    std::map<std::string, PluginEnumValues> resolved;
    std::set<std::string> resolving;

    std::function<const PluginEnumValues &(const std::string &)> resolve =
        [&](const std::string &key) -> const PluginEnumValues & {
            const std::map<std::string, PluginEnumValues>::iterator done = resolved.find(key);
            if (done != resolved.end())
                return done->second;

            static const PluginEnumValues s_empty;
            if (!resolving.insert(key).second) {
                BOOST_LOG_TRIVIAL(warning)
                    << "Plugin option definition dependency cycle detected at '" << key
                    << "'; the cyclic edge is ignored.";
                return s_empty;
            }

            PluginEnumValues effect;
            const std::map<std::string, PluginEnumValues>::const_iterator base = base_values.find(key);
            if (base != base_values.end()) {
                effect = base->second;
            } else if (const ConfigOptionDef *source_def = definition.get(key)) {
                // A replication source that is not itself a patch target still
                // starts from its current definition values.
                effect = option_def_enum_values(*source_def);
            }

            std::string requested_default;
            const std::map<std::string, std::vector<OptionDefPatch>>::const_iterator patches =
                m_option_def_patches.find(key);
            if (patches != m_option_def_patches.end()) {
                // Replication replaces the whole list, so it must run before
                // every contribution no matter which plugin initialized first.
                // Otherwise a contribution recorded before the target existed
                // would be erased by a later replication patch.
                for (const OptionDefPatch &patch : patches->second) {
                    if (patch.kind != RAW_OPTION_DEF_PATCH_REPLICATE_ENUM)
                        continue;

                    // A source that is still being resolved is an ancestor in
                    // the dependency tree: ignore the edge and keep the current
                    // values instead of erasing them.
                    if (resolving.find(patch.source_option_key) != resolving.end()) {
                        BOOST_LOG_TRIVIAL(warning)
                            << "Ignored cyclic plugin option definition edge '"
                            << key << "' -> '" << patch.source_option_key << "'.";
                        continue;
                    }
                    // Snapshot the source now that its own patches applied.
                    effect = resolve(patch.source_option_key);
                }

                for (const OptionDefPatch &patch : patches->second) {
                    switch (patch.kind) {
                    case RAW_OPTION_DEF_PATCH_ADD_ENUM_VALUES:
                        for (const std::pair<std::string, std::string> &entry : patch.enum_values) {
                            if (plugin_enum_has_value(effect, entry.first))
                                continue;
                            if (patch.prepend)
                                effect.insert(effect.begin(), entry);
                            else
                                effect.emplace_back(entry);
                        }
                        break;
                    case RAW_OPTION_DEF_PATCH_REMOVE_ENUM_VALUES:
                        effect.erase(
                            std::remove_if(effect.begin(), effect.end(),
                                           [&patch](const std::pair<std::string, std::string> &entry) {
                                               return std::find(patch.remove_values.begin(),
                                                                patch.remove_values.end(),
                                                                entry.first) != patch.remove_values.end();
                                           }),
                            effect.end());
                        break;
                    case RAW_OPTION_DEF_PATCH_SET_DEFAULT:
                        requested_default = patch.default_serialized_value;
                        break;
                    case RAW_OPTION_DEF_PATCH_REPLICATE_ENUM:
                        // Applied in the first pass.
                        break;
                    default:
                        break;
                    }
                }
            }

            ConfigOptionDef *def = nullptr;
            t_optiondef_map::iterator def_it = definition.options.find(key);
            if (def_it != definition.options.end())
                def = &def_it->second;

            const bool contains_plugin_id = def != nullptr && def->contains_plugin_id;
            if (contains_plugin_id) {
                effect.erase(
                    std::remove_if(effect.begin(), effect.end(),
                                   [this, &key](const std::pair<std::string, std::string> &entry) {
                                       if (entry.first == SLIC3R_SELECTOR_AUTO_VALUE && selector_auto_enabled(key)) return false;
                                       const Plugin *plugin = this->get_plugin(entry.first);
                                       return plugin == nullptr || !this->is_plugin_active(plugin);
                                   }),
                    effect.end());

                if (effect.empty()) {
                    const std::string message = "Plugin-id option '" + key +
                        "' has no active value; the setting is left empty.";
                    BOOST_LOG_TRIVIAL(error) << message;
                    this->add_plugin_message(PluginMessageLevel::Error, nullptr, STEP_NONE, message.c_str());
                }
            }

            if (def != nullptr && def->enum_def.get() != nullptr) {
                // Plugin-created enums own a scripted map that must be rebuilt
                // whenever their value set changes.
                if (def->enum_is_scripted() || contains_plugin_id) {
                    // Read the current default before rebuilding the map: a
                    // ConfigOptionEnumGeneric borrows the map pointer, which
                    // set_enum_as_closed_for_scripted_enum() releases.
                    std::string desired = requested_default;
                    if (desired.empty() && def->default_value)
                        desired = def->default_value->serialize();
                    if (!desired.empty() && desired.front() == '!')
                        desired.erase(desired.begin());

                    const std::map<std::string, SelectorIdentity>::const_iterator owner = m_selector_key_owners.find(key);
                    def->set_enum_as_closed_for_scripted_enum(effect);

                    if (owner != m_selector_key_owners.end()) {
                        finalize_selector_option(*def, owner->second, selector_auto_enabled(key));
                    } else {
                        if (!plugin_enum_has_value(effect, desired))
                            desired = effect.empty() ? std::string() : effect.front().first;

                        if (!desired.empty()) {
                            ConfigOption *default_option = def->create_empty_option();
                            if (default_option->deserialize(desired))
                                def->set_default_value(default_option);
                            else
                                delete default_option;
                        } else {
                            // The rebuilt list is empty: replace the default too so
                            // it does not keep borrowing the released map.
                            def->set_default_value(def->create_empty_option());
                        }
                    }
                } else {
                    BOOST_LOG_TRIVIAL(warning)
                        << "Ignored plugin option patches for '" << key
                        << "': the setting is not a plugin-defined enum.";
                }
            }

            resolving.erase(key);
            const std::map<std::string, PluginEnumValues>::iterator stored =
                resolved.emplace(key, std::move(effect)).first;
            return stored->second;
        };

    for (const std::string &key : target_keys)
        resolve(key);
}

// Return a priority-ordered snapshot of every plugin registered for a step.
std::vector<Plugin *> Orchestrator::get_all_plugins_for_step(slicing_step_t step) const {
    std::vector<Plugin *> list;
    for (const std::unique_ptr<Plugin> &plugin : m_registered_plugins) {
        if (plugin->get_step() == step)
            list.push_back(plugin.get());
    }
    std::stable_sort(list.begin(), list.end(), [](const Plugin *lhs, const Plugin *rhs) {
        return lhs->get_priority() < rhs->get_priority();
    });
    return list;
}

// Filter the step snapshot to plugins currently marked active.
std::vector<Plugin *> Orchestrator::get_active_plugins_for_step(slicing_step_t step) const {
    std::vector<Plugin *> list;
    for (Plugin *plugin : this->get_all_plugins_for_step(step))
        if (this->is_plugin_active(plugin))
            list.push_back(plugin);
    return list;
}

// Return active plugins in the step's current execution order.
std::vector<Plugin *> Orchestrator::get_current_plugins_for_step(slicing_step_t step) const {
    auto it = m_plugins_by_step.find(step);
    if (it == m_plugins_by_step.end())
        return {};

    std::vector<Plugin *> plugins;
    plugins.reserve(it->second.size());
    for (Plugin *plugin : it->second)
        if (this->is_plugin_active(plugin))
            plugins.push_back(plugin);
    return plugins;
}

// Perform a linear ID lookup and return a borrowed pointer when found.
const Plugin *Orchestrator::get_plugin(const std::string &plugin_id) const {
    const Plugin *plugin = nullptr;
    for (const std::unique_ptr<Plugin> &plugin_test : m_registered_plugins) {
        if (plugin_test->get_id() == plugin_id) {
            plugin = plugin_test.get();
            break;
        }
    }
    return plugin;
}

// Perform the mutable form of the ID lookup without transferring ownership.
Plugin *Orchestrator::get_plugin(const std::string &plugin_id) {
    Plugin *plugin = nullptr;
    for (const std::unique_ptr<Plugin> &plugin_test : m_registered_plugins) {
        if (plugin_test->get_id() == plugin_id) {
            plugin = plugin_test.get();
            break;
        }
    }
    return plugin;
}

// Validate an opaque public plugin handle without trusting memory owned by a
// different orchestrator.
bool Orchestrator::owns_plugin(const Plugin *plugin) const
{
    if (plugin == nullptr)
        return false;
    for (const std::unique_ptr<Plugin> &registered : m_registered_plugins)
        if (registered.get() == plugin)
            return true;
    return false;
}

// Test membership in the active set without dereferencing the handle.
bool Orchestrator::is_plugin_active(const Plugin *plugin) const
{
    return plugin != nullptr && m_active_plugins.find(const_cast<Plugin *>(plugin)) != m_active_plugins.end();
}

// Resolve the ID and test the resulting handle without changing activation.
bool Orchestrator::is_plugin_active(const std::string &plugin_id) const
{
    return this->is_plugin_active(this->get_plugin(plugin_id));
}

// Empty the active set and discard dependency refusals, leaving interface refusals intact.
void Orchestrator::clear_active_plugins()
{
    m_active_plugins.clear();
    m_requested_plugin_ids.clear();
    m_resolved_plugin_contracts.clear();
    m_contract_activation_errors.clear();
    resolve_active_plugin_contracts();
    block_unsatisfied_plugin_dependencies();
}

// Activate a borrowed registered plugin only after its interface passes validation.
// Record and log a refusal; deactivation needs no callback and transfers no ownership.
bool Orchestrator::set_plugin_active(Plugin *plugin, bool active)
{
    if (plugin == nullptr)
        return false;

    return set_plugin_active(plugin->get_id(), active);
}

// Retain activation intent and recompute executable membership. Return false
// for an unregistered ID or a plugin whose interface prevents activation.
bool Orchestrator::set_plugin_active(const std::string &plugin_id, bool active)
{
    Plugin *plugin = get_plugin(plugin_id);
    if (active) {
        m_failed_plugin_ids.erase(plugin_id);
        m_blocked_plugin_activations.erase(plugin_id);
        m_requested_plugin_ids.insert(plugin_id);
        if (plugin != nullptr)
            plugin->validate_execution_interface();
    }
    else m_requested_plugin_ids.erase(plugin_id);
    resolve_active_plugin_contracts();
    return plugin != nullptr && (!active || plugin->execution_interface_error() == nullptr);
}

// Copy persisted plugin-to-package associations for unavailable providers.
void Orchestrator::set_plugin_contract_packages(const std::map<std::string, std::string> &packages)
{
    m_contract_plugin_packages = packages;
}

// Retain a native declaration only when its names and versions match the
// manifest; return false with a diagnostic without replacing manifest data.
bool Orchestrator::set_plugin_runtime_contracts(const std::string &package_id,
    const std::map<std::string, uint32_t> &contracts, std::string &error)
{
    PluginContractDeclaration &declaration = m_package_contract_declarations[package_id];
    error = validate_plugin_contracts(contracts);
    if (error.empty() && contracts != declaration.manifest)
        error = "Plugin package '" + package_id + "': manifest/runtime contract mismatch.";
    if (error.empty())
        declaration.runtime = contracts;
    return error.empty();
}

// Resolve contracts from user intent, then derive executable membership and
// queue changed diagnostics without removing failed providers from that intent.
void Orchestrator::resolve_active_plugin_contracts()
{
    PluginContractTable seeds = host_property_contracts();
    // Only requested built-ins seed their observed contracts. Compiled fixed-ID
    // versions already in the table remain authoritative over those declarations.
    for (const std::string &id : m_requested_plugin_ids) {
        const std::map<std::string, std::map<std::string, uint32_t>>::const_iterator builtin = m_builtin_plugin_contracts.find(id);
        if (builtin == m_builtin_plugin_contracts.end()) continue;
        for (const auto &[name, version] : builtin->second) {
            ResolvedPluginContract &seed = seeds[name];
            if (!seed.sources.empty() && seed.sources.front().kind == ContractSourceKind::Host) continue;
            seed.version = version;
            seed.sources.push_back({id, ContractSourceKind::Builtin});
        }
    }
    std::vector<PluginContractDeclaration> active;
    // User-requested IDs, not executable plugins, keep failed providers in the
    // declarations that determine each maximum version.
    for (const std::string &id : m_requested_plugin_ids) {
        std::string package;
        const std::map<std::string, PluginRegistrationSource>::const_iterator source = m_plugin_sources.find(id);
        if (source != m_plugin_sources.end()) package = source->second.package_id;
        // Persisted associations identify the package even when it is not loaded.
        if (package.empty()) {
            const std::map<std::string, std::string>::const_iterator association = m_contract_plugin_packages.find(id);
            if (association != m_contract_plugin_packages.end()) package = association->second;
        }
        const std::map<std::string, PluginContractDeclaration>::const_iterator found = m_package_contract_declarations.find(package);
        if (found == m_package_contract_declarations.end()) continue;
        PluginContractDeclaration declaration = found->second;
        declaration.plugin_id = id;
        const PluginPackageLoadReport *report = plugin_package_load_report(package);
        declaration.initialization_failed = m_failed_plugin_ids.count(id) != 0 ||
            (report != nullptr && report->state == PluginPackageLoadState::Failed);
        active.push_back(std::move(declaration));
    }
    PluginContractResolution resolution = resolve_plugin_contracts(active, seeds);
    const std::map<std::string, std::string> previous_errors = m_contract_activation_errors;
    m_resolved_plugin_contracts = std::move(resolution.contracts);
    // Clear previous contract blocks before applying the newly resolved ones.
    for (const auto &[id, message] : m_contract_activation_errors)
        m_blocked_plugin_activations.erase(id);
    m_contract_activation_errors = std::move(resolution.incompatible);
    // Derive the executable set only after the complete requested set resolves.
    for (const std::string &id : m_requested_plugin_ids) {
        Plugin *plugin = get_plugin(id);
        if (plugin == nullptr) continue;
        if (const char *reason = plugin->execution_interface_error()) {
            m_active_plugins.erase(plugin);
            const std::string diagnostic = "Plugin '" + id + "': " + reason + ".";
            std::string &blocked = m_blocked_plugin_activations[id];
            if (blocked != diagnostic)
                BOOST_LOG_TRIVIAL(error) << "Activation blocked: " << diagnostic;
            blocked = diagnostic;
            continue;
        }
        if (m_contract_activation_errors.count(id) || m_failed_plugin_ids.count(id) || m_blocked_plugin_activations.count(id))
            m_active_plugins.erase(plugin);
        else
            m_active_plugins.insert(plugin);
    }
    for (const auto &[id, message] : m_contract_activation_errors) {
        const Plugin *plugin = get_plugin(id);
        if (plugin == nullptr || plugin->execution_interface_error() == nullptr)
            m_blocked_plugin_activations[id] = message;
        // Queue a message only when this plugin's diagnostic differs.
        const std::map<std::string, std::string>::const_iterator previous = previous_errors.find(id);
        if (plugin != nullptr && (previous == previous_errors.end() || previous->second != message))
            add_plugin_message(PluginMessageLevel::Error, plugin, plugin->get_step(), message.c_str());
    }
    // Remove unrequested plugins last, independently of their contract status.
    for (const std::unique_ptr<Plugin> &plugin : m_registered_plugins)
        if (!m_requested_plugin_ids.count(plugin->get_id())) m_active_plugins.erase(plugin.get());
}

// Check the package attributed by initialization or loading against its retained
// declaration. Host and unattributed callers have no package declaration to check.
bool Orchestrator::property_contract_declared(const char *name, uint32_t version) const
{
    if (name == nullptr || version == 0) return false;
    std::string package;
    if (m_initializing_plugin != nullptr) {
        const std::map<std::string, PluginRegistrationSource>::const_iterator source = m_plugin_sources.find(m_initializing_plugin->get_id());
        if (source != m_plugin_sources.end() && source->second.external_plugin) package = source->second.package_id;
    } else if (!m_plugin_registration_sources.empty() && m_plugin_registration_sources.back().external_plugin)
        package = m_plugin_registration_sources.back().package_id;
    // Host and built-in callers have no package declaration. Registrations
    // outside initialization/loading are also unattributed: this true result
    // is the documented limitation of package attribution at this boundary.
    if (package.empty()) return true;
    const std::map<std::string, PluginContractDeclaration>::const_iterator found = m_package_contract_declarations.find(package);
    if (found != m_package_contract_declarations.end()) {
        for (const std::map<std::string, uint32_t> *declarations :
             {&found->second.manifest, found->second.runtime ? &*found->second.runtime : &found->second.manifest}) {
            const std::map<std::string, uint32_t>::const_iterator declaration = declarations->find(name);
            if (declaration != declarations->end()) return declaration->second == version;
        }
    }
    if (sdk_property_contracts().count(name) != 0) return false;
    for (const auto &[id, declaration] : m_package_contract_declarations)
        if (declaration.manifest.count(name) != 0 || (declaration.runtime && declaration.runtime->count(name) != 0))
            return false;
    return true;
}

std::vector<std::string> Orchestrator::active_plugin_dependency_errors() const
{
    // Sort and deduplicate diagnostics independently of pointer ordering in
    // the active set, so startup logs and GUI messages remain deterministic.
    std::set<std::string> errors;
    for (const Plugin *plugin : m_active_plugins) {
        for (const std::string &dependency_id : plugin->get_dependencies()) {
            const Plugin *dependency = get_plugin(dependency_id);
            if (dependency == nullptr)
                errors.insert("Active plugin '" + plugin->get_id() + "' requires plugin '" + dependency_id + "', which is not loaded.");
            else if (!is_plugin_active(dependency))
                errors.insert("Active plugin '" + plugin->get_id() + "' requires plugin '" + dependency_id + "', which is inactive.");
        }
    }
    return {errors.begin(), errors.end()};
}

// Expand dependencies iteratively; on a missing plugin, clear the output and return false.
bool Orchestrator::plugin_dependency_closure(const std::vector<std::string> &ids,
                                            std::vector<std::string> &closure, std::string &error) const
{
    std::set<std::string> visited;
    std::vector<std::string> pending = ids;
    closure.clear();
    error.clear();
    for (size_t index = 0; index < pending.size(); ++index) {
        const std::string id = pending[index];
        if (!visited.insert(id).second)
            continue;
        const Plugin *plugin = get_plugin(id);
        if (plugin == nullptr) {
            error = "Required plugin '" + id + "' is not loaded.";
            return false;
        }
        for (const std::string &dependency : plugin->get_dependencies()) {
            if (get_plugin(dependency) == nullptr) {
                error = "Plugin '" + id + "' requires plugin '" + dependency + "', which is not loaded.";
                return false;
            }
            pending.push_back(dependency);
        }
    }
    closure.assign(visited.begin(), visited.end());
    return true;
}

// Validate and merge one activation-solidarity declaration without partially
// mutating the accumulated groups when the declaration is invalid.
bool Orchestrator::register_activation_group(const std::string &id,
    const std::vector<std::string> &members, std::string &error)
{
    error.clear();
    std::set<std::string> unique;
    if (id.empty() || members.size() < 2) {
        error = "An activation group needs a nonempty ID and at least two distinct members.";
        return false;
    }
    for (const std::string &member : members) {
        if (member.empty() || !unique.insert(member).second) {
            error = "Activation group '" + id + "' contains an empty or repeated member: '" + member + "'.";
            return false;
        }
    }
    // Validate the entire declaration before merging, so invalid calls cannot
    // partially extend a previously valid group.
    const std::map<std::string, std::set<std::string>>::const_iterator existing = m_activation_groups.find(id);
    if (existing != m_activation_groups.end())
        unique.insert(existing->second.begin(), existing->second.end());
    m_activation_groups.insert_or_assign(id, std::move(unique));
    return true;
}

// Report groups containing IDs that are not registered yet.
std::map<std::string, std::string> Orchestrator::incomplete_activation_groups() const
{
    std::map<std::string, std::string> errors;
    for (const auto &[group, members] : m_activation_groups) {
        std::string missing;
        for (const std::string &member : members)
            if (get_plugin(member) == nullptr)
                missing += "\n" + member;
        if (!missing.empty())
            errors[group] = "Activation group '" + group + "' has missing plugins:" + missing;
    }
    return errors;
}

// Validate dependencies and group membership for a proposed complete selection.
std::map<std::string, std::string> Orchestrator::plugin_activation_errors(
    const std::set<std::string> &selected) const
{
    std::map<std::string, std::string> errors;
    for (const std::string &id : selected) {
        const Plugin *plugin = get_plugin(id);
        if (plugin == nullptr) {
            errors[id] = "Plugin '" + id + "' is not loaded.";
            continue;
        }
        for (const std::string &dependency : plugin->get_dependencies()) {
            if (selected.count(dependency) == 0 || get_plugin(dependency) == nullptr) {
                if (!errors[id].empty()) errors[id] += "\n";
                errors[id] += "Plugin '" + id + "' requires plugin '" + dependency +
                    (get_plugin(dependency) == nullptr ? "', which is not loaded." : "', which is inactive.");
            }
        }
    }
    for (const auto &[group, members] : m_activation_groups) {
        std::string unavailable;
        for (const std::string &member : members)
            if (selected.count(member) == 0 || get_plugin(member) == nullptr)
                unavailable += "\n" + member + (get_plugin(member) == nullptr ? " (not loaded)" : " (inactive)");
        if (unavailable.empty()) continue;
        for (const std::string &member : members) {
            if (selected.count(member) == 0) continue;
            if (!errors[member].empty()) errors[member] += "\n";
            errors[member] += "Plugin '" + member + "' belongs to activation group '" + group +
                "', whose required members are unavailable:" + unavailable;
        }
    }
    return errors;
}

Orchestrator::ActivationChange Orchestrator::propose_plugin_activation(
    const std::vector<std::string> &current, const std::vector<std::string> &requested, bool active) const
{
    ActivationChange result;
    const std::set<std::string> original(current.begin(), current.end());
    const std::set<std::string> explicit_ids(requested.begin(), requested.end());
    std::set<std::string> affected = explicit_ids;
    size_t previous_size;
    do {
        previous_size = affected.size();
        // Expand whole groups before traversing dependency edges. Repeating
        // handles overlapping groups and dependencies that join other groups.
        for (const auto &[group, members] : m_activation_groups) {
            if (std::none_of(members.begin(), members.end(), [&affected](const std::string &id) {
                    return affected.count(id) != 0;
                })) continue;
            result.groups.insert(group);
            affected.insert(members.begin(), members.end());
            result.solidarity_changes.insert(members.begin(), members.end());
        }
        if (active) {
            const std::set<std::string> pass = affected;
            for (const std::string &id : pass) {
                const Plugin *plugin = get_plugin(id);
                if (plugin == nullptr) continue;
                for (const std::string &dependency : plugin->get_dependencies()) {
                    affected.insert(dependency);
                    result.dependency_changes.insert(dependency);
                }
            }
        } else {
            std::set<std::string> remaining = original;
            for (const std::string &id : affected) remaining.erase(id);
            for (const auto &[id, reason] : plugin_activation_errors(remaining)) {
                // Preserve unrelated unavailable configured IDs for repair.
                if (get_plugin(id) == nullptr) continue;
                affected.insert(id);
                result.dependency_changes.insert(id);
            }
        }
    } while (affected.size() != previous_size);

    result.selected = original;
    if (active) {
        for (const auto &[id, reason] : plugin_activation_errors(affected)) {
            if (!result.error.empty()) result.error += "\n";
            result.error += reason;
        }
        if (result.error.empty()) result.selected.insert(affected.begin(), affected.end());
    } else {
        for (const std::string &id : affected) result.selected.erase(id);
    }
    // The confirmation lists only changes beyond the explicit checkbox action.
    for (const std::string &id : affected) {
        const bool additional = explicit_ids.count(id) == 0 &&
            (active ? original.count(id) == 0 : original.count(id) != 0);
        if (!additional) {
            result.solidarity_changes.erase(id);
            result.dependency_changes.erase(id);
        } else if (result.solidarity_changes.count(id) != 0) {
            result.dependency_changes.erase(id);
        }
    }
    return result;
}

void Orchestrator::block_unsatisfied_plugin_dependencies(const std::vector<std::string> &requested)
{
    // Keep interface and shared-contract refusals from assembling this active set; recompute
    // only dependency and group refusals against the accepted members.
    for (auto it = m_blocked_plugin_activations.begin(); it != m_blocked_plugin_activations.end();) {
        const Plugin *plugin = get_plugin(it->first);
        if (m_contract_activation_errors.count(it->first) != 0 ||
            (plugin != nullptr && plugin->execution_interface_error() != nullptr))
            ++it;
        else
            it = m_blocked_plugin_activations.erase(it);
    }
    // Missing requested members never entered m_active_plugins. Include them
    // once so an entirely absent but requested group still produces a notice.
    std::set<std::string> missing_requests;
    for (const std::string &id : requested) {
        if (get_plugin(id) != nullptr) continue;
        for (const auto &[group, members] : m_activation_groups)
            if (members.count(id) != 0) missing_requests.insert(id);
    }
    // Remove one complete generation at a time: a consumer of a rejected
    // plugin is rejected on the next pass, regardless of registration order.
    bool changed;
    do {
        std::set<std::string> selected;
        for (const Plugin *plugin : m_active_plugins) selected.insert(plugin->get_id());
        selected.insert(missing_requests.begin(), missing_requests.end());
        missing_requests.clear();
        const std::map<std::string, std::string> rejected = plugin_activation_errors(selected);
        changed = !rejected.empty();
        for (const auto &[id, reason] : rejected) {
            m_active_plugins.erase(get_plugin(id));
            m_blocked_plugin_activations[id] = reason;
        }
    } while (changed);
}

// Insert the plugin into a step while respecting dependency order and priority.
void Orchestrator::add_plugin_to_step(Plugin *plugin, slicing_step_t step) {
    if (!plugin) {
        return;
    }
    auto it_unique = m_plugins_by_step.find(step);
    if (it_unique != m_plugins_by_step.end()) {
        // replace
        it_unique->second = {plugin};
    } else {
        // create new
        std::vector<Plugin *> &plugins = m_plugins_by_step[step];
        // check not already inside, if so remove it.
        plugins.erase(std::remove(plugins.begin(), plugins.end(), plugin), plugins.end());
        // search best place
        // search from end until a dep is found
        // we have to put it between plugins[i-1] and plugins[i]
        size_t i = plugins.size();
        const std::vector<std::string> &deps = plugin->get_dependencies();
        for (; i > 0; i--) {
            const std::string candidate_id = plugins[i - 1]->get_id();
            for (const std::string &dep : deps) {
                if (candidate_id == dep) {
                    goto found_dep;
                }
            }
        }
    found_dep:
        // now move forward until the  priority is higher than our plugin's
        for (; i < plugins.size(); i++) {
            if (plugins[i]->get_priority() > plugin->get_priority()) {
                break;
            }
        }
        plugins.insert(plugins.begin() + i, plugin);
    }
}

// Delegate one synchronous print through the configured step pipeline.
void Orchestrator::slice(Print &print) {
    Steps::StepPipeline::run_slice(*this, print);
}

// Run the export-side steps up to STEP_GCODE, unless the reference of the previous pass can be reused. The reference is
// reusable when STEP_GCODE is done (so its reading, when one was requested, succeeded), the source it published is at
// the requested path, and that file still exists. The paths are compared as strings: the GUI always passes the same
// one, and a different spelling only costs one more pass of STEP_GCODE. A filesystem error counts as "not usable",
// like in export_print(). Only a reference that is not usable makes STEP_GCODE run again; reusing it leaves the
// reference file, the Print statistics and the published reader untouched, and runs no plugin (writer,
// post-processing scripts, modifiers). The reader ID always comes from the Print, which is the only place that keeps
// it between passes. When the reference is reused, `result` keeps the content of the last reading and only its
// reader_plugin_id is assigned again. A pass that runs reads the file into `result` when one is given; if that read
// fails, `result` is reset, STEP_GCODE is not marked as done and the exception propagates. The final statuses are
// published when the step ran and when the reference was reused. Cancellation and plugin failures throw.
std::string Orchestrator::export_gcode(Print &print,
                                       const std::string &path_template,
                                       GCodeProcessorResult *result)
{
    // The following call may die if the output_filename_format template substitution fails.
    const std::string path = print.output_filepath(path_template);
    // A pass that has nothing to run would not notice a cancellation requested before it.
    print.throw_if_canceled();
    boost::system::error_code filesystem_error;
    const bool reusable = print.is_step_done(STEP_GCODE) && print.gcode_reader_source_path() == path &&
        boost::filesystem::is_regular_file(boost::filesystem::path(path), filesystem_error) && !filesystem_error;
    if (!reusable) {
        // Replay through the worker path: the UI cancellation callback would wait for this very thread.
        print.request_replay_from_worker(Steps::Checkpoint::Plan);
        Steps::StepPipeline::run_gcode(*this, print, path, result);
    }
    const std::string reader_plugin_id = print.gcode_reader_plugin_id();

    if (result != nullptr) {
        result->reader_plugin_id = reader_plugin_id;
        if (print.conflict_result())
            result->conflict_result = *print.conflict_result();
    }

    print.set_status(100, "", PrintBase::SlicingStatus::DEFAULT | PrintBase::SlicingStatus::SECONDARY_STATE);
    print.set_status(100, L("Gcode done"), PrintBase::SlicingStatus::FlagBits::GCODE_ENDED);
    // The bar shows 100 % now, even when no plan published it (a reused reference): an export continues from it.
    print.pipeline_progress().set_shown_percent(100);
    return path;
}

// Build the selected format and delegate the borrowed complete name to the shared suffix matcher, adding only the built-in text aliases; return acceptance without I/O or state changes, propagating allocation failures.
bool Orchestrator::GCodeExporterSelection::accepts_extension(const std::string &destination) const
{
    slic3r_api::GCodeFileFormat format;
    format.extension = extension;
    if (plugin_id == k_default_gcode_exporter_id && extension == slic3r_api::GCodeGeneration::Exporter::k_default_gcode_exporter_extension)
        format.aliases.assign(slic3r_api::GCodeGeneration::Exporter::k_default_gcode_exporter_aliases.begin(),
                              slic3r_api::GCodeGeneration::Exporter::k_default_gcode_exporter_aliases.end());
    return slic3r_api::gcode_destination_matches_format(destination, format);
}

// Build the path from the system temporary directory so that the exporter extension is the
// real suffix even when the prefix contains dots. Only the name is reserved by randomness; no file is created.
std::string Orchestrator::GCodeExporterSelection::temporary_path(const std::string &prefix) const
{
    return (boost::filesystem::temp_directory_path() /
            boost::filesystem::unique_path(prefix + "%%%%-%%%%-%%%%-%%%%" + extension)).string();
}

// Check the borrowed complete destination name and throw a suffix diagnostic on refusal; no files or selection state are changed and allocation errors propagate.
static void require_exporter_extension(const Orchestrator::GCodeExporterSelection &selection,
                                       const std::string &destination)
{
    if (!selection.accepts_extension(destination))
        throw RuntimeError("The G-code exporter '" + selection.plugin_id +
                            "' does not support the destination extension '" + boost::filesystem::path(destination).extension().string() + "'.");
}

// Resolve the exporter, strictly, then run QUERY, which executes on the calling thread with the borrowed Print in the
// payload only, without cancellation or cleanup registration on that Print. A non-empty `explicit_id` names the exporter
// directly (a caller-side choice such as a GUI session choice): it must be a registered, active provider of the exporter
// group, and the configuration setting is neither read for the exporter nor modified. An empty `explicit_id` uses the
// borrowed configuration: a missing key means the built-in exporter, and an unknown, inactive or differently resolved ID
// throws with its own message. The firmware is always resolved from the configuration.
// Return owned ID, extension and action text with removable-media suitability; absent optional fields retain empty text and suitability. No file is created, and invalid selection or incompatible answers throw.
Orchestrator::GCodeExporterSelection Orchestrator::select_gcode_exporter(const Print &print, const DynamicPrintConfig &config,
                                                                         const std::string &explicit_id)
{
    const ConfigOption *selector = config.option(k_gcode_exporter_option_key);
    const std::string plugin_id = !explicit_id.empty() ? explicit_id :
        selector == nullptr ? std::string(k_default_gcode_exporter_id) : selector->serialize();
    Plugin *plugin = this->get_plugin(plugin_id);
    if (plugin == nullptr || plugin->get_step() != STEP_EXPORT ||
        plugin->get_exclusive_group() != k_gcode_exporter_option_key)
        throw RuntimeError("The configured G-code exporter '" + plugin_id + "' is not registered.");
    if (!this->is_plugin_active(plugin))
        throw RuntimeError("The configured G-code exporter '" + plugin_id + "' is inactive.");
    // The same strict resolution is used by orchestrator_select_plugin() and Print::validate(); an explicit choice
    // bypasses the setting, so it has no setting to agree with.
    if (explicit_id.empty() &&
        Steps::selected_active_plugin_from_group(*this, STEP_EXPORT, k_gcode_exporter_option_key, &config) != plugin)
        throw RuntimeError("The configured G-code exporter '" + plugin_id + "' cannot be selected.");

    Plugin *firmware = Steps::selected_active_plugin_from_group(
        *this, GCODE_FIRMWARE, "gcode_firmware_plugin", &config);
    if (firmware == nullptr)
        throw RuntimeError("No active G-code firmware provider is selected.");

    const raw_gcode_export_interface &table = *plugin->gcode_export_interface();
    GCodeExportQueryCapture capture;
    const raw_gcode_export_query query{reinterpret_cast<const print_handle *>(&print), ApiHost::to_config_handle(&config),
        firmware->get_id().c_str(), &capture, &capture_gcode_export_query};
    ExportAttempt attempt(*this, *plugin, nullptr);
    plugin->note_pipeline_run();
    const raw_gcode_export_status status = invoke_export_operation(attempt, table.query, table.header.ctx, query);
    if (capture.callback_exception)
        std::rethrow_exception(capture.callback_exception);
    check_export_provider(attempt, status, "G-code exporter QUERY failed.");
    if (capture.result_count != 1)
        throw RuntimeError("G-code exporter QUERY did not return a result.");
    if (capture.status == RAW_GCODE_EXPORT_QUERY_INCOMPATIBLE)
        throw RuntimeError(capture.message);
    if (capture.status != RAW_GCODE_EXPORT_QUERY_COMPATIBLE)
        throw RuntimeError("G-code exporter QUERY returned an unknown status.");

    GCodeExporterSelection selection;
    selection.plugin_id = plugin_id;
    selection.extension = std::move(capture.extension);
    selection.action_label = std::move(capture.action_label);
    selection.supports_removable_media = capture.supports_removable_media;
    return selection;
}

// Run the exporter chosen by `selection` on a borrowed reference. The exporter reads its destination from `config`
// (setting output_path) and publishes its output itself; this function only prepares what it needs from the host: own the
// filtered metadata, sliced widths and, when the Print has available statistics, their formatted lines and numeric values
// (the plan facts of the numeric part, layer count and highest Z, need no statistics; they are zero without a plan), give it the
// thumbnail renderer, and run it synchronously. Collect form definitions and
// copy answers into config before lending the publication record. QUERY is not run again. What the
// exporter reports about its output is recorded in the Print (Print::export_result()) when it reports it, so a failure or
// a cancellation after that still leaves the result to the caller. Failures and cancellation throw; the reference is never
// reread or changed.
void Orchestrator::export_print(Print &print,
                                DynamicPrintConfig &config,
                                const std::string &reference_path,
                                const GCodeExporterSelection &selection,
                                ThumbnailsGeneratorCallback thumbnail_cb,
                                ExportInputsCallback inputs_cb)
{
    // A previous export's result must not be taken for this one's, whether this export fails early or the exporter reports nothing.
    print.set_export_result(Print::ExportResult());

    if (reference_path.empty())
        throw RuntimeError("G-code export requires a non-empty reference path.");
    boost::system::error_code filesystem_error;
    if (!boost::filesystem::is_regular_file(boost::filesystem::path(reference_path), filesystem_error) || filesystem_error)
        throw RuntimeError("G-code reference file is missing or is not a regular file: '" + reference_path + "'.");

    Plugin *plugin = this->get_plugin(selection.plugin_id);
    if (plugin == nullptr || !this->is_plugin_active(plugin) || plugin->get_step() != STEP_EXPORT)
        throw RuntimeError("The configured G-code exporter became unavailable before export.");

    // These vectors own the strings that the payload borrows until the plugin run returns.
    std::vector<std::pair<std::string, std::string>> configuration_entries;
    encode_gcode_export_configuration(config, configuration_entries);
    const std::vector<std::pair<std::string, std::string>> extrusion_width_entries =
        encode_gcode_export_extrusion_widths(print);
    const GCodeExportStatistics statistics = encode_gcode_export_statistics(print, config);
    const std::vector<std::pair<std::string, std::string>> &statistics_entries = statistics.entries;
    // The numeric per-tool values are a local array, frozen before metadata takes its address.
    std::vector<raw_gcode_export_filament_usage> filament_usages;
    filament_usages.reserve(statistics.filaments.size());
    for (const GCodeExportFilamentUsage &usage : statistics.filaments)
        filament_usages.push_back({uint32_t(usage.tool), usage.length_mm, usage.volume_mm3, usage.weight_g});

    // The entry vectors own these strings; do not modify them after taking their c_str() pointers.
    std::vector<raw_gcode_export_entry> configuration_views;
    configuration_views.reserve(configuration_entries.size());
    std::vector<raw_gcode_export_entry> extrusion_width_views;
    extrusion_width_views.reserve(extrusion_width_entries.size());
    std::vector<raw_gcode_export_entry> statistics_views;
    statistics_views.reserve(statistics_entries.size());
    for (const std::pair<std::string, std::string> &entry : configuration_entries) {
        configuration_views.push_back({entry.first.c_str(), entry.second.c_str()});
    }
    for (const std::pair<std::string, std::string> &entry : extrusion_width_entries) {
        extrusion_width_views.push_back({entry.first.c_str(), entry.second.c_str()});
    }
    for (const std::pair<std::string, std::string> &entry : statistics_entries) {
        statistics_views.push_back({entry.first.c_str(), entry.second.c_str()});
    }
    raw_gcode_export_metadata metadata = {};
    metadata.struct_size = uint32_t(sizeof(metadata));
    metadata.configuration.items = configuration_views.empty() ? nullptr : configuration_views.data();
    metadata.configuration.count = configuration_views.size();
    metadata.extrusion_widths.items = extrusion_width_views.empty() ? nullptr : extrusion_width_views.data();
    metadata.extrusion_widths.count = extrusion_width_views.size();
    metadata.statistics.items = statistics_views.empty() ? nullptr : statistics_views.data();
    metadata.statistics.count = statistics_views.size();
    metadata.estimated_time_seconds = statistics.estimated_time_seconds;
    metadata.first_layer_time_seconds = statistics.first_layer_time_seconds;
    metadata.layer_count = uint32_t(statistics.layer_count);
    metadata.max_print_z = statistics.max_print_z;
    metadata.filaments.items = filament_usages.empty() ? nullptr : filament_usages.data();
    metadata.filaments.count = filament_usages.size();
    metadata.total_length_mm = statistics.total_length_mm;
    metadata.total_volume_mm3 = statistics.total_volume_mm3;
    metadata.total_weight_g = statistics.total_weight_g;

    const raw_gcode_export_interface &table = *plugin->gcode_export_interface();
    ExportAttempt attempt(*this, *plugin, &print);
    ExportInputsReceiver inputs_receiver(*this, attempt, config, *plugin, std::move(inputs_cb));
    // Check user cancellation before a form error, and a form error before a provider status.
    const auto check = [&](raw_gcode_export_status status) {
        if (print.canceled())
            throw ExportCanceledException(true);
        if (inputs_receiver.canceled())
            throw ExportCanceledException(false);
        if (inputs_receiver.failed())
            throw RuntimeError(inputs_receiver.error().empty() ? "The export input form failed." : inputs_receiver.error());
        check_export_provider(attempt, status, "G-code exporter failed.");
    };
    check(RAW_GCODE_EXPORT_OK);
    plugin->note_pipeline_run();
    if (table.describe_inputs != nullptr) {
        const raw_gcode_export_inputs inputs{ApiHost::to_config_handle(&config), &inputs_receiver,
            &ExportInputsReceiver::emit_callback};
        check(invoke_export_operation(attempt, table.describe_inputs, table.header.ctx, inputs));
        inputs_receiver.ask();
        check(RAW_GCODE_EXPORT_OK);
    }

    ExportResultReceiver result_receiver(print);
    // The renderer lives until the plugin returns. It asks the GUI for each image in turn, without
    // holding any Print state lock, and returns SKIPPED when no callback exists.
    const GCodeThumbnailRenderer thumbnail_renderer(print, std::move(thumbnail_cb));
    ExportThumbnailLoan loan{*this, print, thumbnail_renderer.c_renderer(), attempt.execution};
    const raw_gcode_export_request request{reinterpret_cast<const print_handle *>(&print), ApiHost::to_config_handle(&config), reference_path.c_str(),
        &metadata, loan.renderer, &loan, &ExportThumbnailLoan::encode,
        &result_receiver, &ExportResultReceiver::report_callback};
    check(RAW_GCODE_EXPORT_OK);
    check(invoke_export_operation(attempt, table.export_gcode, table.header.ctx, request));
}

// Run STEP_EXPORT alone for the deposited request. The result of the exporter is kept in Print::export_result(). The
// pipeline throws when no request is queued or when the reference is not ready, and no earlier step is replayed.
void Orchestrator::export_requested(Print &print)
{
    Steps::StepPipeline::run_export(*this, print);
}

// Select the exporter (its QUERY gives the extension that names the destination, as in the GUI; the export runner selects it
// again) and refuse an incompatible typed suffix before any work, then generate a private reference
// beside the requested destination (STEP_GCODE rereads it into the print statistics), export it to the
// statistics-finalized path, and always remove the reference. Return the local file that the exporter reported; an exporter that
// wrote none fails the command, which prints that file. The post-processing scripts have already run in STEP_GCODE, on the
// reference. Failures throw. This form talks to the standard input and output.
std::string Orchestrator::export_gcode_cli(Print &print, const std::string &requested_output_path)
{
    return this->export_gcode_cli(print, requested_output_path, boost::nowide::cin, boost::nowide::cout);
}

// Query the borrowed Print, prepare a private reference and request inputs through the supplied streams; return the reported local path or propagate export/I/O failures, cleaning the reference.
std::string Orchestrator::export_gcode_cli(Print &print,
                                         const std::string &requested_output_path,
                                         std::istream &in,
                                         std::ostream &out)
{
    const DynamicPrintConfig &config = print.full_print_config();
    const GCodeExporterSelection selection = this->select_gcode_exporter(print, config);
    const std::string requested_path = print.output_filepath(
        requested_output_path, std::string(), selection.extension);
    const boost::filesystem::path requested_file(requested_path);
    require_exporter_extension(selection, requested_file.string());
    const boost::filesystem::path reference_directory = requested_file.parent_path().empty() ?
        boost::filesystem::current_path() : requested_file.parent_path();
    const boost::filesystem::path reference = reference_directory /
        boost::filesystem::unique_path(".slic3r-cli-reference-%%%%-%%%%-%%%%.gcode");
    try {
        // The local viewer result is discarded: asking for it makes STEP_GCODE reread the reference and fill the statistics.
        GCodeProcessorResult statistics_result;
        this->export_gcode(print, reference.string(), &statistics_result);
        const std::string finalized_path = print.print_statistics().finalize_output_path(requested_path);
        // No renderer on the command line: the exporter's thumbnail requests are skipped.
        Print::ExportRequest request = print.make_export_request(ThumbnailsGeneratorCallback());
        request.set_output_path(finalized_path);
        // An exporter that needs more than the destination asks the user on the standard streams.
        request.inputs = make_stream_export_inputs(in, out);
        print.request_export(std::move(request));
        this->export_requested(print);
        const std::string exported_path = print.export_result().local_path;
        if (exported_path.empty())
            throw RuntimeError("The G-code exporter '" + selection.plugin_id + "' did not write a local file.");
        boost::system::error_code cleanup_error;
        boost::filesystem::remove(reference, cleanup_error);
        if (cleanup_error)
            throw RuntimeError("Could not remove private G-code reference '" +
                               reference.string() + "': " + cleanup_error.message());
        return exported_path;
    } catch (...) {
        boost::system::error_code cleanup_error;
        boost::filesystem::remove(reference, cleanup_error);
        throw;
    }
}
// Initialize active plugins and then validate their read-side configuration contracts.
void Orchestrator::initialize_plugins() {
    for (const std::unique_ptr<Plugin> &plugin_ptr : m_registered_plugins) {
        if (this->is_plugin_active(plugin_ptr.get())) {
            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            // Plugin initialization is allowed to register dynamic options,
            // GUI fragments and GUI rules. Keep the current plugin in the
            // orchestrator so those registration paths can attach diagnostics
            // to the responsible plugin and, for option definitions, disable
            // only that plugin if validation fails.
            m_initializing_plugin = plugin_ptr.get();
            m_initializing_plugin_failed = false;
            m_initializing_plugin_failure.clear();
            const int32_t result = plugin_ptr->initialize(reinterpret_cast<storage_handle *>(&m_plugin_storage[plugin_ptr.get()]));
            if (result != PLUGIN_ERROR_OK && !m_initializing_plugin_failed) {
                const std::string message = error_message(result);
                record_plugin_initialization_failure(message.c_str());
            }
            if (m_initializing_plugin_failed) {
                m_failed_plugin_ids.insert(plugin_ptr->get_id());
                m_active_plugins.erase(plugin_ptr.get());
                BOOST_LOG_TRIVIAL(error) << "Disabled plugin '" << plugin_ptr->get_id()
                                         << "' after initialization failure: "
                                         << m_initializing_plugin_failure;
            } else {
                BOOST_LOG_TRIVIAL(debug) << "Initialized plugin '" << plugin_ptr->get_id() << "' in "
                                         << elapsed_ms(start).count() << " ms.";
            }
            m_initializing_plugin = nullptr;
            m_initializing_plugin_failed = false;
            m_initializing_plugin_failure.clear();
        }
    }

    // The exporter selector is a host feature: it stays on the printer page, after the firmware selector, even when
    // the built-in exporter is inactive. Registering it twice is harmless because identical content is ignored.
    this->add_ui_fragment("printer_fff.ui",
                          k_gcode_exporter_option_key,
                          "page:General:printer\n"
                          "group:Firmware\n"
                          "\tsetting:insert$aftersetting$gcode_firmware_plugin:gcode_exporter_plugin\n",
                          1);

    for (const std::unique_ptr<Plugin> &plugin_ptr : m_registered_plugins) {
        if (!this->is_plugin_active(plugin_ptr.get()))
            continue;

        // Validate read-side config contracts after every active plugin had a
        // chance to publish its option definitions. This allows a plugin to
        // depend on settings created by another active plugin without owning or
        // re-declaring those settings itself.
        for (const Plugin::UsedConfigKey &used_key : plugin_ptr->get_used_config_keys()) {
            std::string failure;
            if (!validate_used_config_key_definition(*plugin_ptr, used_key, failure)) {
                m_failed_plugin_ids.insert(plugin_ptr->get_id());
                m_active_plugins.erase(plugin_ptr.get());
                const std::string message = failure + " Plugin will be disabled.";
                BOOST_LOG_TRIVIAL(error) << "Plugin '" << plugin_ptr->get_id() << "': " << message;
                // This validation runs after plugin initialization, so plugin
                // code cannot report the failure itself. Queue the diagnostic
                // here to make the automatic deactivation visible in the GUI.
                this->add_plugin_message(PluginMessageLevel::Error,
                                         plugin_ptr.get(),
                                         plugin_ptr->get_step(),
                                         message.c_str());
                break;
            }
        }
    }
    // Keep failed providers in the unchanged user-selected set while refreshing
    // source diagnostics; executable membership never seeds contract maxima.
    resolve_active_plugin_contracts();
}

// Start with empty plugin-owned storage.
PluginStorage::PluginStorage() = default;
// Every Entry in the registry destroys its object, so destroying the map releases all allocations.
PluginStorage::~PluginStorage() = default;

// Move the whole registry out under the lock and let the local map destroy the objects after unlocking;
// call only when no callback or handle reader can still use them.
void PluginStorage::clear() {
    std::unordered_map<void *, Entry> released;
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        released.swap(m_entries);
        m_first_extrusion = nullptr;
        m_last_extrusion = nullptr;
    }
}

// Read the registry under the lock; null or untracked exported handles return false without inspecting the object.
bool PluginStorage::contains(void *ptr) const {
    const std::lock_guard<std::mutex> lock(m_mutex);
    return ptr != nullptr && m_entries.find(ptr) != m_entries.end();
}

// Read the tracked allocation count under the lock; the count may change as soon as another callback allocates or frees.
size_t PluginStorage::size() const {
    const std::lock_guard<std::mutex> lock(m_mutex);
    return m_entries.size();
}

// Copy extrusion pointers in insertion order while holding the registry lock; callers must keep these objects alive during inspection, and vector allocation can throw.
std::vector<const ExtrusionEntity *> PluginStorage::stored_extrusions() const
{
    const std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<const ExtrusionEntity *> result;
    for (const Entry *entry = m_first_extrusion; entry != nullptr; entry = entry->next_extrusion)
        result.push_back(static_cast<const ExtrusionEntity *>(entry->object));
    return result;
}

bool PluginStorage::owns_extrusion_roots(const std::set<const ExtrusionEntity *> &roots) const
{
    const std::lock_guard<std::mutex> lock(m_mutex);
    for (const ExtrusionEntity *root : roots) {
        const auto entry = m_entries.find(const_cast<ExtrusionEntity *>(root));
        if (entry == m_entries.end() || !entry->second.is_extrusion || entry->second.object != root)
            return false;
    }
    return true;
}

// Append to the tail of the extrusion chain so iteration follows insertion order.
// Preconditions: m_mutex is held and the entry is not in the chain (a freshly stored extrusion).
void PluginStorage::link_extrusion(Entry &entry)
{
    entry.is_extrusion = true;
    entry.prev_extrusion = m_last_extrusion;
    entry.next_extrusion = nullptr;
    if (m_last_extrusion != nullptr)
        m_last_extrusion->next_extrusion = &entry;
    else
        m_first_extrusion = &entry;
    m_last_extrusion = &entry;
}

// Splice the entry out of the doubly linked extrusion chain, fixing the chain ends when needed.
// Preconditions: m_mutex is held and the entry is a linked extrusion entry (is_extrusion is true).
void PluginStorage::unlink_extrusion(Entry &entry)
{
    if (entry.prev_extrusion != nullptr)
        entry.prev_extrusion->next_extrusion = entry.next_extrusion;
    else
        m_first_extrusion = entry.next_extrusion;
    if (entry.next_extrusion != nullptr)
        entry.next_extrusion->prev_extrusion = entry.prev_extrusion;
    else
        m_last_extrusion = entry.prev_extrusion;
    entry.prev_extrusion = nullptr;
    entry.next_extrusion = nullptr;
    entry.is_extrusion = false;
}

// Look the handle up, detach its entry (and chain link) under the lock, then destroy the object once the
// lock is released so a destructor never runs under it. The entry is invisible to contains(), size() and
// stored_extrusions() from the unlock on; a reader still using the object while another callback frees it
// is not protected (forbidden by the run-context contract).
// Null, unknown or already freed handles are programming errors: assert in Debug, return false otherwise.
bool PluginStorage::free(void *ptr) {
    std::unordered_map<void *, Entry>::node_type node;
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        const std::unordered_map<void *, Entry>::iterator found = ptr == nullptr ? m_entries.end() : m_entries.find(ptr);
        if (found == m_entries.end()) {
            assert(false);
            return false;
        }
        if (found->second.is_extrusion)
            unlink_extrusion(found->second);
        node = m_entries.extract(found);
    }
    // `node` dies here, outside the lock: its Entry destroys the object.
    return true;
}

} // namespace Slic3r
