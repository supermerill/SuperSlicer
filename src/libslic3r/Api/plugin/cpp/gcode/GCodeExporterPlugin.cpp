///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "GCodeExporterPlugin.hpp"

#include <cstring>
#include <stdexcept>

#include "libslic3r/Api/plugin/cpp/ConfigViews.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"

/*
Adapt the host's synchronous export table to C++ providers. Each adapter
borrows the call and its inputs and converts cancellation or exceptions to
C statuses. The host copies response text and form definitions before return.

    query -> query_impl -> emit_result [copy the compatibility answer]
    describe -> input_definitions -> emit_definitions [copy the form fields]
    publish -> export_impl -> report_result [copy the published outcome]
*/

namespace slic3r_api {
namespace {
// Execute one synchronous operation on a borrowed call. Stop on cancellation
// and report other exceptions through the same call before returning failure.
template<class Callback>
raw_gcode_export_status invoke_export_callback(const plugin_call_context *context, Callback callback) noexcept
{
    PluginCall call(context);
    try {
        call.throw_if_cancelled();
        callback(call);
        call.throw_if_cancelled();
        return RAW_GCODE_EXPORT_OK;
    } catch (const PluginCancelled &) {
        return RAW_GCODE_EXPORT_CANCELLED;
    } catch (const std::exception &error) {
        call.error(error.what());
    } catch (...) {
        call.error("Unknown G-code exporter exception.");
    }
    return RAW_GCODE_EXPORT_ERROR;
}
}

// Copy the request's destination from the borrowed configuration, or return empty if unset.
std::string gcode_export_output_path(const Config &config)
{
    return config.has("output_path") ? config.get("output_path").get_string() : std::string();
}

// Lend null-terminated copies to the host for immediate copying; throw if it refuses the report.
void GCodeExportResultReporter::report(std::string_view local_path_utf8, std::string_view label) const
{
    const std::string local_path(local_path_utf8);
    const std::string owned_label(label);
    if (!m_context.report_result(m_context.result_context, local_path.c_str(), owned_label.c_str()))
        throw std::runtime_error("The host refused the export result: an export reports one result.");
}

// Leave the output definitions unchanged for providers that require no form.
void GCodeExporterPluginBase::input_definitions(const Config &, std::vector<raw_config_option_def> &) const {}

// Borrow this registered provider's table only for the exact non-null identifier.
const raw_interface_header *GCodeExporterPluginBase::get_export_table(void *ctx, const char *id) noexcept
{
    return id != nullptr && std::strcmp(id, SLIC3R_GCODE_EXPORT_INTERFACE_ID) == 0
        ? &static_cast<GCodeExporterPluginBase *>(static_cast<PluginBase *>(ctx))->m_table.header : nullptr;
}

// Send the provider's owned query strings to the borrowed emitter and contain provider failures.
raw_gcode_export_status GCodeExporterPluginBase::query(void *ctx, const plugin_call_context *context,
                                                      const raw_gcode_export_query *request) noexcept
{
    return invoke_export_callback(context, [&](PluginCall call) {
        if (request == nullptr || request->print == nullptr || request->config == nullptr ||
            request->firmware_plugin_id == nullptr || request->emit_result == nullptr)
            throw std::invalid_argument("G-code exporter QUERY received invalid operation fields.");
        const auto &provider = *static_cast<const GCodeExporterPluginBase *>(ctx);
        const GCodeExportQuery answer = provider.query_impl(call, Print(request->print), Config(request->config),
                                                           request->firmware_plugin_id);
        const bool compatible = answer.status == RAW_GCODE_EXPORT_QUERY_COMPATIBLE;
        const raw_gcode_export_query_result result{
            sizeof(result), answer.status, answer.extension.empty() ? nullptr : answer.extension.c_str(),
            answer.message.empty() ? nullptr : answer.message.c_str(),
            compatible && !answer.action_label.empty() ? answer.action_label.c_str() : nullptr,
            compatible && answer.supports_removable_media ? 1 : 0};
        request->emit_result(request->result_context, &result);
    });
}

// Collect definitions against the borrowed setup configuration and lend them during emission only.
raw_gcode_export_status GCodeExporterPluginBase::describe(void *ctx, const plugin_call_context *context,
                                                         const raw_gcode_export_inputs *request) noexcept
{
    return invoke_export_callback(context, [&](PluginCall) {
        if (request == nullptr || request->config == nullptr || request->emit_definitions == nullptr)
            throw std::invalid_argument("G-code exporter inputs received invalid operation fields.");
        const auto &provider = *static_cast<const GCodeExporterPluginBase *>(ctx);
        std::vector<raw_config_option_def> definitions;
        provider.input_definitions(Config(request->config), definitions);
        if (!definitions.empty() && !request->emit_definitions(request->definitions_context, definitions.data(), definitions.size()))
            throw std::runtime_error("The host refused the export input definitions.");
    });
}

// Lend the publication request to the provider and contain cancellation and I/O exceptions.
raw_gcode_export_status GCodeExporterPluginBase::publish(void *ctx, const plugin_call_context *context,
                                                        const raw_gcode_export_request *request) noexcept
{
    return invoke_export_callback(context, [&](PluginCall call) {
        if (request == nullptr || request->print == nullptr || request->config == nullptr ||
            request->reference_path == nullptr || request->reference_path[0] == '\0' ||
            request->metadata == nullptr || request->thumbnail_renderer == nullptr ||
            request->encode_thumbnail == nullptr || request->report_result == nullptr)
            throw std::invalid_argument("G-code exporter EXPORT received invalid operation fields.");
        static_cast<const GCodeExporterPluginBase *>(ctx)->export_impl(call, *request);
    });
}

} // namespace slic3r_api
