///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <optional>
#include <utility>

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeThumbnailViews.hpp"

/*
The host validates a thumbnail provider selected by a plugin. Capability
queries read its immutable table. Encoding polls the parent export's
cancellation callback and borrows the Print's run when present. A provider
error affects only that operation.

    orchestrator_gcode_thumbnail_supports_images -> inspect the table without opening a session
    orchestrator_encode_gcode_thumbnail -> encode_one
        -> bind a fresh call and open the provider session
        -> copy results out through the encoder view
        -> destroy the session and check its final status before returning the copy
*/

using namespace slic3r_api;

// Inspect one admitted provider without running code or taking ownership.
extern "C" int32_t orchestrator_gcode_thumbnail_supports_images(orchestrator_handle *,
    const orchestrator_plugin_handle *);
// Publish the copied result after session destruction; borrow callback data
// until return and convert cancellation and exceptions to status codes.
extern "C" raw_plugin_execution_status orchestrator_encode_gcode_thumbnail(orchestrator_handle *,
    const orchestrator_plugin_handle *, const print_handle *, const raw_gcode_thumbnail_renderer *,
    const plugin_run_context *, const raw_gcode_thumbnail_render_request *, int32_t, void *,
    orchestrator_emit_gcode_thumbnail_fn);

namespace {
using ThumbnailBinding = Slic3r::ServiceBinding<raw_gcode_thumbnail_interface, &Slic3r::Plugin::gcode_thumbnail_interface>;

// Validate the borrowed provider before accessing its table; do not open it.
raw_plugin_execution_status validate_provider(const Slic3r::Orchestrator *host, const Slic3r::Plugin *provider);

// Borrow the host and selected provider. Return image or text data owned by the
// caller after destroying the session, or throw if the operation stops or fails.
template<class Operation>
auto encode_one(Slic3r::Orchestrator &host, Slic3r::Plugin &provider,
                const print_handle *print, const raw_gcode_thumbnail_renderer *renderer,
                const plugin_run_context *parent, Operation operation);

template<class Operation>
auto encode_one(Slic3r::Orchestrator &host, Slic3r::Plugin &provider,
                const print_handle *print, const raw_gcode_thumbnail_renderer *renderer,
                const plugin_run_context *parent, Operation operation)
{
    auto *native_print = reinterpret_cast<Slic3r::Print *>(const_cast<print_handle *>(print));
    Slic3r::Orchestrator::RunContext *run = native_print != nullptr ? host.find_run_context(native_print) : nullptr;
    std::optional<Slic3r::Orchestrator::RunContext> standalone;
    if (run == nullptr)
        run = &standalone.emplace();
    ThumbnailBinding binding(host, provider, native_print, *run, Slic3r::ServiceFailurePolicy::Local, nullptr, parent);
    const Slic3r::PluginExecution &execution = binding.execution();
    const raw_gcode_thumbnail_interface &table = binding.table();
    const plugin_call_context *call = execution.handle();
    void *state = nullptr;
    struct Session {
        const raw_gcode_thumbnail_encoder_vtable &operations;
        const plugin_call_context *call;
        void *&state;
        // Release state with the original call, even if that call has stopped.
        void close() noexcept
        {
            if (void *owned = std::exchange(state, nullptr)) {
                try {
                    operations.destroy(call, owned);
                } catch (...) {
                    plugin_call_report_error(call, "Thumbnail provider threw while destroying its session.");
                }
            }
        }
        // Clean up on unwinding if the normal path did not close the session.
        ~Session() { close(); }
    } session{table.operations, call, state};

    try {
        if (execution.stopped_externally())
            throw PluginCancelled{};
        state = table.create(table.header.ctx, call, print, renderer);
        if (execution.stopped_externally())
            throw PluginCancelled{};
        if (state == nullptr || execution.failed())
            throw std::runtime_error("Could not create an encoder session.");
        const raw_gcode_thumbnail_encoder_instance instance{sizeof(instance), state, &table.operations};
        auto result = operation(GCodeThumbnailEncoderView(&instance, call));
        session.close();
        if (execution.stopped_externally())
            throw PluginCancelled{};
        if (execution.failed())
            throw std::runtime_error("The encoder reported an error.");
        return result;
    } catch (const PluginCancelled &) {
        throw;
    } catch (const std::exception &error) {
        if (execution.stopped_externally())
            throw PluginCancelled{};
        if (!execution.failed())
            execution.report_error(error.what());
        throw std::runtime_error("Thumbnail provider '" + provider.get_id() + "' failed: " + error.what());
    } catch (...) {
        if (execution.stopped_externally())
            throw PluginCancelled{};
        if (!execution.failed())
            execution.report_error("Unknown thumbnail provider exception.");
        throw std::runtime_error("Thumbnail provider '" + provider.get_id() + "' failed.");
    }
}

raw_plugin_execution_status validate_provider(const Slic3r::Orchestrator *host, const Slic3r::Plugin *provider)
{
    if (host == nullptr || !host->owns_plugin(provider) || provider->get_step() != GCODE_THUMBNAIL)
        return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
    return host->is_plugin_active(provider) ? RAW_PLUGIN_EXECUTION_SUCCESS : RAW_PLUGIN_EXECUTION_INACTIVE;
}

} // namespace

int32_t orchestrator_gcode_thumbnail_supports_images(orchestrator_handle *host, const orchestrator_plugin_handle *plugin)
{
    try {
        const auto *provider = reinterpret_cast<const Slic3r::Plugin *>(plugin);
        const raw_plugin_execution_status status = validate_provider(reinterpret_cast<Slic3r::Orchestrator *>(host), provider);
        if (status != RAW_PLUGIN_EXECUTION_SUCCESS)
            return status;
        return provider->gcode_thumbnail_interface()->operations.encode_image != nullptr ? 1 : 0;
    } catch (...) {
        return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
    }
}

raw_plugin_execution_status orchestrator_encode_gcode_thumbnail(
    orchestrator_handle *host, const orchestrator_plugin_handle *plugin, const print_handle *print,
    const raw_gcode_thumbnail_renderer *renderer, const plugin_run_context *parent,
    const raw_gcode_thumbnail_render_request *request, int32_t raw_image,
    void *context, orchestrator_emit_gcode_thumbnail_fn emit)
{
    if (request == nullptr || emit == nullptr || (raw_image != 0 && raw_image != 1))
        return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
    try {
        validate_gcode_thumbnail_render_request(*request);
    } catch (const std::invalid_argument &) {
        return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
    } catch (...) {
        return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
    }
    try {
        auto *orchestrator = reinterpret_cast<Slic3r::Orchestrator *>(host);
        auto *provider = reinterpret_cast<Slic3r::Plugin *>(const_cast<orchestrator_plugin_handle *>(plugin));
        const raw_plugin_execution_status status = validate_provider(orchestrator, provider);
        if (status != RAW_PLUGIN_EXECUTION_SUCCESS)
            return status;
        if (raw_image && provider->gcode_thumbnail_interface()->operations.encode_image == nullptr)
            return RAW_PLUGIN_EXECUTION_INVALID_ARGUMENT;
        const GCodeThumbnailEncodedImageBlock block = encode_one(*orchestrator, *provider, print, renderer, parent,
            [&](const GCodeThumbnailEncoderView &view) -> GCodeThumbnailEncodedImageBlock {
                if (raw_image)
                    return view.encode_image(*request);
                GCodeThumbnailEncodedBlock text = view.encode(*request);
                return {text.status, RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET, 0, 0, std::move(text.bytes)};
            });
        const raw_gcode_thumbnail_encoded_image_result result{sizeof(result), block.status, block.format,
            block.width, block.height, block.bytes.empty() ? nullptr : reinterpret_cast<const uint8_t *>(block.bytes.data()),
            block.bytes.size(), nullptr};
        try {
            emit(context, &result);
        } catch (...) {
            // The result must not be published a second time if the caller throws.
            return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
        }
        return RAW_PLUGIN_EXECUTION_SUCCESS;
    } catch (const PluginCancelled &) {
        return RAW_PLUGIN_EXECUTION_CANCELLED;
    } catch (const std::exception &error) {
        const raw_gcode_thumbnail_encoded_image_result result{sizeof(result), RAW_GCODE_THUMBNAIL_STATUS_ERROR,
            RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET, 0, 0, nullptr, 0, error.what()};
        try {
            emit(context, &result);
        } catch (...) {
            // Callers must not unwind across the ABI.
        }
    } catch (...) {
    }
    return RAW_PLUGIN_EXECUTION_PLUGIN_ERROR;
}
