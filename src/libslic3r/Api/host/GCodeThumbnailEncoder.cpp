///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include <optional>
#include <utility>

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeThumbnailViews.hpp"

/*
The host selects a thumbnail provider using the caller's configuration.
Capability queries read its immutable table. Encoding polls the parent export's
cancellation callback and borrows the Print's run when present. A provider
error affects only that operation.

    GCodeThumbnailEncoder constructor -> select provider without opening it
    supports_images -> inspect the table without calling the provider
    encode / encode_image -> encode_one
        -> bind a fresh call and open the provider session
        -> copy results out through the encoder view
        -> destroy the session and check its final status before returning the copy
*/

namespace slic3r_api {

namespace {
using ThumbnailBinding = Slic3r::ServiceBinding<raw_gcode_thumbnail_interface, &Slic3r::Plugin::gcode_thumbnail_interface>;

// Bind one operation. Borrow Print, renderer and the caller's run. Destroy
// published state before releasing the binding; return only copied results.
template<class Operation>
auto encode_one(orchestrator_handle *host_handle, const orchestrator_plugin_handle *provider_handle,
                const print_handle *print, const raw_gcode_thumbnail_renderer *renderer,
                const plugin_run_context *parent, Operation operation)
{
    auto &host = *reinterpret_cast<Slic3r::Orchestrator *>(host_handle);
    auto &provider = *reinterpret_cast<Slic3r::Plugin *>(const_cast<orchestrator_plugin_handle *>(provider_handle));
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

} // namespace

GCodeThumbnailEncoder::GCodeThumbnailEncoder(const OrchestratorView &orchestrator,
    const Print &print, const Config &config, const raw_gcode_thumbnail_renderer *renderer,
    const std::string &provider_id, const plugin_run_context *parent)
    : m_host(orchestrator.handle()), m_provider(nullptr), m_print(print.valid() ? print.handle() : nullptr),
      m_renderer(renderer), m_parent(parent)
{
    const PluginView plugin = provider_id.empty() ?
        orchestrator.select_plugin(config.handle(), GCODE_THUMBNAIL, "thumbnail_encoder_plugin") :
        orchestrator.find_plugin(provider_id);
    if (!plugin.valid() && provider_id.empty() && config.has("thumbnails_format")) {
        const std::string requested = config.get("thumbnails_format").serialize();
        if (!requested.empty())
            throw std::invalid_argument("GCODE_THUMBNAIL provider '" + requested + "' is not active");
    }
    if (!plugin.valid() || plugin.step() != GCODE_THUMBNAIL)
        throw std::invalid_argument(provider_id.empty() ? "No active G-code thumbnail encoder." :
                                    "Unknown GCODE_THUMBNAIL provider: " + provider_id);
    m_provider = plugin.handle();
}

bool GCodeThumbnailEncoder::supports_images() const
{
    const auto &provider = *reinterpret_cast<const Slic3r::Plugin *>(m_provider);
    return provider.gcode_thumbnail_interface()->operations.encode_image != nullptr;
}

GCodeThumbnailEncodedBlock GCodeThumbnailEncoder::encode(const raw_gcode_thumbnail_render_request &request) const
{
    validate_gcode_thumbnail_render_request(request);
    return encode_one(m_host, m_provider, m_print, m_renderer, m_parent,
        [&](const GCodeThumbnailEncoderView &view) { return view.encode(request); });
}

GCodeThumbnailEncodedImageBlock GCodeThumbnailEncoder::encode_image(const raw_gcode_thumbnail_render_request &request) const
{
    validate_gcode_thumbnail_render_request(request);
    if (!supports_images())
        throw std::runtime_error("The G-code thumbnail encoder does not support raw images.");
    return encode_one(m_host, m_provider, m_print, m_renderer, m_parent,
        [&](const GCodeThumbnailEncoderView &view) { return view.encode_image(request); });
}

} // namespace slic3r_api
