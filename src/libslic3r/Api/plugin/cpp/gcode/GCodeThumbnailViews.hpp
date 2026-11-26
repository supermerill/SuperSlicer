///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_GCodeThumbnailViews_hpp_
#define slic3r_GCodeThumbnailViews_hpp_

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "libslic3r/Api/plugin/c/slic3r_gcode_thumbnail.h"
#include "../OrchestratorViews.hpp"
#include "../DataTreeViews.hpp"
#include "../PluginBase.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_thumbnail.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_gcode_export.h"

/*
The renderer view asks the host for pixels; an encoder session consumes those
pixels and returns the selected format's bytes. The provider adapter implements
the C callbacks for a C++ encoder, while the consumer view invokes an acquired
session. These are separate roles even when they participate in the same export.

Select an encoder, check its advertised capabilities, then send a request.
Each request owns its provider session and returns copied bytes. The
renderer stays borrowed and its pixels stay host-owned.

G-code thumbnail C++ adapters
=============================

The renderer view borrows host-owned RGBA8 pixels for one synchronous call.
The encoder adapter owns one provider session per operation. It retains the
bytes and diagnostic long enough for the caller to copy them before destroy.
*/

namespace slic3r_api {

/* Reject malformed requests before either a host renderer or provider sees
   them. Custom vectors are intentionally ignored for predefined cameras, so
   callers may leave those fields zero-initialized. */
inline void validate_gcode_thumbnail_render_request(
    const raw_gcode_thumbnail_render_request &request)
{
    const bool modes_valid =
        int(request.camera) >= int(RAW_GCODE_THUMBNAIL_CAMERA_ISOMETRIC) &&
        request.camera <= RAW_GCODE_THUMBNAIL_CAMERA_CUSTOM &&
        int(request.projection) >= int(RAW_GCODE_THUMBNAIL_PROJECTION_ORTHOGRAPHIC) &&
        request.projection <= RAW_GCODE_THUMBNAIL_PROJECTION_PERSPECTIVE &&
        int(request.framing) >= int(RAW_GCODE_THUMBNAIL_FRAMING_AUTO) &&
        request.framing <= RAW_GCODE_THUMBNAIL_FRAMING_CUSTOM &&
        int(request.color_mode) >= int(RAW_GCODE_THUMBNAIL_COLOR_UNIFORM) &&
        request.color_mode <= RAW_GCODE_THUMBNAIL_COLOR_BY_FILAMENT &&
        int(request.background) >= int(RAW_GCODE_THUMBNAIL_BACKGROUND_TRANSPARENT) &&
        request.background <= RAW_GCODE_THUMBNAIL_BACKGROUND_SOLID;
    const bool flags_valid = request.show_bed <= 1 && request.printable_only <= 1 &&
                             request.parts_only <= 1 && request.with_format_tag <= 1;
    const bool reserved_valid = std::all_of(
        std::begin(request.reserved), std::end(request.reserved),
        [](uint32_t value) { return value == 0; });
    if (request.struct_size < sizeof(raw_gcode_thumbnail_render_request) ||
        request.width == 0 || request.height == 0 || request.width > 2048 ||
        request.height > 2048 || !modes_valid || !flags_valid || !reserved_valid)
        throw std::invalid_argument("The G-code thumbnail render request is invalid.");

}

class GCodeThumbnailImageView
{
public:
    GCodeThumbnailImageView() = default;
    explicit GCodeThumbnailImageView(const raw_gcode_thumbnail_image &image) : m_image(image) {}

    const uint8_t *pixels() const { return m_image.pixels; }
    uint64_t pixels_size() const { return m_image.pixels_size; }
    uint32_t width() const { return m_image.width; }
    uint32_t height() const { return m_image.height; }
    uint32_t stride_bytes() const { return m_image.stride_bytes; }
    raw_gcode_thumbnail_origin origin() const { return m_image.origin; }

private:
    raw_gcode_thumbnail_image m_image = {};
};

struct GCodeThumbnailRenderResult
{
    raw_gcode_thumbnail_status status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
    GCodeThumbnailImageView image;
};

class GCodeThumbnailRendererView
{
public:
    explicit GCodeThumbnailRendererView(const raw_gcode_thumbnail_renderer *renderer = nullptr) :
        m_renderer(renderer)
    {}

    bool valid() const { return m_renderer != nullptr; }
    // Return the borrowed C renderer (null when unavailable) for services that take the C pointer.
    const raw_gcode_thumbnail_renderer *handle() const { return m_renderer; }

    GCodeThumbnailRenderResult render(const raw_gcode_thumbnail_render_request &request) const
    {
        validate_gcode_thumbnail_render_request(request);
        if (m_renderer == nullptr)
            return {RAW_GCODE_THUMBNAIL_STATUS_SKIPPED, {}};
        if (m_renderer->struct_size < sizeof(raw_gcode_thumbnail_renderer) ||
            m_renderer->render == nullptr)
            throw std::invalid_argument("The G-code thumbnail renderer is incomplete.");

        raw_gcode_thumbnail_render_result result = {};
        result.struct_size = sizeof(result);
        result.image.struct_size = sizeof(result.image);
        m_renderer->render(m_renderer->context, &request, &result);
        if (result.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED)
            return {result.status, {}};
        if (result.status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS)
            throw std::runtime_error(result.error_message != nullptr ? result.error_message :
                                     "The host could not render the G-code thumbnail.");
        validate_image(result.image, request);
        return {result.status, GCodeThumbnailImageView(result.image)};
    }

private:
    static void validate_image(const raw_gcode_thumbnail_image &image,
                               const raw_gcode_thumbnail_render_request &request)
    {
        const uint64_t minimum_stride = uint64_t(image.width) * 4u;
        const uint64_t required_size = image.height == 0 ? 0 :
            uint64_t(image.stride_bytes) * (image.height - 1u) + minimum_stride;
        if (image.struct_size < sizeof(raw_gcode_thumbnail_image) || image.pixels == nullptr ||
            image.width != request.width || image.height != request.height ||
            image.pixel_format != RAW_GCODE_THUMBNAIL_PIXEL_FORMAT_RGBA8 ||
            image.origin > RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT ||
            image.stride_bytes < minimum_stride || required_size > image.pixels_size)
            throw std::runtime_error("The host returned an invalid RGBA8 thumbnail image.");
    }

    const raw_gcode_thumbnail_renderer *m_renderer = nullptr;
};

// One compressed image: the bytes of a file in `format`, with the size of the image they hold.
struct GCodeThumbnailEncodedImage
{
    raw_gcode_thumbnail_encoded_format format = RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET;
    uint32_t width = 0;
    uint32_t height = 0;
    std::vector<uint8_t> bytes;
};

class GCodeThumbnailEncoderSession
{
public:
    virtual ~GCodeThumbnailEncoderSession() = default;

    /* Return a complete file block. An empty vector means that the host had no
       renderer and this optional image was skipped. */
    virtual std::vector<uint8_t> encode(const raw_gcode_thumbnail_render_request &request) = 0;

    /* Tell whether encode_image() is implemented. The adapter reads it once, when it builds the
       C instance: a session that returns false publishes no encode_image callback. */
    virtual bool supports_image() const noexcept { return false; }

    /* Return the compressed image of the request, upright and without framing. Empty bytes mean that the host had
       no renderer and this optional image was skipped. Only called when supports_image() is true. */
    virtual GCodeThumbnailEncodedImage encode_image(const raw_gcode_thumbnail_render_request &request)
    {
        (void)request;
        throw std::logic_error("This G-code thumbnail encoder cannot produce a raw image.");
    }
};

namespace detail {

struct GCodeThumbnailEncoderHolder
{
    std::unique_ptr<GCodeThumbnailEncoderSession> session;
    std::vector<uint8_t> bytes;
    // The last compressed image; its bytes back the pointer returned by encode_image until the next call.
    GCodeThumbnailEncodedImage image;
    std::string error;
};

// Destroy the session and its result buffers without freeing the call's storage.
inline void destroy_thumbnail_encoder(const plugin_call_context *, void *opaque) noexcept
{
    delete static_cast<GCodeThumbnailEncoderHolder *>(opaque);
}

// Fill the borrowed text result; the session retains any bytes or diagnostic.
inline void encode_thumbnail(const plugin_call_context *call, void *opaque,
                             const raw_gcode_thumbnail_render_request *request,
                             raw_gcode_thumbnail_encode_result *result) noexcept
{
    if (result == nullptr || result->struct_size < sizeof(raw_gcode_thumbnail_encode_result))
        return;
    result->status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
    result->bytes = nullptr;
    result->bytes_size = 0;
    result->error_message = nullptr;
    if (opaque == nullptr || request == nullptr ||
        request->struct_size < sizeof(raw_gcode_thumbnail_render_request)) {
        result->status = RAW_GCODE_THUMBNAIL_STATUS_INVALID_ARGUMENT;
        return;
    }

    GCodeThumbnailEncoderHolder &holder = *static_cast<GCodeThumbnailEncoderHolder *>(opaque);
    holder.bytes.clear();
    holder.error.clear();
    try {
        if (plugin_call_is_cancelled(call))
            return;
        holder.bytes = holder.session->encode(*request);
        result->bytes = holder.bytes.empty() ? nullptr : holder.bytes.data();
        result->bytes_size = holder.bytes.size();
        result->status = holder.bytes.empty() ? RAW_GCODE_THUMBNAIL_STATUS_SKIPPED :
                                                RAW_GCODE_THUMBNAIL_STATUS_SUCCESS;
    } catch (const std::invalid_argument &error) {
        holder.error = error.what();
        result->status = RAW_GCODE_THUMBNAIL_STATUS_INVALID_ARGUMENT;
    } catch (const std::exception &error) {
        holder.error = error.what();
        result->status = RAW_GCODE_THUMBNAIL_STATUS_ERROR;
    } catch (...) {
        holder.error = "The thumbnail encoder failed with an unknown exception.";
        result->status = RAW_GCODE_THUMBNAIL_STATUS_ERROR;
    }
    if (result->status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS &&
        result->status != RAW_GCODE_THUMBNAIL_STATUS_SKIPPED)
        result->error_message = holder.error.c_str();
}

// C callback of encode_image: same containment of exceptions as encode_thumbnail(). Bytes and diagnostic stay in the holder
// (valid until the next call on the session); a session that returns no byte reports SKIPPED.
inline void encode_thumbnail_image(const plugin_call_context *call, void *opaque,
                                   const raw_gcode_thumbnail_render_request *request,
                                   raw_gcode_thumbnail_encoded_image_result *result) noexcept
{
    if (result == nullptr || result->struct_size < sizeof(raw_gcode_thumbnail_encoded_image_result))
        return;
    result->status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
    result->format = RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET;
    result->width = 0;
    result->height = 0;
    result->bytes = nullptr;
    result->bytes_size = 0;
    result->error_message = nullptr;
    if (opaque == nullptr || request == nullptr ||
        request->struct_size < sizeof(raw_gcode_thumbnail_render_request)) {
        result->status = RAW_GCODE_THUMBNAIL_STATUS_INVALID_ARGUMENT;
        return;
    }

    GCodeThumbnailEncoderHolder &holder = *static_cast<GCodeThumbnailEncoderHolder *>(opaque);
    holder.image = GCodeThumbnailEncodedImage();
    holder.error.clear();
    try {
        if (plugin_call_is_cancelled(call))
            return;
        holder.image = holder.session->encode_image(*request);
        if (holder.image.bytes.empty()) {
            result->status = RAW_GCODE_THUMBNAIL_STATUS_SKIPPED;
        } else {
            result->format = holder.image.format;
            result->width = holder.image.width;
            result->height = holder.image.height;
            result->bytes = holder.image.bytes.data();
            result->bytes_size = holder.image.bytes.size();
            result->status = RAW_GCODE_THUMBNAIL_STATUS_SUCCESS;
        }
    } catch (const std::invalid_argument &error) {
        holder.error = error.what();
        result->status = RAW_GCODE_THUMBNAIL_STATUS_INVALID_ARGUMENT;
    } catch (const std::exception &error) {
        holder.error = error.what();
        result->status = RAW_GCODE_THUMBNAIL_STATUS_ERROR;
    } catch (...) {
        holder.error = "The thumbnail encoder failed with an unknown exception.";
        result->status = RAW_GCODE_THUMBNAIL_STATUS_ERROR;
    }
    if (result->status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS &&
        result->status != RAW_GCODE_THUMBNAIL_STATUS_SKIPPED)
        result->error_message = holder.error.c_str();
}

// The vtable of a session that implements encode_image() and the one of a session that does not (null callback).
inline const raw_gcode_thumbnail_encoder_vtable &thumbnail_encoder_vtable(bool with_image)
{
    static const raw_gcode_thumbnail_encoder_vtable with_image_vtable = {
        sizeof(raw_gcode_thumbnail_encoder_vtable),
        &destroy_thumbnail_encoder,
        &encode_thumbnail,
        &encode_thumbnail_image
    };
    static const raw_gcode_thumbnail_encoder_vtable text_only_vtable = {
        sizeof(raw_gcode_thumbnail_encoder_vtable),
        &destroy_thumbnail_encoder,
        &encode_thumbnail,
        nullptr
    };
    return with_image ? with_image_vtable : text_only_vtable;
}

} // namespace detail

// Transfer a C++ session to an ABI instance and advertise its image support.
inline raw_gcode_thumbnail_encoder_instance make_gcode_thumbnail_encoder_instance(
    std::unique_ptr<GCodeThumbnailEncoderSession> session)
{
    if (!session)
        throw std::invalid_argument("A G-code thumbnail encoder session is required.");
    const bool with_image = session->supports_image();
    detail::GCodeThumbnailEncoderHolder *holder = new detail::GCodeThumbnailEncoderHolder();
    holder->session = std::move(session);
    return {sizeof(raw_gcode_thumbnail_encoder_instance), holder,
            &detail::thumbnail_encoder_vtable(with_image)};
}

// Adapt a C++ provider to the typed table. A provider advertises raw-image
// support at registration; it must create sessions with that capability.
class GCodeThumbnailPluginBase : public PluginBase
{
protected:
    // Borrow the host and publish the codec's fixed capability.
    GCodeThumbnailPluginBase(orchestrator_handle *host, bool with_image)
        : PluginBase(host),
          m_table{{sizeof(raw_gcode_thumbnail_interface), SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MAJOR,
                   SLIC3R_PLUGIN_API_STEP_GCODE_THUMBNAIL_MINOR, this},
                  &create, detail::thumbnail_encoder_vtable(with_image)}
    {}

    // Create a session borrowing the renderer for this operation.
    virtual std::unique_ptr<GCodeThumbnailEncoderSession> make_session(
        const plugin_call_context *call, const print_handle *print,
        const raw_gcode_thumbnail_renderer *renderer) const = 0;

private:
    // Publish the encoder table instead of the legacy callbacks.
    bool legacy_lifecycle_enabled_impl() const noexcept final { return false; }
    // No legacy jobs are dispatched to this service.
    void run_impl(const plugin_run_context *) const final {}
    // Borrow the provider's table when the requested identity matches.
    plugin_get_interface_fn get_interface_impl() const noexcept final
    {
        return [](void *ctx, const char *id) -> const raw_interface_header * {
            return id != nullptr && std::string_view(id) == SLIC3R_GCODE_THUMBNAIL_INTERFACE_ID ?
                &static_cast<GCodeThumbnailPluginBase *>(static_cast<PluginBase *>(ctx))->m_table.header : nullptr;
        };
    }
    // Return owned state or report a provider error without throwing across C.
    static void *create(void *ctx, const plugin_call_context *call, const print_handle *print,
                        const raw_gcode_thumbnail_renderer *renderer) noexcept
    {
        try {
            if (plugin_call_is_cancelled(call))
                return nullptr;
            const GCodeThumbnailPluginBase &provider = *static_cast<GCodeThumbnailPluginBase *>(ctx);
            return make_gcode_thumbnail_encoder_instance(provider.make_session(call, print, renderer)).session;
        } catch (const PluginCancelled &) {
        } catch (const std::exception &error) {
            plugin_call_report_error(call, error.what());
        } catch (...) {
            plugin_call_report_error(call, "Thumbnail provider failed to open a session.");
        }
        return nullptr;
    }
    const raw_gcode_thumbnail_interface m_table;
};

struct GCodeThumbnailEncodedBlock
{
    raw_gcode_thumbnail_status status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
    std::string bytes;
};

// An owned compressed image; bytes is empty when an optional image was skipped.
struct GCodeThumbnailEncodedImageBlock
{
    raw_gcode_thumbnail_status status = RAW_GCODE_THUMBNAIL_STATUS_UNSET;
    raw_gcode_thumbnail_encoded_format format = RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET;
    uint32_t width = 0;
    uint32_t height = 0;
    std::string bytes;
};

class GCodeThumbnailEncoderView
{
public:
    // Borrow one complete ABI instance and its call; reject incomplete instances.
    explicit GCodeThumbnailEncoderView(const raw_gcode_thumbnail_encoder_instance *instance = nullptr,
                                      const plugin_call_context *call = nullptr) : m_instance(instance), m_call(call)
    {
        if (m_instance != nullptr)
            validate();
    }

    bool valid() const { return m_instance != nullptr; }

    // Tell whether the encoder can return compressed images (its vtable carries a non-null encode_image).
    bool supports_images() const
    {
        return m_instance != nullptr && m_instance->vtable->encode_image != nullptr;
    }

    // Ask the encoder for the compressed image of the request. A missing encoder or a skipped image give SKIPPED. An
    // encoder without encode_image throws. A successful answer is checked: known format, non-empty bytes, and the
    // size of the request; anything else throws, whatever the provider.
    GCodeThumbnailEncodedImageBlock encode_image(
        const raw_gcode_thumbnail_render_request &request) const
    {
        validate_gcode_thumbnail_render_request(request);
        if (m_instance == nullptr)
            return {RAW_GCODE_THUMBNAIL_STATUS_SKIPPED, RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET, 0, 0, {}};
        if (!supports_images())
            throw std::runtime_error("The G-code thumbnail encoder does not support raw images.");
        raw_gcode_thumbnail_encoded_image_result result = {};
        result.struct_size = sizeof(result);
        m_instance->vtable->encode_image(m_call, m_instance->session, &request, &result);
        if (result.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED)
            return {result.status, RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_UNSET, 0, 0, {}};
        if (result.status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS)
            throw std::runtime_error(result.error_message != nullptr ? result.error_message :
                                     "The G-code thumbnail encoder failed.");
        if (result.format != RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_PNG &&
            result.format != RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_JPG &&
            result.format != RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI)
            throw std::runtime_error("The G-code thumbnail encoder returned an unknown image format.");
        if (result.bytes == nullptr || result.bytes_size == 0)
            throw std::runtime_error("The G-code thumbnail encoder returned no image bytes.");
        if (result.width != request.width || result.height != request.height)
            throw std::runtime_error("The G-code thumbnail encoder returned an image of unexpected dimensions.");
        return {result.status, result.format, result.width, result.height,
                std::string(reinterpret_cast<const char *>(result.bytes), size_t(result.bytes_size))};
    }

    // Return an owned text block, or throw the provider's error.
    GCodeThumbnailEncodedBlock encode(
        const raw_gcode_thumbnail_render_request &request) const
    {
        validate_gcode_thumbnail_render_request(request);
        if (m_instance == nullptr)
            return {RAW_GCODE_THUMBNAIL_STATUS_SKIPPED, {}};
        raw_gcode_thumbnail_encode_result result = {};
        result.struct_size = sizeof(result);
        m_instance->vtable->encode(m_call, m_instance->session, &request, &result);
        if (result.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED)
            return {result.status, {}};
        if (result.status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS)
            throw std::runtime_error(result.error_message != nullptr ? result.error_message :
                                     "The G-code thumbnail encoder failed.");
        if (result.bytes_size != 0 && result.bytes == nullptr)
            throw std::runtime_error("The G-code thumbnail encoder returned missing bytes.");
        return {result.status,
                result.bytes_size == 0 ? std::string() :
                std::string(reinterpret_cast<const char *>(result.bytes),
                                 size_t(result.bytes_size))};
    }

private:
    void validate() const
    {
        if (m_instance->struct_size < sizeof(raw_gcode_thumbnail_encoder_instance) ||
            m_instance->session == nullptr || m_instance->vtable == nullptr ||
            m_instance->vtable->struct_size < sizeof(raw_gcode_thumbnail_encoder_vtable) ||
            m_instance->vtable->destroy == nullptr || m_instance->vtable->encode == nullptr)
            throw std::invalid_argument("The G-code thumbnail encoder instance is incomplete.");
    }

    const raw_gcode_thumbnail_encoder_instance *m_instance = nullptr;
    const plugin_call_context *m_call = nullptr;
};

// An owned request belongs to its consumer, not to the host writer. An empty
// provider_id selects the exclusive group; an explicit id never falls back.
struct GCodeThumbnailRequest {
    raw_gcode_thumbnail_render_request render = {};
    std::string provider_id;
    raw_gcode_thumbnail_placement placement = RAW_GCODE_THUMBNAIL_BEFORE_START_GCODE;
    bool required = false;
};

// Select a provider using the export's configuration copy or an explicit ID.
// Capability checks do not open a session. Each encode owns a local binding;
// the host, optional parent, Print and renderer must outlive those operations.
class GCodeThumbnailEncoder {
public:
    // Select and borrow a provider, or throw if the requested provider is unavailable.
    GCodeThumbnailEncoder(const OrchestratorView &orchestrator, const Print &print, const Config &config,
        const raw_gcode_thumbnail_renderer *renderer, const std::string &provider_id = {},
        const plugin_run_context *parent = nullptr, const raw_gcode_export_request *export_request = nullptr)
        : m_host(orchestrator.handle()), m_provider(nullptr), m_print(print.valid() ? print.handle() : nullptr),
          m_renderer(renderer), m_parent(parent), m_export_request(export_request)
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

    // Check the admitted table without creating a session or rendering.
    bool supports_images() const
    {
        const int32_t supported = orchestrator_gcode_thumbnail_supports_images(m_host, m_provider);
        if (supported < 0)
            throw std::runtime_error("The G-code thumbnail encoder is unavailable.");
        return supported == 1;
    }
    // Encode and copy a text block, releasing the session even on failure.
    GCodeThumbnailEncodedBlock encode(const raw_gcode_thumbnail_render_request &request) const
    {
        GCodeThumbnailEncodedImageBlock result = encode_result(request, false);
        return {result.status, std::move(result.bytes)};
    }
    // Encode and copy a raw image, releasing the session even on failure.
    GCodeThumbnailEncodedImageBlock encode_image(const raw_gcode_thumbnail_render_request &request) const
    {
        validate_gcode_thumbnail_render_request(request);
        if (!supports_images())
            throw std::runtime_error("The G-code thumbnail encoder does not support raw images.");
        return encode_result(request, true);
    }
private:
    // Copy the borrowed C result without unwinding into the host; throw on stop or failure after return.
    GCodeThumbnailEncodedImageBlock encode_result(const raw_gcode_thumbnail_render_request &request, bool raw_image) const
    {
        validate_gcode_thumbnail_render_request(request);
        struct Result {
            GCodeThumbnailEncodedImageBlock block{};
            std::string message;
            std::exception_ptr copy_error;
        } output;
        const auto emit = [](void *context, const raw_gcode_thumbnail_encoded_image_result *result) noexcept {
                Result &copy = *static_cast<Result *>(context);
                try {
                    copy.block.status = result->status;
                    copy.block.format = result->format;
                    copy.block.width = result->width;
                    copy.block.height = result->height;
                    if (result->bytes_size != 0)
                        copy.block.bytes.assign(reinterpret_cast<const char *>(result->bytes), size_t(result->bytes_size));
                    if (result->error_message != nullptr)
                        copy.message = result->error_message;
                } catch (...) {
                    copy.copy_error = std::current_exception();
                }
            };
        const raw_plugin_execution_status status = m_export_request != nullptr ?
            m_export_request->encode_thumbnail(m_export_request->thumbnail_context, m_provider, &request,
                                                raw_image, &output, emit) :
            orchestrator_encode_gcode_thumbnail(m_host, m_provider, m_print, m_renderer, m_parent, &request,
                                                raw_image, &output, emit);
        if (status == RAW_PLUGIN_EXECUTION_CANCELLED)
            throw PluginCancelled{};
        if (output.copy_error)
            std::rethrow_exception(output.copy_error);
        if (status != RAW_PLUGIN_EXECUTION_SUCCESS)
            throw std::runtime_error(output.message.empty() ? "The G-code thumbnail encoder failed." : output.message);
        return std::move(output.block);
    }

    orchestrator_handle *m_host;
    const orchestrator_plugin_handle *m_provider;
    const print_handle *m_print;
    const raw_gcode_thumbnail_renderer *m_renderer;
    const plugin_run_context *m_parent;
    const raw_gcode_export_request *m_export_request;
};

// Build the standard requests once from config. Provider ids are serialized
// strings, never codec enum indices. BIQU always precedes all file content.
std::vector<GCodeThumbnailRequest> default_gcode_thumbnail_requests(const Config &config);

// Acquire service instances through the public orchestrator and copy output
// into three owned blocks indexed by placement. Failure aborts the caller;
// optional absent renderers skip images, required images fail explicitly.
// Encoders are selected with `config`, the caller's configuration copy.
std::array<std::string, 3> encode_gcode_thumbnails(
    const OrchestratorView &, const Print &, const Config &config,
    const raw_gcode_thumbnail_renderer *, const std::vector<GCodeThumbnailRequest> &requests,
    const raw_gcode_export_request *export_request = nullptr);

// Render requested thumbnails as compressed images and return owned bytes; unsupported providers and required skipped requests throw.
std::vector<GCodeThumbnailEncodedImage> encode_gcode_thumbnail_images(
    const OrchestratorView &, const Print &, const Config &config,
    const raw_gcode_thumbnail_renderer *, const std::vector<GCodeThumbnailRequest> &requests,
    const raw_gcode_export_request *export_request = nullptr);

// Return an empty string for raw-image support, otherwise name the incompatible provider.
std::string gcode_thumbnail_image_incompatibility(const GCodeThumbnailEncoder &, const Config &,
                                                  const std::string &provider_id);

namespace detail {
// Decode an RGB setting, preserving the supplied default when malformed.
inline raw_gcode_thumbnail_color parse_thumbnail_color(const std::string &, raw_gcode_thumbnail_color);
inline raw_gcode_thumbnail_color parse_thumbnail_color(const std::string &text,
                                                 raw_gcode_thumbnail_color fallback)
{
    if (text.size() != 7 || text.front() != '#')
        return fallback;
    raw_gcode_thumbnail_color result = fallback;
    const char *first = text.data() + 1;
    const char *last = text.data() + text.size();
    uint32_t value = 0;
    const std::from_chars_result parsed = std::from_chars(first, last, value, 16);
    if (parsed.ec != std::errc() || parsed.ptr != last)
        return fallback;
    result.red = uint8_t((value >> 16) & 0xffu);
    result.green = uint8_t((value >> 8) & 0xffu);
    result.blue = uint8_t(value & 0xffu);
    result.alpha = 255;
    return result;
}

} // namespace detail
// Build one render request at an explicit pixel size from the borrowed visual settings.
inline raw_gcode_thumbnail_render_request gcode_thumbnail_request_for_size(const Config &config, uint32_t width, uint32_t height)
{
    raw_gcode_thumbnail_render_request request = {};
    request.struct_size = sizeof(request);
    request.width = width;
    request.height = height;
    request.camera = RAW_GCODE_THUMBNAIL_CAMERA_ISOMETRIC;
    request.projection = RAW_GCODE_THUMBNAIL_PROJECTION_ORTHOGRAPHIC;
    request.framing = RAW_GCODE_THUMBNAIL_FRAMING_AUTO;
    request.color_mode = raw_gcode_thumbnail_color_mode(
        config.enum_or_default("thumbnail_color_mode", RAW_GCODE_THUMBNAIL_COLOR_BY_FILAMENT));
    request.background = raw_gcode_thumbnail_background(
        config.enum_or_default("thumbnail_background", RAW_GCODE_THUMBNAIL_BACKGROUND_TRANSPARENT));
    request.show_bed = config.bool_or_default("thumbnails_with_bed", true) ? 1 : 0;
    request.printable_only = 1;
    request.parts_only = config.bool_or_default("thumbnails_with_support", false) ? 0 : 1;
    request.with_format_tag = config.bool_or_default("thumbnails_tag_format", false) ? 1 : 0;
    request.uniform_color = detail::parse_thumbnail_color(
        config.string_or_default("thumbnails_color", "#018aff"), {1, 138, 255, 255});
    request.background_color = detail::parse_thumbnail_color(
        config.string_or_default("thumbnail_background_color", "#ffffff"), {255, 255, 255, 255});
    request.camera_position = {1.0, -1.0, 1.0};
    request.camera_target = {0.0, 0.0, 0.0};
    request.camera_up = {0.0, 0.0, 1.0};
    request.custom_scale = 1.0;
    return request;
}

// Build requests for configured positive integral sizes using the selected text provider and placement.
inline std::vector<GCodeThumbnailRequest> default_gcode_thumbnail_requests(const Config &config)
{
    std::vector<GCodeThumbnailRequest> requests;
    const ConfigOption selected = config.get("thumbnails_format");
    const std::string provider = selected.valid() ? selected.serialize() : "PNG";
    const raw_gcode_thumbnail_placement placement = provider == "BIQU" ? RAW_GCODE_THUMBNAIL_FILE_PREFIX :
        (config.bool_or_default("thumbnails_end_file", false) ? RAW_GCODE_THUMBNAIL_FILE_SUFFIX :
                                                             RAW_GCODE_THUMBNAIL_BEFORE_START_GCODE);

    if (!config.has("thumbnails"))
        return requests;
    const ConfigOption sizes = config.get("thumbnails");
    for (uint32_t idx = 0; idx < sizes.size(); ++idx) {
        const ConfigPoint size = sizes.get_point(idx);
        if (size.x <= 0.0 || size.y <= 0.0)
            continue;
        if (!std::isfinite(size.x) || !std::isfinite(size.y) ||
            std::floor(size.x) != size.x || std::floor(size.y) != size.y ||
            size.x > double(UINT32_MAX) || size.y > double(UINT32_MAX))
            throw std::invalid_argument("Thumbnail dimensions must be finite positive integers.");

        const raw_gcode_thumbnail_render_request request = gcode_thumbnail_request_for_size(config, uint32_t(size.x), uint32_t(size.y));
        requests.push_back({request, {}, placement, false});
    }
    return requests;
}


inline std::array<std::string, 3> encode_gcode_thumbnails(const OrchestratorView &orchestrator,
    const Print &print, const Config &config, const raw_gcode_thumbnail_renderer *renderer,
    const std::vector<GCodeThumbnailRequest> &requests, const raw_gcode_export_request *export_request)
{
    std::array<std::string, 3> blocks;
    for (const GCodeThumbnailRequest &request : requests) {
        validate_gcode_thumbnail_render_request(request.render);
        if (int(request.placement) < 0 || int(request.placement) > 2)
            throw std::invalid_argument("Invalid thumbnail placement.");
        const GCodeThumbnailEncoder encoder(orchestrator, print, config, renderer, request.provider_id, nullptr, export_request);
        const GCodeThumbnailEncodedBlock block = encoder.encode(request.render);
        if (block.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED) {
            if (request.required) throw std::runtime_error("A required thumbnail has no renderer.");
        } else if (!block.bytes.empty()) {
            blocks[size_t(request.placement)].append(block.bytes.data(), block.bytes.size());
        }
    }
    return blocks;
}

// Inspect the table without rendering or opening a session.
inline std::string gcode_thumbnail_image_incompatibility(
    const GCodeThumbnailEncoder &encoder, const Config &config, const std::string &provider_id)
{
    if (encoder.supports_images())
        return {};
    const std::string provider = provider_id.empty() ?
        (config.has("thumbnails_format") ? config.get("thumbnails_format").serialize() : "PNG") : provider_id;
    return "Thumbnail provider '" + provider + "' does not support raw images.";
}

// Validate and acquire each requested provider before rendering any image, then copy successful borrowed bytes into owned results; unsupported providers and required skipped requests throw.
inline std::vector<GCodeThumbnailEncodedImage> encode_gcode_thumbnail_images(
    const OrchestratorView &orchestrator, const Print &print, const Config &config,
    const raw_gcode_thumbnail_renderer *renderer,
    const std::vector<GCodeThumbnailRequest> &requests, const raw_gcode_export_request *export_request)
{
    std::vector<GCodeThumbnailEncodedImage> images;
    if (requests.empty())
        return images;

    std::vector<GCodeThumbnailEncoder> encoders;
    encoders.reserve(requests.size());
    for (const GCodeThumbnailRequest &request : requests) {
        validate_gcode_thumbnail_render_request(request.render);
        encoders.emplace_back(orchestrator, print, config, renderer, request.provider_id, nullptr, export_request);
        const std::string incompatibility = gcode_thumbnail_image_incompatibility(encoders.back(), config, request.provider_id);
        if (!incompatibility.empty())
            throw std::runtime_error(incompatibility);
    }

    for (size_t index = 0; index < requests.size(); ++index) {
        const GCodeThumbnailRequest &request = requests[index];
        const GCodeThumbnailEncodedImageBlock block = encoders[index].encode_image(request.render);
        if (block.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED) {
            if (request.required)
                throw std::runtime_error("A required raw G-code thumbnail was skipped.");
            continue;
        }

        GCodeThumbnailEncodedImage image;
        image.format = block.format;
        image.width = block.width;
        image.height = block.height;
        image.bytes.assign(reinterpret_cast<const uint8_t *>(block.bytes.data()),
                           reinterpret_cast<const uint8_t *>(block.bytes.data()) + block.bytes.size());
        images.push_back(std::move(image));
    }
    return images;
}

} // namespace slic3r_api
#endif
