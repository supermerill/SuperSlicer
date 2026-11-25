///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

/*
Native-thread lifetime probe for a Python thumbnail encoder
===========================================================

The probe invokes encode from a native worker, waits until ctypes has
detached that worker's temporary Python thread state, and keeps the worker
alive while the caller copies the borrowed output or diagnostic. This directly
checks the lifetime of the encoded bytes and diagnostic.
*/

#include "src/libslic3r/Api/plugin/c/slic3r_gcode_thumbnail.h"

#include <algorithm>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>

// The Python v2 fixture supplies these records instead of the live encoder
// table. Only its mock callbacks are invoked here.
using thumbnail_v2_encode_fn = void (*)(void *, const raw_gcode_thumbnail_render_request *,
                                        raw_gcode_thumbnail_encode_result *);
struct ThumbnailV2Table {
    uint32_t struct_size;
    void (*destroy)(void *);
    thumbnail_v2_encode_fn encode;
};
struct ThumbnailV2Instance {
    uint32_t struct_size;
    void *session;
    const ThumbnailV2Table *vtable;
};

#if defined(_WIN32)
#define SLIC3R_TEST_EXPORT __declspec(dllexport)
#else
#define SLIC3R_TEST_EXPORT __attribute__((visibility("default")))
#endif

namespace {

// Retain a binary result whose payload may contain NUL bytes.
struct NativeThumbnailProbe {
    std::mutex mutex;
    std::condition_variable condition;
    raw_gcode_thumbnail_encode_result result{};
    bool callback_finished{false};
    bool release_worker{false};
    std::thread worker;
};

// Copy one borrowed byte range without reading beyond its declared size.
uint32_t copy_bytes(const char *source,
                    size_t source_size,
                    char *output,
                    uint32_t capacity);

} // namespace

extern "C" {

// Invoke one Python thumbnail encoder from a native thread and retain its
// borrowed result after ctypes detaches the temporary Python thread state.
SLIC3R_TEST_EXPORT void *python_gcode_thumbnail_native_probe_create(
    const ThumbnailV2Instance *instance,
    const raw_gcode_thumbnail_render_request *request);
SLIC3R_TEST_EXPORT int32_t python_gcode_thumbnail_native_probe_status(void *probe);
SLIC3R_TEST_EXPORT uint32_t python_gcode_thumbnail_native_probe_copy_bytes(
    void *probe, char *output, uint32_t capacity);
SLIC3R_TEST_EXPORT uint32_t python_gcode_thumbnail_native_probe_copy_error(
    void *probe, char *output, uint32_t capacity);
SLIC3R_TEST_EXPORT void python_gcode_thumbnail_native_probe_destroy(void *probe);

SLIC3R_TEST_EXPORT void *python_gcode_thumbnail_native_probe_create(
    const ThumbnailV2Instance *instance,
    const raw_gcode_thumbnail_render_request *request)
{
    if (instance == nullptr || instance->session == nullptr || instance->vtable == nullptr ||
        instance->vtable->encode == nullptr || request == nullptr)
        return nullptr;

    std::unique_ptr<NativeThumbnailProbe> probe = std::make_unique<NativeThumbnailProbe>();
    NativeThumbnailProbe *raw_probe = probe.get();
    void *session = instance->session;
    const thumbnail_v2_encode_fn encode = instance->vtable->encode;
    const raw_gcode_thumbnail_render_request request_copy = *request;
    raw_probe->worker = std::thread([raw_probe, session, encode, request_copy]() {
        raw_probe->result.struct_size = sizeof(raw_gcode_thumbnail_encode_result);
        encode(session, &request_copy, &raw_probe->result);

        std::unique_lock<std::mutex> lock(raw_probe->mutex);
        raw_probe->callback_finished = true;
        raw_probe->condition.notify_all();
        raw_probe->condition.wait(lock, [raw_probe]() { return raw_probe->release_worker; });
    });

    std::unique_lock<std::mutex> lock(raw_probe->mutex);
    raw_probe->condition.wait(lock, [raw_probe]() { return raw_probe->callback_finished; });
    return probe.release();
}

SLIC3R_TEST_EXPORT int32_t python_gcode_thumbnail_native_probe_status(void *probe)
{
    if (probe == nullptr)
        return RAW_GCODE_THUMBNAIL_STATUS_INVALID_ARGUMENT;
    return static_cast<int32_t>(static_cast<NativeThumbnailProbe *>(probe)->result.status);
}

SLIC3R_TEST_EXPORT uint32_t python_gcode_thumbnail_native_probe_copy_bytes(
    void *probe, char *output, uint32_t capacity)
{
    if (probe == nullptr)
        return 0;
    const raw_gcode_thumbnail_encode_result &result =
        static_cast<NativeThumbnailProbe *>(probe)->result;
    return copy_bytes(reinterpret_cast<const char *>(result.bytes),
                      static_cast<size_t>(result.bytes_size), output, capacity);
}

SLIC3R_TEST_EXPORT uint32_t python_gcode_thumbnail_native_probe_copy_error(
    void *probe, char *output, uint32_t capacity)
{
    if (probe == nullptr)
        return 0;
    const char *message = static_cast<NativeThumbnailProbe *>(probe)->result.error_message;
    return copy_bytes(message, message != nullptr ? std::strlen(message) : 0, output, capacity);
}

SLIC3R_TEST_EXPORT void python_gcode_thumbnail_native_probe_destroy(void *probe)
{
    std::unique_ptr<NativeThumbnailProbe> owned(static_cast<NativeThumbnailProbe *>(probe));
    if (owned == nullptr)
        return;
    {
        std::lock_guard<std::mutex> lock(owned->mutex);
        owned->release_worker = true;
    }
    owned->condition.notify_all();
    owned->worker.join();
}

} // extern "C"

namespace {

uint32_t copy_bytes(const char *source,
                    size_t source_size,
                    char *output,
                    uint32_t capacity)
{
    if (source == nullptr)
        return 0;
    if (output != nullptr && capacity > 0) {
        const size_t copied = std::min(source_size, static_cast<size_t>(capacity - 1));
        std::memcpy(output, source, copied);
        output[copied] = '\0';
    }
    return static_cast<uint32_t>(source_size);
}

} // namespace
