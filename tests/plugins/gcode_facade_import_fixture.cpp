/*
Build a separate plugin-side translation unit with only the public SDK
headers. The exported probe keeps all thumbnail and Reader facade calls
reachable for the import-table check; the test does not run this function.

    gcode_facade_import_probe()
        |-- GCodeThumbnailEncoder -> select, query, encode with a borrowed typed parent
        `-- GCodeReaderService::read -> read an in-memory source
*/
#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeReaderService.hpp"
#include "libslic3r/Api/plugin/cpp/gcode/GCodeThumbnailViews.hpp"

// Borrow test handles and a live optional typed parent to instantiate both
// facades. Contain exceptions instead of unwinding across C.
extern "C" SLIC3R_PLUGIN_API int32_t gcode_facade_import_probe(orchestrator_handle *,
    const print_handle *, const config_handle *, const raw_gcode_reader_state *,
    const raw_gcode_thumbnail_render_request *, const plugin_call_context *);

int32_t gcode_facade_import_probe(orchestrator_handle *host, const print_handle *print,
    const config_handle *config, const raw_gcode_reader_state *initial,
    const raw_gcode_thumbnail_render_request *request, const plugin_call_context *parent)
{
    try {
        const slic3r_api::GCodeThumbnailEncoder thumbnail(slic3r_api::OrchestratorView{host},
            slic3r_api::Print{print}, slic3r_api::Config{config}, nullptr, {}, parent);
        const auto text = thumbnail.encode(*request);
        if (thumbnail.supports_images())
            (void)thumbnail.encode_image(*request);
        const slic3r_api::GCodeReaderService reader(host, print);
        (void)reader.read({}, *initial, std::string_view("G1 X1\n"));
        return text.status;
    } catch (...) {
        return -1;
    }
}
