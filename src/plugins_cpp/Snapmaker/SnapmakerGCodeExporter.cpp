///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "SnapmakerGCodeExporter.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <locale>
#include <random>
#include <sstream>
#include <stdexcept>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <linux/fs.h>
#include <sys/syscall.h>
#include <unistd.h>
#elif defined(__APPLE__)
#include <stdio.h>
#endif

#include "libslic3r/Api/plugin/cpp/gcode/GCodeExportMetadataViews.hpp"

/*
Provide the host with a writer that turns its reference (generated G-code
commands) into a Snapmaker U1 file. A query checks compatibility before the
caller commits to an export; it can inspect PNG support without rendering.
Input definitions expose the escaped default path through a thread-local
string. The host copies it on the same thread before describe returns. Export borrows the configuration,
metadata and renderer for its call and owns the resulting encoded images.
The writer streams the reference unchanged except for a missing final newline.
Object labels are already present in those commands; the writer does not
enumerate or rename objects.
After closing the sibling file (a work file in the destination directory),
the writer verifies its byte count and CRC-32 register (the checksum before
the final XOR). The destination directory must be under the user's control. The destination
name is replaced in one rename; a name that appears after the check is not
overwritten if no destination existed at the check. On systems without an
exclusive rename, a hard link can publish to an unoccupied name. Failure to
remove the staging name afterwards warns but does not hide the result.
The host copies the published path during reporting. The default identity,
snapmaker_orca, writes Snapmaker Orca, which the SuperSlicer G-code settings
loader does not recognize. Choose superslicer to re-import those settings.

    SnapmakerGCodeExporter::query_impl()
        thumbnail_requests(): validate configured sizes without rendering.
        gcode_thumbnail_image_incompatibility(): inspect advertised PNG capability.
    SnapmakerGCodeExporter::export_impl()
        destination_path(): reject invalid destinations before requesting pixels.
        thumbnail_requests() -> encode_gcode_thumbnail_images(): collect optional PNGs.
        sibling_path(): choose an unused name in the destination directory.
        write_export(): assemble text and copy the reference through a checksum.
            base64(): make PNG bytes safe to include in G-code comments.
            configuration_block() -> color_slots(): synchronize colors by tool index.
            read_blocks(): stream the reference.
            FileDigest::add(): count and checksum every output byte.
        read_blocks() -> FileDigest::add(): verify the closed file.
        replace_destination(): publish the verified file or leave the destination untouched.
        GCodeExportResultReporter::report(): give the host the final path.
*/

namespace slic3r_api::SnapmakerPlugin {
#ifndef SNAPMAKER_PLUGIN_DLL
namespace detail {
// Let a synchronous test observe intermediate files before a cancellation check.
thread_local void (*before_cancellation_check)(void *) = nullptr;
// Borrow the test's data until its synchronous export returns.
thread_local void *cancellation_check_context = nullptr;
}
#endif
namespace {

namespace fs = std::filesystem;

// Configuration keys read by this exporter and their ABI types.
const raw_used_config_key k_used_keys[] = {
    {"filament_density", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"filament_diameter", RAW_CO_VECTOR_FLOAT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"notes", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnail_background", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnail_background_color", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnail_color_mode", RAW_CO_ENUM, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnails", RAW_CO_VECTOR_POINT, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnails_color", RAW_CO_STRING, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnails_with_bed", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE},
    {"thumbnails_with_support", RAW_CO_BOOL, RAW_CONTAINER_TYPE_NONE, RAW_PRESET_TYPE_NONE}
};

// Track the fingerprint used to compare written bytes with bytes read back.
struct FileDigest
{
    // Number of bytes included in the fingerprint.
    uint64_t size = 0;
    // Raw reflected IEEE CRC-32 register; no final XOR is applied.
    uint32_t crc = UINT32_MAX;

    // Count bytes and update the reflected IEEE CRC-32 register without a final XOR.
    // Verification compares the raw registers from the write and read passes.
    void add(std::string_view bytes);
};

struct PendingFile
{
    // Name to remove on destruction, or empty once publication releases it.
    fs::path path;

    // Attempt to remove the unpublished sibling without masking the original failure.
    ~PendingFile();
};

// Copy the supported sizes and visual settings into PNG requests; reject malformed positive sizes.
std::vector<GCodeThumbnailRequest> thumbnail_requests(const Config &config);
// Resolve the UTF-8 destination and reject missing parents, directories and aliases
// of the reference.
fs::path destination_path(const Config &config, const fs::path &reference);
// Choose an unused sibling name for the work file without changing the destination.
fs::path sibling_path(const fs::path &destination);
// Write the envelope and reference to the borrowed binary stream, returning its checksum
// and byte count. Throw on non-PNG images, non-finite filament values, I/O failure
// or cancellation.
FileDigest write_export(std::ostream &out, PluginCall call, const Config &config,
                        const fs::path &reference, const GCodeExportMetadataView &metadata,
                        std::string_view producer, std::string_view application,
                        const std::vector<GCodeThumbnailEncodedImage> &images);
// Stream borrowed file data to a synchronous callback and return whether it needs a
// final LF; throw on cancellation or if the file cannot be opened or read.
template<class Consume>
bool read_blocks(const fs::path &path, PluginCall call, Consume consume);
// Convert borrowed PNG bytes to padded Base64 text without line breaks.
// Check cancellation periodically and propagate PluginCancelled.
std::string base64(const std::vector<uint8_t> &bytes, PluginCall call);
// Write the "; <application>_config = begin/end" block using the host's application name.
// Merge extruder and filament colors by tool and use the result for all three color settings
// present in the block, adding filament_multi_colors when needed.
std::string configuration_block(const GCodeExportMetadataListView &settings, std::string_view application);
// Split borrowed semicolon-separated color slots, treating the serialized single empty
// string as empty.
std::vector<std::string_view> color_slots(std::string_view colors);
// Publish the verified file without moving the existing name first, and clear pending.path.
// Throw on cancellation, a directory destination, or failure to publish.
void replace_destination(PendingFile &pending, const fs::path &destination, PluginCall call);
// Check the borrowed execution's stop flag between units of work and throw on cancellation.
void check_cancellation(PluginCall call);

}

void register_snapmaker_gcode_exporter_plugin(orchestrator_handle *orchestrator)
{
    static SnapmakerGCodeExporter plugin(orchestrator);
    orchestrator_register_plugin(orchestrator, plugin.c_instance());
}

int32_t SnapmakerGCodeExporter::used_config_keys(raw_used_config_key *keys) const noexcept
{
    if (keys != nullptr)
        std::copy(std::begin(k_used_keys), std::end(k_used_keys), keys);
    return int32_t(std::size(k_used_keys));
}

void SnapmakerGCodeExporter::input_definitions(const Config &config, std::vector<raw_config_option_def> &definitions) const
{
    if (!gcode_export_output_path(config).empty())
        return;

    // default_serialized_value borrows this string; the host copies it on the calling thread
    // before describe returns.
    thread_local std::string serialized;
    serialized.clear();
    for (char c : config.string_or_default("output_path_suggestion", "")) {
        switch (c) {
        case '\\': serialized += "\\\\"; break;
        case '\n': serialized += "\\n"; break;
        case '\r': serialized += "\\r"; break;
        default: serialized += c; break;
        }
    }
    raw_config_option_def def = raw_config_option_def_init();
    def.opt_key = "output_path";
    def.type = RAW_CO_STRING;
    def.container_type = RAW_CONTAINER_TYPE_PLATER;
    def.option_preset_type = RAW_PRESET_TYPE_FFF_PRINTER;
    def.printer_technology = RAW_PT_FFF;
    def.category = RAW_OPTION_CATEGORY_OUTPUT;
    def.gui_type = RAW_GUI_TYPE_SAVE_PATH;
    def.label = "Output path";
    def.tooltip = "Where the Snapmaker G-code file is written.";
    def.sidetext = "Snapmaker G-code (*.gcode)|*.gcode";
    def.default_serialized_value = serialized.c_str();
    definitions.push_back(def);
}

GCodeExportQuery SnapmakerGCodeExporter::query_impl(PluginCall, const Print &print, const Config &config,
                                                   std::string_view firmware) const
{
    GCodeExportQuery query;
    query.status = RAW_GCODE_EXPORT_QUERY_INCOMPATIBLE;
    if (firmware != "snapmaker") {
        query.message = "Snapmaker G-code requires the snapmaker firmware.";
        return query;
    }
    try {
        // Check the optional encoder only when the file needs images; a query must not open it.
        if (!thumbnail_requests(config).empty()) {
            const OrchestratorView orchestrator(m_orchestrator);
            const PluginView provider = orchestrator.find_plugin("PNG");
            if (!provider.valid() || provider.step() != GCODE_THUMBNAIL)
                query.message = "The PNG thumbnail encoder is unavailable.";
            else {
                const GCodeThumbnailEncoder encoder(orchestrator, print, config, nullptr, "PNG");
                query.message = gcode_thumbnail_image_incompatibility(encoder, config, "PNG");
            }
        }
    } catch (const std::invalid_argument &error) {
        query.message = error.what();
    } catch (const std::runtime_error &error) {
        query.message = error.what();
    }
    if (!query.message.empty())
        return query;
    query.status = RAW_GCODE_EXPORT_QUERY_COMPATIBLE;
    query.extension = ".gcode";
    query.action_label = "Export Snapmaker G-code";
    return query;
}

void SnapmakerGCodeExporter::export_impl(PluginCall call, const raw_gcode_export_request &request) const
{
    check_cancellation(call);
    const Print print(request.print);
    const Config config(request.config);
    const fs::path source = fs::u8path(request.reference_path);
    const fs::path destination = destination_path(config, source);
    const GCodeExportMetadataView metadata_view(request.metadata);
    raw_slic3r_version_info version = {};
    version.struct_size = sizeof(version);
    if (!orchestrator_get_version_info(&version) || !version.application_name || !version.generated_header)
        throw std::runtime_error("Cannot obtain Snapmaker G-code producer information.");

    // Keep the host's date suffix when the software name is replaced.
    std::string producer = version.generated_header;
    const size_t dated = producer.rfind(" on ");
    const std::string date_suffix = dated == std::string::npos ? std::string() : producer.substr(dated);
    if (dated == std::string::npos && producer.size() >= 3 && producer.compare(producer.size() - 3, 3, " on") == 0)
        producer.resize(producer.size() - 3);
    // Defined and scoped by the Snapmaker firmware of this package;
    // absent means the default identity.
    const std::string selected = config.has("snapmaker_slicer_identity") ?
        config.get("snapmaker_slicer_identity").serialize() : "snapmaker_orca";
    // Keep the host producer for superslicer; otherwise report a stable Snapmaker Orca
    // version instead of pairing the Snapmaker Orca name with the host's version.
    if (selected != "superslicer")
        producer = "generated by Snapmaker Orca 2.3.6" + date_suffix;

    const std::vector<GCodeThumbnailEncodedImage> images = encode_gcode_thumbnail_images(
        OrchestratorView(m_orchestrator), print, config, request.thumbnail_renderer, thumbnail_requests(config), &request);
    check_cancellation(call);

    const std::string published_path = destination.u8string();
    PendingFile pending{sibling_path(destination)};
    FileDigest expected;
    // Close the private file before rereading it so verification includes any buffered writes.
    {
        std::ofstream output(pending.path, std::ios::binary);
        output.exceptions(std::ios::failbit | std::ios::badbit);
        expected = write_export(output, call, config, source, metadata_view, producer, version.application_name, images);
        output.close();
    }
    check_cancellation(call);
    FileDigest actual;
    read_blocks(pending.path, call, [&](std::string_view bytes) { actual.add(bytes); });
    if (actual.size != expected.size || actual.crc != expected.crc)
        throw std::runtime_error("Snapmaker G-code verification failed.");
    check_cancellation(call);
    replace_destination(pending, destination, call);
    GCodeExportResultReporter(request).report(published_path, "Snapmaker G-code file");
}

namespace {

std::vector<GCodeThumbnailRequest> thumbnail_requests(const Config &config)
{
    std::vector<GCodeThumbnailRequest> requests;
    if (!config.has("thumbnails"))
        return requests;
    const ConfigOption sizes = config.get("thumbnails");
    // Skip disabled slots and validate dimensions before asking for pixels.
    for (uint32_t i = 0; i < sizes.size(); ++i) {
        const ConfigPoint size = sizes.get_point(i);
        if (size.x <= 0 || size.y <= 0)
            continue;
        if (!std::isfinite(size.x) || !std::isfinite(size.y) ||
            std::floor(size.x) != size.x || std::floor(size.y) != size.y ||
            size.x > 2048 || size.y > 2048)
            throw std::invalid_argument("Snapmaker thumbnail dimensions must be integers from 1 to 2048.");
        raw_gcode_thumbnail_render_request request = gcode_thumbnail_request_for_size(config, uint32_t(size.x), uint32_t(size.y));
        request.with_format_tag = 0;
        validate_gcode_thumbnail_render_request(request);
        requests.push_back({request, "PNG", RAW_GCODE_THUMBNAIL_BEFORE_START_GCODE, false});
    }
    return requests;
}

fs::path destination_path(const Config &config, const fs::path &reference)
{
    const std::string path = gcode_export_output_path(config);
    if (path.empty())
        throw std::invalid_argument("No Snapmaker G-code output path was supplied.");
    fs::path destination = fs::u8path(path);
    if (destination.filename().empty() || fs::is_directory(destination))
        throw std::invalid_argument("Snapmaker G-code output path is a directory.");
    if (!destination.has_extension() || destination.extension() == ".")
        destination += ".gcode";
    const fs::path parent = destination.has_parent_path() ? destination.parent_path() : fs::path(".");
    if (!fs::is_directory(parent) || fs::is_directory(destination))
        throw std::invalid_argument("Snapmaker G-code output path must name a file in an existing directory.");
    // Never replace the reference that supplies the commands for this export.
    const bool same = fs::exists(destination) && fs::exists(reference) ?
        fs::equivalent(destination, reference) : fs::weakly_canonical(destination) == fs::weakly_canonical(reference);
    if (same)
        throw std::invalid_argument("Snapmaker G-code output cannot replace its reference.");
    return destination;
}

fs::path sibling_path(const fs::path &destination)
{
    static std::atomic<uint64_t> sequence{0};
    std::random_device random;
    fs::path candidate;
    // Keep staging names short and independent of the destination's basename.
    do {
        candidate = destination.parent_path() / (".snapmaker-" + std::to_string(random()) +
            "-" + std::to_string(sequence.fetch_add(1, std::memory_order_relaxed)) + ".gcode");
    } while (fs::exists(fs::symlink_status(candidate)));
    return candidate;
}

FileDigest write_export(std::ostream &out, PluginCall call, const Config &config,
                        const fs::path &reference, const GCodeExportMetadataView &metadata,
                        std::string_view producer, std::string_view application,
                        const std::vector<GCodeThumbnailEncodedImage> &images)
{
    FileDigest digest;
    // Feed the same bytes into the stream and the checksum used to verify the closed file.
    const auto append = [&](std::string_view bytes) {
        out.write(bytes.data(), std::streamsize(bytes.size()));
        digest.add(bytes);
    };
    // Preserve the host's blank separators in the extrusion-width section.
    const auto append_list = [&](const GCodeExportMetadataListView &list, bool blank_separators) {
        for (size_t i = 0; i < list.size(); ++i) {
            const GCodeExportMetadataEntryView entry = list.at(i);
            if (blank_separators && entry.key.empty() && entry.value.empty())
                append("\n");
            else
                append("; " + std::string(entry.key) + " = " + std::string(entry.value) + "\n");
        }
    };

    const GCodeExportNumericStatisticsView numeric = metadata.numeric_statistics();
    std::ostringstream header;
    header.imbue(std::locale::classic());
    // Keep decimal points distinct from the commas between tools regardless of the host locale.
    const auto write_filament_values = [&](const char *key, const char *fallback) {
        if (!config.has(key)) {
            header << fallback;
            return;
        }
        const ConfigOption values = config.get(key);
        if (values.size() == 0) {
            header << fallback;
            return;
        }
        for (uint32_t i = 0; i < values.size(); ++i) {
            const double value = values.get_float(i);
            if (!std::isfinite(value))
                throw std::invalid_argument(std::string("Non-finite Snapmaker filament value: ") + key);
            if (i != 0)
                header << ',';
            header << value;
        }
    };
    header << "; HEADER_BLOCK_START\n; " << producer
           << "\n; total layer number: " << numeric.layer_count << "\n; filament_density: ";
    write_filament_values("filament_density", "1.24");
    header << "\n; filament_diameter: ";
    write_filament_values("filament_diameter", "1.75");
    header << "\n; max_z_height: " << std::fixed << std::setprecision(2) << numeric.max_print_z
           << "\n; HEADER_BLOCK_END\n\n";
    append(header.str());
    // Write each PNG as a separate comment block; the declared length counts Base64 characters only.
    for (const GCodeThumbnailEncodedImage &image : images) {
        check_cancellation(call);
        if (image.format != RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_PNG)
            throw std::runtime_error("The PNG thumbnail provider did not return a PNG image.");
        const std::string encoded = base64(image.bytes, call);
        append("; THUMBNAIL_BLOCK_START\n\n;\n; thumbnail begin " + std::to_string(image.width) + "x" +
               std::to_string(image.height) + " " + std::to_string(encoded.size()) + "\n");
        for (size_t i = 0; i < encoded.size(); i += 78) {
            if (i % (78 * 800) == 0)
                check_cancellation(call);
            append("; ");
            append(std::string_view(encoded).substr(i, 78));
            append("\n");
        }
        append("; thumbnail end\n; THUMBNAIL_BLOCK_END\n\n");
    }
    // Prefix each line so notes cannot become executable commands.
    std::string notes = config.string_or_default("notes", "");
    if (!notes.empty()) {
        // Treat CRLF and lone CR as line breaks, just as a G-code reader does.
        for (size_t cr = notes.find('\r'); cr != std::string::npos; cr = notes.find('\r', cr + 1)) {
            if (cr + 1 < notes.size() && notes[cr + 1] == '\n')
                notes.erase(cr, 1);
            else
                notes[cr] = '\n';
        }
        std::istringstream lines(notes);
        std::string line;
        while (std::getline(lines, line))
            append("; " + line + "\n");
        append("\n");
    }
    append_list(metadata.extrusion_widths(), true);
    append("; EXECUTABLE_BLOCK_START\n");
    // Keep the closing marker on its own line without rewriting any command.
    if (read_blocks(reference, call, append))
        append("\n");
    append("; EXECUTABLE_BLOCK_END\n");
    append_list(metadata.statistics(), false);
    append(configuration_block(metadata.configuration(), application));
    return digest;
}

template<class Consume>
bool read_blocks(const fs::path &path, PluginCall call, Consume consume)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("Cannot open Snapmaker G-code input: " + path.u8string());
    std::array<char, 64 * 1024> buffer;
    bool needs_lf = false;
    // Preserve the exact bytes for both streaming and fingerprint verification.
    while (input) {
        check_cancellation(call);
        input.read(buffer.data(), buffer.size());
        const size_t count = size_t(input.gcount());
        if (count != 0) {
            consume(std::string_view(buffer.data(), count));
            needs_lf = buffer[count - 1] != '\n';
        }
    }
    if (input.bad() || !input.eof())
        throw std::runtime_error("Cannot read Snapmaker G-code input: " + path.u8string());
    return needs_lf;
}

void FileDigest::add(std::string_view bytes)
{
    // Build the reflected polynomial table once so each byte needs one lookup.
    static const std::array<uint32_t, 256> table = [] {
        std::array<uint32_t, 256> values{};
        for (uint32_t i = 0; i < values.size(); ++i) {
            uint32_t value = i;
            for (int bit = 0; bit < 8; ++bit)
                value = (value >> 1) ^ ((value & 1u) ? 0xedb88320u : 0u);
            values[i] = value;
        }
        return values;
    }();
    size += bytes.size();
    for (unsigned char byte : bytes)
        crc = (crc >> 8) ^ table[(crc ^ byte) & 0xffu];
}

std::string base64(const std::vector<uint8_t> &bytes, PluginCall call)
{
    constexpr std::string_view alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string text;
    text.reserve((bytes.size() + 2) / 3 * 4);
    // Encode three bytes at a time so only a final partial group needs padding.
    for (size_t i = 0; i < bytes.size(); i += 3) {
        if (i % (3 * (65536 / 3)) == 0)
            check_cancellation(call);
        const bool second = i + 1 < bytes.size();
        const bool third = i + 2 < bytes.size();
        const uint32_t value = (uint32_t(bytes[i]) << 16) | (second ? uint32_t(bytes[i + 1]) << 8 : 0u) |
                               (third ? uint32_t(bytes[i + 2]) : 0u);
        text += alphabet[(value >> 18) & 63u];
        text += alphabet[(value >> 12) & 63u];
        text += second ? alphabet[(value >> 6) & 63u] : '=';
        text += third ? alphabet[value & 63u] : '=';
    }
    return text;
}

std::string configuration_block(const GCodeExportMetadataListView &settings, std::string_view application)
{
    std::vector<std::string_view> extruder, filament;
    size_t last_filament = settings.size();
    bool has_multi = false;
    // Locate the color entries before emitting anything so unrelated settings keep their order.
    for (size_t i = 0; i < settings.size(); ++i) {
        const GCodeExportMetadataEntryView entry = settings.at(i);
        if (entry.key == "extruder_colour")
            extruder = color_slots(entry.value);
        else if (entry.key == "filament_colour") {
            filament = color_slots(entry.value);
            last_filament = i;
        } else if (entry.key == "filament_multi_colors")
            has_multi = true;
    }
    // Prefer each tool's extruder_colour over filament_colour and share the result
    // with filament_multi_colors.
    std::string merged;
    bool has_color = false;
    for (size_t i = 0; i < std::max(extruder.size(), filament.size()); ++i) {
        const std::string_view color = i < extruder.size() && !extruder[i].empty() ?
            extruder[i] : (i < filament.size() ? filament[i] : std::string_view());
        if (i > 0)
            merged += ';';
        merged += color;
        has_color |= !color.empty();
    }
    const std::string marker = "; " + std::string(application) + "_config = ";
    std::string block = "\n" + marker + "begin\n";
    // If the host did not supply filament_multi_colors and at least one merged color is
    // non-empty, insert it after the last filament_colour entry, or first if there is none.
    const bool insert = has_color && !has_multi;
    if (insert && last_filament == settings.size())
        block += "; filament_multi_colors = " + merged + "\n";
    for (size_t i = 0; i < settings.size(); ++i) {
        const GCodeExportMetadataEntryView entry = settings.at(i);
        const bool replace = has_color && (entry.key == "extruder_colour" || entry.key == "filament_colour" ||
                                            entry.key == "filament_multi_colors");
        block += "; " + std::string(entry.key) + " = " + (replace ? merged : std::string(entry.value)) + "\n";
        if (insert && i == last_filament)
            block += "; filament_multi_colors = " + merged + "\n";
    }
    return block + marker + "end\n";
}

std::vector<std::string_view> color_slots(std::string_view colors)
{
    if (colors == "\"\"")
        colors = {};
    std::vector<std::string_view> slots;
    // Empty positions still occupy a tool slot.
    for (;;) {
        const size_t separator = colors.find(';');
        slots.push_back(colors.substr(0, separator));
        if (separator == std::string_view::npos)
            return slots;
        colors.remove_prefix(separator + 1);
    }
}

void replace_destination(PendingFile &pending, const fs::path &destination, PluginCall call)
{
    const fs::path &sibling = pending.path;
    const bool existed = fs::exists(fs::symlink_status(destination));
    if (existed && fs::is_directory(destination))
        throw std::invalid_argument("Snapmaker G-code output path is a directory.");
    check_cancellation(call);
    std::error_code ec;
#ifdef _WIN32
    // Disallow a copy fallback, and allow replacement only if the name existed at the check.
    if (!MoveFileExW(sibling.c_str(), destination.c_str(), existed ? MOVEFILE_REPLACE_EXISTING : 0))
        ec = std::error_code(int(GetLastError()), std::system_category());
#else
    if (existed) {
        fs::rename(sibling, destination, ec);
    } else {
        // Try exclusive rename first on Linux and macOS because FAT does not support hard links.
        // Fall back to a hard link only if exclusive rename is unavailable.
        bool try_link = true;
        // Map unsupported operations to the fallback, but preserve conflicts and other failures.
#if defined(__linux__) && defined(SYS_renameat2) && defined(RENAME_NOREPLACE)
        if (syscall(SYS_renameat2, AT_FDCWD, sibling.c_str(), AT_FDCWD, destination.c_str(), RENAME_NOREPLACE) == 0) {
            try_link = false;
        } else {
            const int error = errno;
            try_link = error == ENOSYS || error == EINVAL || error == EOPNOTSUPP || error == ENOTSUP;
            if (!try_link)
                ec = std::error_code(error, std::generic_category());
        }
#elif defined(__APPLE__) && defined(RENAME_EXCL)
        if (renamex_np(sibling.c_str(), destination.c_str(), RENAME_EXCL) == 0) {
            try_link = false;
        } else {
            const int error = errno;
            try_link = error == EINVAL || error == EOPNOTSUPP || error == ENOTSUP;
            if (!try_link)
                ec = std::error_code(error, std::generic_category());
        }
#endif
        if (try_link) {
            fs::create_hard_link(sibling, destination, ec);
            if (!ec) {
                // The verified file is already public; report any leftover staging name separately.
                std::error_code rm_ec;
                fs::remove(sibling, rm_ec);
                if (rm_ec) {
                    const std::string warning = "Cannot remove temporary Snapmaker G-code work file '" +
                        sibling.u8string() + "': " + rm_ec.message();
                    call.warning(warning.c_str());
                }
            }
            if (ec == std::errc::operation_not_permitted || ec == std::errc::operation_not_supported ||
                ec == std::errc::cross_device_link || ec == std::errc::function_not_supported)
                throw std::runtime_error("Atomic Snapmaker G-code publication without replacement is unavailable on this volume: " + ec.message());
        }
    }
#endif
    // A name that appeared after an absent result belongs to another writer.
    if (!existed && ec == std::errc::file_exists)
        throw std::runtime_error("Snapmaker G-code destination already exists: " + destination.u8string());
    if (ec)
        throw std::runtime_error("Cannot publish Snapmaker G-code '" + destination.u8string() + "': " + ec.message());
    pending.path.clear();
}

PendingFile::~PendingFile()
{
    if (!path.empty()) {
        std::error_code ignored;
        fs::remove(path, ignored);
    }
}

void check_cancellation(PluginCall call)
{
#ifndef SNAPMAKER_PLUGIN_DLL
    // Let file tests act at the same checkpoints at which the host can stop the run.
    if (detail::before_cancellation_check != nullptr)
        detail::before_cancellation_check(detail::cancellation_check_context);
#endif
    call.throw_if_cancelled();
}

}
}
