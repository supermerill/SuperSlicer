///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <sstream>

#include <catch2/catch.hpp>
#include <miniz/miniz.h>
#include <nlohmann/json.hpp>

#include "gcode_export_test_helpers.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Printing/PrintingPlan.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

/* Capture comparable plan, Reader and G-code text for tiny prints. Run
   plugins_tests "[.plate-baseline]" with PLATE_BASELINE_OUT set to the output directory.
   The hidden tag keeps this capture out of ordinary test runs. Capture once per commit
   SHA and diff the files between successive commits. Each scene also checks that its
   intended risk is exercised in the output and fails if it is missing. Each scene writes
   .plan.txt (flattened paths), .roots.txt, .first.txt (first deposition),
   .reader.txt (object names by source and
   movement sources in order, compacted into consecutive runs) and .gcode.txt. Bambu
   also writes brim.slice-info.txt and brim.plate.txt with stable sources in place of
   catalog IDs.

   The plan (print.printing_plan()) orders layers, tools and paths. The Reader is the
   GCodeProcessorResult obtained by reading back the exported G-code. A source is the
   model piece and copy, the plateau (Print::auxiliary_object(), which holds shared
   plate geometry), or a named synthetic entry such as the wipe tower. Internal catalog
   numbers can change without changing any of those sources. A catalog ID indexes the
   plan's source table; PRINTING_OBJECT_INSTANCE_ID_NONE means there is no entry, but
   the source region can still identify the plateau. The Reader's separate
   GCodeProcessorResult::OBJECT_INSTANCE_ID_NONE means a movement is outside any object.
   A root is the top of an extrusion tree whose leaves contain the actual paths.
   The separate root file writes one line per tree with its source name, source bucket role mask,
   zero-based island index in its source layer (or NONE without a source island),
   and path count. Group, layer height and tool headings follow print order.
   The comparison format uses plateau (plate), objet (model object) and synthétique
   (synthetic entry) as stable French source labels.

   layer-skirt uses Marlin firmware labels and perimeter avoidance. object-skirt uses
   RepRap labels in both modes and scripts that report the previous, next and current
   copies, and cleans at object transitions. The shield uses Klipper firmware labels,
   a shared first layer and stepped order with a height limit. brim uses Bambu labels
   in both modes and exports archive metadata. local-skirts uses unstepped object order.
   tower uses a tool change at a specified height.

   Plate baseline test
     |-- capture: apply settings, slice tiny meshes and export
     |     |-- record_plan: visit roots in print order and recognize plate regions
     |     |     |-- source: resolve a catalog number
     |     |     |-- source_island_index: find the island that owns the root's source bucket
     |     |     `-- record_paths: retain each path and its inherited role
     |     |-- capture_reader: validate and write names and movement sources
     |     |-- capture_bambu: export the archive and normalize its metadata
     |     |     `-- zip_member: copy the G-code and metadata out of the archive
     |     |-- check_entry_detour: match planning coordinates to consecutive Reader moves
     |     |-- normalize: replace internal IDs while keeping firmware commands
     |     `-- write_text: write roots, paths, first extrusion and normalized exports
     `-- repeat for each scene, writing only to PLATE_BASELINE_OUT
*/

namespace Slic3r {
namespace {

namespace fs = std::filesystem;
namespace E2E = Test::PluginE2E;
using namespace Printing;

// A geometric leaf's source, group, Z, exact role, points and positive-flow flag.
struct PlanPath {
    // Stable name of the source.
    std::string source;
    // Index in plan.groups.
    size_t group;
    // Height in scaled layer coordinates.
    coord_t z;
    // Exact mask of the resolved extrusion role.
    ExtrusionRole role;
    // Ordered points in scaled XY coordinates.
    Points points;
    // True when the resolved flow is positive and the path has at least two points.
    bool deposits;
};

// Slice and export one named scene, then write its comparison files.
void capture(const fs::path &directory, const E2E::Case &scene);
// Return the source name without retaining catalog or object pointers.
std::string source(const Print &print, PrintingObjectInstanceId id);
// Write ordered plan paths and a separate root listing. Return the source and tool of the first
// positive-flow path at the lowest Z, failing if there is none.
std::string record_plan(const Print &print, std::ostream &plan_text, std::ostream &roots_text,
                        std::vector<PlanPath> &paths);
// Find the bucket's zero-based island index in its source layer from the borrowed layer group.
// Return no index for generated work without a bucket; fail if a supplied bucket is not found.
std::optional<size_t> source_island_index(const PrintingLayerGroup &group, const LayerRegionIsland *bucket);
// Replace numeric catalog IDs in the regular expression's first capture group with their stable sources.
std::string normalize(const Print &print, const std::string &text, const std::regex &ids);
// Write and collect geometric leaves; report whether one has at least two points and positive resolved flow.
bool record_paths(const ExtrusionEntity &entity, const std::string &name, size_t group, coord_t z,
    const ExtrusionAttributes *attributes, std::ostream &out, std::vector<PlanPath> &paths);
// Check that the first move from plate adhesion into model deposition follows its planned bend at the layer Z.
void check_entry_detour(const std::vector<PlanPath> &paths, const GCodeProcessorResult &reader);
// Validate the Reader's copy attribution and write its names and consecutive movement-source runs.
void capture_reader(const Print &print, const GCodeProcessorResult &result, const fs::path &destination);
// Export and remove the temporary Bambu archive, write normalized metadata and return the enclosed G-code.
std::string capture_bambu(Orchestrator &host, Print &print, const fs::path &directory, const fs::path &reference);
// Copy the named archive member, free the miniz buffer locally and fail if extraction fails.
std::string zip_member(const fs::path &archive, const char *member);
// Write bytes without newline conversion; fail the test on any write error.
void write_text(const fs::path &path, const std::string &text);

TEST_CASE("Capture plate baseline", "[.plate-baseline]")
{
    const char *output = std::getenv("PLATE_BASELINE_OUT");
    INFO("Set PLATE_BASELINE_OUT to the capture directory.");
    REQUIRE((output != nullptr && *output != '\0'));
    const fs::path directory(output);
    fs::create_directories(directory);
    Test::Plugins::ensure_plugin_test_runtime_initialized();

    const std::vector<E2E::Case> scenes{
        {"layer-skirt", {{"avoid_crossing_perimeters", "1"}}},
        {"object-skirt", {{"print_plan_builder", "ordering.plan_builder.by_object"},
            {"gcode_flavor", "reprapfirmware"}, {"gcode_label_objects", "both"},
            {"nozzle_cleaning_gcode", "; baseline nozzle clean"},
            {"nozzle_cleaning_interval_volume", "0.01"}, {"nozzle_cleaning_when", "object"},
            {"between_objects_gcode", "; baseline prior={previous_instances_id[0]} next={next_instances_id[0]}"},
            {"before_layer_gcode", "; baseline current={if size(current_instances_id)>0}{current_instances_id[0]}{else}-1{endif}"}}},
        {"shield", {{"print_plan_builder", "ordering.plan_builder.by_object"},
            {"draft_shield", "enabled"}, {"skirt_distance", "1"}, {"gcode_flavor", "klipper"},
            {"complete_objects_one_first_layer", "1"},
            {"complete_objects_step", "0.4"}, {"complete_objects_step_max_z", "0.8"}}},
        {"brim", {{"skirts", "0"}, {"brim_width", "2"}, {"brim_per_object", "0"},
            {"gcode_flavor", "bambu"}, {"gcode_label_objects", "both"}}},
        {"local-skirts", {{"print_plan_builder", "ordering.plan_builder.by_object"},
            {"complete_objects_one_skirt", "0"}}},
        {"tower", {{"nozzle_diameter", "0.4,0.4"}, {"filament_diameter", "1.75,1.75"},
            {"single_extruder_multi_material", "1"},
            {"wipe_tower", "1"}, {"wipe_tower_x", "90"}, {"wipe_tower_y", "90"},
            {"single_extruder_multi_material_priming", "0"},
            {"wiping_volumes_matrix", "0,8,8,0"}, {"filament_minimal_purge_on_wipe_tower", "2,2"}}}
    };
    for (const E2E::Case &scene : scenes)
        capture(directory, scene);
}

void capture(const fs::path &directory, const E2E::Case &scene)
{
    CAPTURE(scene.name);
    DynamicPrintConfig defaults = DynamicPrintConfig::full_print_config();
    if (scene.name == "tower")
        defaults.set_num_extruders(2);
    defaults.set_deserialize_strict({{"print_plan_builder", "ordering.plan_builder.by_layer"},
        {"complete_objects_one_skirt", "1"}, {"complete_objects_sort", "object"},
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"skirts", "1"}, {"skirt_height", "1"}, {"brim_width", "0"}, {"wipe_tower", "0"},
        {"perimeters", "1"}, {"fill_density", "0%"}, {"binary_gcode", "0"},
        {"gcode_label_objects", "firmware"}, {"gcode_flavor", "marlin2"},
        {"start_gcode", ""}, {"end_gcode", ""}});
    DynamicPrintConfig config = E2E::apply_case(defaults, scene);
    Orchestrator &host = Orchestrator::instance();
    struct TravelActivation {
        Orchestrator &host;
        std::vector<std::pair<const char *, bool>> saved;
        // Restore activation of the initially unblocked providers changed by this scene.
        ~TravelActivation() {
            for (const auto &[id, active] : saved)
                host.set_plugin_active(id, active);
        }
    } travel{host, {}};
    if (scene.name == "layer-skirt") {
        const char *providers[] = {"layer_extrusion_edit.travel.default", "layer_extrusion_edit.travel.advanced",
                 "layer_extrusion_edit.travel.advanced.zones.island_attractors",
                 "layer_extrusion_edit.travel.advanced.zones.forbidden_tops"};
        for (const char *id : providers)
            REQUIRE(host.blocked_plugin_activations().count(id) == 0);
        for (const char *id : providers) {
            travel.saved.emplace_back(id, host.is_plugin_active(id));
            REQUIRE(host.set_plugin_active(id, true));
        }
        for (const char *id : providers)
            REQUIRE(host.is_plugin_active(id));
        config.set_deserialize_strict(Steps::plugin_exclusive_group_option_key(host, STEP_LAYER_EXTRUSION_EDIT,
            "layer_extrusion_edit.travel"), "layer_extrusion_edit.travel.advanced");
        config.set_deserialize_strict({{"avoid_crossing_not_first_layer", "0"}, {"avoid_crossing_perimeters_max_detour", "0"}});
    }
    const TriangleMesh cube = make_cube(8., 8., 1.6);
    Print print;
    Model model;
    Test::init_print({cube, cube}, print, model, config);
    model.objects()[0].instances.front()->set_offset(Vec3d(35., 35., 0.));
    model.objects()[1].instances.front()->set_offset(Vec3d(scene.name == "shield" ? 47. : 65., 35., 0.));
    if (scene.name == "tower") {
        model.custom_gcode_per_print_z.mode = CustomGCode::MultiAsSingle;
        model.custom_gcode_per_print_z.gcodes.push_back(
            {scale_to_layer_coord(0.6), CustomGCode::ToolChange, 2, "#FF0000", ""});
        model.custom_gcode_per_print_z.gcodes.push_back(
            {scale_to_layer_coord(1.0), CustomGCode::ToolChange, 1, "#00FF00", ""});
    }
    print.apply(model, config);
    print.set_status_silent();
    print.process();

    const fs::path raw_path = directory / (scene.name + ".raw.gcode");
    GCodeProcessorResult result;
    host.export_gcode(print, raw_path.string(), &result);
    REQUIRE(print.printing_plan() != nullptr);
    std::ostringstream plan_text;
    std::ostringstream roots_text;
    std::vector<PlanPath> paths;
    const std::string first = record_plan(print, plan_text, roots_text, paths);
    write_text(directory / (scene.name + ".plan.txt"), plan_text.str());
    write_text(directory / (scene.name + ".roots.txt"), roots_text.str());
    write_text(directory / (scene.name + ".first.txt"), first);
    capture_reader(print, result, directory / (scene.name + ".reader.txt"));

    std::string gcode;
    if (scene.name == "brim") {
        gcode = capture_bambu(host, print, directory, raw_path);
    } else {
        std::ifstream input(raw_path, std::ios::binary);
        REQUIRE(input.good());
        gcode.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
    }
    fs::remove(raw_path);
    if (scene.name == "object-skirt" || scene.name == "brim")
        CHECK(gcode.find("\n; printing object ") != std::string::npos);
    if (scene.name == "object-skirt") {
        CHECK(gcode.find("; baseline nozzle clean") != std::string::npos);
        CHECK(gcode.find("; baseline prior=0 next=1") != std::string::npos);
        CHECK(gcode.find("; baseline current=0") != std::string::npos);
        CHECK(gcode.find("M486 S0 A\"") != std::string::npos);
    } else if (scene.name == "shield") {
        CHECK(gcode.find("EXCLUDE_OBJECT_START") != std::string::npos);
    } else if (scene.name == "brim") {
        CHECK(gcode.find("\nM624 ") != std::string::npos);
    } else if (scene.name == "layer-skirt") {
        CHECK(gcode.find("M486 T2\n") != std::string::npos);
        CHECK(gcode.find("\nM486 S0\n") != std::string::npos);
        check_entry_detour(paths, result);
    }
    const coord_t first_z = scale_to_layer_coord(0.2);
    const auto has_skirt = [&paths](const std::string &name, coord_t z) {
        return std::any_of(paths.begin(), paths.end(), [&](const PlanPath &path) {
            return path.source == name && path.z == z && path.deposits && path.role.is_skirt();
        });
    };
    if (scene.name == "layer-skirt" || scene.name == "object-skirt" || scene.name == "brim") {
        CHECK(has_skirt("plateau", first_z));
        if (scene.name == "brim") {
            // Each disjoint cube needs a closed brim around its footprint, not just another loop on the other cube.
            for (const double x : {35., 65.}) {
                CAPTURE(x);
                CHECK(std::any_of(paths.begin(), paths.end(), [&](const PlanPath &path) {
                    if (path.source != "plateau" || path.z != first_z || !path.role.is_skirt() ||
                        !path.deposits || path.points.size() < 4 || path.points.front() != path.points.back())
                        return false;
                    const Polygon contour(path.points);
                    // Probe the four corners of this cube and the center of the other cube.
                    return contour.contains(Point::new_scale(x, 35.)) &&
                           contour.contains(Point::new_scale(x + 8., 35.)) &&
                           contour.contains(Point::new_scale(x, 43.)) &&
                           contour.contains(Point::new_scale(x + 8., 43.)) &&
                           !contour.contains(Point::new_scale(x == 35. ? 69. : 39., 39.));
                }));
            }
        }
    } else if (scene.name == "local-skirts") {
        CHECK_FALSE(has_skirt("plateau", first_z));
        for (const char *name : {"objet:0/instance:0", "objet:1/instance:0"})
            CHECK(has_skirt(name, first_z));
    } else if (scene.name == "shield") {
        const PrintingPlan &plan = *print.printing_plan();
        REQUIRE_FALSE(plan.groups.empty());
        const PrintingGroup &prefix = plan.groups.front();
        CHECK(prefix.layers.size() == 1);
        REQUIRE_FALSE(prefix.layers.empty());
        CHECK(prefix.layers.front().print_z == first_z);
        for (const char *name : {"objet:0/instance:0", "objet:1/instance:0"})
            CHECK(std::any_of(paths.begin(), paths.end(), [&](const PlanPath &path) {
                return path.group == 0 && path.source == name && path.z == first_z && path.deposits;
            }));
        const PrintingGroup &tail = plan.groups.back();
        REQUIRE_FALSE(tail.layers.empty());
        CHECK(tail.layers.front().print_z == scale_to_layer_coord(0.8));
        CHECK(tail.printing_catalog_ids.size() == 2);
        CHECK(has_skirt("plateau", scale_to_layer_coord(1.6)));
    } else if (scene.name == "tower") {
        CHECK(std::any_of(paths.begin(), paths.end(), [](const PlanPath &path) {
            return path.source == "synthétique:Wipe tower" && path.role.is_wipetower() && path.deposits;
        }));
        const std::vector<PrintingLayerGroup> &layers = print.printing_plan()->groups.front().layers;
        for (const double z : {0.6, 1.0}) {
            CAPTURE(z);
            const auto layer = std::find_if(layers.begin(), layers.end(), [z](const PrintingLayerGroup &candidate) {
                return candidate.print_z == scale_to_layer_coord(z);
            });
            REQUIRE(layer != layers.end());
            REQUIRE(layer->tool_groups.size() == 2);
            CHECK(layer->tool_groups.front().extruder_id == (z == 0.6 ? 0 : 1));
            const int expected_incoming_tool = z == 0.6 ? 1 : 0;
            CHECK(layer->tool_groups.back().extruder_id == expected_incoming_tool);
            // These are the G-code spellings of the two event heights, not scaled layer coordinates.
            const size_t layer_start = gcode.find(z == 0.6 ? "\n;Z:0.6\n" : "\n;Z:1\n");
            REQUIRE(layer_start != std::string::npos);
            const size_t next_layer_start = gcode.find("\n;LAYER_CHANGE\n", layer_start);
            CHECK(gcode.substr(layer_start, next_layer_start - layer_start).find(
                "\nT" + std::to_string(expected_incoming_tool) + "\n") != std::string::npos);
        }
    }
    // Only the producer lines of the outer envelope and its embedded reference can carry export dates.
    const std::regex dated_producer(
        "^(; generated by [^\\r\\n]+) on [0-9]{4}-[0-9]{2}-[0-9]{2} at [0-9]{2}:[0-9]{2}:[0-9]{2} UTC(\\r?)$");
    const auto strip_producer_date = [&](size_t start) {
        const size_t length = gcode.find('\n', start) - start;
        gcode.replace(start, length, std::regex_replace(gcode.substr(start, length), dated_producer, "$1$2"));
    };
    if (scene.name == "brim") {
        REQUIRE(gcode.rfind("; HEADER_BLOCK_START\n", 0) == 0);
        const std::string executable = "\n; EXECUTABLE_BLOCK_START\n";
        const size_t block = gcode.find(executable);
        REQUIRE(block != std::string::npos);
        strip_producer_date(block + executable.size());
        strip_producer_date(gcode.find('\n') + 1);
    } else {
        strip_producer_date(0);
    }
    REQUIRE(gcode.find("; SLIC3R_OBJECT_INSTANCE_ID=") != std::string::npos);
    gcode = normalize(print, gcode, std::regex("; SLIC3R_OBJECT_INSTANCE_ID=([0-9]+)"));
    gcode = normalize(print, gcode, std::regex("unique label id: ([0-9]+)"));
    const size_t label_list = gcode.find("; model label id: ");
    if (label_list != std::string::npos) {
        // The Bambu list, unique label id and identify_id also contain catalog IDs.
        const size_t length = gcode.find('\n', label_list) - label_list;
        gcode.replace(label_list, length, normalize(print, gcode.substr(label_list, length), std::regex("([0-9]+)")));
    }
    write_text(directory / (scene.name + ".gcode.txt"), gcode);
}

void capture_reader(const Print &print, const GCodeProcessorResult &result, const fs::path &destination)
{
    const std::vector<PrintingObjectInstance> &catalog = print.printing_plan()->object_instances;
    REQUIRE(result.object_names.size() == catalog.size());
    for (size_t i = 0; i < catalog.size(); ++i)
        if (catalog[i].object && catalog[i].object->model_object()) {
            INFO(source(print, static_cast<PrintingObjectInstanceId>(i)));
            CHECK(std::any_of(result.moves.begin(), result.moves.end(), [i](const GCodeProcessorResult::MoveVertex &move) {
                return move.object_id == i && move.type == EMoveType::Extrude;
            }));
        }
    std::ostringstream reader_text;
    reader_text << "object_names " << result.object_names.size() << '\n';
    for (size_t i = 0; i < result.object_names.size(); ++i)
        reader_text << source(print, static_cast<PrintingObjectInstanceId>(i)) << ' ' << result.object_names[i] << '\n';
    // Consecutive runs preserve the attribution of every move without duplicating its geometry.
    reader_text << "move sources\n";
    for (size_t i = 0; i < result.moves.size();) {
        size_t end = i + 1;
        while (end < result.moves.size() && result.moves[end].object_id == result.moves[i].object_id)
            ++end;
        reader_text << (result.moves[i].object_id == GCodeProcessorResult::OBJECT_INSTANCE_ID_NONE ?
            "NONE" : source(print, result.moves[i].object_id)) << ' ' << end - i << '\n';
        i = end;
    }
    write_text(destination, reader_text.str());
}

std::string capture_bambu(Orchestrator &host, Print &print, const fs::path &directory, const fs::path &reference)
{
    const fs::path archive = directory / "brim.gcode.3mf";
    const Orchestrator::GCodeExporterSelection selection = host.select_gcode_exporter(
        print, print.full_print_config(), "gcode.exporter.bambu3mf");
    REQUIRE(Test::export_print_to(host, print, print.full_print_config(), reference.string(),
        archive.string(), selection) == archive.string());
    std::string gcode = zip_member(archive, "Metadata/plate_1.gcode");
    const std::string xml = zip_member(archive, "Metadata/slice_info.config");
    REQUIRE(xml.find("identify_id=\"") != std::string::npos);
    write_text(directory / "brim.slice-info.txt", normalize(print, xml, std::regex("identify_id=\"([0-9]+)\"")));
    nlohmann::json plate = nlohmann::json::parse(zip_member(archive, "Metadata/plate_1.json"));
    // Plate JSON object IDs index the same catalog as identify_id and the G-code labels.
    REQUIRE_FALSE(plate.at("bbox_objects").empty());
    for (nlohmann::json &object : plate.at("bbox_objects"))
        object.at("id") = source(print, object.at("id").get<uint32_t>());
    write_text(directory / "brim.plate.txt", plate.dump(2) + "\n");
    fs::remove(archive);
    REQUIRE(gcode.find("unique label id: ") != std::string::npos);
    REQUIRE(gcode.find("; model label id: ") != std::string::npos);
    return gcode;
}

std::string source(const Print &print, PrintingObjectInstanceId id)
{
    if (id == PRINTING_OBJECT_INSTANCE_ID_NONE)
        return "NONE";
    const PrintingObjectInstance &instance = print.printing_plan()->object_instances.at(id);
    if (instance.object == nullptr)
        return "synthétique:" + instance.name;
    if (instance.object == print.auxiliary_object())
        return "plateau";
    if (instance.object->model_object() != nullptr) {
        for (size_t i = 0; i < print.objects().size(); ++i)
            if (&print.objects()[i] == instance.object)
                return "objet:" + std::to_string(i) + "/instance:" + std::to_string(instance.object_instance_idx);
        FAIL("A model-backed catalog entry points outside Print::objects().");
    }
    FAIL("A catalog entry has a non-model owner other than the plate.");
    return {};
}

std::string record_plan(const Print &print, std::ostream &plan_text, std::ostream &roots_text,
                        std::vector<PlanPath> &paths)
{
    std::set<const LayerRegionIsland *> plate_regions;
    if (const PrintObject *plate = print.auxiliary_object())
        for (const Layer &layer : plate->auxiliary_layers())
            for (const LayerSliceIsland &island : layer.islands())
                for (const LayerRegionIsland &region : island.regions_islands())
                    plate_regions.insert(&region);
    std::optional<coord_t> first_z;
    std::string first;
    size_t index = 0;
    for (const PrintingGroup &group : print.printing_plan()->groups) {
        plan_text << "group " << index << '\n';
        roots_text << "group " << index++ << '\n';
        for (const PrintingLayerGroup &layer : group.layers) {
            plan_text << " Z " << layer.print_z << '\n';
            roots_text << " Z " << layer.print_z << '\n';
            for (const PrintingToolGroup &tool : layer.tool_groups) {
                plan_text << "  tool " << tool.extruder_id << '\n';
                roots_text << "  tool " << tool.extruder_id << '\n';
                for (const PrintingExtrusion &extrusion : tool.extrusions) {
                    const std::string name = (extrusion.printing_catalog_id == PRINTING_OBJECT_INSTANCE_ID_NONE &&
                        plate_regions.count(extrusion.region_island)) ? "plateau" : source(print, extrusion.printing_catalog_id);
                    if (!extrusion.root)
                        continue;
                    const size_t first_path = paths.size();
                    // The group heading has already advanced index to the next group.
                    if (record_paths(*extrusion.root, name, index - 1, layer.print_z, nullptr, plan_text, paths) &&
                        (!first_z || layer.print_z < *first_z)) {
                        first_z = layer.print_z;
                        first = name + " tool " + std::to_string(tool.extruder_id) + '\n';
                    }
                    const std::optional<size_t> island = source_island_index(layer, extrusion.region_island);
                    roots_text << "   root " << name
                               << " role mask " << static_cast<unsigned>(extrusion.sregion_island_role())
                               << " island " << (island ? std::to_string(*island) : "NONE")
                               << " paths " << paths.size() - first_path << '\n';
                }
            }
        }
    }
    REQUIRE(first_z.has_value());
    return first;
}

std::optional<size_t> source_island_index(const PrintingLayerGroup &group, const LayerRegionIsland *bucket)
{
    if (bucket == nullptr)
        return std::nullopt;
    for (const Layer *layer : group.layers) {
        for (size_t index = 0; index < layer->islands().size(); ++index) {
            for (const LayerRegionIsland &candidate : layer->island(index).regions_islands())
                if (&candidate == bucket)
                    return index;
        }
    }
    FAIL("A root's source bucket does not belong to any layer in its layer group.");
    return std::nullopt;
}

bool record_paths(const ExtrusionEntity &entity, const std::string &name, size_t group, coord_t z,
    const ExtrusionAttributes *attributes, std::ostream &out, std::vector<PlanPath> &paths)
{
    if (const ExtrusionAttributes *direct = entity.get_property<ExtrusionAttributes>())
        attributes = direct;
    if (const ArcPolyline *path = entity.polyline_or_null()) {
        const ExtrusionRole role = attributes ? attributes->extrusion_role() : ExtrusionRole::None;
        out << "   " << name << " role mask " << static_cast<unsigned>(role());
        Polyline points = path->to_polyline();
        for (const Point &point : points.points)
            out << ' ' << point.x() << ',' << point.y();
        out << '\n';
        const bool deposits = attributes && attributes->mm3_per_mm > 0. && points.points.size() > 1;
        paths.push_back({name, group, z, role, std::move(points.points), deposits});
        return deposits;
    }
    bool deposits = false;
    for (size_t i = 0; i < entity.child_count(); ++i)
        deposits = record_paths(entity.child(i), name, group, z, attributes, out, paths) || deposits;
    return deposits;
}

void check_entry_detour(const std::vector<PlanPath> &paths, const GCodeProcessorResult &reader)
{
    const auto first_piece = std::find_if(paths.begin(), paths.end(), [](const PlanPath &path) {
        return path.deposits && path.source.rfind("objet:", 0) == 0;
    });
    REQUIRE(first_piece != paths.end());
    REQUIRE(first_piece != paths.begin());
    const PlanPath &travel = *(first_piece - 1);
    REQUIRE(travel.role == ExtrusionRole::Travel);
    REQUIRE(first_piece - paths.begin() >= 2);
    const PlanPath &skirt = *(first_piece - 2);
    REQUIRE(skirt.source == "plateau");
    REQUIRE(skirt.role.is_skirt());
    REQUIRE(skirt.deposits);
    REQUIRE(travel.z == first_piece->z);
    REQUIRE(skirt.z == travel.z);
    REQUIRE(travel.points.size() == 3);
    CHECK(travel.points.front() == skirt.points.back());
    CHECK(travel.points.back() == first_piece->points.front());
    const Vec2d incoming = (travel.points[1] - travel.points[0]).cast<double>();
    const Vec2d outgoing = (travel.points[2] - travel.points[1]).cast<double>();
    // A nonzero cross product shows that the two segments are not collinear.
    CHECK(incoming.x() * outgoing.y() != incoming.y() * outgoing.x());

    const auto matches = [&travel](const Vec3f &position, const Point &point) {
        return std::abs(position.x() - unscaled(point.x())) <= 0.001 &&
               std::abs(position.y() - unscaled(point.y())) <= 0.001 &&
               std::abs(position.z() - unscaled(travel.z)) <= 0.001;
    };
    bool emitted = false;
    for (size_t i = 2; i < reader.moves.size() && !emitted; ++i) {
        const GCodeProcessorResult::MoveVertex &turn_move = reader.moves[i - 1];
        const GCodeProcessorResult::MoveVertex &arrival_move = reader.moves[i];
        // Reader moves store endpoints, so the move before the turn supplies the start position.
        emitted = turn_move.type == EMoveType::Travel && arrival_move.type == EMoveType::Travel &&
            matches(reader.moves[i - 2].position, travel.points[0]) &&
            matches(turn_move.position, travel.points[1]) &&
            matches(arrival_move.position, travel.points[2]);
    }
    CHECK(emitted);
}

std::string normalize(const Print &print, const std::string &text, const std::regex &ids)
{
    std::string normalized;
    size_t offset = 0;
    for (std::sregex_iterator match(text.begin(), text.end(), ids), end; match != end; ++match) {
        const size_t start = match->position(1);
        normalized.append(text, offset, start - offset);
        normalized += source(print, static_cast<PrintingObjectInstanceId>(std::stoul(match->str(1))));
        offset = start + match->length(1);
    }
    return normalized.append(text, offset);
}

std::string zip_member(const fs::path &archive, const char *member)
{
    mz_zip_archive zip{};
    REQUIRE(mz_zip_reader_init_file(&zip, archive.string().c_str(), 0));
    size_t size = 0;
    void *bytes = mz_zip_reader_extract_file_to_heap(&zip, member, &size, 0);
    mz_zip_reader_end(&zip);
    const std::unique_ptr<void, decltype(&mz_free)> data(bytes, &mz_free);
    REQUIRE(data != nullptr);
    return std::string(static_cast<const char *>(data.get()), size);
}

void write_text(const fs::path &path, const std::string &text)
{
    std::ofstream output(path, std::ios::binary);
    output << text;
    output.close();
    REQUIRE(output.good());
}

}
}
