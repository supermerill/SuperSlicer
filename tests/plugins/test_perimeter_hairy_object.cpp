#include <catch2/catch.hpp>

#ifdef SLIC3R_TEST_PYTHON_PLUGINS

#include <array>

#include "gcode_test_helpers.hpp"
#include "layer_extrusion_edit_transition_test_helpers.hpp"
#include "perimeter_test_helpers.hpp"
#include "plugin_e2e_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/Steps/StepGeneratePerimeter.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepPipeline.hpp"
#include "libslic3r/Steps/StepPostPerimeterGeneration.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"

/*
Check that the Python HairyObject package loads and appends strokes to painted
perimeters. A single layer can be skipped by the plugin's density calculation,
so the geometry test checks both the total and four sampled layers (object
indices 0, 5, 10, 15). The box with the larger Y coordinates carries paint.
A second box across a narrow gap must not acquire hairs when the painted area
expands.

    HairyObject adds hairs to painted walls
        init_print: place the merged two-box mesh in one object
        run_print_step: slice and apply XY compensation (StepPostSlicing),
            then paint the wall
        run_print_step: generate perimeters, then append hairs to them
    HairyObject handles different margins on one island
        apply: assign the two touching volumes to different print regions
        run_print_step: compensate both regions and sample the painted wall
    HairyObject exports painted STL walls
        linear_cases: verify that each declared plugin setting varies
        stl_round_trip, apply_case, init_print, process, export_gcode_cli:
            slice each variation, write G-code, and read it back
    Python HairyObject plugin is available to perimeter tests
        python_plugin_test_runtime_available: verify the Python plugin runtime
*/

// Check that hairs follow a painted wall as compensation moves its contour.
TEST_CASE("HairyObject adds hairs to painted walls", "[plugins][perimeter][hairy-object][python]")
{
    using namespace Slic3r;
    using namespace Slic3r::Test::PerimeterPluginTests;
    // The inclined variant moves the painted wall 0.25 mm along Y per millimeter of Z.
    const bool inclined = GENERATE(false, true);
    CAPTURE(inclined);
    float gap = 0.4f;
    Model model;
    Print print;
    DynamicPrintConfig config = perimeter_config({
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"hairy_object_hair_density", "1"}, {"hairy_object_hair_length", "1"},
        {"first_layer_size_compensation_no_collapse", "0"}, {"slice_closing_radius", "0"}
    });
    // At one hair/mm² and 0.2 mm layers the plugin samples object layers 0, 5, 10, 15...
    // Expected half change of the island's X width from XY compensation at those four indices.
    std::array<double, 4> expected_shift = {};
    // The 0.05 mm margin stops short of this neighbour, but a fixed 0.3 mm margin reaches it.
    SECTION("No compensation needs only the basic paint margin") { gap = 0.12f; }
    SECTION("Opposite corrections cancel before taking the absolute value") {
        config.set_deserialize_strict("xy_size_compensation", "-0.2");
        config.set_deserialize_strict("first_layer_size_compensation", "0.2");
        config.set_deserialize_strict("first_layer_size_compensation_layers", "1");
        expected_shift = {0., -0.2, -0.2, -0.2};
    }
    SECTION("Grow the outside") {
        config.set_deserialize_strict("xy_size_compensation", "0.1");
        expected_shift.fill(0.1);
    }
    SECTION("Shrink the outside") {
        config.set_deserialize_strict("xy_size_compensation", "-0.1");
        expected_shift.fill(-0.1);
    }
    SECTION("Hole compensation must not expand the outer mask") {
        config.set_deserialize_strict("xy_inner_size_compensation", "0.5");
    }
    SECTION("Fade the first-layer correction over fifteen layers") {
        // Coverage and neighbour checks only inspect indices 0, 5, 10 and 15, so a stepped
        // fade matching those layers can pass.
        config.set_deserialize_strict("first_layer_size_compensation", "-0.3");
        config.set_deserialize_strict("first_layer_size_compensation_layers", "15");
        expected_shift = {-0.3, -0.2, -0.1, 0.};
        SECTION("Without a raft") {}
        SECTION("Skip the first object layer with a one-layer raft without restarting the fade") {
            // Applying the first-layer correction here would extend the mask 0.35 mm across this gap.
            gap = 0.32f;
            config.set_deserialize_strict("raft_layers", "1");
            expected_shift[0] = 0.;
        }
    }
    indexed_triangle_set cube = its_make_cube(20., 20., 20.);
    indexed_triangle_set neighbour = its_make_cube(20., 2., 20.);
    for (Vec3f &vertex : neighbour.vertices)
        vertex.y() -= 2.f + gap;
    its_merge(cube, std::move(neighbour));
    if (inclined)
        for (Vec3f &vertex : cube.vertices)
            vertex.y() += 0.25f * vertex.z();
    Test::init_print({TriangleMesh(std::move(cube))}, print, model, config);
    Orchestrator &host = Orchestrator::instance();
    Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, print);
    PrintObject &object = print.object(0);
    Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, host, print);
    FacetsAnnotation &paint = object.model_object()->volumes.front()->facets_annotation_mutable(
        "perimeter.post_process.hairy_object.painting");
    // The serialized code "4" marks an unsplit triangle as an enforcer.
    // Paint both triangles of the wall facing negative Y.
    paint.set_triangle_from_string(6, "4");
    paint.set_triangle_from_string(7, "4");
    {
        Test::TransitionPipeline::ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, "python.perimeter.post_process.hairy_object"});
        Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, Orchestrator::instance(), print);
        Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, Orchestrator::instance(), print);
    }
    // Each thin-wall group holds one child per hair. The box needs no thin walls of its own.
    size_t hairs = 0;
    for (size_t idx = 0; idx < object.layer_count(); ++idx) {
        CAPTURE(idx);
        const Layer &layer = object.layer(idx);
        REQUIRE(layer.islands().size() == 2);
        const size_t painted = layer.island(0).get_bounding_box().min.y() > layer.island(1).get_bounding_box().min.y() ? 0 : 1;
        const BoundingBox &box = layer.island(painted).get_bounding_box();
        size_t row = 0;
        for (size_t i = 0; i < 2; ++i)
            for (const LayerRegionIsland &region : layer.island(i).regions_islands())
                for (const ExtrusionEntity *entity : region.extrusion(LayerRegionIsland::PERIMETERS).entities()) {
                    if (!entity->has_role(ExtrusionRole::ThinWall))
                        continue;
                    REQUIRE(i == painted);
                    for (const ExtrusionEntityUPtr &hair : entity->children()) {
                        // Compare with the compensated contour at slicer precision. Clipping can
                        // straighten nearly collinear edges before the plugin samples them.
                        const Point &root = hair->first_point();
                        CHECK(layer.island(i).get_slice().contour.on_boundary(root, SCALED_EPSILON));
                        if (hair->last_point().y() < root.y())
                            CHECK(root.y() - box.min.y() <= SCALED_EPSILON);
                        ++row;
                    }
                }
        if (idx % 5 == 0 && idx / 5 < expected_shift.size()) {
            const double width = unscaled(box.size().x());
            CHECK((width - 20.) / 2. == Approx(expected_shift[idx / 5]).margin(0.0001));
            CHECK(row >= 19);
            CHECK(row <= 21);
        }
        hairs += row;
    }
    // The nominal target is 400 hairs: 20 sampled rows over 20 mm of height, each with
    // about 20 hairs along 20 mm of wall. Allow about one hair per row for endpoint
    // clipping and compensation length changes.
    CHECK(hairs >= 380);
    CHECK(hairs <= 420);
}

// Check the displaced wall on each sampled layer when two regions need different paint margins.
TEST_CASE("HairyObject handles different margins on one island", "[plugins][perimeter][hairy-object][python]")
{
    using namespace Slic3r;
    using namespace Slic3r::Test::PerimeterPluginTests;
    const DynamicPrintConfig config = perimeter_config({
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"hairy_object_hair_density", "1"}, {"hairy_object_hair_length", "1"}
    });
    Model model;
    ModelObject *part = model.add_object();
    // Join the boxes along X and paint the negative-Y wall of the left box.
    ModelVolume *left = part->add_volume(make_cube(8., 8., 1.2));
    left->config.set_deserialize_strict("xy_size_compensation", "0.1");
    FacetsAnnotation &paint = left->facets_annotation_mutable("perimeter.post_process.hairy_object.painting");
    paint.set_triangle_from_string(6, "4");
    paint.set_triangle_from_string(7, "4");
    TriangleMesh right = make_cube(8., 8., 1.2);
    right.translate(8., 0., 0.);
    part->add_volume(std::move(right));
    part->add_instance();
    model.center_instances_around_point({100., 100.});
    part->ensure_on_bed();
    Print print;
    print.auto_assign_extruders(part);
    print.apply(model, config);
    Orchestrator &host = Orchestrator::instance();
    Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepSlicing::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, host, print);
    Test::TransitionPipeline::ScopedActivePlugins active({SIMPLE_PERIMETER_GENERATOR, "python.perimeter.post_process.hairy_object"});
    Test::Plugins::run_print_step(Steps::StepGeneratePerimeter::run_step, host, print);
    Test::Plugins::run_print_step(Steps::StepPostPerimeterGeneration::run_step, host, print);
    REQUIRE(print.object(0).layer_count() >= 6);
    for (size_t idx : {0u, 5u}) {
        CAPTURE(idx);
        const Layer &layer = print.object(0).layer(idx);
        REQUIRE(layer.islands().size() == 1);
        const LayerSliceIsland &island = layer.island(0);
        // Differing margins on the layer trigger the per-region mask path; this test uses a shared island.
        // Assertions check hairs near the moved left wall, not the narrower right mask.
        REQUIRE(island.regions().size() == 2);
        std::vector<double> offsets;
        for (const LayerRegion *region : island.regions())
            offsets.push_back(region->region().config().option("xy_size_compensation")->get_float());
        CHECK(std::abs(offsets[0] - offsets[1]) == Approx(0.1));
        size_t row = 0;
        for (const LayerRegionIsland &region : island.regions_islands())
            if (region.has_extrusion(LayerRegionIsland::PERIMETERS))
                for (const ExtrusionEntity *entity : region.extrusion(LayerRegionIsland::PERIMETERS).entities())
                    if (entity->has_role(ExtrusionRole::ThinWall))
                        for (const ExtrusionEntityUPtr &hair : entity->children())
                            if (hair->first_point().x() < 0 && hair->first_point().y() - island.get_bounding_box().min.y() <= SCALED_EPSILON)
                                ++row;
        CHECK(row >= 7);
    }
}

// Export a painted box for each setting. Check Thin wall presence in every case, and
// hair length and count ratios for the default, long-hair and dense-hair cases.
TEST_CASE("HairyObject exports painted STL walls", "[plugins][perimeter][hairy-object][python][plugin-e2e]")
{
    using namespace Slic3r;
    namespace E2E = Test::PluginE2E;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Orchestrator &host = Orchestrator::instance();
    DynamicPrintConfig baseline = DynamicPrintConfig::full_print_config();
    baseline.set_deserialize_strict({
        {"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"hairy_object_hair_length", "1"}, {"hairy_object_hair_density", "1"},
        {"step_gcode_plugin", "gcode.printing_plan_file_writer"}, {"gcode_flavor", "marlin2"}
    });
    baseline.set_deserialize_strict(Steps::plugin_exclusive_group_option_key(host, STEP_ORDERING, "ordering.extrusion_tree"),
                                    "ordering.extrusion_tree.advanced");
    const std::vector<E2E::Domain> domains = {
        {{"hairy_object_hair_length"}, {{"zero length", {{"hairy_object_hair_length", "0"}}},
                                        {"long hairs", {{"hairy_object_hair_length", "2"}}}}},
        {{"hairy_object_hair_density"}, {{"zero density", {{"hairy_object_hair_density", "0"}}},
                                         {"dense hairs", {{"hairy_object_hair_density", "4"}}}}},
        {{"xy_size_compensation"}, {{"grow", {{"xy_size_compensation", "0.1"}}},
                                    {"shrink", {{"xy_size_compensation", "-0.1"}}}}},
        {{"first_layer_size_compensation", "first_layer_size_compensation_layers"},
            {{"fade", {{"first_layer_size_compensation", "-0.1"}, {"first_layer_size_compensation_layers", "3"}}}}},
        {{"raft_layers"}, {{"raft", {{"raft_layers", "1"}}}}},
        {{"perimeter_extruder", "nozzle_diameter", "min_layer_height", "max_layer_height",
          "filament_diameter", "extrusion_multiplier"},
            {{"second nozzle", {{"perimeter_extruder", "2"}, {"nozzle_diameter", "0.4,0.6"},
                                {"min_layer_height", "5%,5%"}, {"max_layer_height", "75%,75%"},
                                {"filament_diameter", "1.75,1.75"}, {"extrusion_multiplier", "1,1"}}}}}
    };
    const std::vector<E2E::Case> cases = E2E::linear_cases(host, {"python.perimeter.post_process.hairy_object"}, baseline, domains);
    const TriangleMesh mesh = E2E::stl_round_trip(TriangleMesh(its_make_cube(8., 8., 1.2)));
    double default_length = 0.;
    size_t default_count = 0;
    for (const E2E::Case &test : cases) {
        INFO(test.name);
        Model model;
        Print print;
        const DynamicPrintConfig config = E2E::apply_case(baseline, test);
        Test::init_print({mesh}, print, model, config);
        FacetsAnnotation &paint = print.object(0).model_object()->volumes.front()->facets_annotation_mutable(
            "perimeter.post_process.hairy_object.painting");
        // Cover all sides regardless of the triangle order after STL import.
        for (int i = 0; i < int(mesh.its.indices.size()); ++i)
            paint.set_triangle_from_string(i, "4");
        print.process();
        REQUIRE(print.object(0).layer_count() > 0);
        // Try to remove the G-code file and its .tmp companion after reading or on exception.
        const boost::filesystem::path path = Test::GCode::temporary_gcode_path();
        std::string code;
        try {
            code = Test::GCode::read_text_file(host.export_gcode_cli(print, path.string()));
            Test::GCode::remove_output_pair(path);
        } catch (...) {
            Test::GCode::remove_output_pair(path);
            throw;
        }
        CHECK(code.find("G1 ") != std::string::npos);
        CHECK(code.find(" E") != std::string::npos);
        const bool enabled = config.opt_float("hairy_object_hair_length") > 0. && config.opt_float("hairy_object_hair_density") > 0.;
        CHECK((code.find("Thin wall") != std::string::npos) == enabled);
        // Each hair is a one-segment path. Count positive-E XY moves under the last
        // "TYPE:Thin wall" marker as a hair-count indicator.
        bool thin_wall = false;
        double length = 0.;
        size_t count = 0;
        GCodeReader reader;
        reader.parse_buffer(code, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
            if (line.comment().rfind("TYPE:", 0) == 0)
                thin_wall = line.comment() == "TYPE:Thin wall";
            if (thin_wall && line.extruding(state) && line.dist_XY(state) > 0.) {
                length += line.dist_XY(state);
                ++count;
            }
        });
        if (test.name == "default") {
            REQUIRE(count > 0);
            default_length = length;
            default_count = count;
            CHECK(default_length == Approx(default_count));
        } else if (test.name == "long hairs")
            CHECK(length == Approx(2 * default_length).epsilon(0.02));
        else if (test.name == "dense hairs") {
            // Both densities keep two layers on this short model, while the higher density
            // packs about 2.4 times more samples along the contour (accepted range 2.5..3).
            CHECK(count >= default_count * 2.5);
            CHECK(count <= default_count * 3);
        }
    }
}

TEST_CASE("Python HairyObject plugin is available to perimeter tests", "[plugins][perimeter][hairy-object][python]")
{
    // This smoke test keeps the Python plugin fixture honest: the CMake target
    // copies the source plugin into the runtime folder, then the test bootstrap
    // loads it beside the other Python examples.
    REQUIRE(Slic3r::Test::Plugins::python_plugin_test_runtime_available());
}

#endif
