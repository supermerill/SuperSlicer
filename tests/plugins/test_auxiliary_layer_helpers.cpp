/*
Test auxiliary-layer construction, region assignment and public geometry views
against the owning Print. Box models distinguish the default, part-override,
modifier and ignored negative-volume cases at the chosen Z. Tests build auxiliary
regions and compare their assignments and areas, then check surface transfer and
native slice/island reconstruction. These checks cover publication as well as
the geometry that remains owned by the Print. The mesh-mask error test checks
that an incomplete auxiliary layer is removed while existing layers remain.

A supported roof is fully processed to obtain object and support islands. Its
C getter must borrow exactly the native perimeter-slice collection, and the C++
view must expose that same handle and size. Object collections must include a
non-empty example; support collections must stay empty. These are filled XY
areas for travel boundaries, not extrusion paths.

Test scenes
|-- box models: check default/override/modifier assignment and that negative volumes
|   do not further clip the supplied subject
|-- generic and print-level auxiliary layers: check ownership and region helpers
|-- mesh-mask error: check exception propagation and removal of only the new layer
|-- surface publication: check transfer, clearing and rejection on object layers
|-- layer-height ranges: check every configured range
|-- native island writes: compare slices, islands, infill areas and bounding boxes
|-- overlap detachment
|   |-- build_up_down_graph(): link consecutive auxiliary test layers
|   |-- detach_overlap_links(): clear only affected neighbor references
|   |-- set_islands(): replace islands and clear affected neighbor references
|   |-- object_remove_auxiliary_layer(): remove one layer and clear affected neighbor references
|   `-- remove_auxiliary_layers(): count selections and verify survivor order
`-- supported roof: compare C/C++ borrowed perimeter slices with native collections
*/
#include <catch2/catch.hpp>

#include <array>

#include "plugin_test_helpers.hpp"
#include "test_data.hpp"

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/internal/LayerAccess.hpp"
#include "libslic3r/Api/internal/LayerIslandAccess.hpp"
#include "libslic3r/Api/plugin/cpp/AuxiliaryLayerHelpers.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/SurfaceViews.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Config/ConfigOption.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/NativeAdhesionLayerHelpers.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"
#include "libslic3r/PrintRegion.hpp"
#include "libslic3r/Steps/StepLayerHeightGeneration.hpp"
#include "libslic3r/Steps/StepPostSlicing.hpp"
#include "libslic3r/Steps/StepSlicing.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <cmath>
#include <set>
#include <vector>

namespace {

using namespace Slic3r;

struct Box
{
    double min_x = 0.;
    double min_y = 0.;
    double min_z = 0.;
    double max_x = 0.;
    double max_y = 0.;
    double max_z = 0.;
};

/*
The tests use explicit boxes instead of the canned cube fixture because
auxiliary-layer masks are evaluated at one Z. Controlling the box extents keeps
the expected mask relationships obvious: a small modifier box is visibly inside
the large model-part box.
*/
TriangleMesh make_box(const Box &box)
{
    std::vector<Vec3f> vertices = {
        {float(box.min_x), float(box.min_y), float(box.min_z)},
        {float(box.max_x), float(box.min_y), float(box.min_z)},
        {float(box.max_x), float(box.max_y), float(box.min_z)},
        {float(box.min_x), float(box.max_y), float(box.min_z)},
        {float(box.min_x), float(box.min_y), float(box.max_z)},
        {float(box.max_x), float(box.min_y), float(box.max_z)},
        {float(box.max_x), float(box.max_y), float(box.max_z)},
        {float(box.min_x), float(box.max_y), float(box.max_z)}
    };
    std::vector<Vec3i32> faces = {
        {0, 2, 1}, {0, 3, 2},
        {4, 5, 6}, {4, 6, 7},
        {0, 1, 5}, {0, 5, 4},
        {1, 2, 6}, {1, 6, 5},
        {2, 3, 7}, {2, 7, 6},
        {3, 0, 4}, {3, 4, 7}
    };
    return TriangleMesh(std::move(vertices), std::move(faces));
}

DynamicPrintConfig print_config()
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"layer_height", "1"},
        {"first_layer_height", "1"},
        {"fill_density", "20%"},
        {"support_material", "0"}
    });
    return config;
}

ModelVolume *add_volume(ModelObject &object, TriangleMesh &&mesh, ModelVolumeType type)
{
    ModelVolume *volume = object.add_volume(std::move(mesh), type, false);
    volume->set_type(type);
    return volume;
}

DynamicPrintConfig fill_density_config(const char *value)
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();

    DynamicPrintConfig config;
    config.set_deserialize_strict({{"fill_density", value}});
    return config;
}

Model make_auxiliary_region_model(bool part_has_region_override, bool with_modifier, bool with_negative)
{
    Model model;
    ModelObject *object = model.add_object();
    object->name = "auxiliary_layer_regions.stl";

    ModelVolume *part = add_volume(*object, make_box({-10., -10., 0., 10., 10., 10.}), ModelVolumeType::MODEL_PART);
    if (part_has_region_override)
        part->config.assign_config(fill_density_config("80%"));

    if (with_modifier) {
        ModelVolume *modifier =
            add_volume(*object, make_box({-4., -4., 0., 4., 4., 10.}), ModelVolumeType::PARAMETER_MODIFIER);
        modifier->config.assign_config(fill_density_config("90%"));
    }

    if (with_negative)
        add_volume(*object, make_box({-3., -3., 0., 3., 3., 10.}), ModelVolumeType::NEGATIVE_VOLUME);

    object->add_instance();
    return model;
}

void init_print_from_model(Model &model, Print &print)
{
    DynamicPrintConfig config = print_config();
    model.center_instances_around_point({100, 100});
    for (ModelObject &object : model.objects()) {
        object.ensure_on_bed();
        print.auto_assign_extruders(&object);
    }
    print.apply(model, config);
    print.validate();
    print.set_status_silent();
}

void run_until_sliced(Print &print)
{
    Orchestrator &orchestrator = Orchestrator::instance();
    Slic3r::Test::Plugins::run_print_step(Steps::StepLayerHeightGeneration::run_step, orchestrator, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepSlicing::run_step, orchestrator, print);
    Slic3r::Test::Plugins::run_print_step(Steps::StepPostSlicing::run_step, orchestrator, print);
}

ExPolygon shifted_copy(const ExPolygon &source, coord_t dx)
{
    ExPolygon shifted = source;
    shifted.translate(Point(dx, 0));
    return shifted;
}

slic3r_api::Print print_view(Print &print)
{
    return slic3r_api::Print(reinterpret_cast<const print_handle *>(&print));
}

slic3r_api::Object object_view(PrintObject &object)
{
    return slic3r_api::Object(reinterpret_cast<const object_handle *>(&object));
}

slic3r_api::ExPolygonCollection expolygons_view(const ExPolygons &expolygons)
{
    return slic3r_api::ExPolygonCollection(reinterpret_cast<const expolygon_collection_handle *>(&expolygons));
}

double area_mm2(const ExPolygons &areas)
{
    return unscaled(unscaled(std::abs(area(areas))));
}

ExPolygon rectangle_expolygon(const double min_x, const double min_y, const double max_x, const double max_y)
{
    return ExPolygon(Polygon({
        Point(scale_i(min_x), scale_i(min_y)),
        Point(scale_i(max_x), scale_i(min_y)),
        Point(scale_i(max_x), scale_i(max_y)),
        Point(scale_i(min_x), scale_i(max_y))
    }));
}

} // namespace

TEST_CASE("PrintApply keeps region zero as object default fallback",
          "[plugins][auxiliary-layer][regions]")
{
    Model model = make_auxiliary_region_model(true, false, false);
    Print print;
    init_print_from_model(model, print);

    const PrintObject &object = print.object(0);
    REQUIRE(object.num_printing_regions() >= 2);

    /*
    The only model part overrides fill_density, so older region creation could
    make that model-part region index zero. Auxiliary layers need index zero to
    stay the object default region because it receives subject pixels outside
    all model-part/modifier masks.
    */
    CHECK(object.printing_region(0).config().fill_density.value == Approx(20.));
}

TEST_CASE("Auxiliary layer C API creates mutable generic layers",
          "[plugins][auxiliary-layer][api]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, false);
    Print print;
    init_print_from_model(model, print);
    PrintObject &object = print.object(0);
    object.clear_auxiliary_layers();

    const object_handle *object_handle_value = reinterpret_cast<const object_handle *>(&object);
    layer_handle *layer_handle_value =
        object_add_auxiliary_layer(object_handle_value, scale_i(1.), scale_i(1.), scale_i(0.5));

    REQUIRE(layer_handle_value != nullptr);
    REQUIRE(object_count_auxiliary_layer(object_handle_value) == 1);
    CHECK(object_get_auxiliary_layer(object_handle_value, 0) == layer_handle_value);

    /*
    Auxiliary layers are generic plugin work layers. They start with regions
    matching the object's PrintRegions but no raw slices; a later helper or
    plugin writes geometry and recomputes islands explicitly.
    */
    Layer *layer = reinterpret_cast<Layer *>(layer_handle_value);
    CHECK(layer->regions().size() == object.num_printing_regions());
    CHECK(layer->lslices().empty());

    CHECK(object_remove_auxiliary_layer(object_handle_value, layer_handle_value) != 0);
    CHECK(object_count_auxiliary_layer(object_handle_value) == 0);
}

TEST_CASE("Layer views without an adjacent layer are invalid",
          "[plugins][auxiliary-layer][api]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, false);
    Print print;
    init_print_from_model(model, print);
    run_until_sliced(print);
    PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() > 1);
    const slic3r_api::Object view = object_view(object);

    // Object layers are linked to each other, except below the first and above the last one.
    const slic3r_api::Layer first = view.layer(0);
    const slic3r_api::Layer last = view.layer(view.layer_count() - 1);
    CHECK_FALSE(first.lower_layer().valid());
    CHECK(first.upper_layer().same_handle(view.layer(1)));
    CHECK(view.layer(1).lower_layer().same_handle(first));
    CHECK_FALSE(last.upper_layer().valid());

    // Support layers are auxiliary layers: even stacked, the host links none of them.
    const slic3r_api::Layer bottom = view.add_auxiliary_layer(scale_i(0.2), scale_i(0.2), scale_i(0.1));
    const slic3r_api::Layer top = view.add_auxiliary_layer(scale_i(0.2), scale_i(0.4), scale_i(0.3));
    for (const slic3r_api::Layer &layer : {bottom, top}) {
        CHECK_FALSE(layer.lower_layer().valid());
        CHECK_FALSE(layer.upper_layer().valid());
    }
}

TEST_CASE("Print auxiliary object owns print-level auxiliary layers outside object list",
          "[plugins][auxiliary-layer][api]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    const print_handle *print_handle_value = reinterpret_cast<const print_handle *>(&print);
    CHECK(print_count_object(print_handle_value) == 0);
    CHECK(print.auxiliary_object() == nullptr);

    object_handle *first_auxiliary_object = print_get_auxiliary_object(print_handle_value);
    object_handle *second_auxiliary_object = print_get_auxiliary_object(print_handle_value);
    REQUIRE(first_auxiliary_object != nullptr);
    CHECK(first_auxiliary_object == second_auxiliary_object);
    CHECK(print_count_object(print_handle_value) == 0);

    /*
    The hidden object is a normal auxiliary-layer owner. It has no object layers
    and no model instances, but it has one synthetic print instance and the
    fallback PrintRegion needed by object_add_auxiliary_layer().
    */
    CHECK(object_count_layer(first_auxiliary_object) == 0);
    CHECK(object_count_instance(first_auxiliary_object) == 1);
    REQUIRE(object_count_region(first_auxiliary_object) >= 1);

    layer_handle *layer_handle_value =
        object_add_auxiliary_layer(first_auxiliary_object, scale_i(1.), scale_i(1.), scale_i(0.5));
    REQUIRE(layer_handle_value != nullptr);
    CHECK(object_count_auxiliary_layer(first_auxiliary_object) == 1);
    CHECK(object_get_auxiliary_layer(first_auxiliary_object, 0) == layer_handle_value);

    print.clear();
    CHECK(print.auxiliary_object() == nullptr);
}

TEST_CASE("Auxiliary layer helper builds regions on print-level auxiliary object",
          "[plugins][auxiliary-layer][regions]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);

    const ExPolygons subject{ rectangle_expolygon(10., 10., 30., 30.) };
    slic3r_api::AuxiliaryLayerBuildResult result =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            storage,
            print_view(print),
            print_view(print).auxiliary_object(),
            expolygons_view(subject),
            scale_i(1.),
            scale_i(1.),
            scale_i(0.5));

    REQUIRE(result.created);
    const object_handle *auxiliary_object = print_get_auxiliary_object(reinterpret_cast<const print_handle *>(&print));
    REQUIRE(auxiliary_object != nullptr);
    CHECK(object_count_auxiliary_layer(auxiliary_object) == 1);

    const Layer &layer = *reinterpret_cast<const Layer *>(result.layer.handle());
    REQUIRE(layer.regions().size() >= 1);
    REQUIRE(!layer.lslices().empty());
    REQUIRE(!layer.islands().empty());
    CHECK(area_mm2(layer.lslices()) == Approx(area_mm2(subject)).epsilon(0.001));
}

TEST_CASE("Auxiliary layer helper splits subject into default, part and modifier regions",
          "[plugins][auxiliary-layer][regions]")
{
    Model model = make_auxiliary_region_model(true, true, false);
    Print print;
    init_print_from_model(model, print);
    run_until_sliced(print);

    PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() > 0);
    const Layer &source_layer = object.layer(0);
    REQUIRE(!source_layer.lslices().empty());

    ExPolygons subject = source_layer.lslices();
    const ExPolygons part_area = subject;
    subject.push_back(shifted_copy(source_layer.lslices().front(), scale_i(80.)));

    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    slic3r_api::AuxiliaryLayerBuildResult result =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            storage,
            print_view(print),
            object_view(object),
            expolygons_view(subject),
            source_layer.scaled_height(),
            source_layer.scaled_print_z(),
            scale_i(source_layer.slice_z));

    REQUIRE(result.created);
    REQUIRE(object.auxiliary_layer_count() == 1);

    const Layer &auxiliary_layer = object.auxiliary_layer(0);
    REQUIRE(auxiliary_layer.regions().size() == object.num_printing_regions());
    CHECK(!auxiliary_layer.lslices().empty());
    CHECK(auxiliary_layer.islands().size() == auxiliary_layer.lslices().size());

    const double full_subject_area = area_mm2(subject);
    ExPolygons raw_union;
    for (const LayerRegion &region : auxiliary_layer.regions())
        append(raw_union, region.get_raw_slices());
    CHECK(area_mm2(union_ex(raw_union)) == Approx(full_subject_area).epsilon(0.001));

    /*
    The shifted copy is outside every model volume. It must remain in region
    zero, while the real model-part slice is stolen by the model-part region
    and its central modifier area is stolen again by the modifier region.
    */
    CHECK(area_mm2(auxiliary_layer.region(0).get_raw_slices()) > 1.);
    CHECK(area_mm2(auxiliary_layer.region(0).get_raw_slices()) < area_mm2(subject));

    bool has_part_region = false;
    bool has_modifier_region = false;
    const double part_area_mm2 = area_mm2(part_area);
    for (size_t region_idx = 1; region_idx < auxiliary_layer.regions().size(); ++region_idx) {
        const double region_area = area_mm2(auxiliary_layer.region(region_idx).get_raw_slices());
        has_part_region = has_part_region || (region_area > part_area_mm2 * 0.5);
        has_modifier_region = has_modifier_region || (region_area > 1. && region_area < part_area_mm2 * 0.5);
    }
    CHECK(has_part_region);
    CHECK(has_modifier_region);
}

// Trigger a mesh slicing error after creating the new layer. Verify only the new layer is removed.
TEST_CASE("Auxiliary layer helper removes the new layer when region assignment throws",
          "[plugins][auxiliary-layer][regions]")
{
    Model model = make_auxiliary_region_model(true, false, false);
    Print print;
    init_print_from_model(model, print);

    PrintObject &object = print.object(0);
    const slic3r_api::Object view = object_view(object);
    const slic3r_api::Layer existing = view.add_auxiliary_layer(scale_i(1.), scale_i(1.), scale_i(0.5));
    REQUIRE(existing.valid());
    const size_t layer_count = object.auxiliary_layers().size();

    // Only the mesh slicer reads the closing radius; the host still creates the auxiliary layer.
    const_cast<PrintObjectConfig &>(object.config()).slice_closing_radius.value = -1.;
    PluginStorage storage;
    const ExPolygons subject{rectangle_expolygon(-2., -2., 2., 2.)};
    CHECK_THROWS_WITH(slic3r_api::build_auxiliary_layer_regions_from_subject(
                          reinterpret_cast<storage_handle *>(&storage), print_view(print), view,
                          expolygons_view(subject), scale_i(1.), scale_i(2.), scale_i(1.5)),
                      "The TriangleMesh slicing arguments are invalid.");
    REQUIRE(object.auxiliary_layers().size() == layer_count);
    CHECK(object_get_auxiliary_layer(view.handle(), 0) == existing.handle());
}

TEST_CASE("Auxiliary layer helper ignores negative volumes by default",
          "[plugins][auxiliary-layer][regions]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, true);
    Print print;
    init_print_from_model(model, print);
    run_until_sliced(print);

    PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() > 0);
    const Layer &source_layer = object.layer(0);
    REQUIRE(!source_layer.lslices().empty());

    PluginStorage plugin_storage;
    storage_handle *storage = reinterpret_cast<storage_handle *>(&plugin_storage);
    slic3r_api::AuxiliaryLayerBuildResult result =
        slic3r_api::build_auxiliary_layer_regions_from_subject(
            storage,
            print_view(print),
            object_view(object),
            expolygons_view(source_layer.lslices()),
            source_layer.scaled_height(),
            source_layer.scaled_print_z(),
            scale_i(source_layer.slice_z));

    REQUIRE(result.created);
    const Layer &auxiliary_layer = object.auxiliary_layer(0);

    /*
    The subject is already the geometry the plugin chose to print. A negative
    volume in the model may affect object slicing, but it must not punch a new
    hole in this auxiliary subject unless a future helper explicitly asks for
    that behavior.
    */
    ExPolygons raw_union;
    for (const LayerRegion &region : auxiliary_layer.regions())
        append(raw_union, region.get_raw_slices());
    CHECK(area_mm2(union_ex(raw_union)) == Approx(area_mm2(source_layer.lslices())).epsilon(0.001));
}

// Publish fill surfaces into an auxiliary island-region through the C API: replace, clear, and the refusal on an
// object layer (checked unchanged). Auxiliary editing is allowed through STEP_FINALIZE_SLICING and while idle.
TEST_CASE("Auxiliary fill-surface publication moves and clears but rejects object layers",
          "[plugins][auxiliary-layer][surface]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, false);
    Print print;
    init_print_from_model(model, print);
    print.process();
    PrintObject &object = print.object(0);
    REQUIRE_FALSE(object.layers().empty());
    REQUIRE_FALSE(object.layer(0).islands().empty());
    REQUIRE_FALSE(object.layer(0).island(0).regions_islands().empty());
    LayerRegionIsland &object_region = object.layer(0).island(0).regions_island(0);
    const size_t original_count = object_region.fill_surfaces().size();
    REQUIRE(original_count > 0);
    const SurfaceType original_type = object_region.fill_surfaces().at(0).surface_type;

    // Build an auxiliary layer with one island, then create its island-region.
    const ExPolygon area = rectangle_expolygon(0., 0., 4., 4.);
    const ExPolygons subject{area};
    PluginStorage storage;
    const slic3r_api::AuxiliaryLayerBuildResult built = slic3r_api::build_auxiliary_layer_regions_from_subject(
        reinterpret_cast<storage_handle *>(&storage), print_view(print), object_view(object),
        expolygons_view(subject), scale_i(0.2), scale_i(0.2), scale_i(0.1));
    REQUIRE(built.created);
    layer_handle *layer = object_get_auxiliary_layer(reinterpret_cast<const object_handle *>(&object), 0);
    layer_region_island_handle *region = layer_island_get_or_create_region_island(
        layer_get_island_mutable(layer, 0), nullptr, 0, 0);
    REQUIRE(region != nullptr);
    slic3r_api::StoredSurfaceCollection surfaces(reinterpret_cast<storage_handle *>(&storage));
    const slic3r_api::ExPolygon surface_area(reinterpret_cast<const expolygon_handle *>(&area));
    const raw_surface_type type = slic3r_api::srf_type().internal().sparse().raw();

    // Replace: the source is emptied and the destination holds exactly one surface, in every editable state.
    struct RunningStep {
        Print &print;
        // Restore idle access even if an assertion stops the loop.
        ~RunningStep() { print.set_running_step(STEP_NONE); }
    } reset{print};
    for (slicing_step_t step : {STEP_SUPPORT, STEP_FINALIZE_SLICING, STEP_NONE}) {
        print.set_running_step(step);
        surfaces.append(surface_area, type);
        REQUIRE(layer_region_island_set_fill_surfaces(region, surfaces.mutable_handle()) == 1);
        CHECK(surfaces.empty());
        CHECK(layer_region_island_count_fill_surface(region) == 1);
        CHECK(surface_get_type(layer_region_island_get_fill_surface(region, 0)) == type);
    }

    // Clear with a null source.
    REQUIRE(layer_region_island_set_fill_surfaces(region, nullptr) == 1);
    CHECK(layer_region_island_count_fill_surface(region) == 0);

    // An island-region of an object layer is refused and neither side changes; so is a null destination.
    surfaces.append(surface_area, type);
    CHECK(layer_region_island_set_fill_surfaces(reinterpret_cast<layer_region_island_handle *>(&object_region),
                                                surfaces.mutable_handle()) == 0);
    CHECK(object_region.fill_surfaces().size() == original_count);
    CHECK(object_region.fill_surfaces().at(0).surface_type == original_type);
    CHECK(surfaces.size() == 1);
    CHECK(layer_region_island_set_fill_surfaces(nullptr, surfaces.mutable_handle()) == 0);
    CHECK(surfaces.size() == 1);
}

// Three height ranges of one object each override fill_density: PrintApply must create a printing region for every
// range. Before the fix, LayerRanges::assign ignored every range after the first one.
TEST_CASE("PrintApply applies every layer height range", "[plugins][regions][layer-ranges]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, false);
    // Every range config carries a layer height within the printer limits, which the height profile reads.
    const auto range_config = [](const char *density) {
        DynamicPrintConfig config = fill_density_config(density);
        config.set_deserialize_strict("layer_height", "0.2");
        return config;
    };
    for (ModelObject &object : model.objects()) {
        object.layer_config_ranges[t_layer_height_range(0., 3.)].assign_config(range_config("10%"));
        object.layer_config_ranges[t_layer_height_range(3., 6.)].assign_config(range_config("40%"));
        object.layer_config_ranges[t_layer_height_range(6., 9.)].assign_config(range_config("70%"));
    }
    Print print;
    init_print_from_model(model, print);

    const PrintObject &object = print.object(0);
    std::set<long> densities;
    for (size_t idx = 0; idx < object.num_printing_regions(); ++idx)
        densities.insert(std::lround(object.printing_region(idx).config().fill_density.value));
    CHECK(densities.count(10) == 1);
    CHECK(densities.count(40) == 1);
    CHECK(densities.count(70) == 1);
}

TEST_CASE("Layer native island writes publish consistent slices, islands and infill areas",
          "[plugins][auxiliary-layer][islands]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Model model = make_auxiliary_region_model(false, false, false);
    Print print;
    init_print_from_model(model, print);
    run_until_sliced(print);

    PrintObject &object = print.object(0);
    // Main-layer islands are frozen after post-slicing (m_islands_locked), so the native writes would assert; use a fresh auxiliary layer.
    Layer &layer = object.add_auxiliary_layer(0, scale_i(0.2), scale_i(0.2));

    // set_islands: lslices equals the input and each island matches its input element, in order.
    const ExPolygons input{
        rectangle_expolygon(0., 0., 10., 10.),
        rectangle_expolygon(20., 0., 30., 5.),
        rectangle_expolygon(40., 0., 45., 15.)
    };
    ExPolygons source = input;
    ApiInternal::LayerAccess::set_islands(layer, std::move(source));
    REQUIRE(layer.lslices() == input);
    REQUIRE(layer.islands().size() == input.size());
    for (size_t idx = 0; idx < input.size(); ++idx) {
        CHECK(layer.island(idx).get_slice() == input[idx]);
        CHECK(layer.island(idx).get_bounding_box() == get_extents(input[idx]));
    }

    // recompute_slices_from_islands: lslices equals the islands' slices, in order.
    ApiInternal::LayerIslandAccess::slice_mutable(layer.island(1)) = rectangle_expolygon(50., 0., 60., 10.);
    ApiInternal::LayerAccess::recompute_slices_from_islands(layer);
    REQUIRE(layer.lslices().size() == input.size());
    for (size_t idx = 0; idx < input.size(); ++idx)
        CHECK(layer.lslices()[idx] == layer.island(idx).get_slice());
    CHECK(layer.lslices()[0] == input[0]);
    CHECK(layer.lslices()[1] == rectangle_expolygon(50., 0., 60., 10.));
    CHECK(layer.lslices()[2] == input[2]);

    // set_infill_areas: the areas and their bounding boxes match.
    const ExPolygons areas{ rectangle_expolygon(1., 1., 4., 4.), rectangle_expolygon(5., 5., 9., 8.) };
    ExPolygons areas_source = areas;
    ApiInternal::LayerIslandAccess::set_infill_areas(layer.island(0), std::move(areas_source));
    CHECK(layer.island(0).infill_areas() == areas);
    REQUIRE(layer.island(0).infill_areas_bboxes().size() == areas.size());
    for (size_t idx = 0; idx < areas.size(); ++idx)
        CHECK(layer.island(0).infill_areas_bboxes()[idx] == get_extents(areas[idx]));
}

// Prove that link detachment, island replacement and layer removal clear reciprocal links across layers.
TEST_CASE("Auxiliary island edits detach reciprocal overlap links", "[plugins][auxiliary-layer][islands]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    PrintObject &object = print.mutable_auxiliary_object();
    const coord_t height = scale_i(0.2);
    const ExPolygons slices{rectangle_expolygon(0., 0., 10., 10.)};
    for (size_t idx = 0; idx < 5; ++idx) {
        Layer &layer = object.add_auxiliary_layer(idx, height, coord_t(idx + 1) * height);
        ApiInternal::LayerAccess::set_islands(layer, ExPolygons(slices));
        if (idx != 0)
            Layer::build_up_down_graph(object.auxiliary_layer(idx - 1), layer);
    }
    Layer &bottom = object.auxiliary_layer(0);
    Layer &middle = object.auxiliary_layer(1);
    Layer &above = object.auxiliary_layer(2);
    const Layer &next = object.auxiliary_layer(3);
    const Layer &top = object.auxiliary_layer(4);
    REQUIRE(bottom.island(0).overlaps_above.size() == 1);
    REQUIRE(middle.island(0).overlaps_below.size() == 1);
    REQUIRE(middle.island(0).overlaps_above.size() == 1);
    REQUIRE(above.island(0).overlaps_below.size() == 1);
    REQUIRE(bottom.island(0).overlaps_above.front().to == &middle.island(0));
    REQUIRE(middle.island(0).overlaps_below.front().to == &bottom.island(0));
    REQUIRE(middle.island(0).overlaps_above.front().to == &above.island(0));
    REQUIRE(above.island(0).overlaps_below.front().to == &middle.island(0));

    SECTION("Clear an island's links without destroying it") {
        middle.detach_overlap_links();
        CHECK(middle.island(0).overlaps_below.empty());
        CHECK(middle.island(0).overlaps_above.empty());
        CHECK(above.island(0).overlaps_below.empty());
        CHECK(object.auxiliary_layers().size() == 5);
    }
    SECTION("Replace the linked islands") {
        const ExPolygons replacement{rectangle_expolygon(1., 1., 9., 9.)};
        ApiInternal::LayerAccess::set_islands(middle, ExPolygons(replacement));
        REQUIRE(middle.islands().size() == 1);
        CHECK(middle.island(0).get_slice() == replacement.front());
        CHECK(middle.island(0).overlaps_below.empty());
        CHECK(middle.island(0).overlaps_above.empty());
        CHECK(above.island(0).overlaps_below.empty());
    }
    SECTION("Remove a linked layer through the C API") {
        REQUIRE(object_remove_auxiliary_layer(object_view(object).handle(),
                                              reinterpret_cast<layer_handle *>(&middle)) != 0);
        REQUIRE(object.auxiliary_layers().size() == 4);
        CHECK(&object.auxiliary_layer(1) == &above);
        CHECK(above.island(0).overlaps_below.empty());
        const layer_island_handle *above_island = reinterpret_cast<const layer_island_handle *>(&above.island(0));
        CHECK(layer_island_count_lower_island(above_island) == 0);
    }
    SECTION("Remove two linked layers while visiting each original layer once") {
        std::array<int, 5> visits{};
        remove_auxiliary_layers(object, [&visits](const Layer &layer) {
            ++visits.at(layer.id());
            return layer.id() == 1 || layer.id() == 2;
        });
        CHECK(visits == (std::array<int, 5>{1, 1, 1, 1, 1}));
        REQUIRE(object.auxiliary_layers().size() == 3);
        CHECK(&object.auxiliary_layer(0) == &bottom);
        CHECK(&object.auxiliary_layer(1) == &next);
        CHECK(&object.auxiliary_layer(2) == &top);
        CHECK(next.island(0).overlaps_below.empty());
    }

    CHECK(bottom.island(0).overlaps_above.empty());
    REQUIRE(next.island(0).overlaps_above.size() == 1);
    REQUIRE(top.island(0).overlaps_below.size() == 1);
    CHECK(next.island(0).overlaps_above.front().to == &top.island(0));
    CHECK(top.island(0).overlaps_below.front().to == &next.island(0));
}

// Slice a supported roof and compare borrowed collections with their owners after perimeter and support publication.
TEST_CASE("Island perimeter slices expose the exact published object and support domains",
          "[plugins][islands][perimeter-slices]")
{
    DynamicPrintConfig config = print_config();
    config.set_deserialize_strict({{"layer_height", "0.2"}, {"first_layer_height", "0.2"},
        {"support_material", "1"}, {"support_material_style", "grid"},
        {"support_material_contact_distance", "0.2"}, {"dont_support_bridges", "0"}});
    TriangleMesh mesh = make_box({0., 0., 0., 4., 8., 2.});
    mesh.merge(make_box({0., 0., 2., 12., 8., 2.6}));
    Model model;
    Print print;
    Slic3r::Test::init_print({mesh}, print, model, config);
    print.process();

    CHECK(layer_island_get_perimeter_slices(nullptr) == nullptr);
    bool saw_object = false;
    bool saw_support = false;
    std::vector<const Layer *> layers;
    for (const Layer &layer : print.object(0).layers())
        layers.push_back(&layer);
    for (const Layer &layer : print.object(0).auxiliary_layers())
        layers.push_back(&layer);
    for (const Layer *layer_ptr : layers) {
        const Layer &layer = *layer_ptr;
        const bool support = support_layer_role(layer).is_support();
        for (const LayerSliceIsland &island : layer.islands()) {
            const layer_island_handle *handle = reinterpret_cast<const layer_island_handle *>(&island);
            const expolygon_collection_handle *collection = layer_island_get_perimeter_slices(handle);
            REQUIRE(collection != nullptr);
            CHECK(reinterpret_cast<const ExPolygons *>(collection) == &island.get_perimeter_slices());
            CHECK(*reinterpret_cast<const ExPolygons *>(collection) == island.get_perimeter_slices());
            const slic3r_api::LayerIsland view(handle);
            CHECK(view.perimeter_slices().handle() == collection);
            CHECK(view.perimeter_slices().size() == island.get_perimeter_slices().size());
            if (support) {
                CHECK(island.get_perimeter_slices().empty());
                saw_support = true;
            } else if (!island.get_perimeter_slices().empty())
                saw_object = true;
        }
    }
    CHECK(saw_object);
    CHECK(saw_support);
}
