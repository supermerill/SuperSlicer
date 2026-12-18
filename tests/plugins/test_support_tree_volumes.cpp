#include "polygon_metrics_test_helpers.hpp"
#include "support_grid_test_helpers.hpp"
#include "support_tree_test_helpers.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/cpp/VolumeViews.hpp"
#include "libslic3r/Plugins/Support/Common/SupportParams.hpp"
#include "libslic3r/Plugins/Support/Tree/TreeElements.hpp"
#include "libslic3r/Plugins/Support/Tree/TreeGeometry.hpp"
#include "libslic3r/Plugins/Support/Tree/TreeSettings.hpp"
#include "libslic3r/Plugins/Support/Tree/TreeVolumes.hpp"

#include <algorithm>
#include <atomic>
#include <exception>
#include <mutex>
#include <random>
#include <stdexcept>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <boost/core/null_deleter.hpp>
#include <boost/log/core.hpp>
#include <boost/log/sinks/sync_frontend.hpp>
#include <boost/log/sinks/text_ostream_backend.hpp>
#include <boost/make_shared.hpp>
#include <boost/shared_ptr.hpp>

#include <oneapi/tbb/parallel_for.h>
#include <oneapi/tbb/task_arena.h>
#include <oneapi/tbb/task_group.h>

/* TreeVolumes tests. TreeVolumes caches the collision, avoidance, placeable and wall restriction areas that the tree routing reads.
   precalculate() fills the caches for the keys (radius, layer) a tree normally requests; any other key is computed when it is first
   requested, by whichever thread asks, while other threads read and fill the same caches. The tests check what that lazy path
   must guarantee:
   - an area computed on demand equals the one of a precalculated reference (deterministic, one thread);
   - the placeable areas of radius 0 are placeable areas also when nothing was precalculated;
   - a reference returned by a getter stays valid and unchanged when its cache grows to a later layer;
   - many threads requesting keys that are not precalculated all get the reference areas (stress test);
   - a lazy computation checks the cancellation of the context given to the constructor and throws PluginCancelled, also from a cancelled TBB group, without publishing a partial area;
   - the no-support zones: one box, a curved zone (cylinder) and two overlapping boxes are sliced like the native ones, within the
       resolution of the slicing, and enter the collision, while a support blocker stays out of it;
   - the volume helpers accept either a legacy context or a PluginCall, and
     produce the same slices for transformed, overlapping zones;
   - physical Z gaps include only closer object layers (within Z rounding tolerance), and model-root surfaces use the last layer
     at or below the bottom-gap boundary. A one-layer ledge makes these choices observable independently of branch routing.
   After precalculate(), a lazy computation logs an error line "Had to calculate ...". The tests capture the log to assert that a
   request really took the lazy path, so that they do not silently test the caches only.

       volume overload test
           |-- make_zone_print() -> prepare the scene with two transformed zones
           |-- slice_support_modifier_volume() -> slice one zone
           |-- slice_support_volumes() with supplied heights -> slice and unite both zones
           `-- slice_support_volumes() at object layer heights -> slice and unite both zones
       tests -> compare results across contexts, then stop the explicit call */

using namespace Slic3r;
namespace PM = Slic3r::Test::PolygonMetrics;
namespace SG = Slic3r::Test::SupportGrid;
namespace ST = Slic3r::Test::SupportTree;
namespace TF = Slic3r::TreeFamily;

namespace {
using Volumes = TF::TreeVolumes;

// Builds a sliced post with one thin ledge in the selected height band, then checks a probe point under the ledge only.
// Prints and polygon storage are local owners; slicing and allocation failures propagate to Catch.
void check_physical_gap_ledge(bool variable, double band_z, const char *uniform_gap = "0.25");

// Check a positive-XY collision ramp below a single-layer ledge, either in a thin band or next to the object's top.
void check_collision_ramp(bool virtual_top);

// Slices an owned post twice to place a one-layer ledge at a real slice Z, then checks a point under the ledge only against all collision and placeable
// windows. variable selects a thin/thick profile, band_z selects its band and uniform_gap supplies the uniform-case clearance in mm;
// slicing and allocation failures propagate to Catch.
void check_physical_gap_ledge(bool variable, double band_z, const char *uniform_gap)
{
    DynamicPrintConfig config = SG::config("tree", false, 3);
    config.set_deserialize_strict({{"support_material_xy_spacing", "0"},
        {"support_material_contact_distance", variable ? "0.2" : uniform_gap},
        {"support_material_bottom_contact_distance", variable ? "0.2" : uniform_gap}});
    const std::vector<coordf_t> profile = variable ?
        std::vector<coordf_t>{0., 0.05, 2., 0.05, 2.01, 0.3, 6., 0.3} : std::vector<coordf_t>{};
    Print seed;
    Model seed_model;
    if (variable)
        SG::init_print_with_profile(seed, seed_model, make_cube(2., 2., 6.), profile, config);
    else
        Test::init_print({make_cube(2., 2., 6.)}, seed, seed_model, config);
    SG::prefix(seed);
    size_t j = 0;
    while (j < seed.object(0).layer_count() && seed.object(0).layer(j).unscaled_print_z() < band_z)
        ++j;
    REQUIRE(j + 5 < seed.object(0).layer_count());
    TriangleMesh mesh = make_cube(2., 2., 6.);
    TriangleMesh ledge = make_cube(4., 2., 0.01);
    ledge.translate(0., 0., seed.object(0).layer(j).slice_z - 0.005);
    mesh.merge(ledge);
    Print print;
    Model model;
    if (variable)
        SG::init_print_with_profile(print, model, std::move(mesh), profile, config);
    else
        Test::init_print({mesh}, print, model, config);
    SG::prefix(print);
    const PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() == seed.object(0).layer_count());
    const BoundingBox bounds = get_extents(object.layer(j).lslices());
    const Point probe(bounds.max.x() - scale_i(0.5), (bounds.min.y() + bounds.max.y()) / 2);
    const slic3r_api::Support::Common::SupportParams params = SG::params(print, object);
    const TF::TreeSettings settings = ST::tree_settings(print, object, params);
    REQUIRE(settings.support_rests_on_model);
    PluginStorage storage;
    const Test::SupportTree::SupportTestExecution execution;
    Volumes volumes(SG::object_view(object), SG::print_view(print), settings, SG::handle(storage), execution.call(), execution.token());
    size_t above_hits = 0, below_hits = 0, placeable_hits = 0;
    for (size_t layer = 0; layer < object.layer_count(); ++layer) {
        CAPTURE(variable, band_z, j, layer);
        // Only the ledge layer contains this point; the post is two millimetres narrower.
        bool object_contains = false;
        for (const ExPolygon &polygon : object.layer(layer).lslices())
            object_contains = object_contains || polygon.contains(probe);
        REQUIRE(object_contains == (layer == j));
        bool collision_contains = false;
        for (const Polygon &polygon : SG::native(volumes.getCollision(0, TF::LayerIndex(layer))))
            if (polygon.contains(probe))
                collision_contains = !collision_contains;
        const coord_t eps = scale_to_layer_coord(EPSILON);
        const bool expected = layer == j || (j > layer ?
            object.layer(j).scaled_bottom_z() + eps < object.layer(layer).scaled_print_z() + scale_to_layer_coord(params.gap_above) :
            object.layer(j).scaled_print_z() > object.layer(layer).scaled_bottom_z() - scale_to_layer_coord(params.gap_below) + eps);
        CHECK(collision_contains == expected);
        above_hits += expected && j > layer;
        below_hits += expected && j < layer;
        // The last surface at or below the physical bottom-gap boundary is the only possible model-root surface.
        int surface = -1;
        for (size_t below = 0; below < layer; ++below)
            if (object.layer(below).scaled_print_z() <= object.layer(layer).scaled_bottom_z() - scale_to_layer_coord(params.gap_below) + eps)
                surface = int(below);
        bool placeable_contains = false;
        for (const Polygon &polygon : SG::native(volumes.getPlaceableAreas(0, TF::LayerIndex(layer))))
            if (polygon.contains(probe))
                placeable_contains = !placeable_contains;
        CHECK(placeable_contains == (surface == int(j)));
        placeable_hits += placeable_contains;
    }
    REQUIRE(above_hits > 0);
    REQUIRE(below_hits > 0);
    REQUIRE(placeable_hits > 0);
    if (!variable) {
        // At h=0.2, gaps 0.08, 0.25 and 0.5 include respectively one, two and three neighbours on either side.
        const uint32_t count = std::string(uniform_gap) == "0.08" ? 1u : std::string(uniform_gap) == "0.5" ? 3u : 2u;
        for (size_t layer = 0; layer < object.layer_count(); ++layer) {
            CHECK(settings.z_distance_top_layers[layer] == count);
            CHECK(settings.z_distance_bottom_layers[layer] == std::min<size_t>(count, layer));
        }
        CHECK(above_hits == count);
        CHECK(below_hits == count);
        if (std::string(uniform_gap) == "0.08")
            CHECK(std::round(params.gap_above / 0.2) == 0.);
        if (std::string(uniform_gap) == "0.5")
            CHECK(std::round(params.gap_above / 0.2) == 3.);
    } else if (band_z < 2.) {
        // In the 0.05 band, gap=0.2 includes clearances 0, 0.05, 0.10, 0.15, but not 0.20.
        CHECK(settings.z_distance_top_layers[j] == 4);
        CHECK(settings.z_distance_bottom_layers[j] == 4);
    } else {
        // In the 0.3 band, only clearance zero is below gap=0.2.
        CHECK(settings.z_distance_top_layers[j] == 1);
        CHECK(settings.z_distance_bottom_layers[j] == 1);
    }
}

// Slices locally owned posts to put a ledge at one real slice Z, then probes between the correct ramp and a one-layer ramp.
// virtual_top selects uniform layers with a virtual extension; storage owns both comparison caches and failures reach Catch.
void check_collision_ramp(bool virtual_top)
{
    DynamicPrintConfig config = SG::config("tree", false, 3);
    config.set_deserialize_strict({{"support_material_xy_spacing", "0.4"},
        {"support_material_contact_distance", virtual_top ? "0.6" : "0.2"},
        {"support_material_bottom_contact_distance", virtual_top ? "0.6" : "0.2"}});
    const std::vector<coordf_t> profile{0., 0.05, 2., 0.05, 2.01, 0.3, 6., 0.3};
    Print seed;
    Model seed_model;
    if (virtual_top)
        Test::init_print({make_cube(2., 2., 6.)}, seed, seed_model, config);
    else
        SG::init_print_with_profile(seed, seed_model, make_cube(2., 2., 6.), profile, config);
    SG::prefix(seed);
    size_t j = virtual_top ? seed.object(0).layer_count() - 1 : 1;
    while (!virtual_top && seed.object(0).layer(j).unscaled_print_z() < 1.)
        ++j;
    TriangleMesh mesh = make_cube(2., 2., 6.);
    TriangleMesh ledge = make_cube(4., 2., 0.01);
    ledge.translate(0., 0., seed.object(0).layer(j).slice_z - 0.005);
    mesh.merge(ledge);
    Print print;
    Model model;
    if (virtual_top)
        Test::init_print({mesh}, print, model, config);
    else
        SG::init_print_with_profile(print, model, std::move(mesh), profile, config);
    SG::prefix(print);
    const PrintObject &object = print.object(0);
    REQUIRE(object.layer_count() == seed.object(0).layer_count());
    const TF::TreeSettings settings = ST::tree_settings(print, object, SG::params(print, object));
    const TF::LayerIndex layer = TF::LayerIndex(j - 1);
    REQUIRE(settings.z_distance_top_layers[layer] == (virtual_top ? 3u : 4u));
    if (virtual_top) {
        // 0.6 on 0.2 layers is the smallest simple gap whose near-top collision boundary differs when virtual layers are ignored.
        CHECK(settings.z_distance_top_layers[j] == 3);
        CHECK(settings.z_distance_top_layers[j - 2] == 3);
        CHECK(settings.z_distance_bottom_layers[j] == 3);
    }
    const coord_t radius = settings.min_radius;
    const coord_t xy = settings.xy_distance;
    REQUIRE(radius > 0);
    REQUIRE(xy > 0);
    const BoundingBox bounds = get_extents(object.layer(j).lslices());
    // At i=1, n=4 reaches 3xy/4 and n=3 reaches 2xy/3; n=1 reaches only xy/2. The radius shifts all boundaries equally.
    const coord_t extra = virtual_top ? 7 * xy / 12 : 5 * xy / 8;
    const Point probe(bounds.max.x() + radius + extra, (bounds.min.y() + bounds.max.y()) / 2);
    PluginStorage storage;
    const Test::SupportTree::SupportTestExecution execution;
    Volumes volumes(SG::object_view(object), SG::print_view(print), settings, SG::handle(storage), execution.call(), execution.token());
    bool correct_contains = false;
    for (const Polygon &polygon : SG::native(volumes.getCollision(radius, layer)))
        if (polygon.contains(probe))
            correct_contains = !correct_contains;
    CHECK(correct_contains);
    TF::TreeSettings truncated = settings;
    truncated.z_distance_top_layers[layer] = 1;
    Volumes one_layer(SG::object_view(object), SG::print_view(print), truncated, SG::handle(storage), execution.call(), execution.token());
    bool truncated_contains = false;
    for (const Polygon &polygon : SG::native(one_layer.getCollision(radius, layer)))
        if (polygon.contains(probe))
            truncated_contains = !truncated_contains;
    CHECK_FALSE(truncated_contains);
}

// Layers that precalculate() computes for the volumes under test, the layer at which they are requested (not precalculated), and the
// layers that precalculate() computes for the reference, which answers from its caches.
constexpr TF::LayerIndex precalculated_layers = 2;
constexpr TF::LayerIndex lazy_layer = 4;
constexpr TF::LayerIndex reference_layers = 8;

// Collects the text of the Boost.Log records emitted while it is alive, so a test can tell whether TreeVolumes took its lazy path.
class LogCapture {
    using Backend = boost::log::sinks::text_ostream_backend;
    using Sink    = boost::log::sinks::synchronous_sink<Backend>;
public:
    LogCapture()
    {
        boost::shared_ptr<Backend> backend = boost::make_shared<Backend>();
        backend->add_stream(boost::shared_ptr<std::ostream>(&m_text, boost::null_deleter()));
        backend->auto_flush(true);
        m_sink = boost::make_shared<Sink>(backend);
        boost::log::core::get()->add_sink(m_sink);
    }
    ~LogCapture() { boost::log::core::get()->remove_sink(m_sink); }
    LogCapture(const LogCapture &) = delete;
    LogCapture &operator=(const LogCapture &) = delete;

    // Number of times the text appears in the records captured so far.
    size_t count(const std::string &needle) const
    {
        // The sink writes into m_text under this lock.
        const Sink::locked_backend_ptr lock = m_sink->locked_backend();
        const std::string text = m_text.str();
        size_t found = 0;
        for (size_t at = text.find(needle); at != std::string::npos; at = text.find(needle, at + needle.size()))
            ++ found;
        return found;
    }

private:
    std::ostringstream      m_text;
    boost::shared_ptr<Sink> m_sink;
};

// The first object of a sliced print, with the tree settings read from it.
struct Scene {
    // The storage owns the areas of the volumes made from the scene, so it is declared first and destroyed last.
    PluginStorage    storage;
    Print            print;
    Model            model;
    TF::TreeSettings settings;
    Test::SupportTree::SupportTestExecution execution{&print};

    explicit Scene(bool build_plate_only = false, const char *xy_spacing = "3")
    {
        DynamicPrintConfig config = SG::config("tree", false, 3);
        config.set_deserialize_strict({{"support_material_xy_spacing", xy_spacing}});
        if (build_plate_only)
            config.set_deserialize_strict({{"support_material_buildplate_only", "1"}});
        Test::init_print({SG::slab(true)}, print, model, config);
        SG::prefix(print);
        settings = Slic3r::Test::SupportTree::tree_settings(print, print.object(0), SG::params(print, print.object(0)));
    }
    const PrintObject &object() const { return print.object(0); }
    // Build volumes over the first object, keeping the call and area storage in the scene.
    Volumes volumes() { return volumes(execution.token()); }

    // Keep the same worker execution while borrowing a combined stop source.
    Volumes volumes(slic3r_api::CancellationToken stop)
    { return Volumes(SG::object_view(object()), SG::print_view(print), settings, SG::handle(storage), execution.call(), stop); }
};

// One area that TreeVolumes can give: its kind and the arguments of the getter.
enum class Kind { Collision, Avoidance, Placeable, Wall };
struct Request {
    Kind                 kind;
    coord_t              radius;
    TF::LayerIndex       layer;
    Volumes::AvoidanceType type      = Volumes::AvoidanceType::Fast;
    bool                 to_model    = false;
};

// Calls the getter of the request.
const slic3r_api::StoredPolygonCollection &fetch(const Volumes &volumes, const Request &request)
{
    switch (request.kind) {
    case Kind::Collision: return volumes.getCollision(request.radius, request.layer);
    case Kind::Avoidance: return volumes.getAvoidance(request.radius, request.layer, request.type, request.to_model);
    case Kind::Placeable: return volumes.getPlaceableAreas(request.radius, request.layer);
    case Kind::Wall:      return volumes.getWallRestriction(request.radius, request.layer);
    }
    return volumes.getCollision(request.radius, request.layer);
}

// The start of the log line that the getter writes when it has to compute the request, with the radius rounded as the getter does.
std::string lazy_message(const Volumes &volumes, const Request &request)
{
    const std::string key = std::to_string(volumes.ceilRadius(request.radius)) + " and layer " + std::to_string(request.layer) + ",";
    switch (request.kind) {
    case Kind::Collision: return "Had to calculate collision at radius " + key;
    case Kind::Avoidance: return std::string(request.to_model ? "Had to calculate Avoidance to model at radius " : "Had to calculate Avoidance at radius ") + key;
    case Kind::Placeable: return "Had to calculate Placeable Areas at radius " + key;
    case Kind::Wall:      return "Had to calculate Wall restrictions at radius " + key;
    }
    return {};
}

// A readable form of the request for the failure messages.
std::string describe(const Request &request)
{
    static const char *const kinds[] = { "collision", "avoidance", "placeable", "wall restriction" };
    static const char *const types[] = { "slow", "fast safe", "fast" };
    std::string text = std::string(kinds[int(request.kind)]) + " radius " + std::to_string(request.radius) + " layer " + std::to_string(request.layer);
    if (request.kind == Kind::Avoidance)
        text += std::string(" ") + types[int(request.type)] + (request.to_model ? " to model" : " to plate");
    return text;
}

// The areas are computed by the same deterministic code from the same outlines, so equal areas have the same canonical rings (the
// rings are sorted and start at their smallest point, so that the order of a Clipper result does not matter).
using Rings = std::vector<ST::Ring>;
Rings rings(const slic3r_api::StoredPolygonCollection &area) { return ST::rings_of_view(area); }
bool same(const slic3r_api::StoredPolygonCollection &a, const slic3r_api::StoredPolygonCollection &b) { return rings(a) == rings(b); }
bool same(const slic3r_api::StoredPolygonCollection &a, const Rings &b) { return rings(a) == b; }
}

// Exercises one-layer ledges in thin and thick real-Z bands and in the conservative fractional-gap uniform case.
TEST_CASE("Tree collision and placeable windows respect physical Z gaps", "[plugins][support-tree-volumes][support-tree-physical-gap]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    check_physical_gap_ledge(true, 1.);
    check_physical_gap_ledge(true, 4.);
    check_physical_gap_ledge(false, 2.);
    check_collision_ramp(false);
    check_collision_ramp(true);
}

// Uniform windows and one-layer ledge collisions remain physical for gaps below half a layer and above a whole layer.
TEST_CASE("Tree windows include physical neighbours for small and large Z gaps", "[plugins][support-tree-volumes][support-tree-gap-sizes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const char *gap = GENERATE("0.08", "0.5");
    CAPTURE(gap);
    check_physical_gap_ledge(false, 2., gap);
}

// The no-support zones of the object are avoided like the object. The volumes slice them with the helper shared with the other
// support families, at the print resolution, where the native PrintObject::slice_support_volumes() uses the default resolution: a contour
// lies within the resolution of the native one, so the slices are compared with the native ones by the area between them, which is
// bounded by the perimeter times the resolution. The zone volumes stand beside the post, under the roof.
namespace {
// Slice the scene with helper meshes of the given type in object coordinates.
// When centered, each helper's placement is carried by its own volume transform.
// A supplied resolution overrides the print preset in millimetres.
void make_zone_print(Print &print, Model &model, const std::vector<TriangleMesh> &zones,
                      ModelVolumeType type = ModelVolumeType::NO_SUPPORT_ZONE, bool center_zones = false,
                      const char *resolution = nullptr);

// Create a box with its minimum corner at (x, y, z) in object coordinates.
TriangleMesh zone_box(double x, double y, double z, double sx, double sy, double sz);

void make_zone_print(Print &print, Model &model, const std::vector<TriangleMesh> &zones,
                      ModelVolumeType type, bool center_zones, const char *resolution)
{
    DynamicPrintConfig config = SG::config("tree", false, 3);
    config.set_deserialize_strict({{"support_material_xy_spacing", "3"}});
    if (resolution != nullptr)
        config.set_deserialize_strict("resolution", resolution);
    Test::init_print({SG::slab(true)}, print, model, config);
    if (! zones.empty()) {
        for (ModelObject &model_object : model.objects())
            for (const TriangleMesh &zone : zones)
                model_object.add_volume(TriangleMesh(zone), type, center_zones);
        print.apply(model, config);
        print.validate();
        print.set_status_silent();
    }
    SG::prefix(print);
}

// Compare all explicit support-volume overloads, then stop the call and check release.
TEST_CASE("Support volume overloads share geometry and honour the explicit call's stop",
          "[plugins][support-tree-volumes][tree-volumes]")
{
    namespace Common = slic3r_api::Support::Common;
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print print;
    Model model;
    make_zone_print(print, model, {zone_box(9., 2., 1., 3., 3., 2.), zone_box(11., 2., 1., 3., 3., 2.)},
                    ModelVolumeType::NO_SUPPORT_ZONE, true, "0.03125");
    Orchestrator &host = Orchestrator::instance();
    Plugin *plugin = host.get_plugin("support.demand.overhangs");
    REQUIRE(plugin != nullptr);
    Orchestrator::RunContext run;
    PluginExecution execution(host, *plugin, print, STEP_SUPPORT_DEMAND, run);
    const slic3r_api::PluginCall call(execution.handle());
    storage_handle *storage = call.storage();
    const slic3r_api::Object object = SG::object_view(print.object(0));
    const slic3r_api::Print print_view = SG::print_view(print);
    const raw_volume_type type = RAW_VOLUME_TYPE_NO_SUPPORT_ZONE;
    std::vector<slic3r_api::Volume> zones;
    for (uint32_t idx = 0; idx < object.volume_count(); ++idx)
        if (object.volume(idx).type() == type)
            zones.push_back(object.volume(idx));
    REQUIRE(zones.size() == 2);
    // The fourth column of the row-major matrix holds the translation.
    CHECK(zones[0].matrix().value[3] != zones[1].matrix().value[3]);
    const std::vector<float> zs = Common::layer_slice_zs(object);
    const c_mesh_slicing_params params = Common::support_modifier_slicing_params(print_view, object);
    const c_mesh_slicing_params inherited = Common::support_modifier_slicing_params(object);
    CHECK(params.resolution == 0.03125);
    CHECK(inherited.resolution == params.resolution);
    CHECK(inherited.mode == params.mode);
    CHECK(inherited.mode_below == params.mode_below);
    for (size_t i = 0; i < 16; ++i)
        CHECK(inherited.transform.value[i] == params.transform.value[i]);

    tbb::task_arena arena(1);
    arena.execute([&] {
        const auto single_call = Common::slice_support_modifier_volume(zones[0], zs, params, storage, call);
        const auto union_call = Common::slice_support_volumes(print_view, object, type, zs, storage, call);
        const auto object_call = Common::slice_support_volumes(print_view, object, type, storage, call);
        const std::vector<ExPolygons> native = print.object(0).slice_support_volumes(ModelVolumeType::NO_SUPPORT_ZONE);
        REQUIRE(native.size() == zs.size());
        REQUIRE(single_call.size() == zs.size());
        REQUIRE(union_call.size() == zs.size());
        REQUIRE(object_call.size() == zs.size());
        unsigned sliced_layers = 0;
        for (size_t layer = 0; layer < zs.size(); ++layer) {
            CAPTURE(layer);
            const auto &single = *reinterpret_cast<const ExPolygons *>(single_call[layer].handle());
            const auto &united = *reinterpret_cast<const ExPolygons *>(union_call[layer].handle());
            CHECK(PM::sym_diff_mm2(to_polygons(united), to_polygons(native[layer])) <= 1e-3);
            CHECK(united == *reinterpret_cast<const ExPolygons *>(object_call[layer].handle()));
            if (!united.empty()) {
                ++sliced_layers;
                CHECK(PM::mm2(area(single)) == Approx(9.).margin(0.05));
                CHECK(PM::mm2(area(united)) == Approx(15.).margin(0.05));
            }
        }
        CHECK(sliced_layers > 0);
    });
    const size_t before = storage_size(storage);
    execution.request_stop();
    CHECK_THROWS_AS(Common::slice_support_modifier_volume(zones[0], zs, params, storage, call), slic3r_api::PluginCancelled);
    CHECK_THROWS_AS(Common::slice_support_volumes(print_view, object, type, zs, storage, call), slic3r_api::PluginCancelled);
    CHECK_THROWS_AS(Common::slice_support_volumes(print_view, object, type, storage, call), slic3r_api::PluginCancelled);
    CHECK(storage_size(storage) == before);
}

// Slices the zone volumes of the print with the helper TreeVolumes uses, takes the union of the volumes layer by layer with the
// native clipper, and checks on every layer that the area between this union and the native slice_support_volumes() stays within
// the bound of the layer. The bound is 1e-3 mm2 when nothing is simplified (boxes: only rounding differs) and the perimeter times
// the resolution of the slicing when the outline is curved (the cleaning of the outline moves it by up to the resolution).
// Returns the number of layers that have a native slice.
size_t compare_zone_slices(const Print &print, storage_handle *run_storage, bool curved)
{
    size_t sliced_layers = 0;
    const slic3r_api::Object object = SG::object_view(print.object(0));
    const std::vector<ExPolygons> native = print.object(0).slice_support_volumes(ModelVolumeType::NO_SUPPORT_ZONE);
    const std::vector<float> zs = slic3r_api::Support::Common::layer_slice_zs(object);
    const c_mesh_slicing_params params = slic3r_api::Support::Common::support_modifier_slicing_params(SG::print_view(print), object);
    const ST::SupportTestExecution execution;
    const double resolution = scale_d(params.resolution);
    std::vector<Polygons> api(native.size());
    for (uint32_t idx = 0; idx < object.volume_count(); ++ idx) {
        if (object.volume(idx).type() != RAW_VOLUME_TYPE_NO_SUPPORT_ZONE)
            continue;
        const std::vector<slic3r_api::StoredExPolygonCollection> slices =
            slic3r_api::Support::Common::slice_support_modifier_volume(object.volume(idx), zs, params, run_storage, execution.call());
        REQUIRE(slices.size() == native.size());
        for (size_t layer_idx = 0; layer_idx < slices.size(); ++ layer_idx) {
            const slic3r_api::StoredPolygonCollection rings = TF::to_polygons(run_storage, slices[layer_idx]);
            append(api[layer_idx], SG::native(rings));
        }
    }
    for (size_t layer_idx = 0; layer_idx < native.size(); ++ layer_idx) {
        const Polygons native_rings = to_polygons(native[layer_idx]);
        const Polygons united = union_(api[layer_idx]);
        const double difference_mm2 = PM::sym_diff_mm2(united, native_rings);
        const double bound_mm2 = curved ? PM::mm2(total_length(native_rings) * resolution) : 1e-3;
        CAPTURE(layer_idx, difference_mm2, bound_mm2);
        CHECK(difference_mm2 <= bound_mm2);
        sliced_layers += native_rings.empty() ? 0 : 1;
    }
    return sliced_layers;
}
TriangleMesh zone_box(double x, double y, double z, double sx, double sy, double sz)
{
    TriangleMesh box = make_cube(sx, sy, sz);
    box.translate(x, y, z);
    return box;
}

// The collision of radius 0 on a layer, copied into the run storage, for the scene with the given helper volumes.
slic3r_api::StoredPolygonCollection zone_collision(storage_handle *run_storage, const std::vector<TriangleMesh> &zones, TF::LayerIndex layer,
                                                   ModelVolumeType type = ModelVolumeType::NO_SUPPORT_ZONE)
{
    Print print;
    Model model;
    make_zone_print(print, model, zones, type);
    const TF::TreeSettings settings = ST::tree_settings(print, print.object(0), SG::params(print, print.object(0)));
    const Test::SupportTree::SupportTestExecution execution(&print);
    Volumes volumes(SG::object_view(print.object(0)), SG::print_view(print), settings, run_storage, execution.call(), execution.token());
    slic3r_api::StoredPolygonCollection copy(run_storage);
    copy.copy_from(volumes.getCollision(0, layer));
    return copy;
}

}

// One box: its collision contains the collision of the object alone and is larger by the box.
TEST_CASE("No-support zones are part of the collision and support blockers are not", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    // The storage owns the collections below and the areas of the volumes, so it is declared first.
    PluginStorage storage;
    storage_handle *run_storage = SG::handle(storage);
    constexpr TF::LayerIndex layer = 8;
    const slic3r_api::StoredPolygonCollection without = zone_collision(run_storage, {}, layer);
    // The scene grows the object by the 3 mm XY distance, so the post reaches x = 7 on this layer, while a zone enters the
    // collision with its own outline (radius 0). A 3 x 3 mm zone at x = 9 to 12 does not touch the grown post, so the collision
    // gains exactly its 9 mm2.
    const slic3r_api::StoredPolygonCollection with = zone_collision(run_storage, { zone_box(9., 2., 1., 3., 3., 2.) }, layer);
    const double added_mm2 = PM::mm2(TF::polygons_area(with) - TF::polygons_area(without));
    CAPTURE(added_mm2);
    CHECK(added_mm2 == Approx(9.).margin(0.05));
    const slic3r_api::StoredPolygonCollection lost = TF::polygons_diff(run_storage, without, with);
    CHECK(PM::mm2(TF::polygons_area(lost)) < 1e-3);
    // A support blocker only removes support demand: the same box as a blocker leaves the collision of the object alone.
    const slic3r_api::StoredPolygonCollection blocked = zone_collision(run_storage, { zone_box(9., 2., 1., 3., 3., 2.) }, layer,
                                                                      ModelVolumeType::SUPPORT_BLOCKER);
    const slic3r_api::StoredPolygonCollection gained = TF::polygons_diff(run_storage, blocked, without);
    const slic3r_api::StoredPolygonCollection dropped = TF::polygons_diff(run_storage, without, blocked);
    CHECK(PM::mm2(TF::polygons_area(gained)) < 1e-3);
    CHECK(PM::mm2(TF::polygons_area(dropped)) < 1e-3);

    Print print;
    Model model;
    make_zone_print(print, model, { zone_box(5., 2., 1., 3., 3., 2.) });
    CHECK(compare_zone_slices(print, run_storage, false) > 0);
}

// A curved zone: the slices follow the native ones within the resolution along the whole contour.
TEST_CASE("Curved no-support zones are sliced within the resolution of the native slices", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    PluginStorage storage;
    Print print;
    Model model;
    TriangleMesh cylinder = make_cylinder(1.5, 2.);
    cylinder.translate(6.5, 4., 1.);
    make_zone_print(print, model, { cylinder });
    CHECK(compare_zone_slices(print, SG::handle(storage), true) > 0);
}

// Two overlapping zones are united: the slices equal the native union, and the collision equals the one of a single zone that
// has the shape of the two (the offset of the union is the union of the offsets for boxes, up to the resolution).
TEST_CASE("Overlapping no-support zones are united like the native ones", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    PluginStorage storage;
    storage_handle *run_storage = SG::handle(storage);
    constexpr TF::LayerIndex layer = 8;
    TriangleMesh first = zone_box(5., 2., 1., 3., 3., 2.);
    TriangleMesh second = zone_box(6.5, 3.5, 1., 3., 3., 2.);
    TriangleMesh both = first;
    both.merge(second);

    Print print;
    Model model;
    make_zone_print(print, model, { first, second });
    CHECK(compare_zone_slices(print, run_storage, false) > 0);

    const slic3r_api::StoredPolygonCollection two_volumes = zone_collision(run_storage, { first, second }, layer);
    const slic3r_api::StoredPolygonCollection one_volume = zone_collision(run_storage, { both }, layer);
    const slic3r_api::StoredPolygonCollection only_first = zone_collision(run_storage, { first }, layer);
    // The collision of the merged mesh and the one of the two volumes differ by rounding along the contour: perimeter x resolution.
    const double resolution = scale_d(SG::print_view(print).config().get("resolution").get_float());
    const double bound = PM::mm2(total_length(SG::native(one_volume)) * resolution);
    const slic3r_api::StoredPolygonCollection extra = TF::polygons_diff(run_storage, two_volumes, one_volume);
    const slic3r_api::StoredPolygonCollection missing = TF::polygons_diff(run_storage, one_volume, two_volumes);
    CHECK(PM::mm2(TF::polygons_area(extra)) <= bound);
    CHECK(PM::mm2(TF::polygons_area(missing)) <= bound);
    // The second zone counts: its part outside of the first one enlarges the collision.
    CHECK(PM::mm2(TF::polygons_area(two_volumes) - TF::polygons_area(only_first)) > 2.);
}
// The placeable areas of radius 0 are computed together with the collision of radius 0. A cold cache must not hand the collision back
// as placeable areas: the first call, a second call and the precalculated reference give the same areas.
TEST_CASE("Cold radius 0 placeable areas are placeable areas and not collisions", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);
    // A layer where the placeable areas exist and differ from the collision, so that mixing them up shows.
    TF::LayerIndex layer = -1;
    for (TF::LayerIndex idx = 2; idx <= reference_layers && layer < 0; ++ idx) {
        const slic3r_api::StoredPolygonCollection &placeable = reference.getPlaceableAreas(0, idx);
        if (placeable.size() > 0 && ! same(placeable, reference.getCollision(0, idx)))
            layer = idx;
    }
    REQUIRE(layer >= 0);
    const Rings expected  = rings(reference.getPlaceableAreas(0, layer));
    const Rings collision = rings(reference.getCollision(0, layer));

    Volumes cold = scene.volumes();
    const Rings first  = rings(cold.getPlaceableAreas(0, layer));
    const Rings second = rings(cold.getPlaceableAreas(0, layer));
    CHECK_FALSE(first == collision);
    CHECK(first == expected);
    CHECK(second == expected);
}

// Without resting on the model nobody places a branch on it, so no placeable area exists. The request still has to return, as it did
// before the placeable areas of radius 0 were re-read after their computation: it gives the collision.
TEST_CASE("Radius 0 placeable areas without resting on the model return the collision", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene(true);
    REQUIRE_FALSE(scene.settings.support_rests_on_model);
    Volumes volumes = scene.volumes();
    const Rings placeable = rings(volumes.getPlaceableAreas(0, lazy_layer));
    Volumes other = scene.volumes();
    CHECK(placeable == rings(other.getCollision(0, lazy_layer)));
}

// The caches promise that a returned reference stays valid while they grow. Hold one, ask the same cache for a later layer, which
// makes it grow, and check that the same object is still there with the same content.
TEST_CASE("References from the volume caches survive the growth of the cache", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const coord_t radius = scene.settings.branch_radius;
    const std::vector<Request> requests{
        Request{ Kind::Collision, radius, 1 },
        Request{ Kind::Avoidance, radius, 1 },
        Request{ Kind::Placeable, radius, 1 },
        Request{ Kind::Wall,      radius, 1 } };
    for (const Request &small : requests) {
        CAPTURE(describe(small));
        Request large = small;
        large.layer   = 6;
        Volumes volumes = scene.volumes();
        const slic3r_api::StoredPolygonCollection &held    = fetch(volumes, small);
        const slic3r_api::StoredPolygonCollection *address = &held;
        const Rings content = rings(held);
        // The later layer is not cached yet: the cache grows to hold it.
        fetch(volumes, large);
        const slic3r_api::StoredPolygonCollection &again = fetch(volumes, small);
        // The content is only read when the object is still the one that was returned: a destroyed one must not be touched.
        const bool stable = &again == address;
        CHECK(stable);
        if (stable)
            CHECK(rings(held) == content);
    }
}

// Builds soluble tree/organic collision masks at zero printed clearance and trims a probe strip 0.02--0.08 mm outside a cube;
// the strip stays printable while a 0.1 mm mask would remove it. Local print/storage own inputs and outputs; slicing, geometry
// and allocation failures reach Catch. The shared grid parameters retain the same zero clearance and configured line gap.
TEST_CASE("Soluble tree and organic masks allow support within 0.1 mm at zero XY clearance", "[plugins][support-tree-routing][tree-volumes][support-tree-xy-clearance]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    const char *style = GENERATE("tree", "organic", "grid");
    CAPTURE(style);
    DynamicPrintConfig config = SG::config(style, true, 3);
    config.set_deserialize_strict({{"support_material_xy_spacing", "0"}, {"support_material_spacing", "2.5"}});
    Print print;
    Model model;
    Test::init_print({make_cube(2., 2., 2.)}, print, model, config);
    SG::prefix(print);
    const PrintObject &object = print.object(0);
    const slic3r_api::Support::Common::SupportParams params = SG::params(print, object);
    REQUIRE(params.soluble);
    CHECK(params.gap_xy == 0);
    CHECK(params.base_spacing_gap == 2.5);
    if (std::string(style) == "grid") return;
    const TF::TreeSettings settings = ST::tree_settings(print, object, params);
    REQUIRE(settings.xy_distance == params.gap_xy);
    REQUIRE(settings.safe_step_distance == scale_i(0.1));
    const TF::LayerIndex layer = TF::LayerIndex(object.layer_count() / 2);
    const BoundingBox bounds = get_extents(object.layer(size_t(layer)).lslices());
    const coord_t y = (bounds.min.y() + bounds.max.y()) / 2;
    const Polygons probe{Polygon{Point(bounds.max.x() + scale_i(0.02), y - scale_i(0.1)),
        Point(bounds.max.x() + scale_i(0.08), y - scale_i(0.1)),
        Point(bounds.max.x() + scale_i(0.08), y + scale_i(0.1)),
        Point(bounds.max.x() + scale_i(0.02), y + scale_i(0.1))}};
    PluginStorage storage;
    const Test::SupportTree::SupportTestExecution execution;
    Volumes volumes(SG::object_view(object), SG::print_view(print), settings, SG::handle(storage), execution.call(), execution.token());
    const Polygons collision = SG::native(volumes.getCollision(0, layer));
    CHECK(intersection(probe, collision).empty());
    const Polygons printable = diff(probe, collision);
    CHECK(diff(probe, printable).empty());
    CHECK(diff(printable, probe).empty());
    CHECK(diff(probe, offset(collision, scale_i(0.1))).empty());
}

// At radius zero and zero printed XY clearance, 1.9 * max(radius, xy_distance) is below the can_move threshold of 0.5;
// avoidance cannot propagate and falls back to collision, independently of the safe-offset routing step.
// The request has to return: nothing used to be published for such a key, and the getter computed it again for ever.
TEST_CASE("The avoidance of a branch that cannot move is its collision", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene(false, "0");
    REQUIRE(scene.settings.xy_distance == 0);
    REQUIRE(1.9f * float(std::max(coord_t(0), scene.settings.xy_distance)) < 0.5f);
    for (Volumes::AvoidanceType type : { Volumes::AvoidanceType::Slow, Volumes::AvoidanceType::FastSafe, Volumes::AvoidanceType::Fast })
        for (bool to_model : { false, true }) {
            Request request{ Kind::Avoidance, 0, lazy_layer, type, to_model };
            CAPTURE(describe(request));
            // Nothing is precalculated, and radius 0 is not a key that precalculate() computes.
            Volumes volumes = scene.volumes();
            const slic3r_api::StoredPolygonCollection &avoidance = fetch(volumes, request);
            const slic3r_api::StoredPolygonCollection &collision = volumes.getCollision(0, lazy_layer);
            // To the model, the places where a branch can stand are free.
            const slic3r_api::StoredPolygonCollection expected = to_model ?
                TF::polygons_diff(SG::handle(scene.storage), collision, volumes.getPlaceableAreas(0, lazy_layer)) :
                TF::polygons_union(SG::handle(scene.storage), collision);
            if (type == Volumes::AvoidanceType::Fast)
                CHECK(same(avoidance, expected));
            else {
                // The slow and the holefree avoidances start from the holefree collision, which is not public: it contains the
                // plain collision.
                const slic3r_api::StoredPolygonCollection missing = TF::polygons_diff(SG::handle(scene.storage), expected, avoidance);
                CHECK(TF::polygons_area(missing) <= TF::sqr(scale_d(0.01)));
            }
        }
}

// With a branch diameter equal to the tip diameter, no radius is smaller than the branch radius, so precalculate() gives no key to the holefree collisions. An empty list of
// keys must be a no-op: its size is the grainsize of the TBB loop, which TBB rejects when it is not positive.
TEST_CASE("Precalculation without holefree collision keys completes", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Print            print;
    Model            model;
    DynamicPrintConfig config = SG::config("tree", false, 3);
    config.set_deserialize_strict({{"support_material_xy_spacing", "0"},
                                   {"support_tree_branch_diameter", "0.42"},
                                   {"support_tree_tip_diameter", "0.42"}});
    Test::init_print({SG::slab(true)}, print, model, config);
    SG::prefix(print);
    const TF::TreeSettings settings = Slic3r::Test::SupportTree::tree_settings(print, print.object(0), SG::params(print, print.object(0)));
    REQUIRE(settings.min_radius == settings.branch_radius);

    PluginStorage storage;
    const Test::SupportTree::SupportTestExecution execution(&print);
    Volumes volumes(SG::object_view(print.object(0)), SG::print_view(print), settings, SG::handle(storage), execution.call(), execution.token());
    volumes.precalculate(reference_layers);
    CHECK(volumes.getCollision(settings.branch_radius, 1).size() > 0);
}

// Every kind of area, requested for a layer that precalculate() did not compute (asserted from the log), equals the area of a
// reference that answers from its caches. One fresh volumes object per request, so that every request is lazy.
TEST_CASE("Areas computed on demand equal the precalculated areas", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const coord_t tip = scene.settings.min_radius, branch = scene.settings.branch_radius;
    std::vector<Request> requests;
    for (coord_t radius : { tip, branch }) {
        requests.push_back(Request{ Kind::Collision, radius, lazy_layer });
        requests.push_back(Request{ Kind::Wall,      radius, lazy_layer });
    }
    // Radius 0 is computed with the collisions, the other radii from it.
    for (coord_t radius : { coord_t(0), tip, branch })
        requests.push_back(Request{ Kind::Placeable, radius, lazy_layer });
    for (Volumes::AvoidanceType type : { Volumes::AvoidanceType::Slow, Volumes::AvoidanceType::FastSafe, Volumes::AvoidanceType::Fast })
        for (bool to_model : { false, true })
            requests.push_back(Request{ Kind::Avoidance, tip, lazy_layer, type, to_model });

    const LogCapture capture;
    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);
    for (const Request &request : requests) {
        CAPTURE(describe(request));
        const size_t lazy_before = capture.count("Had to calculate");
        const Rings expected = rings(fetch(reference, request));
        REQUIRE(capture.count("Had to calculate") == lazy_before);

        Volumes volumes = scene.volumes();
        volumes.precalculate(precalculated_layers);
        const std::string message = lazy_message(volumes, request);
        const size_t before = capture.count(message);
        const Rings actual = rings(fetch(volumes, request));
        // The request took the lazy path, otherwise the comparison would test the caches only.
        REQUIRE(capture.count(message) > before);
        CHECK(actual == expected);
    }
}

// Count polls across workers. Stop the actual execution at the chosen poll,
// or cancel its enclosing TBB group with or without also requesting a host stop.
struct CancelHost {
    Test::SupportTree::SupportTestExecution &execution;
    mutable std::atomic<int> calls{ 0 };
    std::atomic<int>  cancel_from{ 0 };
    tbb::task_group_context *group = nullptr;
    int               group_from = 0;
    bool              group_reports_cancel = false;

    // Borrow this counter and its execution until every worker returns.
    slic3r_api::CancellationToken token() const
    {
        return slic3r_api::CancellationToken(this, [](const void *context) {
            const CancelHost &host = *static_cast<const CancelHost *>(context);
            const int call = ++ host.calls;
            const int cancel_from = host.cancel_from.load();
            if (host.group != nullptr && call >= host.group_from) {
                host.group->cancel_group_execution();
                if (host.group_reports_cancel)
                    host.execution.stop();
            } else if (cancel_from > 0 && call >= cancel_from) {
                host.execution.stop();
            }
            return host.execution.call().cancelled();
        });
    }
};

// Concurrent cold requests share per-layer outline and placeable unions across radii; each worker owns its result slot,
// joined results match serial areas, and captured worker exceptions fail assertions on the test thread.
TEST_CASE("Lazy per-layer unions agree under concurrent radius requests", "[plugins][support-tree-volumes][support-layer-unions]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    std::vector<Request> requests;
    for (TF::LayerIndex layer : {1, 3, 5})
        for (coord_t radius : {scene.settings.min_radius, scene.settings.branch_radius}) {
            requests.push_back(Request{Kind::Collision, radius, layer});
            requests.push_back(Request{Kind::Placeable, radius, layer});
        }
    Volumes serial = scene.volumes();
    std::vector<Rings> expected;
    for (const Request &request : requests)
        expected.push_back(rings(fetch(serial, request)));
    Volumes concurrent = scene.volumes();
    std::vector<int> mismatches(4, 0);
    std::vector<std::exception_ptr> errors(4);
    // Each worker requests every key in a rotated order; areas and their storage outlive the joined loop.
    tbb::parallel_for(0, 4, [&](int worker) {
        try {
            for (size_t offset = 0; offset < requests.size(); ++offset) {
                const size_t idx = (offset + size_t(worker)) % requests.size();
                if (rings(fetch(concurrent, requests[idx])) != expected[idx])
                    ++mismatches[worker];
            }
        } catch (...) { errors[worker] = std::current_exception(); }
    });
    for (size_t worker = 0; worker < errors.size(); ++worker) {
        REQUIRE_FALSE(bool(errors[worker]));
        CHECK(mismatches[worker] == 0);
    }
}

// Host cancellation checks bracket outline union initialization and follow the radius-zero surface union inside call_once.
// The boolean operation itself exposes no cancellation hook; failures at these reachable boundaries must leave retries equal to serial areas.
TEST_CASE("Interrupted per-layer union initialization remains retryable", "[plugins][support-tree-volumes][support-layer-unions]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    for (Kind kind : {Kind::Collision, Kind::Placeable}) {
        const Request request{kind, scene.settings.branch_radius, 1};
        Volumes serial = scene.volumes();
        const Rings expected = rings(fetch(serial, request));
        CancelHost host{scene.execution};
        Volumes volumes = scene.volumes(host.token());
        if (kind == Kind::Placeable)
            volumes.getPlaceableAreas(0, 1);
        host.calls = 0;
        host.cancel_from = kind == Kind::Collision ? 2 : 1;
        REQUIRE_THROWS_AS(fetch(volumes, request), slic3r_api::PluginCancelled);
        host.cancel_from = 0;
        scene.execution.reset_stop();
        CHECK(rings(fetch(volumes, request)) == expected);
    }
}

// Requests for every kind of area on a layer that precalculate() does not compute. The Slow and FastSafe avoidances, which need the
// holefree collisions, are asked for the radius of a tip, as only the radii below the branch radius have holefree collisions.
std::vector<Request> lazy_requests(const TF::TreeSettings &settings)
{
    const coord_t tip = settings.min_radius, branch = settings.branch_radius;
    std::vector<Request> requests{
        Request{ Kind::Collision, branch, lazy_layer },
        Request{ Kind::Wall,      branch, lazy_layer },
        Request{ Kind::Placeable, branch, lazy_layer },
        Request{ Kind::Avoidance, branch, lazy_layer, Volumes::AvoidanceType::Fast, false },
        Request{ Kind::Avoidance, branch, lazy_layer, Volumes::AvoidanceType::Fast, true } };
    for (Volumes::AvoidanceType type : { Volumes::AvoidanceType::Slow, Volumes::AvoidanceType::FastSafe })
        for (bool to_model : { false, true })
            requests.push_back(Request{ Kind::Avoidance, tip, lazy_layer, type, to_model });
    return requests;
}

// The lazy computations check the context given to the constructor: a request for an area that precalculate() did not compute
// throws PluginCancelled once the host cancels, whatever the call at which it does. A computation cut at any point publishes no
// partial area: once the host stops cancelling, the same request returns the area of the reference.
TEST_CASE("A cancelled context interrupts the lazy computation of an area", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const std::vector<Request> requests = lazy_requests(scene.settings);

    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);

    for (const Request &request : requests) {
        CAPTURE(describe(request));
        const Rings expected = rings(fetch(reference, request));

        // Without cancellation, the request makes some number of checks.
        CancelHost counter{scene.execution};
        {
            Volumes volumes = scene.volumes(counter.token());
            volumes.precalculate(precalculated_layers);
            counter.calls = 0;
            CHECK(rings(fetch(volumes, request)) == expected);
        }
        const int total = counter.calls;
        REQUIRE(total > 1);

        // The host cancels from the k-th check on: the first checks always interrupt the request, a later one may find the request
        // done (the checks run on several threads, so their order varies): the request is cancelled exactly when the host had cancelled
        // by the time it ended (calls >= cancel_from). Either way no partial area is kept.
        for (const int from : { 1, 2, total / 4, total / 2, total - 1, total }) {
            CAPTURE(from, total);
            CancelHost host{scene.execution};
            Volumes volumes = scene.volumes(host.token());
            volumes.precalculate(precalculated_layers);
            host.calls = 0;
            host.cancel_from = std::max(from, 1);
            bool cancelled = false;
            try {
                fetch(volumes, request);
            } catch (const slic3r_api::PluginCancelled &) {
                cancelled = true;
            }
            if (from <= 2)
                CHECK(cancelled);
            CHECK(cancelled == (host.calls.load() >= host.cancel_from.load()));
            host.cancel_from = 0;
            scene.execution.reset_stop();
            CHECK(rings(fetch(volumes, request)) == expected);
        }
    }
}

// What a call ends with: no exception, the cancellation of the plugin, the error of a cancelled TBB group, or something else.
enum class Outcome { Returned, PluginCancelled, GroupCancelled, Other };
template<class Fn> Outcome outcome_of(Fn &&fn)
{
    try {
        fn();
    } catch (const slic3r_api::PluginCancelled &) {
        return Outcome::PluginCancelled;
    } catch (const std::runtime_error &) {
        return Outcome::GroupCancelled;
    } catch (...) {
        return Outcome::Other;
    }
    return Outcome::Returned;
}

// When the TBB group that runs a call is cancelled, TBB skips the parallel loops nested in the call without any exception. A getter
// whose computation is skipped must throw instead of reading its cache again, which misses again, forever (the stack overflows). The
// group is cancelled on purpose from inside a one-index parallel_for, on one thread, and the missing areas are requested there. In the
// first variant the host reports the cancellation too (PluginCancelled); in the second only the group is cancelled, as when another
// task of the group failed (the call must still end, with the error of the group). Outside the group the same volumes still work.
TEST_CASE("A TBB group that is cancelled interrupts the lazy computation of an area", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const std::vector<Request> requests = lazy_requests(scene.settings);

    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);

    for (const bool host_cancelled : { true, false }) {
        CAPTURE(host_cancelled);
        Volumes volumes = scene.volumes();
        volumes.precalculate(precalculated_layers);

        std::vector<Outcome> outcomes(requests.size(), Outcome::Returned);
        tbb::task_group_context group;
        tbb::parallel_for(0, 1, [&](int) {
            group.cancel_group_execution();
            if (host_cancelled)
                scene.execution.stop();
            for (size_t idx = 0; idx < requests.size(); ++ idx)
                outcomes[idx] = outcome_of([&] { fetch(volumes, requests[idx]); });
        }, group);
        scene.execution.reset_stop();

        for (size_t idx = 0; idx < requests.size(); ++ idx) {
            CAPTURE(describe(requests[idx]));
            CHECK(outcomes[idx] == (host_cancelled ? Outcome::PluginCancelled : Outcome::GroupCancelled));
            // Nothing partial was published: outside the cancelled group the area is the one of the reference.
            CHECK(rings(fetch(volumes, requests[idx])) == rings(fetch(reference, requests[idx])));
        }
    }
}

// The group may also be cancelled in the middle of a computation, by the k-th check of the host (a sibling task failing at any point):
// the loops already running are cut short, the later ones are skipped, and the request ends, either complete (the cancellation came
// after its last check) or by an exception, without hanging, crashing or publishing a partial area. A host that also reports the
// cancellation ends it with PluginCancelled; one that does not, with the error of the group. Outside the group the area is the one
// of the reference.
TEST_CASE("A TBB group that is cancelled during a lazy computation leaves no partial area", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const std::vector<Request> requests = lazy_requests(scene.settings);

    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);

    for (const Request &request : requests) {
        CAPTURE(describe(request));
        const Rings expected = rings(fetch(reference, request));

        // Without cancellation, the request makes some number of checks.
        CancelHost counter{scene.execution};
        {
            Volumes volumes = scene.volumes(counter.token());
            volumes.precalculate(precalculated_layers);
            counter.calls = 0;
            CHECK(rings(fetch(volumes, request)) == expected);
        }
        const int total = counter.calls;
        REQUIRE(total > 1);

        for (const bool host_reports : { true, false })
            for (const int from : { 1, 2, total / 4, total / 2, total - 1, total }) {
                CAPTURE(host_reports, from, total);
                tbb::task_group_context group;
                CancelHost host{scene.execution};
                Volumes volumes = scene.volumes(host.token());
                volumes.precalculate(precalculated_layers);
                host.calls = 0;
                host.group = &group;
                host.group_from = std::max(from, 1);
                host.group_reports_cancel = host_reports;
                Outcome outcome = Outcome::Returned;
                tbb::parallel_for(0, 1, [&](int) { outcome = outcome_of([&] { fetch(volumes, request); }); }, group);
                // The first checks always fall inside the computation, so it cannot have returned.
                if (from <= 2)
                    CHECK(outcome == (host_reports ? Outcome::PluginCancelled : Outcome::GroupCancelled));
                else
                    CHECK(outcome != Outcome::Other);
                if (! host_reports)
                    CHECK(outcome != Outcome::PluginCancelled);
                host.group = nullptr;
                scene.execution.reset_stop();
                CHECK(rings(fetch(volumes, request)) == expected);
            }
    }
}

// The routing can ask for the wider base of a branch near the build plate, and caches hold exactly the radii that precalculate()
// computes: the foot target of every layer where a branch can have it (its drawn radius reaches the branch radius, which the foot
// needs) must be covered, or the routing computes it on demand from its parallel loops.
TEST_CASE("Precalculation covers the wider base of a branch", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const LogCapture capture;
    constexpr TF::LayerIndex top_layer = 10;
    Volumes volumes = scene.volumes();
    volumes.precalculate(top_layer);
    size_t widened_layers = 0;
    for (TF::LayerIndex layer = 1; layer <= top_layer; ++ layer) {
        if (scene.settings.foot_target[layer] <= double(scene.settings.branch_radius) ||
            scene.settings.min_radius + scene.settings.path_gain(layer, top_layer - layer) < double(scene.settings.branch_radius))
            continue;
        const coord_t radius = coord_t(scene.settings.foot_target[layer]);
        ++ widened_layers;
        CAPTURE(layer, radius);
        const size_t lazy_before = capture.count("Had to calculate");
        volumes.getCollision(radius, layer);
        volumes.getAvoidance(radius, layer, Volumes::AvoidanceType::Fast, false);
        volumes.getAvoidance(radius, layer, Volumes::AvoidanceType::Fast, true);
        CHECK(capture.count("Had to calculate") == lazy_before);
    }
    // The scene has a base to cover on the layers considered.
    CHECK(widened_layers > 0);
}

// A merge is refused when the merged collision radius needs a higher cache step than both branches.
TEST_CASE("Tree merge is refused only when the merged radius crosses a higher cache step", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const Volumes volumes = scene.volumes();
    const coord_t low = scene.settings.branch_radius;
    const coord_t low_ceil = volumes.ceilRadius(low);
    // The first radius, in steps of 0.01 mm, that needs a higher cache step than the branch radius.
    coord_t high = low;
    while (volumes.ceilRadius(high) == low_ceil)
        high += scale_i(0.01);
    const coord_t high_ceil = volumes.ceilRadius(high);
    REQUIRE(high_ceil > low_ceil);
    // Within one step: a slightly larger merged radius in the same step is accepted.
    CHECK_FALSE(TF::merge_crosses_cache_step(volumes.ceilRadius(high - scale_i(0.01)), low_ceil, low_ceil));
    CHECK_FALSE(TF::merge_crosses_cache_step(low_ceil, low_ceil, low_ceil));
    // A higher step than both parents: refused.
    CHECK(TF::merge_crosses_cache_step(high_ceil, low_ceil, low_ceil));
    // One parent already in the higher step: accepted, from either side.
    CHECK_FALSE(TF::merge_crosses_cache_step(high_ceil, low_ceil, high_ceil));
    CHECK_FALSE(TF::merge_crosses_cache_step(high_ceil, high_ceil, low_ceil));
    // A smaller merged step is accepted too.
    CHECK_FALSE(TF::merge_crosses_cache_step(low_ceil, high_ceil, high_ceil));
}

namespace {
// The steps of the table of cache radii from the first one up to max_radius, read through ceilRadius().
std::vector<coord_t> cache_steps(const Volumes &volumes, const coord_t max_radius)
{
    std::vector<coord_t> steps;
    for (coord_t step = volumes.ceilRadius(1); step <= max_radius; step = volumes.ceilRadius(step + 1))
        steps.push_back(step);
    return steps;
}

// Settings of the scene with the radius of the foot on the build plate replaced. Only the table of cache radii follows it: the
// foot targets and the other per-layer values of the settings keep the original foot.
TF::TreeSettings with_bp_radius(const TF::TreeSettings &settings, const coord_t bp_radius)
{
    TF::TreeSettings changed = settings;
    changed.bp_radius = bp_radius;
    return changed;
}
}

// With the default settings (tip 0.4 mm, branch 1 mm, foot 3.75 mm, 0.4 mm nozzles) the table keeps the scale steps below the
// step that the branch radius rounds up to (0.4 mm, then 1.5 mm), has a step every 0.2 mm (half a nozzle) from that step to the radius of the
// foot, then continues with the scale steps above.
TEST_CASE("Tree cache radii have fine steps between the branch radius step and the foot", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene(false, "0");
    REQUIRE(scene.settings.min_radius == scale_i(0.4));
    REQUIRE(scene.settings.branch_radius == scale_i(1.));
    REQUIRE(scene.settings.bp_radius == scale_i(3.75));
    REQUIRE(scene.settings.foot_cache_step == scale_i(0.2));
    const Volumes volumes = scene.volumes();
    // 1.5 mm + k * 0.2 mm up to 3.7 mm, then the radius of the foot (not aligned), then the scale steps above it.
    const std::vector<coord_t> expected{ scale_i(0.4), scale_i(1.5), scale_i(1.7), scale_i(1.9), scale_i(2.1), scale_i(2.3), scale_i(2.5), scale_i(2.7),
        scale_i(2.9), scale_i(3.1), scale_i(3.3), scale_i(3.5), scale_i(3.7), scale_i(3.75), scale_i(3.9), scale_i(5.85), scale_i(8.775) };
    CHECK(cache_steps(volumes, scale_i(9.)) == expected);
    CHECK(volumes.ceilRadius(0) == 0);

    // Monotone, never below the radius, idempotent; the band steps are 0.2 mm apart.
    coord_t previous = 0;
    for (coord_t radius = 1; radius < scale_i(10.); radius += 3571) {
        const coord_t ceiled = volumes.ceilRadius(radius);
        CAPTURE(radius, ceiled);
        CHECK(ceiled >= radius);
        CHECK(ceiled >= previous);
        CHECK(volumes.ceilRadius(ceiled) == ceiled);
        if (radius > scale_i(1.5) && radius <= scale_i(3.75))
            CHECK(ceiled - radius <= scene.settings.foot_cache_step);
        previous = ceiled;
    }
    // One nanometre on each side of the branch radius: the scale step above it (1.5 mm), the band is not entered.
    const coord_t branch = scene.settings.branch_radius;
    CHECK(volumes.ceilRadius(branch - 1) == scale_i(1.5));
    CHECK(volumes.ceilRadius(branch) == scale_i(1.5));
    CHECK(volumes.ceilRadius(branch + 1) == scale_i(1.5));
    CHECK(volumes.ceilRadius(scale_i(0.4) + 1) == scale_i(1.5));
    // One nanometre on each side of the start of the band.
    CHECK(volumes.ceilRadius(scale_i(1.5)) == scale_i(1.5));
    CHECK(volumes.ceilRadius(scale_i(1.5) + 1) == scale_i(1.7));
    // The same on each side of the radius of the foot, which is a step of the table.
    const coord_t foot = scene.settings.bp_radius;
    CHECK(volumes.ceilRadius(foot - 1) == foot);
    CHECK(volumes.ceilRadius(foot + 1) == scale_i(3.9));
}

// The band of fine steps ends at the radius of the foot even when that is not a multiple of the step above the start of the band,
// and starts at the scale step that branch_radius rounds up to. Without a band (the foot radius not above the branch radius, or the
// start of the band not below the end) the table is the scale alone.
TEST_CASE("Tree cache radii end the band at the foot radius and have no band without a foot", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene(false, "0");
    const coord_t branch = scene.settings.branch_radius;
    // The scale step that branch_radius rounds up to: the start of the band (the scale is 0.4; 1.5; 2.6; 3.9).
    const coord_t start = scale_i(1.5);
    REQUIRE(branch > scale_i(0.4));
    REQUIRE(branch <= start);
    const std::vector<coord_t> scale{ scale_i(0.4), scale_i(1.5), scale_i(2.6), scale_i(3.9), scale_i(5.85), scale_i(8.775) };
    SECTION("unaligned upper bound") {
        const coord_t foot = scale_i(3.65);
        const Volumes volumes(SG::object_view(scene.object()), SG::print_view(scene.print), with_bp_radius(scene.settings, foot), SG::handle(scene.storage), scene.execution.call(), scene.execution.token());
        // The end of the band is the foot radius: ... 3.5, then 3.65, then the scale steps above it.
        CHECK(volumes.ceilRadius(scale_i(3.5)) == scale_i(3.5));
        CHECK(volumes.ceilRadius(scale_i(3.5) + 1) == foot);
        CHECK(volumes.ceilRadius(foot) == foot);
        CHECK(volumes.ceilRadius(foot + 1) > foot + scale_i(0.1));
        // A branch of the branch radius is below the band: it keeps the scale step.
        CHECK(volumes.ceilRadius(branch) == start);
        // The band starts at the scale step: the steps are foot_cache_step (0.2 mm) apart from there on.
        CHECK(volumes.ceilRadius(start) == start);
        CHECK(volumes.ceilRadius(start + 1) == start + scene.settings.foot_cache_step);
        for (coord_t radius = start + 1; radius <= foot; radius += scale_i(0.01)) {
            CAPTURE(radius);
            const coord_t gap = volumes.ceilRadius(radius) - radius;
            CHECK(gap >= 0);
            CHECK(gap < scene.settings.foot_cache_step);
        }
    }
    SECTION("no band") {
        // The foot radius not above the branch radius, or the start of the band not below its end: the scale.
        for (const coord_t foot : { start, branch, branch / 2 }) {
            const Volumes volumes(SG::object_view(scene.object()), SG::print_view(scene.print), with_bp_radius(scene.settings, foot), SG::handle(scene.storage), scene.execution.call(), scene.execution.token());
            CAPTURE(foot);
            CHECK(cache_steps(volumes, scale_i(9.)) == scale);
        }
        // One nanometre more of foot gives a band of one step.
        const Volumes opened(SG::object_view(scene.object()), SG::print_view(scene.print), with_bp_radius(scene.settings, start + 1), SG::handle(scene.storage), scene.execution.call(), scene.execution.token());
        CHECK(opened.ceilRadius(start) == start);
        CHECK(opened.ceilRadius(start + 1) == start + 1);
    }
}
// The step of the band follows foot_cache_step: 0.4 mm for the steps of a 0.8 mm nozzle, and no band without a step.
TEST_CASE("Tree cache radii follow the step of the foot band", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene(false, "0");
    TF::TreeSettings wide = scene.settings;
    wide.foot_cache_step = scale_i(0.4);
    const Volumes wide_volumes(SG::object_view(scene.object()), SG::print_view(scene.print), wide, SG::handle(scene.storage), scene.execution.call(), scene.execution.token());
    const std::vector<coord_t> expected{ scale_i(0.4), scale_i(1.5), scale_i(1.9), scale_i(2.3), scale_i(2.7), scale_i(3.1), scale_i(3.5),
        scale_i(3.75), scale_i(3.9), scale_i(5.85), scale_i(8.775) };
    CHECK(cache_steps(wide_volumes, scale_i(9.)) == expected);
    TF::TreeSettings none = scene.settings;
    none.foot_cache_step = 0;
    const Volumes plain(SG::object_view(scene.object()), SG::print_view(scene.print), none, SG::handle(scene.storage), scene.execution.call(), scene.execution.token());
    CHECK(cache_steps(plain, scale_i(9.)) == std::vector<coord_t>{ scale_i(0.4), scale_i(1.5), scale_i(2.6), scale_i(3.9), scale_i(5.85), scale_i(8.775) });
}

// precalculate() covers every step of the table between the path radius of a layer and the largest radius the layer allows (the path
// plus the foot excess, foot_target - branch_radius): the radii a catch-up or a partial foot can stop on.
TEST_CASE("Precalculation covers the fine cache steps a branch can stop on", "[plugins][support-tree-routing][tree-volumes]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    Scene scene;
    const LogCapture capture;
    constexpr TF::LayerIndex top_layer = 10;
    Volumes volumes = scene.volumes();
    volumes.precalculate(top_layer);
    size_t steps_checked = 0;
    for (TF::LayerIndex layer = 1; layer <= top_layer; ++ layer) {
        const coord_t path_radius = coord_t(scene.settings.min_radius + scene.settings.path_gain(layer, top_layer - layer));
        const coord_t foot_excess = scene.settings.foot_target[layer] > double(scene.settings.branch_radius) && path_radius >= scene.settings.branch_radius ?
            coord_t(scene.settings.foot_target[layer]) - scene.settings.branch_radius : 0;
        // Every radius from the path radius to the bound, one per cache step.
        for (coord_t radius = path_radius; radius <= path_radius + foot_excess; radius = volumes.ceilRadius(radius) + 1) {
            CAPTURE(layer, radius);
            const size_t lazy_before = capture.count("Had to calculate");
            volumes.getCollision(radius, layer);
            volumes.getAvoidance(radius, layer, Volumes::AvoidanceType::Fast, false);
            volumes.getAvoidance(radius, layer, Volumes::AvoidanceType::Fast, true);
            CHECK(capture.count("Had to calculate") == lazy_before);
            ++ steps_checked;
        }
    }
    CHECK(steps_checked > size_t(top_layer));
}
// Many threads request keys that are not precalculated at once, in their own order. Whatever the interleaving of the lazy
// computations, every thread must get the reference areas and no computation may fail. The interleavings come from the timing of
// the threads, so this complements the deterministic tests above and cannot prove their absence; each iteration starts from fresh
// caches to give the race many chances. The error lines of the lazy path widen the windows and are also what the test checks for.
// It takes about 8 s in Debug, so it is also tagged [slow]: the repository runs the slow cases when Plugins/Support (Common, Grid,
// Tree) change and before each commit.
TEST_CASE("Concurrent requests for areas that are not precalculated agree with the reference", "[plugins][support-tree-routing][tree-volumes][slow]")
{
    Test::Plugins::ensure_plugin_test_runtime_initialized();
    constexpr int iterations = 40, thread_count = 8;
    Scene scene;
    const coord_t radius = scene.settings.branch_radius;
    std::vector<Request> requests;
    for (TF::LayerIndex layer = lazy_layer - 1; layer <= lazy_layer + 1; ++ layer) {
        requests.push_back(Request{ Kind::Collision, radius, layer });
        requests.push_back(Request{ Kind::Avoidance, radius, layer, Volumes::AvoidanceType::Fast, false });
        requests.push_back(Request{ Kind::Avoidance, radius, layer, Volumes::AvoidanceType::Slow, false });
        requests.push_back(Request{ Kind::Avoidance, radius, layer, Volumes::AvoidanceType::Fast, true });
        requests.push_back(Request{ Kind::Placeable, radius, layer });
        requests.push_back(Request{ Kind::Wall,      radius, layer });
    }

    const LogCapture capture;
    Volumes reference = scene.volumes();
    reference.precalculate(reference_layers);
    std::vector<Rings> expected;
    for (const Request &request : requests)
        expected.push_back(rings(fetch(reference, request)));

    int completed = 0;
    for (int iteration = 0; iteration < iterations; ++ iteration) {
        Volumes volumes = scene.volumes();
        volumes.precalculate(precalculated_layers);
        std::atomic<int>  ready{ 0 };
        std::atomic<bool> go{ false };
        std::mutex        failures_mutex;
        std::vector<std::string> failures;
        std::vector<std::thread> threads;
        for (int thread = 0; thread < thread_count; ++ thread)
            threads.emplace_back([&, thread] {
                // Each thread asks for all the keys in its own order.
                std::vector<size_t> order(requests.size());
                for (size_t idx = 0; idx < order.size(); ++ idx)
                    order[idx] = idx;
                std::mt19937 random(unsigned(iteration * 131 + thread));
                std::shuffle(order.begin(), order.end(), random);
                ++ ready;
                while (! go.load())
                    std::this_thread::yield();
                for (size_t idx : order) {
                    try {
                        if (! same(fetch(volumes, requests[idx]), expected[idx])) {
                            std::lock_guard<std::mutex> lock(failures_mutex);
                            failures.push_back("different area: " + describe(requests[idx]));
                        }
                    } catch (const std::exception &error) {
                        std::lock_guard<std::mutex> lock(failures_mutex);
                        failures.push_back(std::string(error.what()) + ": " + describe(requests[idx]));
                    }
                }
            });
        // Release all the threads together.
        while (ready.load() < thread_count)
            std::this_thread::yield();
        go = true;
        for (std::thread &thread : threads)
            thread.join();
        std::string all_failures;
        for (const std::string &failure : failures)
            all_failures += failure + "\n";
        INFO("iteration " << iteration << ":\n" << all_failures);
        CHECK(failures.empty());
        ++ completed;
        if (! failures.empty())
            break;
    }

    // Every iteration started from fresh caches, so the first request of each kind took the lazy path.
    CHECK(capture.count("Had to calculate collision at radius ") >= size_t(completed));
    CHECK(capture.count("Had to calculate Avoidance at radius ") >= size_t(completed));
    CHECK(capture.count("Had to calculate Avoidance to model at radius ") >= size_t(completed));
    CHECK(capture.count("Had to calculate Placeable Areas at radius ") >= size_t(completed));
    CHECK(capture.count("Had to calculate Wall restrictions at radius ") >= size_t(completed));
}
