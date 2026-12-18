
#include <catch2/catch.hpp>

#include <boost/uuid/detail/sha1.hpp>

#include <iomanip>
#include <locale>
#include <map>
#include <sstream>
#include <string>
#include <typeinfo>

#include "perimeter_test_helpers.hpp"
#include "plugin_test_helpers.hpp"
#include "test_native_fill_goldens.hpp"
#include "libslic3r/Api/internal/ExtrusionPropertyAccess.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Fill/FillBase.hpp"
#include "libslic3r/Fill/FillRectilinear.hpp"
#include "libslic3r/Fill/FillSmooth.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/Thread.hpp"
#include "portable_hexfloat.hpp"

/* Check generic path and ring builders directly, before source publication.
   Hand-built inputs cover valid and invalid paths, exact endpoint closure,
   degenerate rings, copy/consume ownership and overload-specific winding. A
   retained prefix proves that append operations do not replace prior children.
   Snapshots include geometry, direct attributes, permissions and alpha-renamed
   IDs; generic descendants are required independently of their legacy shell.
   Only named builder references are exercised here. Other native-fill references
   in the shared table are not evidence for producers until their cases run.
   ControlledFill supplies empty or one-line output to the generic acquisition
   overload, checking that prepared root state and existing child handles survive.
   Native recipe cases cover six filler families on five shapes and four declared
   recipes. They qualify their named producer references, including delegated
   Arachne boundaries. Controlled paths separately check exact volume clamps.

       TEST_CASE
           |-- extrusion_entities_append_paths/loops/loops_and_paths()
           `-- record_fill()
               |-- fill_snapshot() -> write_fill_tree() [complete stored state]
               |-- fill_digest() [named immutable reference]
               `-- require_generic_fill() [owned descendant representation]
*/

namespace {

using namespace Slic3r;
using namespace Slic3r::Test::PerimeterPluginTests;

// Freeze a complete tree without tying its oracle to absolute IDs or dynamic types.
void write_fill_tree(const ExtrusionEntity &entity, std::ostringstream &out, std::map<uint64_t, size_t> &ids);
// Return the full stored tree text, including direct scopes and explicit Z samples.
std::string fill_snapshot(const ExtrusionEntity &entity);
// Hash the complete tree text for the pre-migration oracle.
std::string fill_digest(const std::string &text);
// Check generic nodes and the fixed child count at this fixture's recorded boundary.
void require_generic_fill(const ExtrusionEntity &entity, const std::string &path,
                          const Slic3r::Test::NativeFillGolden &golden, bool &found_delegate);
// Compare complete stored output and require direct generic construction of owned subtrees.
void record_fill(const std::string &name, const ExtrusionEntity &entity);
// Construct wide, holed, narrow, branching and tailed native surfaces.
ExPolygons producer_shapes();
// Find a segment-bearing leaf for a numeric flow oracle, without a Path cast.
const ExtrusionEntity *first_fill_leaf(const ExtrusionEntity &entity);

// Supply fixed centerlines to exercise shared extrusion acquisition independently of pattern geometry.
class ControlledFill : public Fill
{
    Polylines m_lines;
public:
    explicit ControlledFill(Polylines lines) : m_lines(std::move(lines)) {}
    Fill *clone() const override { return new ControlledFill(*this); }
    Polylines fill_surface(const Surface *, const FillParams &) const override { return m_lines; }
};

void write_fill_tree(const ExtrusionEntity &entity, std::ostringstream &out, std::map<uint64_t, size_t> &ids)
{
    const size_t next_id = ids.size();
    const size_t id = ids.emplace(entity.get_id(), next_id).first->second;
    out << '{' << id << ':' << entity.is_leaf() << entity.can_sort() << entity.can_reverse()
        << entity.can_rotate() << entity.ExtrusionEntity::is_loop() << ':';
    const ExtrusionAttributes *attributes = entity.get_property<ExtrusionAttributes>();
    const ExtrusionPropertyLoopRole *loop = entity.get_property<ExtrusionPropertyLoopRole>();
    CHECK(ApiInternal::ExtrusionPropertyAccess::property_count(entity) == size_t(attributes != nullptr) + size_t(loop != nullptr));
    if (attributes != nullptr)
        out << 'a' << int32_t(attributes->role) << ',' << attributes->mm3_per_mm << ','
            << attributes->width << ',' << attributes->height << ',' << int(attributes->no_seam);
    if (loop != nullptr)
        out << 'l' << loop->perimeter_flags << ',' << loop->perimeter_idx << ',' << loop->reserved;
    if (const ArcPolyline *line = entity.polyline_or_null()) {
        CHECK_FALSE(line->has_arc());
        REQUIRE(line->size() >= 2);
        REQUIRE(attributes != nullptr);
        out << 'z' << line->has_z_offset();
        for (size_t index = 0; index < line->size(); ++index) {
            out << '(' << line->get_point(index).x() << ',' << line->get_point(index).y();
            if (line->has_z_offset())
                out << ',' << line->z_offset(index);
            out << ')';
        }
    }
    for (const ExtrusionEntityUPtr &child : entity.children()) {
        REQUIRE(child != nullptr);
        write_fill_tree(*child, out, ids);
    }
    out << '}';
}
std::string fill_snapshot(const ExtrusionEntity &entity)
{
    std::ostringstream out;
    Slic3r::Test::use_portable_hexfloat(out);
    std::map<uint64_t, size_t> ids;
    write_fill_tree(entity, out, ids);
    out << entity.total_volume();
    return out.str();
}

std::string fill_digest(const std::string &text)
{
    boost::uuids::detail::sha1 digest;
    digest.process_bytes(text.data(), text.size());
    unsigned int words[5];
    digest.get_digest(words);
    std::ostringstream result;
    for (const unsigned int word : words)
        result << std::hex << std::setfill('0') << std::setw(8) << word;
    return result.str();
}

void require_generic_fill(const ExtrusionEntity &entity, const std::string &path,
                          const Slic3r::Test::NativeFillGolden &golden, bool &found_delegate)
{
    INFO(path);
    if (!path.empty())
        REQUIRE(typeid(entity) == typeid(ExtrusionEntity));
    if (golden.delegate_count != 0 && path == golden.delegate_parent) {
        REQUIRE_FALSE(found_delegate);
        REQUIRE(entity.child_count() == golden.delegate_count);
        found_delegate = true;
    }
    for (size_t index = 0; index < entity.child_count(); ++index)
        require_generic_fill(entity.child(index), path.empty() ? std::to_string(index) : path + '.' + std::to_string(index), golden, found_delegate);
}

void record_fill(const std::string &name, const ExtrusionEntity &entity)
{
    INFO(name);
    const Slic3r::Test::NativeFillGolden *golden = nullptr;
    for (const Slic3r::Test::NativeFillGolden &candidate : Slic3r::Test::native_fill_goldens)
        if (name == candidate.name) {
            REQUIRE(golden == nullptr);
            golden = &candidate;
        }
    REQUIRE(golden != nullptr);
    const std::string tree = fill_snapshot(entity);
    CHECK(fill_digest(tree) == golden->digest);
    bool found_delegate = false;
    require_generic_fill(entity, "", *golden, found_delegate);
    CHECK(found_delegate == (golden->delegate_count != 0));
}

ExPolygons producer_shapes()
{
    ExPolygons shapes{rectangle_expolygon(0., 0., 6., 4.), rectangle_with_hole_expolygon(),
        rectangle_expolygon(0., 0., 12., 0.3)};
    const ExPolygons branching = union_ex(ExPolygons{rectangle_expolygon(-6., -3., -2., 3.),
        rectangle_expolygon(-2.1, -0.15, 2.1, 0.15), rectangle_expolygon(2., -3., 6., 3.)});
    const ExPolygons tailed = union_ex(ExPolygons{rectangle_expolygon(0., 0., 6., 4.),
        rectangle_expolygon(5.9, 1.8, 10., 2.1)});
    REQUIRE(branching.size() == 1);
    REQUIRE(tailed.size() == 1);
    shapes.push_back(branching.front());
    shapes.push_back(tailed.front());
    return shapes;
}

const ExtrusionEntity *first_fill_leaf(const ExtrusionEntity &entity)
{
    if (entity.polyline_or_null() != nullptr)
        return &entity;
    for (const ExtrusionEntityUPtr &child : entity.children())
        if (const ExtrusionEntity *leaf = first_fill_leaf(*child))
            return leaf;
    return nullptr;
}

} // namespace

TEST_CASE("Native fill producers retain complete recipes and delegated boundaries", "[plugins][native-fill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const PrintConfig print;
    PrintObjectConfig object;
    object.parent = &print;
    PrintRegionConfig region;
    region.parent = &object;
    const ExPolygons shapes = producer_shapes();
    for (size_t family = 0; family < 6; ++family)
        for (size_t shape = 0; shape < shapes.size(); ++shape)
            for (size_t recipe = 0; recipe < 4; ++recipe) {
                CAPTURE(family, shape, recipe);
                std::unique_ptr<Fill> filler;
                if (family == 0) filler.reset(Fill::new_from_type(ipRectilinear));
                else if (family == 1) filler.reset(Fill::new_from_type(ipMonotonic));
                else if (family == 2) filler.reset(Fill::new_from_type(ipRectiWithPerimeter));
                else if (family == 3) filler = std::make_unique<FillSmooth>();
                else if (family == 4) filler = std::make_unique<FillRectilinearSawtooth>();
                else filler.reset(Fill::new_from_type(ipConcentric));
                REQUIRE(filler != nullptr);
                const Surface surface(stPosInternal | stDensSolid, shapes[shape]);
                FillParams params;
                params.config = &region;
                params.density = recipe == 0 ? 0.35f : 1.f;
                params.dont_adjust = recipe != 2;
                params.fill_exactly = recipe == 2;
                params.monotonic = recipe >= 2;
                params.add_gap_fill = family != 5 && recipe != 0;
                params.use_arachne = family == 5;
                params.layer_height = 0.2f;
                params.fill_resolution = scale_i(0.0125);
                params.role = ExtrusionRole::SolidInfill;
                params.flow_mult = 0.73f;
                params.flow = Flow::new_from_width(0.45f, 0.4f, 0.2f, recipe == 2 ? 0.75f : 1.f, false);
                params.anchor_length = 1000.f;
                params.anchor_length_max = 1000.f;
                filler->set_config(&print, &object);
                filler->set_bounding_box(get_extents(surface.expolygon));
                filler->angle = 0.37f;
                filler->layer_id = 2;
                filler->z = 0.6;
                filler->overlap = 0.2;
                if (recipe != 3)
                    filler->no_overlap_expolygons = {surface.expolygon};
                filler->init_spacing(params.flow.spacing(), params);
                Slic3r::thread_data().seed_random_generator(42);
                ExtrusionEntitiesPtr raw;
                filler->fill_surface_extrusion(&surface, params, raw);
                ExtrusionEntityCollection output;
                output.append(std::move(raw));
                CHECK(raw.empty());
                record_fill("producer-" + std::to_string(family) + '-' + std::to_string(shape) + '-' + std::to_string(recipe), output);
            }
}

TEST_CASE("Native fill volume clamps preserve exact conditional multipliers", "[plugins][native-fill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    PrintRegionConfig region;
    const Surface surface(stPosInternal | stDensSolid, rectangle_expolygon(0., 0., 1., 1.));
    for (const bool long_path : {false, true})
        for (const bool adjust : {false, true}) {
            CAPTURE(long_path, adjust);
            Polyline line;
            if (long_path) {
                for (size_t index = 0; index < 8; ++index) {
                    line.points.emplace_back(scale_i(index % 2 == 0 ? 0.05 : 0.95), scale_i(0.1 + index * 0.1));
                    line.points.emplace_back(scale_i(index % 2 == 0 ? 0.95 : 0.05), scale_i(0.1 + index * 0.1));
                }
            } else {
                line.points = {Point(scale_i(0.1), scale_i(0.5)), Point(scale_i(0.3), scale_i(0.5))};
            }
            ControlledFill filler(Polylines{line});
            FillParams params;
            params.config = &region;
            params.density = 1.f;
            params.dont_adjust = !adjust;
            params.fill_exactly = adjust;
            params.fill_resolution = scale_i(0.0125);
            params.role = ExtrusionRole::SolidInfill;
            params.flow_mult = 0.73f;
            params.flow = Flow::new_from_width(0.45f, 0.4f, 0.2f, 1.f, false);
            filler.no_overlap_expolygons = {surface.expolygon};
            filler.init_spacing(params.flow.spacing(), params);
            ExtrusionEntitiesPtr raw;
            filler.fill_surface_extrusion(&surface, params, raw);
            ExtrusionEntityCollection output;
            output.append(std::move(raw));
            const ExtrusionEntity *leaf = first_fill_leaf(output);
            REQUIRE(leaf != nullptr);
            const ExtrusionAttributes *attributes = leaf->get_property<ExtrusionAttributes>();
            REQUIRE(attributes != nullptr);
            const double multiplier = adjust ? (long_path ? 0.8 : 1.3) : 1.;
            CHECK(attributes->mm3_per_mm == params.flow.mm3_per_mm() * params.flow_mult * multiplier);
            CHECK(attributes->width == float(params.flow.width() * params.flow_mult * multiplier));
            record_fill("clamp-" + std::to_string(long_path) + '-' + std::to_string(adjust), output);
        }
}

// Reject short inputs before checking the polygon invariant, without consuming a borrowed source.
TEST_CASE("Native generic loop destinations ignore polygons with fewer than three vertices", "[plugins][native-fill]")
{
    const ExtrusionAttributes attributes{ExtrusionRole::SolidInfill, ExtrusionFlow{0.12, 0.45f, 0.2f}};
    for (const bool consume : {false, true}) {
        CAPTURE(consume);
        // Populate public points directly so constructor checks do not preempt the input filter.
        Polygons loops(3);
        loops[1].points = {Point(0, 0)};
        loops[2].points = {Point(0, 0), Point(1000000, 0)};
        const std::vector<Points> before{loops[0].points, loops[1].points, loops[2].points};
        ExtrusionEntity output(ExtrusionEntity::Children{}, true, true, false);
        if (consume)
            extrusion_entities_append_loops(output, std::move(loops), ExtrusionAttributes(attributes), false);
        else
            extrusion_entities_append_loops(output, loops, ExtrusionAttributes(attributes), false);
        CHECK(output.child_count() == 0);
        if (consume) {
            CHECK(loops.empty());
        } else {
            REQUIRE(loops.size() == before.size());
            for (size_t index = 0; index < loops.size(); ++index)
                CHECK(loops[index].points == before[index]);
        }
    }
}

TEST_CASE("Native geometry builders preserve overload specific inputs and closure", "[plugins][native-fill]")
{
    const ExtrusionAttributes attributes{ExtrusionRole::SolidInfill, ExtrusionFlow{0.12, 0.45f, 0.2f}};
    for (size_t method = 0; method < 5; ++method)
        for (const bool can_reverse : {false, true}) {
            CAPTURE(method, can_reverse);
            ExtrusionEntity output(ExtrusionEntity::Children{}, true, true, false);
            ExtrusionEntityUPtr prefix = std::make_unique<ExtrusionEntity>(false, ArcPolyline(Points{{-5000000, 0}, {-4000000, 0}}));
            prefix->add_property(attributes);
            const ExtrusionEntity *prefix_handle = prefix.get();
            output.append_child(std::move(prefix));
            Polygon clockwise = rectangle_expolygon(0., 0., 3., 2.).contour;
            clockwise.make_clockwise();
            Polylines lines{Polyline{Point(0, 0), Point(1000000, 0)}, clockwise.split_at_first_point(),
                Polyline{Point(0, 0)}, Polyline{Point(7000000, 0), Point(7000000, 0)}};
            const Polylines before_lines = lines;
            Polygons loops{clockwise, Polygon{Point(0, 0), Point(1000000, 0)},
                Polygon{Point(0, 0), Point(1000000, 0), Point(2000000, 0)}};
            const Polygons before_loops = loops;
            if (method == 0)
                extrusion_entities_append_paths(output, lines, attributes.extrusion_role(), attributes.mm3_per_mm,
                                                 attributes.width, attributes.height, can_reverse);
            else if (method == 1)
                extrusion_entities_append_paths(output, std::move(lines), ExtrusionAttributes(attributes), can_reverse);
            else if (method == 2)
                extrusion_entities_append_loops(output, loops, ExtrusionAttributes(attributes), can_reverse);
            else if (method == 3)
                extrusion_entities_append_loops(output, std::move(loops), ExtrusionAttributes(attributes), can_reverse);
            else
                extrusion_entities_append_loops_and_paths(output, std::move(lines), ExtrusionAttributes(attributes), can_reverse);
            CHECK(&output.child(0) == prefix_handle);
            if (method == 0) {
                REQUIRE(lines.size() == before_lines.size());
                for (size_t index = 0; index < lines.size(); ++index)
                    CHECK(lines[index].points == before_lines[index].points);
            } else if (method == 2) {
                REQUIRE(loops.size() == before_loops.size());
                for (size_t index = 0; index < loops.size(); ++index)
                    CHECK(loops[index].points == before_loops[index].points);
            } else if (method == 3) {
                CHECK(loops.empty());
            } else {
                CHECK(lines.empty());
            }
            CHECK(output.child_count() == (method == 2 || method == 3 ? 3 : 4));
            record_fill("builder-" + std::to_string(method) + '-' + std::to_string(can_reverse), output);
        }
}

TEST_CASE("Native fill acquisition preserves a prepared destination for empty and nonempty output", "[plugins][native-fill]")
{
    Slic3r::Test::Plugins::ensure_plugin_test_runtime_initialized();
    const PrintRegionConfig region;
    const Surface surface(stPosInternal | stDensSolid, rectangle_expolygon(0., 0., 14., 2.));
    const Polyline line{Point(scale_i(10.), 0), Point(scale_i(12.), 0)};
    FillParams params;
    params.config = &region;
    params.density = 1.f;
    params.role = ExtrusionRole::SolidInfill;
    params.flow = Flow::new_from_width(0.45f, 0.4f, 0.2f, 1.f, false);
    const ExtrusionAttributes attributes{params.role, params.flow};
    for (const bool sortable : {false, true})
        for (const bool emit : {false, true}) {
            CAPTURE(sortable, emit);
            ControlledFill filler(emit ? Polylines{line} : Polylines{});
            filler.init_spacing(params.flow.spacing(), params);
            ExtrusionEntity output(ExtrusionEntity::Children{}, sortable, true, false);
            output.set_can_rotate(false);
            ExtrusionPropertySpeed &speed = output.get_or_add_property<ExtrusionPropertySpeed>();
            speed.speed_mm_per_s = 17.f;
            for (const coord_t start : {coord_t(-5000000), coord_t(-3000000)}) {
                ExtrusionEntityUPtr prefix = std::make_unique<ExtrusionEntity>(false,
                    ArcPolyline(Points{{start, 0}, {start + 1000000, 0}}));
                prefix->add_property(attributes);
                output.append_child(std::move(prefix));
            }
            const uint64_t root_id = output.get_id();
            const ExtrusionPropertySpeed *speed_handle = &speed;
            const size_t property_count = ApiInternal::ExtrusionPropertyAccess::property_count(output);
            const ExtrusionEntity *first = &output.child(0);
            const ExtrusionEntity *second = &output.child(1);
            const uint64_t first_id = first->get_id();
            const uint64_t second_id = second->get_id();
            const std::string first_before = fill_snapshot(*first);
            const std::string second_before = fill_snapshot(*second);

            static_cast<const Fill &>(filler).fill_surface_extrusion(&surface, params, output);

            CHECK(output.get_id() == root_id);
            CHECK_FALSE(output.is_leaf());
            CHECK(output.can_sort() == sortable);
            CHECK(output.can_reverse());
            CHECK_FALSE(output.can_rotate());
            CHECK(ApiInternal::ExtrusionPropertyAccess::property_count(output) == property_count);
            REQUIRE(output.get_property<ExtrusionPropertySpeed>() == speed_handle);
            CHECK(speed_handle->speed_mm_per_s == 17.f);
            REQUIRE(output.child_count() == (emit ? 3 : 2));
            CHECK(&output.child(0) == first);
            CHECK(&output.child(1) == second);
            CHECK(first->get_id() == first_id);
            CHECK(second->get_id() == second_id);
            CHECK(fill_snapshot(*first) == first_before);
            CHECK(fill_snapshot(*second) == second_before);
            if (emit) {
                const ExtrusionEntity &added = output.child(2);
                REQUIRE(typeid(added) == typeid(ExtrusionEntity));
                REQUIRE(added.child_count() == 1);
                const ExtrusionEntity &leaf = added.child(0);
                REQUIRE(typeid(leaf) == typeid(ExtrusionEntity));
                REQUIRE(leaf.has_polyline());
                CHECK(leaf.polyline_ref().to_polyline().points == line.points);
                REQUIRE(leaf.get_property<ExtrusionAttributes>() != nullptr);
                CHECK(leaf.get_property<ExtrusionAttributes>()->mm3_per_mm == params.flow.mm3_per_mm());
            }
        }
}
