///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "SeamPlacerViews.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Geometry/ArcWelder.hpp"

// The factory builds an owned session before exposing it to the caller.
// Placement and priority borrow immutable geometry and report failures through
// the provider's context. The consuming wrapper checks points without
// flattening arcs and destroys the session before that context expires.
//
//   create -> make_session -> initialize -> transfer state
//   SeamPlacer::place_seam -> place -> point_belongs_to_loop
//   SeamPlacer::get_priority -> priority -> check the finite ranking
//   SeamPlacer::~SeamPlacer -> reset -> destroy
namespace slic3r_api {
namespace {

// Call one operation before a stop, and copy an exception's diagnostic while it is alive.
template<class Fn> int32_t invoke(PluginCall call, Fn &&fn) noexcept;
// Destroy the owned session even after the host stops the run.
void destroy(const plugin_call_context *, void *session) noexcept;
// Set the ranking of one borrowed loop and region, containing provider exceptions.
int32_t priority(const plugin_call_context *context, const void *session,
                 const extrusion_entity_handle *loop, const layer_region_handle *region, float *out) noexcept;
// Set one proposed point on the borrowed loop, containing provider exceptions.
int32_t place(const plugin_call_context *context, const void *session,
              const extrusion_entity_handle *loop, const layer_region_handle *region,
              c_point approach, c_point *out) noexcept;
// Verify a point against the loop's complete line and arc geometry.
bool point_belongs_to_loop(const ExtrusionEntity &loop, c_point point);
// Attribute a missing or invalid result to the provider unless the run already stopped.
[[noreturn]] void fail_operation(const plugin_call_context *context, const char *message);
}

SeamPlacerPlugin::SeamPlacerPlugin(orchestrator_handle *host)
    : PluginBase(host),
      m_table{{sizeof(m_table), SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MAJOR,
               SLIC3R_PLUGIN_API_STEP_SEAM_PLACER_MINOR, this}, &create, &destroy, &priority, &place}
{}

plugin_get_interface_fn SeamPlacerPlugin::get_interface_impl() const noexcept { return &lookup; }

const raw_interface_header *SeamPlacerPlugin::lookup(void *provider, const char *id) noexcept
{
    if (id == nullptr || std::strcmp(id, SLIC3R_SEAM_PLACER_INTERFACE_ID) != 0)
        return nullptr;
    return &static_cast<const SeamPlacerPlugin *>(static_cast<const PluginBase *>(provider))->m_table.header;
}

int32_t SeamPlacerPlugin::create(void *provider, const plugin_call_context *context, printing_plan_handle *plan,
                               const print_region_handle *const *regions, uint32_t count, void **state) noexcept
{
    if (provider == nullptr || plan == nullptr || state == nullptr || (count != 0 && regions == nullptr))
        return 0;
    const PluginCall call(context);
    return invoke(call, [&] {
        // The factory configures separate sequential progress ranges for visibility.
        const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(context);
        const SeamInitialization initialization{call,
            execution == nullptr ? nullptr : reinterpret_cast<const print_handle *>(execution->print_or_null()),
            {}, [execution](double fraction, const char *message) {
                if (execution != nullptr)
                    execution->report_service_phase_progress(fraction, message);
            }};
        std::vector<PrintRegion> views;
        views.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            if (regions[i] == nullptr)
                throw std::invalid_argument("A seam batch contains an invalid PrintRegion.");
            views.emplace_back(regions[i]);
        }
        std::unique_ptr<SeamPlacerSession> session =
            static_cast<const SeamPlacerPlugin *>(provider)->make_session(initialization);
        if (!session)
            throw std::runtime_error("The seam provider did not create a session.");
        session->initialize(PrintingPlan(plan), views);
        call.throw_if_cancelled();
        *state = session.release();
    });
}

SeamPlacer::SeamPlacer(const raw_seam_placer_interface &table, const plugin_call_context *call,
                       printing_plan_handle *plan, const print_region_handle *const *regions, uint32_t count)
    : m_table(&table), m_call(call)
{
    if (table.create(table.header.ctx, call, plan, regions, count, &m_session) != 1 || m_session == nullptr) {
        reset();
        fail_operation(call, "The seam placer could not initialize its session.");
    }
}

SeamPlacer::SeamPlacer(SeamPlacer &&other) noexcept
    : m_table(other.m_table), m_call(other.m_call), m_session(std::exchange(other.m_session, nullptr))
{}

SeamPlacer::SeamPlacer(const raw_seam_placer_interface &table, const plugin_call_context *call, void *session)
{
    if (session == nullptr || table.header.struct_size < sizeof(raw_seam_placer_interface) ||
        table.destroy == nullptr || table.get_priority == nullptr || table.place_seam == nullptr)
        throw std::invalid_argument("The seam placer session is incomplete.");
    m_table = &table;
    m_call = call;
    m_session = session;
}

SeamPlacer &SeamPlacer::operator=(SeamPlacer &&other) noexcept
{
    if (this != &other) {
        reset();
        m_table = other.m_table;
        m_call = other.m_call;
        m_session = std::exchange(other.m_session, nullptr);
    }
    return *this;
}

SeamPlacer::~SeamPlacer() { reset(); }
bool SeamPlacer::valid() const noexcept { return m_session != nullptr; }

c_point SeamPlacer::place_seam(const ExtrusionEntity &loop, const LayerRegion &region, c_point approach) const
{
    if (!valid())
        throw std::logic_error("The seam placer instance is invalid.");
    if (!loop.is_loop() || !region.valid())
        throw std::invalid_argument("Seam placement needs a closed loop and a valid LayerRegion.");
    c_point point{};
    if (m_table->place_seam(m_call, m_session, loop.handle(), region.handle(), approach, &point) != 1)
        fail_operation(m_call, "The seam placer callback failed.");
    if (!point_belongs_to_loop(loop, point))
        fail_operation(m_call, "The seam placer returned a point outside the loop path.");
    return point;
}

float SeamPlacer::get_priority(const ExtrusionEntity &loop, const LayerRegion &region) const
{
    if (!valid())
        throw std::logic_error("The seam placer instance is invalid.");
    if (!loop.is_loop() || !region.valid())
        throw std::invalid_argument("Seam priority needs a closed loop and a valid LayerRegion.");
    float result = 0.f;
    if (m_table->get_priority(m_call, m_session, loop.handle(), region.handle(), &result) != 1)
        fail_operation(m_call, "The seam placer priority callback failed.");
    if (!std::isfinite(result))
        fail_operation(m_call, "The seam placer returned a non-finite priority.");
    return result;
}

void SeamPlacer::reset() noexcept
{
    if (valid())
        m_table->destroy(m_call, std::exchange(m_session, nullptr));
}

namespace {
template<class Fn> int32_t invoke(PluginCall call, Fn &&fn) noexcept
{
    try {
        call.throw_if_cancelled();
        fn();
        return 1;
    } catch (const PluginCancelled &) {
    } catch (const std::exception &error) {
        if (!call.cancelled())
            call.error(error.what());
    } catch (...) {
        if (!call.cancelled())
            call.error("The seam provider threw an unknown exception.");
    }
    return 0;
}

void destroy(const plugin_call_context *, void *session) noexcept
{
    delete static_cast<SeamPlacerSession *>(session);
}

int32_t priority(const plugin_call_context *context, const void *session,
                 const extrusion_entity_handle *loop, const layer_region_handle *region, float *out) noexcept
{
    if (session == nullptr || out == nullptr || loop == nullptr || region == nullptr || !extrusion_is_loop(loop))
        return 0;
    return invoke(PluginCall(context), [&] {
        const float result = static_cast<const SeamPlacerSession *>(session)->get_priority(ExtrusionEntity(loop), LayerRegion(region));
        if (!std::isfinite(result))
            throw std::runtime_error("The seam placer returned a non-finite priority.");
        *out = result;
    });
}

int32_t place(const plugin_call_context *context, const void *session,
              const extrusion_entity_handle *loop, const layer_region_handle *region,
              c_point approach, c_point *out) noexcept
{
    if (session == nullptr || out == nullptr || loop == nullptr || region == nullptr || !extrusion_is_loop(loop))
        return 0;
    return invoke(PluginCall(context), [&] {
        *out = static_cast<const SeamPlacerSession *>(session)->place_seam(ExtrusionEntity(loop), LayerRegion(region), approach);
    });
}

bool point_belongs_to_loop(const ExtrusionEntity &loop, c_point point)
{
    const Slic3r::ExtrusionEntity *core = reinterpret_cast<const Slic3r::ExtrusionEntity *>(loop.handle());
    const Slic3r::ArcPolyline path = core->as_polyline();
    if (path.empty())
        return false;
    const Slic3r::Geometry::ArcWelder::PathSegmentProjection projection = Slic3r::Geometry::ArcWelder::point_to_path_projection(
        path.get_arc(), Slic3r::Point(point.x, point.y));
    return projection.valid() && projection.distance2 <= double(SCALED_EPSILON) * double(SCALED_EPSILON);
}

[[noreturn]] void fail_operation(const plugin_call_context *context, const char *message)
{
    const PluginCall call(context);
    const Slic3r::PluginExecution *execution = Slic3r::PluginExecution::from_handle(context);
    if (execution != nullptr && execution->stopped_externally())
        throw PluginCancelled{};
    call.error(message);
    throw std::runtime_error(message);
}
}
} // namespace slic3r_api
