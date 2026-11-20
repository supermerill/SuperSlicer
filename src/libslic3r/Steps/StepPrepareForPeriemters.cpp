
#include "StepPrepareForPeriemters.hpp"
#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_pre_perimeter.h"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintObject.hpp"

#include "StepRunner.hpp"

/* This module runs perimeter-preparation plugins and clears auxiliary layers used for skirts and brims.
   It also registers selector metadata defined by StepSelectorTraits.hpp with Orchestrator, the plugin manager.
   Call graph:
     register_selector_traits
       Orchestrator::register_builtin_step_selector
     clear
       PrintObject::clear_auxiliary_layers
       Print::reset_auxiliary_object
     run_step
       Detail::run_object_step_plugin [legacy object callbacks]
       Detail::run_pipeline_plugin [one session per plugin execution]
         setup / run / finalize [confine plugin exceptions]
         complete_plugin / throw_if_plugin_stopped [publish the outcome]
   Plugins receive the print and each object's data through the step context. */

namespace Slic3r::Steps::StepPrepareForPeriemters {

// Install the perimeter-preparation selector declaration on the supplied host.
void register_selector_traits(Orchestrator &orchestrator);

void register_selector_traits(Orchestrator &orchestrator)
{
    StepSelectorTraits traits;
    traits.category = RAW_OPTION_CATEGORY_PERIMETER;
    traits.option_preset_type = RAW_PRESET_TYPE_FFF_PRINT;
    const int32_t registered = orchestrator.register_builtin_step_selector(STEP_PRE_PERIMETER, std::move(traits));
    assert(registered == 1);
    (void)registered;
}

void clear(Print &print)
{
    for (PrintObject &object : print.objects())
        object.clear_auxiliary_layers();
    // Print-level auxiliaries have a hidden owner and are not included in print.objects().
    print.reset_auxiliary_object();
}
void prepare(Print &) {}

bool validate_pre(const Print &, std::string &)
{
    return true;
}

bool validate_post(const Print &, std::string &)
{
    return true;
}

void run_step(Orchestrator &orchestrator, Print &print)
{
    const size_t count = print.objects().size();
    // Borrow the Print and the object at a valid index without copying geometry.
    const auto payload_for = [&print](const size_t object_idx) {
        run_ctx_prepare_for_perimeters context = {};
        context.print = reinterpret_cast<const print_handle *>(&print);
        context.object = reinterpret_cast<const object_handle *>(&print.object(object_idx));
        return context;
    };
    for (Plugin *plugin : selected_or_active_plugins_for_step(orchestrator, STEP_PRE_PERIMETER,
                                                              &print.full_print_config())) {
        if (plugin == nullptr)
            continue;
        if (const raw_pipeline_interface *table = plugin->pipeline_interface()) {
            assert(count <= UINT32_MAX);
            std::vector<run_ctx_prepare_for_perimeters> objects;
            objects.reserve(count);
            for (size_t index = 0; index < count; ++index)
                objects.push_back(payload_for(index));
            pipeline_pre_perimeter_payload payload {uint32_t(count), objects.data()};
            Detail::run_pipeline_plugin(orchestrator, print, STEP_PRE_PERIMETER, *plugin, *table, &payload);
        } else {
            Detail::run_object_step_plugin(orchestrator, print, STEP_PRE_PERIMETER, *plugin, count, payload_for);
            print.pipeline_progress().complete_plugin(STEP_PRE_PERIMETER, plugin->get_id());
        }
    }
}

} // namespace Slic3r::Steps::StepPrepareForPeriemters
