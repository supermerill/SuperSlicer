///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_perimeter_markfirstloop_hpp_
#define plugins_perimeter_markfirstloop_hpp_

#include "libslic3r/Api/plugin/cpp/PerimeterStepViews.hpp"

namespace slic3r_api { namespace Perimeter { namespace MarkFirstLoopPlugin {

// PerimeterGenerationModule that marks the innermost generated perimeter loops.
//
// The module runs after the perimeter tree has been fully generated. At that
// point it can inspect parent/child relationships instead of guessing from
// geometry. A loop receives FIRST_LOOP only when no child branch below the same
// perimeter node contains another taggable loop.
struct Hooks {
    // Bind the loop-marking hook to this module instance.
    static raw_perimeter_generation_module_interface table(void *ctx) noexcept;
};

class MarkFirstLoop : public PerimeterModulePlugin<Hooks>
{
public:
    static MarkFirstLoop &instance(orchestrator_handle *orch);

private:
    // Construct the registered module and its table.
    MarkFirstLoop(orchestrator_handle *orch) : PerimeterModulePlugin(orch) {}

    const char *id_impl() const noexcept override;
    slicing_step_t step_impl() const noexcept override;
    const char *const *dependencies_impl() const noexcept override;
    int32_t priority_impl() const noexcept override;
};

void register_mark_first_loop_plugin(orchestrator_handle *orch);

}}} // namespace slic3r_api::Perimeter::MarkFirstLoopPlugin

#endif // plugins_perimeter_markfirstloop_hpp_
