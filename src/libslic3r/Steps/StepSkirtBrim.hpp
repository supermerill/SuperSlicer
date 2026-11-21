///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef steps_stepskirtbrim_hpp_
#define steps_stepskirtbrim_hpp_

#include <string>

#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"

namespace Slic3r {
class Orchestrator;
class Print;

namespace Steps::StepSkirtBrim {

/*
STEP_SKIRT_BRIM runs first-layer adhesion plugins.

The step is a plugin chain, not one exclusive generator. A brim plugin and a
skirt plugin can both run in the same step, while each sub-feature may declare
its own exclusive group for alternative implementations. Both pipeline and
legacy plugins receive run_ctx_skirt_brim from slic3r_step_skirt_brim.h.
The host owns the final Print and object storage; plugins publish extrusion
trees through the data-tree API.
*/

void clear(Print &print);
void prepare(Print &print);
bool validate_pre(const Print &print, std::string *error = nullptr);
bool validate_post(const Print &print, std::string *error = nullptr);
// Run the selected plugins. Keep an Orchestrator::RunScope bound to the Print
// (see Orchestrator::enter_run) while any pipeline plugin can be selected.
// Normalize paths and rebuild the first-layer hull only after the whole chain succeeds.
void run_step(Orchestrator &orchestrator, Print &print);

} // namespace Steps::StepSkirtBrim
} // namespace Slic3r

#endif // steps_stepskirtbrim_hpp_
