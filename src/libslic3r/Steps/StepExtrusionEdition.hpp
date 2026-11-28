///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef steps_stepextrusionedition_hpp_
#define steps_stepextrusionedition_hpp_

#include <string>

#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"

namespace Slic3r {
class Orchestrator;
class Print;

namespace Steps::StepExtrusionEdition {

// StepPipeline calls prepare then run_step. Callers can use clear to remove
// prior events. validate_pre checks only that a plan is present;
// validate_post always returns true.
// Pipeline providers receive run_ctx_extrusion_edition from slic3r_step_extrusion_edit.h.

void clear(Print &print);
void prepare(Print &print);
bool validate_pre(const Print &print, std::string *error = nullptr);
bool validate_post(const Print &print, std::string *error = nullptr);
// Do nothing without a plan; otherwise run the selected plugins on the borrowed plan in
// priority order. Keep a guard from Orchestrator::register_run alive while pipeline plugins
// can run. Propagate a failure or stop before calling later plugins.
void run_step(Orchestrator &orchestrator, Print &print);

} // namespace Steps::StepExtrusionEdition
} // namespace Slic3r

#endif // steps_stepextrusionedition_hpp_
