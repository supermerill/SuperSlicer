///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef slic3r_Plugins_LayerExtrusionEdit_CreateRetractionLift_hpp_
#define slic3r_Plugins_LayerExtrusionEdit_CreateRetractionLift_hpp_

/*
Retraction-lift creation for compact PrintingPlan scopes
========================================================

CreateRetractionLift runs after semantic retraction, wipe creation, layer entry
state and travel routing. It turns the Z lift requested by the source settings
into explicit geometry inside the already reserved transition phases.

Prerequisites
-------------

- CreateTransitionScope has produced non-nested compact scopes.
- A retraction provider has placed Retract requests in source.after.
- A travel provider has filled target.travel when movement is required.
- Scope roots and printable content are fixed, non-sortable and non-reversible.

Mutations and guarantees
------------------------

During prepare_group(), each worker applies one ramp across the outgoing Wipe leaves
of each phase that do not carry disable_lift, including motion without retraction.
A wipe already ramped and marked by its producer is left as written. The ramp
covers the last wipe_lift_length of the selected leaves, capped to their total
length. When both settings are positive, the first point keeps its path Z and
every following Z is the maximum of the preceding selected wipe Z and its
original path Z plus the ramp. For planar wipes the last selected point rises
by wipe_lift; for non-planar wipes it takes the running maximum instead.
The host barrier publishes the source summary before edit_group() shapes the
incoming travel. If a retracting phase ends in geometry, its last geometric
Z can contribute to the travel start, even if this provider did not ramp that
leaf. A worker modifies only the incoming travel of its own layer and does
not read neighboring layers' extrusion trees.

The travel ends at its original destination Z, except when a positive
max_print_height caps that destination. The source wipe or lift may change
the start Z without changing the original destination XY.
*/

#include "libslic3r/Api/plugin/c/slic3r_orchestrator.h"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace CreateRetractionLiftPlugin {

/* Register the built-in provider which materializes retract-related Z lift. */
void register_create_retraction_lift_plugin(orchestrator_handle *orchestrator);

}}} // namespace slic3r_api::LayerExtrusionEdit::CreateRetractionLiftPlugin

#endif // slic3r_Plugins_LayerExtrusionEdit_CreateRetractionLift_hpp_
