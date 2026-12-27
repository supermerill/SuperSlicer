# Small area flow compensation

`layer_extrusion_edit.small_area_flow` adjusts the flow of short solid infill
lines, which over-extrude in small areas. It owns
`small_area_infill_flow_compensation_model`, a region setting: objects, parts
and modifiers can have their own value. The setting is a graph of flow factors
per extrusion length in mm. It is disabled by default, and it has no effect with
less than two points.

Only paths whose role is exactly solid infill or top solid infill change.
Bridges, ironing and every other role keep their flow, and so do deposits, paths
already expressed in E/mm and paths without a source island. Nothing changes on
source layers whose bottom is at Z zero, to not compromise adhesion.

## Factor of a segment

Each segment of a path has its mm3/mm flow multiplied by the factor that the
graph gives for the length of the whole segment. The first point of the graph is
moved to length 0 and the last one to factor 1, so a segment at least as long as
the last point keeps its flow. The points between use the curve type of the
graph. An arc is one segment, measured along the arc.

Factors are normally between 0 and 1, which reduces the flow, and the graph
editor stops at 1. A factor above 1 is applied too and raises the flow, but it only
comes from a point above 1, which a graph stored in a profile may hold. A spline
may overshoot between its points: its factor is limited to the lowest and highest
factors of the points of the graph, once the last one is moved to factor 1.

A path is split where the factor changes. Neighbouring segments with the same
factor stay in one piece; geometry, width, height and the other properties are
preserved. A path without any change is not modified.

A path that holds a segment of at most `SCALED_EPSILON` (0.000128 mm) is left
untouched, its other segments included, because the host cannot split it. So is
a path that holds an almost closed arc, whose two end points are not farther
apart than that: the split could drop the arc.

A factor that is not a finite number greater than 0 stops the slicing with an
error naming the setting: a path without flow cannot be printed. The default
graph gives 0 only at length 0.

## Regions with different models

A segment is never cut at a region border. Its regions are the ones that contain
its start, middle or end point; for an arc, its start or end point. The lowest
factor among the models of these regions applies to the whole segment. Regions
without a model are ignored, and a segment whose regions have no model keeps its
flow.

A modifier that a segment crosses strictly between these points is not seen.

## Order

The plugin runs at priority -5, after first-layer flow (-10) and before the
default speed editor (0). The two flow plugins never change the same layer.
Autospeed and volumetric speed limits consume the compensated flow: under a
volumetric limit, a compensated segment may be printed faster than without the
compensation.

Autospeed takes the thinnest eligible flow of the print as its reference,
compensated segments included, so one strongly compensated short segment slows
every feature printed with autospeed. On an 8 mm cube with speeds at 0,
`max_volumetric_speed` at 20 and the default graph enabled, perimeters went from
30-73 mm/s down to 1.3-2.6 mm/s. `autospeed_min_thin_flow`, when enabled and above
0, replaces this minimum by a configured floor: at 15%, the same perimeters print
at 20-40 mm/s.

## Verbose G-code

With `gcode_comments`, each compensated segment is a piece of its own and has a
comment on its own line before the move, with its flow before the compensation
in mm3/mm and its length in mm:

```
; Old Flow Value: 0.09164 Length: 0.57278
G1 Y100.286 E3.80338
```

A path that is not split and already has custom G-code keeps it, and gets no
comment.

The comment is custom G-code, which fan anticipation (`fan_speedup_time`) treats
as a barrier (see properties.md), so verbose G-code may move fan commands around
compensated segments.

## Differences from the legacy G-code writer

- Speed is computed from the compensated flow, not from the full flow.
- Arcs are compensated.
- The first layer is a layer whose bottom is at Z zero, not the first layer of
  the object.
- A spline is limited to the lowest and highest factors of its points; it
  applied the overshoot.
- A factor of 0 is an error; it wrote a move without extrusion.
- The verbose comment gives the old flow; it gave the new value under the same
  label.
- Lines are not cut at the border of a modifier. Infill was generated
  separately for regions with different models.
- The segments of the plan are measured as generated, so very short segments are
  more frequent. The legacy writer measured the lines left by its G-code
  simplification: with `gcode_min_length` (0.02 mm by default) or
  `max_gcode_per_second`, it removed points from paths without arcs, and it
  joined a path shorter than `gcode_min_length` to the next one when they touched.
- A path that holds a segment the host cannot split is left untouched as a whole.
