"""Exercise discovery and island publication with a Python generator.

The native slicer creates the surfaces; the generator reports one recipe
per surface through the real discovery callback and uses a native pattern.
It keeps only copied recipes between setup and run.
"""

from slic3r_api import STEP_INFILL, scale_i, unscaled
from slic3r_api_generated import CPoint, INFILL_PATTERN_RUNTIME_ID_INVALID, RAW_EXTRUSION_ROLE_INTERNAL_INFILL
from slic3r_extrusion_views import StoredExtrusionEntity
from slic3r_pipeline import Execution, PluginPipeline, Session
from steps.infill import InfillBatch, InfillPatternAssignment, InfillSurfaceInput, RawInfillPatternParams


def targets(record):
    """Visit object surfaces in stable layer, island and region order."""
    for layer in record.infill_object().layers():
        for island in layer.islands():
            for region in island.region_islands():
                if region.region_count():
                    primary = region.region(0)
                    for surface in region.fill_surfaces():
                        yield InfillSurfaceInput(layer, island, region, primary, surface)


class InfillGeneratorProbe(PluginPipeline[InfillBatch, Session]):
    """Use a simple fixed recipe to test the native dispatchers, not a production algorithm."""

    def __init__(self, refuse=False):
        """Identify the generator as a selectable STEP_INFILL provider."""
        super().__init__("python.test.infill.generator_refuse" if refuse else "python.test.infill.generator", STEP_INFILL)
        self.refuse = refuse

    def pipeline_setup(self, execution: Execution[InfillBatch]):
        """Group assignments by resolved pattern, copying only recipe values to the session."""
        batch = execution.payload
        session = Session()
        session.recipes = []
        for index in range(batch.object_count()):
            record = batch.object_at(index)
            pattern = record.resolve_pattern_id("test.pattern.probe")
            assert record.pattern_plugin_id(pattern) == "test.pattern.probe"
            recipes = []
            groups = {}
            for target in targets(record):
                params = RawInfillPatternParams()
                params.pattern_id = pattern
                params.surface_type = target.surface.type()
                params.extrusion_role = RAW_EXTRUSION_ROLE_INTERNAL_INFILL
                params.flow = target.primary_region.flow(params.extrusion_role)
                params.density = 0.25
                params.flow_mult = 1.0
                params.spacing = unscaled(params.flow.spacing)
                params.layer_height = unscaled(target.layer.height())
                params.z = unscaled(target.layer.print_z())
                params.bridge_angle = -1.0
                params.object_bounding_box.min = CPoint(-scale_i(2), -scale_i(2))
                params.object_bounding_box.max = CPoint(scale_i(2), scale_i(2))
                assert record.modify_surface_recipe(target, params)
                recipes.append(params)
                groups.setdefault(params.pattern_id, []).append(
                    InfillPatternAssignment(target.island, target.region_island, params, (target.surface,))
                )
            for pattern_id, assignments in groups.items():
                assert record.report_pattern_assignments(pattern_id, assignments)
            session.recipes.append(recipes)
        return session

    def pipeline_run(self, execution, session):
        """Rebuild views and emit while each target island is bound to the native call."""
        batch = execution.payload
        for index in range(batch.object_count()):
            record = batch.object_at(index)
            rows = {}
            for target, params in zip(targets(record), session.recipes[index], strict=True):
                rows.setdefault(target.island.c_handle().value, []).append((target, params))
            for items in rows.values():
                def generate(call, island):
                    """Write and move each borrowed surface's output in this island."""
                    for target, params in items:
                        with StoredExtrusionEntity(target.layer.api, call.execution_storage()) as output:
                            call.report_warning("generator emission")
                            pattern = INFILL_PATTERN_RUNTIME_ID_INVALID if self.refuse else params.pattern_id
                            if not island.generate_pattern(pattern, target, params, output):
                                call.throw_if_cancelled()
                                raise RuntimeError("pattern generation refused")
                            if not island.append_region_island_extrusion(target.region_island, params.extrusion_role, output):
                                call.throw_if_cancelled()
                                raise RuntimeError("pattern output transfer refused")
                            assert not output.child_count()

                record.run_island(items[0][0].island, generate)
                assert not record.report_pattern_assignments(items[0][1].pattern_id, ())
