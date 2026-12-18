"""Run a bounded overlap witness for patterns used by the native generator.

make_providers creates a pattern and the two modifiers that select it and
adjust its recipe. The native witness checks that generation overlaps
within one state and that finish and state release follow the last exit.
"""

import ctypes
import weakref

from slic3r_extrusion_views import EPropertyAttributes, StoredExtrusionEntity
from slic3r_api_generated import INFILL_PATTERN_RUNTIME_ID_INVALID
from slic3r_pipeline import Session
from steps.infill_pattern import InfillPatternPlugin
from steps.infill_recipe_modifier import InfillSurfaceRecipeModifierPlugin


PATTERN_ID = "python.test.infill.pattern"


class PatternProbe(InfillPatternPlugin):
    """Write one perimeter edge per fill surface with the supplied recipe."""

    requires_preparation = True

    def __init__(self, api):
        """Keep only the fixed test identity and CDLL entry on the provider."""
        super().__init__(PATTERN_ID)
        self.event = api.host.python_infill_probe_event
        self.event.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_void_p]
        self.event.restype = ctypes.c_int

    def prepare(self, call, batch):
        """Verify the host aggregated the edited recipes before returning state."""
        assignments = [assignment for index in range(batch.object_count())
                       for assignment in batch.object_at(index).assignments()]
        mode = self.event(5, 0, None)
        assert sum(len(group.surfaces) for group in assignments) == (1 if mode == 6 else 2)
        assert all(group.params.density == 0.5 for group in assignments)
        if mode == 3:
            return None
        if mode == 4:
            raise ValueError("probe prepare failure")
        state = Session()
        state.token = id(state)
        weakref.finalize(state, self.event, 4, state.token, None)
        assert self.event(0, state.token, batch.print().c_handle()) == 1
        if mode == 5:
            call.report_error("probe prepare failure after state")
        return state

    def generate(self, call, state, surface):
        """Wait for two Python callers on distinct outputs, then write unless stopped."""
        output = surface.output
        assert surface.params.density == 0.5
        try:
            if state is None:
                assert self.event(5, 0, None) == 3
                call.report_warning("pattern generated with None")
            else:
                assert self.event(6, state.token, surface.print.c_handle()) == 1
                arrived = self.event(1, state.token, output.c_handle())
                if arrived < 0:
                    raise RuntimeError("probe generation failure")
                assert arrived == 1
                call.throw_if_cancelled()
            with StoredExtrusionEntity(output.api, call.execution_storage(),
                                       surface.target.surface.expolygon().contour().points()[:2]) as path:
                attr = path.property(EPropertyAttributes)
                attr.role = surface.params.extrusion_role
                attr.height = surface.params.layer_height
                attr.width = 0.4
                attr.mm3_per_mm = 0.08
                output.add_child_move(path)
        finally:
            if state is not None:
                assert self.event(2, state.token, output.c_handle()) == 1

    def finish(self, call, state):
        """Record cleanup after both generation jobs have returned."""
        assert self.event(3, state.token, None) == 1


class ModifierProbe(InfillSurfaceRecipeModifierPlugin):
    """Cooperate in priority order to select the pattern and set its density."""

    def __init__(self, select):
        """Set the pattern choice before the modifier that checks it runs."""
        name = "select" if select else "density"
        super().__init__("python.test.infill." + name, priority=0 if select else 10)
        self.select = select

    def modify(self, call, recipe):
        """Edit the supplied record in place, and let the second modifier see the first one's edit."""
        if self.select:
            recipe.params.pattern_id = recipe.resolve_pattern_id(PATTERN_ID)
        else:
            assert recipe.pattern_plugin_id(INFILL_PATTERN_RUNTIME_ID_INVALID) is None
            assert recipe.pattern_plugin_id(0xFFFFFFFF) is None
            assert recipe.pattern_plugin_id(recipe.params.pattern_id) == PATTERN_ID
            recipe.params.density = 0.5
        return True


class SupportPatternProbe(InfillPatternPlugin):
    """Write a path for a support surface that has no model island."""

    def __init__(self):
        """Register without preparation or a finish hook."""
        super().__init__("python.test.infill.support_pattern")

    def generate(self, call, state, surface):
        """Require the optional handles to be absent, then publish a support path."""
        assert state is None
        assert surface.target.island is None
        assert surface.target.region_island is None
        output = surface.output
        points = surface.target.surface.expolygon().contour().points()
        with StoredExtrusionEntity(output.api, call.execution_storage(), points[:2]) as path:
            attr = path.property(EPropertyAttributes)
            attr.role = surface.params.extrusion_role
            attr.height = surface.params.layer_height
            attr.width = 0.4
            attr.mm3_per_mm = 0.08
            output.add_child_move(path)
        call.report_warning("Python pattern emitted support paths")


def make_providers(api):
    """Construct inactive providers for the installed package's native test."""
    return [PatternProbe(api), ModifierProbe(True), ModifierProbe(False), SupportPatternProbe()]
