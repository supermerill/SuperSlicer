#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Supply an infill pattern to the native host.

Return an InfillPatternPlugin from register_plugin. Generate writes the
paths for one surface into the output assigned to that surface. If preparation is used,
implement prepare and finish together. A returned session is shared
read-only by generation jobs for that Print. None is an empty state and
does not receive finish. The host joins all generation before calling
finish for a transferred session, including on stop. Views expire at
callback return and cannot be stored in the session.

The loader calls _slic3r_pattern_prepare with a batch of assigned surfaces,
_slic3r_pattern_generate with the optional state and one surface, and
_slic3r_pattern_finish before releasing the state.
"""

from dataclasses import dataclass
from typing import Iterator

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import INFILL_PATTERN, RawInfillPatternParams, RunCtxInfillPattern, RunCtxInfillPatternInit
from slic3r_datatree_views import Layer, LayerIsland, LayerRegion, LayerRegionIsland, Object, Print
from slic3r_extrusion_views import MutableExtrusionEntity
from slic3r_geometry_views import ExPolygonCollection
from slic3r_pipeline import Session, _report_failure
from slic3r_run_context import PluginCall
from slic3r_surface_views import Surface


@dataclass
class InfillSurfaceInput:
    """Borrow one surface; a support surface may have no model island or primary region."""

    layer: Layer | None
    island: LayerIsland | None
    region_island: LayerRegionIsland | None
    primary_region: LayerRegion | None
    surface: Surface
    no_overlap_areas: ExPolygonCollection | None = None


@dataclass
class InfillPatternAssignment:
    """Associate a copied recipe with borrowed surfaces on one region island."""

    island: LayerIsland
    region_island: LayerRegionIsland
    params: RawInfillPatternParams
    surfaces: tuple[Surface, ...]


class InfillPatternObject:
    """Borrow the assignments for one object during preparation."""

    def __init__(self, api, record) -> None:
        """Borrow the object's preparation record."""
        self._api = api
        self._record = record

    def object(self) -> Object:
        """Borrow the object from this preparation record."""
        return Object(self._api, self._record.object)

    def assignments(self) -> Iterator[InfillPatternAssignment]:
        """Yield borrowed surfaces with private copies of their recipe."""
        for index in range(self._record.assignment_count):
            row = self._record.assignments[index]
            yield InfillPatternAssignment(
                LayerIsland(self._api, row.layer_island), LayerRegionIsland(self._api, row.region_island),
                RawInfillPatternParams.from_buffer_copy(row.params.contents),
                tuple(Surface(self._api, row.surfaces[i]) for i in range(row.surface_count)),
            )


@abi_requires_headers("steps/slic3r_step_infill.h")
class InfillPatternBatch:
    """Borrow the host's assignments grouped by object for one pattern."""

    def __init__(self, api, address: int) -> None:
        """Borrow the batch until preparation returns."""
        self._api = api
        self._record = RunCtxInfillPatternInit.from_address(address)

    def print(self) -> Print:
        """Borrow the Print receiving the pattern's paths."""
        return Print(self._api, self._record.print)

    def object_count(self) -> int:
        """Return the number of assigned objects."""
        return self._record.object_count

    def object_at(self, index: int) -> InfillPatternObject:
        """Borrow the assignments for a valid object index."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return InfillPatternObject(self._api, self._record.objects[index])


@abi_requires_headers("steps/slic3r_step_infill.h")
class InfillPatternSurface:
    """Borrow one target and writable output with a local recipe copy."""

    def __init__(self, api, address: int) -> None:
        """Lend the geometry and output only until generation returns."""
        record = RunCtxInfillPattern.from_address(address)
        self.print = Print(api, record.print)
        self.object = Object(api, record.object)
        self.target = _surface_input(api, record)
        self.params = RawInfillPatternParams.from_buffer_copy(record.params.contents)
        self.output = MutableExtrusionEntity(api, record.output)


def _surface_input(api, record) -> InfillSurfaceInput:
    """Borrow geometry from a pattern or modifier record."""
    return InfillSurfaceInput(
        Layer(api, record.layer) if record.layer else None,
        LayerIsland(api, record.island) if record.island else None,
        LayerRegionIsland(api, record.region_island) if record.region_island else None,
        LayerRegion(api, record.primary_region) if record.primary_region else None,
        Surface(api, record.surface),
        ExPolygonCollection(api, record.no_overlap_areas) if record.no_overlap_areas else None,
    )


@abi_requires_headers("slic3r_infill_pattern.h", "steps/slic3r_step_infill.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class InfillPatternPlugin(PluginBase):
    """Publish a generator and, optionally, paired state hooks."""

    requires_preparation: bool = False

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Copy the provider descriptor with its fixed step."""
        super().__init__(plugin_id, INFILL_PATTERN, **metadata)

    def prepare(self, call: PluginCall, batch: InfillPatternBatch) -> Session | None:
        """Return no state by default."""
        return None

    def generate(self, call: PluginCall, state: Session | None, surface: InfillPatternSurface) -> None:
        """Write this surface's extrusion into its borrowed output."""
        raise NotImplementedError

    def finish(self, call: PluginCall, state: Session) -> None:
        """Perform no explicit state cleanup by default."""

    def _slic3r_pattern_hooks(self) -> int:
        """Describe the mandatory generator and the optional paired hooks."""
        if type(self).generate is InfillPatternPlugin.generate:
            raise TypeError("Infill pattern must implement generate")
        prepare = type(self).prepare is not InfillPatternPlugin.prepare
        finish = type(self).finish is not InfillPatternPlugin.finish
        if prepare != finish or self.requires_preparation and not prepare:
            raise TypeError("Infill pattern prepare and finish must be implemented together when required")
        return int(prepare) | (int(bool(self.requires_preparation)) << 1)

    def _slic3r_pattern_prepare(self, api, address: int, batch: int) -> tuple[bool, Session | None]:
        """Return the status and optional state, including a state produced just before stop."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            result = self.prepare(call, InfillPatternBatch(api, batch))
            if result is not None and not isinstance(result, Session):
                raise TypeError("Infill pattern prepare must return a Session or None")
            return not call.is_cancelled(), result
        except BaseException as exc:
            _report_failure(call, "infill pattern prepare", exc)
            return False, None

    def _slic3r_pattern_generate(self, api, address: int, surface: int, state: Session | None) -> bool:
        """Generate one surface and return false on failure or observed stop."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            if self.generate(call, state, InfillPatternSurface(api, surface)) is not None:
                raise TypeError("Infill pattern generate must return None")
            return not call.is_cancelled()
        except BaseException as exc:
            _report_failure(call, "infill pattern generate", exc)
            return False

    def _slic3r_pattern_finish(self, api, address: int, state: Session) -> None:
        """Finish a transferred state even when the Print was stopped."""
        call = PluginCall(api, address)
        try:
            self.finish(call, state)
        except BaseException as exc:
            _report_failure(call, "infill pattern finish", exc)


__all__ = ["InfillPatternPlugin", "InfillPatternBatch", "InfillPatternObject", "InfillPatternSurface"]
