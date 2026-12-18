#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Place starts on closed extrusion loops during print ordering.

Return a SeamPlacerPlugin from register_plugin. Create one Session from the
borrowed plan and regions. Priority and placement can overlap on that session;
do not retain geometry from these calls or mutate it. The host joins placements
before calling destroy. The private adapters lend the geometry and write
result records only after validating the return value and checking for a stop.
"""

import ctypes
import math
import operator

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import CPoint, SEAM_PLACER
from slic3r_datatree_views import LayerRegion, PrintRegion
from slic3r_extrusion_views import ExtrusionEntity
from slic3r_pipeline import Session, _report_failure
from slic3r_printing_plan_views import MutablePrintingPlan
from slic3r_run_context import PluginCall


class SeamRegionBatch:
    """Lend the plan and ordered array of PrintRegions during create."""

    def __init__(self, api, plan, regions, count):
        """Keep borrowed addresses for the duration of create."""
        self._api = api
        self._plan = plan
        self._regions = ctypes.cast(regions, ctypes.POINTER(ctypes.c_void_p))
        self._count = count

    def plan(self) -> MutablePrintingPlan:
        """Borrow the plan passed to the provider."""
        return MutablePrintingPlan(self._api, self._plan)

    def region_count(self) -> int:
        """Return the number of borrowed regions."""
        return self._count

    def region_at(self, index: int) -> PrintRegion:
        """Borrow the region at a zero-based index or raise IndexError."""
        index = operator.index(index)
        if not 0 <= index < self._count:
            raise IndexError("seam region index out of range")
        return PrintRegion(self._api, self._regions[index])


@abi_requires_headers("steps/slic3r_step_seam_placer.h", "slic3r_plugin_types.h", "slic3r_plugin_call_context.h")
class SeamPlacerPlugin(PluginBase):
    """Publish the four operations of a seam placement provider."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Register this provider's identity and fixed step."""
        super().__init__(plugin_id, SEAM_PLACER, **metadata)

    def create(self, call: PluginCall, batch: SeamRegionBatch) -> Session:
        """Prepare the state shared by the placement workers."""
        raise NotImplementedError

    def get_priority(self, call: PluginCall, session: Session, loop: ExtrusionEntity,
                     region: LayerRegion) -> float:
        """Return a finite score for the region sharing this loop."""
        raise NotImplementedError

    def place_seam(self, call: PluginCall, session: Session, loop: ExtrusionEntity,
                   region: LayerRegion, approach: CPoint) -> CPoint:
        """Return a point on the loop using scaled platter coordinates."""
        raise NotImplementedError

    def destroy(self, call: PluginCall, session: Session) -> None:
        """Release any additional resources after the workers join."""

    def _slic3r_seam_create(self, api, address, plan, regions, count):
        """Prepare state and report a failure without returning a session."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            state = self.create(call, SeamRegionBatch(api, plan, regions, count))
            if not isinstance(state, Session):
                raise TypeError("seam create must return a Session")
            # The host owns cleanup even if create requested a stop after making state.
            return state
        except BaseException as exc:
            _report_failure(call, "seam create", exc)
            return None

    def _slic3r_seam_priority(self, api, address, state, loop, region, output):
        """Copy a finite C float to the output only on success."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            value = self.get_priority(call, state, ExtrusionEntity(api, loop), LayerRegion(api, region))
            priority = ctypes.c_float(value).value
            if not math.isfinite(priority):
                raise ValueError("seam priority must be finite")
            call.throw_if_cancelled()
            ctypes.c_float.from_address(output).value = priority
            return True
        except BaseException as exc:
            _report_failure(call, "seam priority", exc)
            return False

    def _slic3r_seam_place(self, api, address, state, loop, region, x, y, output):
        """Copy a point to the output only on success; the host checks that it lies on the loop."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            point = self.place_seam(call, state, ExtrusionEntity(api, loop), LayerRegion(api, region), CPoint(x, y))
            if not isinstance(point, CPoint):
                raise TypeError("place_seam must return a CPoint")
            call.throw_if_cancelled()
            ctypes.memmove(output, ctypes.byref(point), ctypes.sizeof(CPoint))
            return True
        except BaseException as exc:
            _report_failure(call, "seam placement", exc)
            return False

    def _slic3r_seam_destroy(self, api, address, state):
        """Run provider cleanup even when the call is stopped."""
        call = PluginCall(api, address)
        try:
            self.destroy(call, state)
        except BaseException as exc:
            _report_failure(call, "seam destroy", exc)


__all__ = ["SeamPlacerPlugin", "SeamRegionBatch"]
