#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Supply edits and local geometry for the manager's wipe tower.

Register a WipeTowerWipePlugin. Edit the borrowed whole plan first, collect
requests by value from the post-edit plan, then write local geometry into
the manager's borrowed roots. A request's anchors are indices into the
post-edit plan. The band rectangle and exit use millimeters; points written
to roots use scaled local coordinates. Return None from generate to leave
the exit unchanged. Stop collecting immediately if the reporter returns
False; that is not a provider error. No callback inputs survive the call.
"""

import ctypes
import math
import operator
from collections.abc import Callable
from dataclasses import dataclass

import slic3r_api_generated as raw
from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_datatree_views import Print
from slic3r_extrusion_views import MutableExtrusionEntity
from slic3r_pipeline import _report_failure
from slic3r_printing_plan_views import MutablePrintingPlan, PrintingPlan
from slic3r_run_context import PluginCall


def _unsigned(value, maximum):
    """Convert an integer without wrapping when written to the C record."""
    value = operator.index(value)
    if not 0 <= value <= maximum:
        raise ValueError("wipe tower index or identifier is outside its C range")
    return value


@abi_requires_headers("steps/slic3r_step_wipe_tower_wipe.h")
@dataclass(frozen=True)
class WipeTowerAnchor:
    """An insertion point inside an ordered tool visit of the post-edit plan."""

    group_idx: int
    layer_group_idx: int
    tool_group_idx: int
    extrusion_idx: int

    @classmethod
    def _copy(cls, value):
        """Copy the four indices from a borrowed request."""
        return cls(value.group_idx, value.layer_group_idx, value.tool_group_idx, value.extrusion_idx)

    def _raw(self):
        """Build an independent C anchor with checked indices."""
        return raw.CWipeTowerAnchor(*(_unsigned(value, 0xFFFFFFFF) for value in
            (self.group_idx, self.layer_group_idx, self.tool_group_idx, self.extrusion_idx)))


@abi_requires_headers("steps/slic3r_step_wipe_tower_wipe.h")
@dataclass(frozen=True)
class WipeTowerRequest:
    """One band request, copied when reported to the manager."""

    private_id: int
    incoming: WipeTowerAnchor
    outgoing: WipeTowerAnchor
    has_incoming: bool
    has_outgoing: bool
    purge_volume: float
    floating: bool

    @classmethod
    def _copy(cls, value):
        """Copy the request and both anchors without retaining its native address."""
        return cls(value.private_id, WipeTowerAnchor._copy(value.incoming), WipeTowerAnchor._copy(value.outgoing),
                   bool(value.has_incoming), bool(value.has_outgoing), value.purge_volume, bool(value.floating))

    def _raw(self):
        """Build the submitted record; the manager validates anchors against the plan."""
        return raw.CWipeTowerRequest(_unsigned(self.private_id, 0xFFFFFFFFFFFFFFFF),
            self.incoming._raw(), self.outgoing._raw(), bool(self.has_incoming), bool(self.has_outgoing),
            self.purge_volume, bool(self.floating))


@abi_requires_headers("steps/slic3r_step_wipe_tower_wipe.h")
@dataclass(frozen=True)
class WipeTowerBand:
    """Copied path bounds and two optional, non-owning output roots.

    The usable width is max.x - min.x. An entry copied from the previous band's
    exit may lie outside these bounds; use it only to pick a side, never to
    extrude a connector. The built-in wipe_tower.wipe.toolchange.default
    provider starts the first row at the nearer X edge.
    """

    tower_catalog_id: int
    print_z: float
    layer_height: float
    min: raw.CVec2d
    max: raw.CVec2d
    entry: raw.CVec2d
    extrusion_width: float
    incoming_root: MutableExtrusionEntity | None
    outgoing_root: MutableExtrusionEntity | None
    line_spacing: float

    @classmethod
    def _borrow(cls, api, value):
        """Copy scalar inputs and borrow the roots for one generation."""
        minimum, maximum, entry = (raw.CVec2d(point.x, point.y) for point in (value.min, value.max, value.entry))
        return cls(value.tower_catalog_id, value.print_z, value.layer_height, minimum, maximum, entry,
                   value.extrusion_width,
                   MutableExtrusionEntity(api, value.incoming_root) if value.incoming_root else None,
                   MutableExtrusionEntity(api, value.outgoing_root) if value.outgoing_root else None,
                   value.line_spacing)


@abi_requires_headers("steps/slic3r_step_wipe_tower_wipe.h", "slic3r_plugin_call_context.h",
                      "slic3r_plugin_types.h", "slic3r_printing_plan.h")
class WipeTowerWipePlugin(PluginBase):
    """Publish the edit, collect and generate operations without a session."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Use the wipe service step and copy the provider descriptor."""
        super().__init__(plugin_id, raw.WIPE_TOWER_WIPE, **metadata)

    def edit(self, call: PluginCall, print: Print, plan: MutablePrintingPlan) -> None:
        """Edit the whole plan before any provider collects requests."""

    def collect(self, call: PluginCall, print: Print, plan: PrintingPlan,
                report: Callable[[WipeTowerRequest], bool]) -> None:
        """Submit requests synchronously, stopping on the first refusal."""
        raise NotImplementedError

    def generate(self, call: PluginCall, print: Print, plan: PrintingPlan,
                 request: WipeTowerRequest, band: WipeTowerBand) -> raw.CVec2d | None:
        """Write local geometry into the supplied roots and optionally give an exit."""
        raise NotImplementedError

    def _slic3r_wipe_edit(self, api, address, print_, plan):
        """Lend mutable plan data and report a failure on the provider's call."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            self.edit(call, Print(api, print_), MutablePrintingPlan(api, plan))
        except BaseException as exc:
            _report_failure(call, "wipe edit", exc)

    def _slic3r_wipe_collect(self, api, address, print_, plan, context, report):
        """Lend the plan and copy requests through the host's borrowed reporter."""
        call = PluginCall(api, address)
        reporter = raw.WIPE_TOWER_REPORT_REQUEST(report)

        def emit(request):
            """Copy a request into the host or return False when it refuses."""
            call.throw_if_cancelled()
            if not isinstance(request, WipeTowerRequest):
                raise TypeError("report requires a WipeTowerRequest")
            value = request._raw()
            return bool(reporter(context, ctypes.byref(value)))

        try:
            call.throw_if_cancelled()
            self.collect(call, Print(api, print_), PrintingPlan(api, plan), emit)
        except BaseException as exc:
            _report_failure(call, "wipe collect", exc)

    def _slic3r_wipe_generate(self, api, address, print_, plan, request, band, output):
        """Lend roots and copy a finite exit only when supplied on success."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            tail = self.generate(call, Print(api, print_), PrintingPlan(api, plan),
                                 WipeTowerRequest._copy(raw.CWipeTowerRequest.from_address(request)),
                                 WipeTowerBand._borrow(api, raw.CWipeTowerBand.from_address(band)))
            if tail is None:
                return
            if not isinstance(tail, raw.CVec2d) or not math.isfinite(tail.x) or not math.isfinite(tail.y):
                raise ValueError("wipe exit must be a finite CVec2d or None")
            call.throw_if_cancelled()
            ctypes.memmove(output, ctypes.byref(tail), ctypes.sizeof(tail))
        except BaseException as exc:
            _report_failure(call, "wipe generate", exc)


__all__ = ["WipeTowerAnchor", "WipeTowerBand", "WipeTowerRequest", "WipeTowerWipePlugin"]
