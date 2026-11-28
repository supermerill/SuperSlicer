#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""High-level Python views for the remaining execution-step payloads.

Address-based legacy views validate the step before exposing borrowed host
objects; the pipeline payloads are selected by the pipeline step that supplied
their record. Support and support-toolpath providers use Execution.payload to
borrow their batch, then object_at() for each assigned record. Those records
keep their original address when passed back to the pattern callbacks.
Data-tree and printing-plan handles are wrapped in their normal
Python views. The legacy G-code context returns the opaque firmware
address; the pipeline writer borrows a typed view of that instance.

All returned handles are borrowed and valid only during the current
legacy or pipeline callback. Collection setters
document the few operations that move plugin-owned content into the host.
Nothing in this module frees a payload or a host-owned data-tree object.

``FinalizeSlicingContext`` reads support completion and local request masks before
the printing plan exists. It can replace several corrected copies of infill trees
in one checked call, so a failed correction does not leave only some paths changed.
After success, the wrappers for those copies own the old contents.
"""

from __future__ import annotations

import ctypes
from collections.abc import Callable
import operator
from typing import TYPE_CHECKING

import slic3r_api_generated as _raw

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import (
    PluginRunContext,
    RawInfillPatternParams,
    RawFinalInfillReplacement,
    RunCtxDetectSupportSpots,
    RunCtxExtrusionEdition,
    RunCtxExtrusionOrdering,
    RunCtxExtrusionSimplification,
    RunCtxFinalizeSlicing,
    RunCtxGenerateGcode,
    RunCtxGenerateSupport,
    PipelineGenerateSupportPayload,
    RunCtxGenerateWipeTower,
    RunCtxGroupInfillRegions,
    RunCtxLayerExtrusionEdition,
    RunCtxLayerStiching,
    RunCtxPrepareForPerimeters,
    RunCtxPrepareInfill,
    RunCtxSkirtBrim,
    RunCtxSupportDemand,
    RunCtxSupportToolpath,
    PipelineSupportToolpathPayload,
    STEP_EXTRUSION_EDIT,
    STEP_EXTRUSION_SIMPLIFICATION,
    STEP_GCODE,
    STEP_INFILL_GROUP,
    STEP_LAYER_EXTRUSION_EDIT,
    STEP_LAYER_STICHING,
    STEP_ORDERING,
    STEP_PRE_INFILL,
    STEP_SKIRT_BRIM,
    STEP_SUPPORT_DEMAND,
    STEP_SUPPORT_SPOT,
    STEP_WIPETOWER,
)
from slic3r_datatree_views import (
    Layer,
    LayerIsland,
    LayerRegion,
    LayerRegionIsland,
    MutablePrint,
    Object,
    Print,
)
from slic3r_extrusion_views import MutableExtrusionEntity
from slic3r_geometry_views import ExPolygonCollection, MutableExPolygonCollection
from slic3r_printing_plan_views import (
    LayerExtrusionEditPrintingLayerGroup,
    MutablePrintingPlan,
    PrintingGroup,
    PrintingPlan,
)
from slic3r_surface_views import Surface
from slic3r_run_context import PluginCall, PluginRunContextView, _exception_snapshot, _raise_exception_snapshot

if TYPE_CHECKING:
    from steps.gcode_firmware import GCodeFirmwareView
    from steps.wipe_tower import WipeTowerBand, WipeTowerRequest


def _address(handle) -> int:
    """Return a numeric C handle without changing or taking its ownership."""
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    if hasattr(handle, "address"):
        return int(handle.address)
    try:
        return int(handle)
    except (TypeError, ValueError):
        return int(ctypes.cast(handle, ctypes.c_void_p).value or 0)


def _void_p(handle) -> ctypes.c_void_p:
    return ctypes.c_void_p(_address(handle))


class _PayloadContext(PluginRunContextView):
    """Shared validated storage for one borrowed ctypes step payload."""

    def __init__(self, api, common: PluginRunContext, payload_ptr) -> None:
        super().__init__(api, common)
        self._payload_ptr = payload_ptr
        self.payload = payload_ptr.contents

    @classmethod
    def _from_run_context(cls, api, run_ctx_address: int, step: int, payload_type, required=()):
        if not run_ctx_address:
            return None
        common = PluginRunContext.from_address(int(run_ctx_address))
        if common.step != step or not common.data:
            return None
        payload_ptr = ctypes.cast(common.data, ctypes.POINTER(payload_type))
        payload = payload_ptr.contents
        if any(not getattr(payload, field) for field in required):
            return None
        return cls(api, common, payload_ptr)


class _PrintObjectContext(_PayloadContext):
    """Base for simple object steps with borrowed read-only Print and Object."""

    def _print(self) -> Print:
        return Print(self.api, self.payload.print)

    def _object(self) -> Object:
        return Object(self.api, self.payload.object)


@abi_requires_headers("steps/slic3r_step_pre_perimeter.h")
class PrePerimeterObject:
    """Borrow a record from PipelinePrePerimeterPayload.objects immediately before perimeter generation."""

    def __init__(self, api, payload: RunCtxPrepareForPerimeters) -> None:
        """Require the host's Print and object handles; retain neither owner."""
        if not payload.print or not payload.object:
            raise ValueError("Incomplete pre-perimeter object record")
        self._api = api
        self.payload = payload

    def pre_perimeter_print(self) -> Print:
        """Borrow the Print for the lifetime of the pipeline execution."""
        return Print(self._api, self.payload.print)

    def pre_perimeter_object(self) -> Object:
        """Borrow the assigned object for the lifetime of the pipeline execution."""
        return Object(self._api, self.payload.object)


@abi_requires_headers("steps/slic3r_step_pre_infill.h")
class PreInfillContext(_PrintObjectContext):
    """Read-only object context used to prepare surfaces before infill grouping."""

    @classmethod
    def from_pre_infill_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_PRE_INFILL, RunCtxPrepareInfill, ("print", "object"))

    def pre_infill_print(self) -> Print:
        return self._print()

    def pre_infill_object(self) -> Object:
        return self._object()


@abi_requires_headers("steps/slic3r_step_infill_group.h")
class InfillGroupingContext(_PrintObjectContext):
    """Read-only object context for plugins grouping compatible infill regions."""

    @classmethod
    def from_infill_grouping_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_INFILL_GROUP, RunCtxGroupInfillRegions, ("print", "object"))

    def infill_grouping_print(self) -> Print:
        return self._print()

    def infill_grouping_object(self) -> Object:
        return self._object()


@abi_requires_headers("steps/slic3r_step_support.h")
class SupportObject:
    """Borrow one support-generation record and its pattern callbacks."""

    def __init__(self, api, payload: RunCtxGenerateSupport) -> None:
        """Validate the required handles and keep the original record address for callbacks."""
        if not all((payload.print, payload.object, payload.resolve_pattern_id, payload.generate_pattern)):
            raise ValueError("Incomplete support object record")
        self._api = api
        self.payload = payload
        self._payload_ptr = ctypes.pointer(payload)

    def support_print(self) -> Print:
        """Borrow the Print until the session ends."""
        return Print(self._api, self.payload.print)

    def support_object(self) -> Object:
        """Borrow the assigned object until the session ends."""
        return Object(self._api, self.payload.object)

    def support_resolve_pattern_id(self, plugin_id: str) -> int:
        """Runtime id of an INFILL_PATTERN plugin, valid only during this step run."""
        return int(self.payload.resolve_pattern_id(self._payload_ptr, plugin_id.encode("utf-8")))

    def support_generate_pattern(
        self, pattern_id: int, layer, island, region_island, primary_region,
        surface, no_overlap_areas, params, output: MutableExtrusionEntity,
    ) -> bool:
        """Fill ``surface`` into the caller-owned ``output``; the host never publishes it at this step.

        The caller only reads ``output`` (for example to sample points).
        ``layer``, ``island``, ``region_island``, ``primary_region`` and
        ``no_overlap_areas`` may be None at this step. ``params`` is a complete
        caller-built RawInfillPatternParams (see the C header for the fields to
        set). False means nothing was generated: an unknown id, a pattern
        refused by this step, or an error contained by the host (a pattern
        setup() or run failure, or a cancellation). In the last case ``output``
        is left as an empty collection, no exception is raised, and the step
        stops with the standard "was cancelled" error once the family returns;
        return from the family soon.
        """
        params_ptr = ctypes.byref(params) if isinstance(params, RawInfillPatternParams) else params
        return bool(self.payload.generate_pattern(
            self._payload_ptr, int(pattern_id), _void_p(layer), _void_p(island),
            _void_p(region_island), _void_p(primary_region), _void_p(surface),
            _void_p(no_overlap_areas), params_ptr, _void_p(output),
        ))


@abi_requires_headers("steps/slic3r_step_support_toolpath.h")
class SupportToolpathObject:
    """Borrow one object's support auxiliary surfaces and pattern callbacks."""

    def __init__(self, api, payload: RunCtxSupportToolpath) -> None:
        """Validate the required handles and keep the original record address for callbacks."""
        if not all((payload.print, payload.object, payload.resolve_pattern_id, payload.generate_pattern)):
            raise ValueError("Incomplete support toolpath object record")
        self._api = api
        self.payload = payload
        self._payload_ptr = ctypes.pointer(payload)

    def support_toolpath_print(self) -> Print:
        """The print being processed; use it only during this callback."""
        return Print(self._api, self.payload.print)

    def support_toolpath_object(self) -> Object:
        """The object whose support auxiliary layers the algorithm processes."""
        return Object(self._api, self.payload.object)

    def support_toolpath_resolve_pattern_id(self, plugin_id: str) -> int:
        """Runtime id of an INFILL_PATTERN plugin, valid only during this step run."""
        return int(self.payload.resolve_pattern_id(self._payload_ptr, plugin_id.encode("utf-8")))

    def support_toolpath_generate_pattern(
        self, pattern_id: int, layer, island, region_island, primary_region,
        surface, no_overlap_areas, params, output: MutableExtrusionEntity,
    ) -> bool:
        """Fill ``surface`` into borrowed/plugin-owned ``output``; the caller publishes it.

        ``params`` is a complete caller-built RawInfillPatternParams (see the C
        header for the fields to set). False means nothing was generated
        because of an unknown id or a pattern refused by this step.
        """
        params_ptr = ctypes.byref(params) if isinstance(params, RawInfillPatternParams) else params
        return bool(self.payload.generate_pattern(
            self._payload_ptr, int(pattern_id), _void_p(layer), _void_p(island),
            _void_p(region_island), _void_p(primary_region), _void_p(surface),
            _void_p(no_overlap_areas), params_ptr, _void_p(output),
        ))


@abi_requires_headers("steps/slic3r_step_support.h")
class SupportBatch:
    """Borrow support-generation records in Print order."""

    def __init__(self, api, _call, address: int) -> None:
        """Borrow the batch at the address supplied by the loader."""
        self._api = api
        self._batch = PipelineGenerateSupportPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of assigned records."""
        return self._batch.count

    def object_at(self, index: int) -> SupportObject:
        """Borrow the assigned object or raise IndexError for an invalid index."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return SupportObject(self._api, self._batch.objects[index])


@abi_requires_headers("steps/slic3r_step_support_toolpath.h")
class SupportToolpathBatch:
    """Borrow support toolpath records and their corresponding Print indices."""

    def __init__(self, api, _call, address: int) -> None:
        """Borrow the indexed batch at the address supplied by the loader."""
        self._api = api
        self._batch = PipelineSupportToolpathPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of assigned records."""
        return self._batch.count

    def total_object_count(self) -> int:
        """Return the Print's object count, including unassigned objects."""
        return self._batch.total_object_count

    def object_index_at(self, index: int) -> int:
        """Return the Print index of an assigned record or raise IndexError."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return self._batch.object_indices[index]

    def object_at(self, index: int) -> SupportToolpathObject:
        """Borrow the assigned object or raise IndexError for an invalid index."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return SupportToolpathObject(self._api, self._batch.objects[index])


@abi_requires_headers("steps/slic3r_step_support_spot.h")
class SupportSpotContext(_PrintObjectContext):
    """Read-only object context for detecting local support spots."""

    @classmethod
    def from_support_spot_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_SUPPORT_SPOT, RunCtxDetectSupportSpots, ("print", "object"))

    def support_spot_print(self) -> Print:
        return self._print()

    def support_spot_object(self) -> Object:
        return self._object()


@abi_requires_headers("steps/slic3r_step_wipetower.h")
class WipeTowerContext(_PayloadContext):
    """Borrow the Print and mutable whole plan without callable wipe services."""

    @classmethod
    def from_wipe_tower_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_WIPETOWER, RunCtxGenerateWipeTower, ("print", "plan"))

    def wipe_tower_print(self) -> Print:
        """Borrow the read-only source print for this callback."""
        return Print(self.api, self.payload.print)

    def wipe_tower_plan(self) -> MutablePrintingPlan:
        """Borrow the working plan for whole-plan edits during this callback."""
        return MutablePrintingPlan(self.api, self.payload.plan)


@abi_requires_headers("steps/slic3r_step_wipetower.h", "slic3r_printing_plan.h", "slic3r_plugin_call_context.h")
class WipeTowerPayload:
    """Borrow the whole plan and its dispatchers for the active manager."""

    def __init__(self, api, call: PluginCall, address: int):
        """Keep the original payload and call together for dispatch."""
        self._api = api
        self._call = call
        self._record = RunCtxGenerateWipeTower.from_address(address)

    def print(self) -> Print:
        """Borrow the read-only source Print."""
        return Print(self._api, self._record.print)

    def plan(self) -> MutablePrintingPlan:
        """Borrow the working plan owned by the manager's host."""
        return MutablePrintingPlan(self._api, self._record.plan)

    def wipe_plugin_count(self) -> int:
        """Return the number of available wipe providers in dispatch order."""
        return self._record.wipe_plugin_count

    def _dispatch(self, name, index, *arguments) -> bool:
        """Pass the unchanged record and call with an in-range provider index."""
        index = operator.index(index)
        if not 0 <= index < self.wipe_plugin_count():
            raise IndexError("wipe provider index out of range")
        callback = getattr(self._record, name)
        if not callback:
            raise RuntimeError(f"the host did not supply {name}")
        return bool(callback(ctypes.byref(self._record), self._call._handle, index, *arguments))

    def edit_wipe(self, index: int) -> bool:
        """Dispatch an edit; False tells the manager to stop."""
        return self._dispatch("edit_wipe", index)

    def collect_wipe(self, index: int, report: Callable[[WipeTowerRequest], bool]) -> bool:
        """Copy requests into the reporter; an exception is re-raised after dispatch, and a refusal is final."""
        from steps.wipe_tower import WipeTowerRequest

        failure = None
        refused = False

        @_raw.WIPE_TOWER_REPORT_REQUEST
        def receive(_, request):
            """Keep a refusal terminal and never let an exception leave the C callback."""
            nonlocal failure, refused
            if not refused:
                try:
                    refused = not report(WipeTowerRequest._copy(request.contents))
                except BaseException as exc:
                    failure = _exception_snapshot(exc)
                    refused = True
            return int(not refused)

        success = self._dispatch("collect_wipe", index, None, receive)
        if failure is not None:
            self._call.throw_if_cancelled()
            _raise_exception_snapshot(failure)
        return success

    def generate_wipe(self, index: int, request: WipeTowerRequest, band: WipeTowerBand) -> _raw.CVec2d | None:
        """Lend the manager's roots to one provider and copy its exit on success."""
        request_record = request._raw()
        band_record = _raw.CWipeTowerBand(band.tower_catalog_id, band.print_z, band.layer_height,
            band.min, band.max, band.entry, band.extrusion_width,
            _address(band.outgoing_root), _address(band.incoming_root), band.line_spacing)
        exit = _raw.CVec2d(band.entry.x, band.entry.y)
        if not self._dispatch("generate_wipe", index, ctypes.byref(request_record),
                              ctypes.byref(band_record), ctypes.byref(exit)):
            return None
        return exit


@abi_requires_headers("steps/slic3r_step_finalize_slicing.h", "slic3r_plugin_call_context.h")
class FinalizeSlicingContext:
    """Replace corrected infill before path ordering, with support paths available.

    The context, object and request masks are borrowed only for the current run.
    Query completion before interpreting an empty mask as a calculated result.
    """

    def __init__(self, api, call: PluginCall, record: RunCtxFinalizeSlicing):
        """Borrow one object record from the batch for the duration of its synchronous call."""
        self.api = api
        self._call = call
        self.payload = record

    def finalize_slicing_print(self) -> Print:
        """Borrow the source Print from the object record."""
        return Print(self.api, self.payload.print)

    def finalize_slicing_object(self) -> Object:
        """Borrow the object whose infill roots may be exchanged."""
        return Object(self.api, self.payload.object)

    def support_demand_computed(self) -> bool:
        """Return whether final requests were computed, including an empty result."""
        return bool(self.payload.support_demand_computed)

    def support_material_generated(self) -> bool:
        """Return whether material producers completed or no material was expected.

        This flag does not imply that any support paths exist.
        """
        return bool(self.payload.support_material_generated)

    def requested_support_areas(self, island: LayerIsland) -> ExPolygonCollection:
        """Borrow final requests on an island of this object for the current run.

        The mask is not printed material; interpret emptiness only after demand completes.
        """
        return ExPolygonCollection(self.api, self.payload.get_requested_support_areas(island.c_handle()))

    def replace_infill_buckets(self, replacements) -> bool:
        """Exchange unique existing buckets with storage-owned donors as one checked batch.

        Each pair is (borrowed_destination, stored_donor), or their addresses.
        Use this call's execution storage and only this object's existing infill/gap/ironing
        roots. Destinations and donors must each be unique. False leaves both sides
        unchanged; success leaves donors owning old contents and invalidates prior
        descendant views. Python conversion/allocation errors propagate before C.
        """
        pairs = list(replacements)
        entries = (RawFinalInfillReplacement * len(pairs))()
        for index, (destination, donor) in enumerate(pairs):
            entries[index].destination = _address(destination)
            entries[index].prepared = _address(donor)
        return bool(self.api.host.replace_infill_buckets_v2(
            self._call.c_handle(), self.payload.object, entries, len(entries)
        ))


@abi_requires_headers("steps/slic3r_step_extrusion_simplification.h")
class ExtrusionSimplificationContext(_PrintObjectContext):
    """Object context for simplifying the object's extrusion trees in place."""

    @classmethod
    def from_extrusion_simplification_run_context(cls, api, address: int):
        return cls._from_run_context(
            api, address, STEP_EXTRUSION_SIMPLIFICATION, RunCtxExtrusionSimplification, ("print", "object")
        )

    def extrusion_simplification_print(self) -> Print:
        return self._print()

    def extrusion_simplification_object(self) -> Object:
        return self._object()


@abi_requires_headers("steps/slic3r_step_layer_stiching.h")
class LayerStitchingContext(_PrintObjectContext):
    """Object context for joining compatible paths after per-layer editing."""

    @classmethod
    def from_layer_stitching_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_LAYER_STICHING, RunCtxLayerStiching, ("print", "object"))

    def layer_stitching_print(self) -> Print:
        return self._print()

    def layer_stitching_object(self) -> Object:
        return self._object()


@abi_requires_headers("steps/slic3r_step_skirt_brim.h")
class SkirtBrimContext(_PayloadContext):
    """Expose the host-owned mutable Print used to publish skirt/brim layers."""

    @classmethod
    def from_skirt_brim_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_SKIRT_BRIM, RunCtxSkirtBrim, ("print",))

    def skirt_brim_mutable_print(self) -> MutablePrint:
        """Borrow the mutable Print; never free or retain it after the callback."""
        return MutablePrint(self.api, self.payload.print)


class _PrintingPlanContext(_PayloadContext):
    """Common read-only Print plus a host-owned printing-plan work copy."""

    def _print(self) -> Print:
        return Print(self.api, self.payload.print)

    def _plan_handle(self) -> int:
        return _address(self.payload.plan)

    def _plan(self) -> MutablePrintingPlan:
        return MutablePrintingPlan(self.api, self.payload.plan)


@abi_requires_headers("steps/slic3r_step_ordering.h")
class OrderingContext(_PrintingPlanContext):
    """Context for ordering structures within a mutable host printing plan."""

    @classmethod
    def from_ordering_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_ORDERING, RunCtxExtrusionOrdering, ("print", "plan"))

    def ordering_print(self) -> Print:
        return self._print()

    def ordering_plan_handle(self) -> int:
        """Return the low-level borrowed plan address for legacy plugin code."""
        return self._plan_handle()

    def ordering_plan(self) -> MutablePrintingPlan:
        """Borrow the mutable ordering plan; never free or retain it after the callback."""
        return self._plan()


@abi_requires_headers("steps/slic3r_step_extrusion_edit.h")
class ExtrusionEditContext(_PrintingPlanContext):
    """Whole-plan extrusion-edit context."""

    @classmethod
    def from_extrusion_edit_run_context(cls, api, address: int):
        return cls._from_run_context(api, address, STEP_EXTRUSION_EDIT, RunCtxExtrusionEdition, ("print", "plan"))

    def extrusion_edit_print(self) -> Print:
        return self._print()

    def extrusion_edit_plan_handle(self) -> int:
        """Return the low-level borrowed plan address for legacy plugin code."""
        return self._plan_handle()

    def extrusion_edit_plan(self) -> MutablePrintingPlan:
        """Borrow the mutable whole-plan work copy for this callback."""
        return self._plan()


@abi_requires_headers("steps/slic3r_step_layer_extrusion_edit.h")
class LayerExtrusionEditContext(_PrintingPlanContext):
    """Per-layer plan context whose layer-group extrusion roots may be edited."""

    @classmethod
    def from_layer_extrusion_edit_run_context(cls, api, address: int):
        return cls._from_run_context(
            api,
            address,
            STEP_LAYER_EXTRUSION_EDIT,
            RunCtxLayerExtrusionEdition,
            ("print", "plan", "group", "layer_group"),
        )

    def layer_extrusion_edit_print(self) -> Print:
        return self._print()

    def layer_extrusion_edit_plan_handle(self) -> int:
        return self._plan_handle()

    def layer_extrusion_edit_plan(self) -> PrintingPlan:
        """Borrow read-only structural context shared by parallel layer jobs."""
        return PrintingPlan(self.api, self.payload.plan)

    def layer_extrusion_edit_group_handle(self) -> int:
        """Return the borrowed read-only PrintingGroup containing this job."""
        return _address(self.payload.group)

    def layer_extrusion_edit_group(self) -> PrintingGroup:
        """Borrow the containing group without granting structural mutation."""
        return PrintingGroup(self.api, self.payload.group)

    def layer_extrusion_edit_layer_group_handle(self) -> int:
        """Return the borrowed mutable PrintingLayerGroup owned by this job."""
        return _address(self.payload.layer_group)

    def layer_extrusion_edit_layer_group(self) -> LayerExtrusionEditPrintingLayerGroup:
        """Borrow a restricted view exposing mutation only on cloned roots."""
        return LayerExtrusionEditPrintingLayerGroup(self.api, self.payload.layer_group)

    def layer_extrusion_edit_group_index(self) -> int:
        return int(self.payload.group_idx)

    def layer_extrusion_edit_layer_group_index(self) -> int:
        return int(self.payload.layer_group_idx)


@abi_requires_headers("steps/slic3r_step_gcode.h")
class GCodeContext(_PrintingPlanContext):
    """Final output data with a borrowed opaque firmware handle."""

    @classmethod
    def from_gcode_run_context(cls, api, address: int):
        return cls._from_run_context(
            api,
            address,
            STEP_GCODE,
            RunCtxGenerateGcode,
            ("print", "plan", "output_path", "publish_reader_source_path"),
        )

    def gcode_print(self) -> Print:
        return self._print()

    def gcode_plan_handle(self) -> int:
        return self._plan_handle()

    def gcode_plan(self) -> PrintingPlan:
        """Borrow the finalized read-only plan owned by this G-code run."""
        return PrintingPlan(self.api, self.payload.plan)

    def gcode_firmware_handle(self) -> int:
        """Return the borrowed, non-callable firmware handle."""
        return _address(self.payload.firmware)


    def gcode_output_path(self) -> str:
        """Copy the borrowed UTF-8 output path into an independently owned Python string."""
        return self.payload.output_path.decode("utf-8")

    def publish_gcode_reader_source_path(self, path: str) -> None:
        """Publish the completed text file that the host Reader may consume.

        The host copies ``path`` during this call but does not own the file.
        The writer must keep it available while the resulting preview is used,
        and may publish at most one path during the current run.
        """
        if not isinstance(path, str) or not path:
            raise ValueError("the G-code Reader source path must be a non-empty string")
        encoded = path.encode("utf-8")
        if not self.payload.publish_reader_source_path(
            self.payload.reader_source_context, encoded
        ):
            raise RuntimeError("the host rejected the G-code Reader source path")


@abi_requires_headers("steps/slic3r_step_gcode.h", "slic3r_gcode_firmware.h", "slic3r_plugin_call_context.h")
class GCodePayload:
    """Borrow the final plan, firmware instance and destination for a writer."""

    def __init__(self, api, call: PluginCall, address: int):
        """Keep the record and writer call for this callback; the firmware is called through its own instance."""
        self._api = api
        self._call = call
        self._record = RunCtxGenerateGcode.from_address(address)

    def print(self) -> Print:
        """Borrow the read-only source Print."""
        return Print(self._api, self._record.print)

    def plan(self) -> PrintingPlan:
        """Borrow the finalized read-only plan."""
        return PrintingPlan(self._api, self._record.plan)

    def firmware(self) -> GCodeFirmwareView:
        """Borrow the host's instance without taking ownership."""
        from steps.gcode_firmware import GCodeFirmwareView

        return GCodeFirmwareView(self._api, self._record.firmware)

    def output_path(self) -> str:
        """Copy the destination from the writer's record."""
        return self._record.output_path.decode("utf-8")

    def publish_reader_source_path(self, path: str) -> None:
        """Publish one complete Reader source; the host copies the path, not the file."""
        if not isinstance(path, str) or not path or "\0" in path:
            raise ValueError("the G-code Reader source path must be a non-empty string without NUL")
        self._call.throw_if_cancelled()
        if not self._record.publish_reader_source_path(self._record.reader_source_context, path.encode("utf-8")):
            self._call.throw_if_cancelled()
            raise RuntimeError("the host rejected the G-code Reader source path")

@abi_requires_headers("steps/slic3r_step_support_demand.h")
class SupportDemandContext(_PrintObjectContext):
    """
    STEP_SUPPORT_DEMAND payload: the print and the object whose islands get a
    support demand.

    Read an island's demand with LayerIsland.support_demand(); edit it in place
    through support_demand_get_island_mutable(), available on every run context
    from STEP_SUPPORT_DEMAND through STEP_SUPPORT.
    """

    @classmethod
    def from_support_demand_run_context(cls, api, address: int):
        fields = ("print", "object")
        return cls._from_run_context(api, address, STEP_SUPPORT_DEMAND, RunCtxSupportDemand, fields)

    def support_demand_print(self) -> Print:
        return self._print()

    def support_demand_object(self) -> Object:
        return self._object()


__all__ = [
    "ExtrusionEditContext",
    "ExtrusionSimplificationContext",
    "GCodeContext",
    "GCodePayload",
    "InfillGroupingContext",
    "LayerExtrusionEditContext",
    "LayerStitchingContext",
    "OrderingContext",
    "FinalizeSlicingContext",
    "PreInfillContext",
    "PrePerimeterObject",
    "SkirtBrimContext",
    "SupportBatch",
    "SupportObject",
    "SupportDemandContext",
    "SupportSpotContext",
    "SupportToolpathBatch",
    "SupportToolpathObject",
    "WipeTowerContext",
    "WipeTowerPayload",
]
