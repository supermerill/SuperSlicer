#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Python helper for the perimeter generation plugin step.

Pipeline providers receive a PerimeterBatch. During run, call run_island
once per assigned island unless stopped, from the execution thread or a
task bound to it. The body borrows a PerimeterIsland until it returns.
Legacy providers receive a PerimeterContext for the current island.
Both paths group compatible layer regions and call
run_region_group(). The host owns the perimeter-node tree, calls registered
perimeter modules before/after each generated ring, and publishes the final
extrusions and fill areas back into the layer data tree.

Context contents
----------------

PerimeterIsland and PerimeterContext expose:

* read-only perimeter_print(), perimeter_object(), perimeter_layer(), and
  perimeter_island() views for the island being processed;
* LayerIsland.get_or_create_region_island(), from the data-tree views, when a
  generator needs an additional destination LayerRegionIsland;
* set_region_island_extrusion(), which publishes a generated extrusion tree to
  the selected LayerRegionIsland;
* run_region_group(), the host-managed perimeter loop. The plugin provides a
  synchronous node callback and the host calls active perimeter modules around
  each generated node.

PerimeterGenerationContextView is passed to the node callback and to perimeter
modules. It exposes the temporary root node, current LayerRegionIsland,
perimeter_generation_plugin_storage(), layer index, and callbacks to split a node or rebuild its
children. PerimeterNodeView exposes the node area, fill area, mutable extrusion
bucket, perimeter indexes, parent/children, and helpers for requesting more
perimeters.

Typical use
-----------

    # Inside pipeline_run; generate_island groups regions and calls run_region_group.
    for index in range(execution.payload.island_count()):
        execution.payload.run_island(index, generate_island)

The generator callback is synchronous. The state object and ctypes callback are
kept alive until run_region_group() returns.
"""

from __future__ import annotations

import ctypes
from typing import Callable, Iterable

from slic3r_api_generated import (
    PERIMETER_GENERATE_ISLAND,
    PERIMETER_GENERATE_NODE,
    PerimeterGenerationContext,
    PerimeterNode,
    PerimeterNodeSpan,
    PipelinePerimeterPayload,
    PluginRunContext,
    RAW_EXTRUSION_ROLE_INTERNAL_PERIMETER,
    RunCtxGeneratePerimeter,
    STEP_PERIMETER,
)
from slic3r_datatree_views import Layer, LayerIsland, LayerRegion, LayerRegionIsland, Object, Print
from slic3r_extrusion_views import ExtrusionEntity, MutableExtrusionEntity
from slic3r_geometry_views import ExPolygon, ExPolygonCollection, MutableExPolygonCollection
from slic3r_region_settings_views import RegionSettings
from slic3r_abi import abi_requires_headers
from slic3r_run_context import (
    PluginCall,
    PluginRunContextView,
    _clear_exception_references,
    _exception_snapshot,
    _raise_exception_snapshot,
)


def _address(handle) -> int:
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    if hasattr(handle, "handle"):
        return _address(handle.handle())
    return int(handle)


def _void_p(handle) -> ctypes.c_void_p:
    return ctypes.c_void_p(_address(handle))


def _region_handle(region) -> int:
    if isinstance(region, LayerRegion):
        return region.address
    return _address(region)


def _expolygon_handle(expolygon) -> int:
    if expolygon is None:
        return 0
    if isinstance(expolygon, ExPolygon):
        return expolygon.address
    return _address(expolygon)


def _expolygon_collection_handle(collection) -> int:
    if collection is None:
        return 0
    if isinstance(collection, ExPolygonCollection):
        return collection.address
    return _address(collection)


def _extrusion_handle(extrusion) -> int:
    if extrusion is None:
        return 0
    if isinstance(extrusion, ExtrusionEntity):
        return extrusion.address
    return _address(extrusion)


class PerimeterNodeView:
    """
    Borrowed mutable view over one host-owned perimeter node.

    The node and its handles are valid only during the current generator or
    module callback. Store generated perimeter extrusion in extrusions(), then
    return child areas through the output collections passed to the
    generator callback.
    """

    def __init__(self, api, node_ptr: ctypes.POINTER(PerimeterNode)) -> None:
        self.api = api
        self._ptr = node_ptr

    @property
    def raw(self) -> PerimeterNode:
        return self._ptr.contents

    def area(self) -> ExPolygon:
        return ExPolygon(self.api, self.raw.area)

    def fill_area(self) -> ExPolygon:
        return ExPolygon(self.api, self.raw.fill_area)

    def extrusions(self) -> MutableExtrusionEntity:
        return MutableExtrusionEntity(self.api, self.raw.extrusions)

    def perimeter_idx(self) -> int:
        return int(self.raw.perimeter_idx)

    def perimeter_needed(self) -> int:
        return int(self.raw.perimeter_needed)

    def set_perimeter_needed(self, value: int) -> None:
        self.raw.perimeter_needed = int(value)

    def parent(self) -> "PerimeterNodeView | None":
        return None if not self.raw.parent else PerimeterNodeView(
            self.api,
            ctypes.cast(self.raw.parent, ctypes.POINTER(PerimeterNode)),
        )

    def child_count(self) -> int:
        return int(self.raw.child_count)

    def child(self, idx: int) -> "PerimeterNodeView":
        if idx < 0 or idx >= self.child_count():
            raise IndexError(idx)
        if not self.raw.children:
            raise IndexError(idx)
        child_ptr = ctypes.cast(self.raw.children[idx], ctypes.POINTER(PerimeterNode))
        return PerimeterNodeView(self.api, child_ptr)

    def children_snapshot(self) -> list["PerimeterNodeView"]:
        """
        Copy child node pointers before a loop that may structurally edit them.

        split_node() and rebuild_children() may replace the parent child array.
        The returned views point to nodes, not to array slots, so the snapshot
        remains useful for the common split workflow.
        """
        return [self.child(idx) for idx in range(self.child_count())]

    def needs_more_perimeters(self) -> bool:
        return self.perimeter_needed() > 0 and self.perimeter_idx() < self.perimeter_needed()

    def is_last_perimeter(self) -> bool:
        return self.perimeter_needed() == 0 or self.perimeter_idx() + 1 >= self.perimeter_needed()

    def add_perimeters(self, count: int) -> None:
        if count > 0:
            self.raw.perimeter_needed = int(self.raw.perimeter_needed) + int(count)

    def request_current_perimeter(self) -> None:
        self.raw.perimeter_needed = max(int(self.raw.perimeter_needed), int(self.raw.perimeter_idx) + 1)


class PerimeterGenerationContextView:
    """
    Borrowed context shared with one run_region_group() traversal.

    It exposes the same print/object/layer/island handles as the parent
    STEP_PERIMETER payload, plus the plugin storage used for temporary geometry.
    """

    def __init__(self, api, context_ptr: ctypes.POINTER(PerimeterGenerationContext)) -> None:
        self.api = api
        self._ptr = context_ptr

    @property
    def raw(self) -> PerimeterGenerationContext:
        return self._ptr.contents

    @property
    def common(self) -> PluginRunContext:
        return self.raw.run_ctx.contents

    def perimeter_generation_plugin_storage(self) -> int:
        return _address(self.common.plugin_storage)

    def perimeter_generation_print(self) -> Print:
        return Print(self.api, self.raw.print)

    def perimeter_generation_object(self) -> Object:
        return Object(self.api, self.raw.object)

    def perimeter_generation_layer(self) -> Layer:
        return Layer(self.api, self.raw.layer)

    def perimeter_generation_island(self) -> LayerIsland:
        return LayerIsland(self.api, self.raw.island)

    def perimeter_generation_region_island(self) -> LayerRegionIsland:
        return LayerRegionIsland(self.api, self.raw.region_island)

    def root(self) -> PerimeterNodeView:
        return PerimeterNodeView(self.api, self.raw.root)

    def layer_id_from_object(self) -> int:
        current_layer = self.perimeter_generation_layer()
        for layer_idx, layer in enumerate(self.perimeter_generation_object().layers()):
            if layer.same_handle(current_layer):
                return layer_idx
        return -1

    @abi_requires_headers(
        "steps/slic3r_step_perimeter.h",
        "slic3r_data_tree.h",
        "slic3r_config.h",
        "slic3r_config_option.h",
    )
    def region_settings(self, option_groups: Iterable[Iterable[str]]) -> RegionSettings:
        """
        Build regional setting buckets for the current borrowed LayerIsland.

        The helper owns only Python bookkeeping. Its regions and configuration
        options remain owned by the current print, while temporary clip output
        belongs to the callback's plugin storage. Do not retain the helper or
        its clips after this perimeter-generation callback returns or after the
        storage is cleared.
        """
        return RegionSettings(
            self.api,
            self.perimeter_generation_plugin_storage(),
            self.perimeter_generation_island(),
            option_groups,
        )

    @abi_requires_headers("steps/slic3r_step_perimeter.h", "slic3r_data_tree.h")
    def perimeter_flow(self):
        """
        Copy the internal-perimeter reference flow for the current island.

        This mirrors the C++ convenience helper and uses the first source
        region. It is a default physical scale, not a promise that all regions
        share the same flow; use ``region_settings()`` when relevant settings
        differ. The returned CFlow is copied by value and needs no release.
        """
        island = self.perimeter_generation_island()
        if island.region_count() == 0:
            raise ValueError("perimeter_flow requires an island with at least one region")
        return island.region(0).flow(RAW_EXTRUSION_ROLE_INTERNAL_PERIMETER)

    def split_node(self, node: PerimeterNodeView, clip) -> list[PerimeterNodeView]:
        """
        Split a node with a clip ExPolygonCollection and return inside nodes.

        clip may be None to mean "accept all". Structural edits are owned by
        the host perimeter loop; callers should refresh child snapshots after
        calling this helper.
        """
        if clip is None:
            return [node]
        if not self.raw.split_node:
            return []

        span = PerimeterNodeSpan()
        self.raw.split_node(
            self._ptr,
            node._ptr,
            _void_p(_expolygon_collection_handle(clip)),
            ctypes.byref(span),
        )
        out: list[PerimeterNodeView] = []
        for idx in range(int(span.count)):
            if span.items and span.items[idx]:
                out.append(PerimeterNodeView(self.api, ctypes.cast(span.items[idx], ctypes.POINTER(PerimeterNode))))
        return out

    def rebuild_children(self, node: PerimeterNodeView, areas, fill_areas=None) -> bool:
        if not self.raw.rebuild_children:
            return False
        self.raw.rebuild_children(
            self._ptr,
            node._ptr,
            _void_p(_expolygon_collection_handle(areas)),
            _void_p(_expolygon_collection_handle(fill_areas)),
        )
        return True


@abi_requires_headers("steps/slic3r_step_perimeter.h")
class PerimeterIsland:
    """
    High-level wrapper around the STEP_PERIMETER payload.

    Use run_region_group() inside the host's island scope. The object,
    callbacks and context are borrowed and expire on return from that scope.
    """

    def __init__(self, api, call, payload_ptr) -> None:
        """Borrow the island payload and the context used for diagnostics."""
        self.api = api
        self._call = call
        self._payload_ptr = payload_ptr
        self.payload = payload_ptr.contents

    def perimeter_print(self) -> Print:
        return Print(self.api, self.payload.print)

    def perimeter_object(self) -> Object:
        return Object(self.api, self.payload.object)

    def perimeter_layer(self) -> Layer:
        return Layer(self.api, self.payload.layer)

    def perimeter_island(self) -> LayerIsland:
        return LayerIsland(self.api, self.payload.island)

    def set_region_island_extrusion(
        self,
        region_island: LayerRegionIsland,
        role: int,
        extrusion,
    ) -> bool:
        """Transfer extrusion to a group in the active island, or return False if refused."""
        if not self.payload.set_region_island_extrusion:
            return False
        return bool(self.payload.set_region_island_extrusion(
            region_island.c_handle(),
            int(role),
            _void_p(_extrusion_handle(extrusion)),
        ))

    def run_region_group(
        self,
        regions: Iterable[LayerRegion],
        root_area: ExPolygon | None,
        generator_state,
        generate_node: Callable[
            [object, PerimeterGenerationContextView, PerimeterNodeView, MutableExPolygonCollection, MutableExPolygonCollection],
            bool | int,
        ],
    ) -> int:
        """Generate one region group with local state; repeat for other groups in this island."""
        region_addresses = [_region_handle(region) for region in regions]
        region_array = None
        if region_addresses:
            region_array = (ctypes.c_void_p * len(region_addresses))(*region_addresses)

        call = self._call
        deferred = None

        def callback(_user, raw_context, raw_node, inner_areas, inner_fill_areas) -> int:
            """Run the node body, returning failure even when its diagnostic cannot be sent."""
            nonlocal deferred
            try:
                if deferred is not None or not raw_context or not raw_node:
                    return 0
                generation = PerimeterGenerationContextView(self.api, raw_context)
                node = PerimeterNodeView(self.api, raw_node)
                inner = MutableExPolygonCollection(self.api, inner_areas)
                inner_fill = MutableExPolygonCollection(self.api, inner_fill_areas)
                return 1 if generate_node(generator_state, generation, node, inner, inner_fill) else 0
            except BaseException as exc:
                snapshot = _exception_snapshot(exc)
                deferred = snapshot
                try:
                    if not snapshot[2] and not call.is_cancelled():
                        call.report_error(f"Python perimeter generator callback failed: {snapshot[1]}")
                        deferred = None
                    _clear_exception_references(exc)
                except BaseException:
                    # A broken reporting hook must not escape through ctypes.
                    pass
                return 0

        c_callback = PERIMETER_GENERATE_NODE(callback)
        status = int(self.payload.run_region_group(
            ctypes.cast(self._payload_ptr, ctypes.c_void_p),
            region_array,
            len(region_addresses),
            _void_p(_expolygon_handle(root_area)),
            None,
            c_callback,
        ))
        call.throw_if_cancelled()
        if deferred is not None:
            _raise_exception_snapshot(deferred)
        return status


@abi_requires_headers("steps/slic3r_step_perimeter.h")
class PerimeterContext(PerimeterIsland, PluginRunContextView):
    """Add the legacy run context to the borrowed island record."""

    def __init__(self, api, common: PluginRunContext, payload_ptr) -> None:
        """Borrow both records without taking ownership."""
        PluginRunContextView.__init__(self, api, common)
        PerimeterIsland.__init__(self, api, PluginRunContextView(api, common), payload_ptr)

    @classmethod
    def from_perimeter_run_context(cls, api, run_ctx_address: int) -> "PerimeterContext | None":
        """Return the legacy view for a usable island in this step, or None."""
        if not run_ctx_address:
            return None
        common = PluginRunContext.from_address(int(run_ctx_address))
        if common.step != STEP_PERIMETER or not common.data:
            return None
        payload_ptr = ctypes.cast(common.data, ctypes.POINTER(RunCtxGeneratePerimeter))
        payload = payload_ptr.contents
        if not payload.print or not payload.object or not payload.layer or not payload.island:
            return None
        if not payload.run_region_group:
            return None
        return cls(api, common, payload_ptr)


@abi_requires_headers("steps/slic3r_step_perimeter.h", "slic3r_plugin_call_context.h")
class PerimeterBatch:
    """Borrow the assigned islands and enter their scopes one at a time."""

    def __init__(self, api, call: PluginCall, address: int) -> None:
        """Borrow the host API, context and pipeline payload for this callback."""
        self._api = api
        self._call = call
        self._batch = PipelinePerimeterPayload.from_address(address)

    def island_count(self) -> int:
        """Return the number of assigned islands."""
        return self._batch.count

    def run_island(self, index: int, body: Callable[[PluginCall, PerimeterIsland], None]) -> None:
        """Enter one island during run and borrow its view until the body returns."""
        if not 0 <= index < self.island_count():
            raise IndexError(index)
        self._call.throw_if_cancelled()
        record = self._batch.islands[index]
        call = self._call

        def generate(_user_data, context):
            """Run the body on the host's bound island and return success or diagnosed failure."""
            try:
                payload = ctypes.cast(context.contents.data, ctypes.POINTER(RunCtxGeneratePerimeter))
                body(call, PerimeterIsland(self._api, call, payload))
                return 0 if call.is_cancelled() else 1
            except BaseException as exc:
                try:
                    if not call.is_cancelled():
                        call.report_error(f"Python perimeter island failed: {_exception_snapshot(exc)[1]}")
                except BaseException:
                    # The host still receives failure and cannot publish this island.
                    pass
                return 0

        callback = PERIMETER_GENERATE_ISLAND(generate)
        status = record.run_island(ctypes.byref(record), call._handle, None, callback)
        self._call.throw_if_cancelled()
        if not status:
            raise RuntimeError("Host did not complete the perimeter island")


__all__ = ["PerimeterBatch", "PerimeterContext", "PerimeterGenerationContextView", "PerimeterIsland", "PerimeterNodeView"]
