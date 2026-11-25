#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Python helper for the surface generation plugin step.

STEP_SURFACE_GENERATION runs after perimeters. The perimeter step has already
computed island-level infill areas; a surface generator turns those areas into
LayerRegionIsland fill surfaces that later steps classify as top, bottom,
bridge, sparse, solid, and so on.

Context contents
----------------

Pipeline providers borrow a SurfaceGenerationBatch and visit its assigned
SurfaceGenerationObject records inside bound tasks. Legacy providers borrow
a SurfaceGenerationContext from their run context address. Both expose:

* read-only surface_generation_print() and surface_generation_object() views;
  the plugin iterates layers, islands, and LayerRegionIslands through the
  data-tree views;
* data-tree helpers such as LayerIsland.get_or_create_region_island(), used
  after the plugin has resolved the destination extruder;
* set_fill_surfaces() and set_fill_surface_groups(), which build host-owned
  Surface objects from ExPolygon areas and move them into a LayerRegionIsland;
* append_surface_like(), for copying the non-geometric attributes of an
  existing Surface while replacing its geometry;
* clear_fill_surfaces(), which removes the surfaces from one destination.

Use Execution.call for pipeline cancellation, progress and diagnostics.
The legacy context supplies those operations directly.

Typical use
-----------

    ctx = api.surface_generation_context(run_ctx_address)
    obj = ctx.surface_generation_object()
    for layer in obj.layers():
        for island in layer.islands():
            regions = list(island.regions())
            region_island = island.get_or_create_region_island(regions, extruder_id=0)
            ctx.set_fill_surfaces(region_island, island.infill_areas(),
                                  RAW_SURFACE_TYPE_POS_INTERNAL | RAW_SURFACE_TYPE_DENS_SPARSE)

set_fill_surfaces() builds a temporary SurfaceCollection in plugin storage and
asks the host callback to move it into the LayerRegionIsland. The source
ExPolygon collection may be borrowed or storage-owned; it only needs to stay
alive until set_fill_surfaces() returns.
"""

from __future__ import annotations

import ctypes
from typing import Iterator

from slic3r_api_generated import (
    PipelineSurfaceGenerationPayload,
    PluginRunContext,
    RunCtxSurfaceGeneration,
    STEP_SURFACE_GENERATION,
)
from slic3r_datatree_views import LayerRegionIsland, Object, Print
from slic3r_geometry_views import ExPolygonCollection
from slic3r_surface_views import Surface
from slic3r_abi import abi_requires_headers
from slic3r_run_context import PluginRunContextView


def _address(handle) -> int:
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    return int(handle)


def _void_p(handle) -> ctypes.c_void_p:
    return ctypes.c_void_p(_address(handle))


def _areas_handle(areas) -> int:
    if areas is None:
        return 0
    if isinstance(areas, ExPolygonCollection):
        return areas.address
    return _address(areas)


@abi_requires_headers("steps/slic3r_step_surface_generation.h")
class SurfaceGenerationObject:
    """Borrow read-only Print and object views and publish typed fill surfaces."""

    def __init__(self, api, payload, storage: int) -> None:
        """Borrow the object's record and storage for temporary surfaces."""
        self.api = api
        self.payload = payload
        self._storage = storage

    def surface_generation_print(self) -> Print:
        return Print(self.api, self.payload.print)

    def surface_generation_object(self) -> Object:
        return Object(self.api, self.payload.object)

    def set_fill_surfaces(self, region_island: LayerRegionIsland, areas, surface_type: int) -> bool:
        return self.set_fill_surface_groups(region_island, [(areas, surface_type)])

    def set_fill_surface_groups(self, region_island: LayerRegionIsland, groups) -> bool:
        """
        Move a complete SurfaceCollection into a LayerRegionIsland.

        ``groups`` is an iterable of ``(areas, surface_type)`` pairs. All groups
        are appended to one temporary collection before the callback is called,
        so top/bottom/internal classification does not overwrite itself.
        """
        storage = _void_p(self._storage)
        surfaces = self.api.host.storage_new_surface_collection(storage)
        if not surfaces:
            return False
        try:
            for areas, surface_type in groups:
                if areas is None:
                    continue
                if hasattr(areas, "empty") and areas.empty():
                    continue
                self.api.host.surface_collection_append_expolygons_copy(
                    surfaces,
                    _void_p(_areas_handle(areas)),
                    int(surface_type),
                )
            return bool(self.payload.set_region_island_fill_surfaces(region_island.c_handle(), surfaces))
        finally:
            self.api.host.storage_free(storage, surfaces)

    def append_surface_like(self, surface_collection, source: Surface, areas) -> None:
        """
        Append clipped pieces of an existing Surface to a temporary collection.

        Use this when a surface-generation plugin splits an existing Surface and
        must keep the host-side metadata attached to it. New surfaces with only
        a type bitmask should use surface_collection_append_expolygons_copy()
        instead.
        """
        if areas is None:
            return
        if hasattr(areas, "empty") and areas.empty():
            return
        self.payload.append_surface_like(
            _void_p(surface_collection),
            source.c_handle(),
            _void_p(_areas_handle(areas)),
        )

    def clear_fill_surfaces(self, region_island: LayerRegionIsland) -> bool:
        return bool(self.payload.set_region_island_fill_surfaces(region_island.c_handle(), None))


@abi_requires_headers("steps/slic3r_step_surface_generation.h")
class SurfaceGenerationContext(SurfaceGenerationObject, PluginRunContextView):
    """Add the legacy run context to the borrowed object record."""

    def __init__(self, api, common: PluginRunContext, payload_ptr) -> None:
        """Borrow both records; neither is released by this view."""
        PluginRunContextView.__init__(self, api, common)
        SurfaceGenerationObject.__init__(self, api, payload_ptr.contents, self.plugin_storage())

    @classmethod
    def from_surface_generation_run_context(cls, api, run_ctx_address: int) -> "SurfaceGenerationContext | None":
        """Return the legacy view for a usable object in this step, or None."""
        if not run_ctx_address:
            return None
        common = PluginRunContext.from_address(int(run_ctx_address))
        if common.step != STEP_SURFACE_GENERATION or not common.data:
            return None
        payload_ptr = ctypes.cast(common.data, ctypes.POINTER(RunCtxSurfaceGeneration))
        payload = payload_ptr.contents
        if not payload.print or not payload.object:
            return None
        if not payload.set_region_island_fill_surfaces or not payload.append_surface_like:
            return None
        return cls(api, common, payload_ptr)


@abi_requires_headers("steps/slic3r_step_surface_generation.h")
class SurfaceGenerationBatch:
    """Borrow the assigned surface generation objects, in host order."""

    def __init__(self, api, call, address: int) -> None:
        """Borrow the payload and storage used to build temporary surfaces."""
        self._api = api
        self._storage = call.execution_storage()
        self._batch = PipelineSurfaceGenerationPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of assigned records."""
        return self._batch.count

    def object_at(self, index: int) -> SurfaceGenerationObject:
        """Borrow the record at a valid index; reject out-of-range access."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return SurfaceGenerationObject(self._api, self._batch.objects[index], self._storage)

    def objects(self) -> Iterator[SurfaceGenerationObject]:
        """Yield the assigned objects in order while the payload is valid."""
        for index in range(self.object_count()):
            yield self.object_at(index)


__all__ = ["SurfaceGenerationBatch", "SurfaceGenerationContext", "SurfaceGenerationObject"]
