#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Python helper for STEP_POST_PERIMETER plugins.

Post-perimeter plugins run after perimeter generation has attached extrusion
trees and fill areas to each LayerRegionIsland. They are allowed to edit the
perimeter extrusion buckets in place and, when needed, replace the island fill
areas that the surface-generation step will consume.

Context contents
----------------

Pipeline providers borrow a PostPerimeterBatch and visit its assigned
PostPerimeterObject records inside bound tasks. Legacy providers obtain a
PostPerimeterContext from their run context address. Both object views expose:

* read-only post_perimeter_print() and post_perimeter_object() views; topology
  is not edited directly here;
* post_perimeter_mutable_extrusion(), the callback that borrows one extrusion bucket from a
  LayerRegionIsland for a specific role;
* set_island_fill_areas() and set_island_fill_free_areas(), which replace the
  island-level areas consumed by surface generation;
* project_painting_to_polygons(), which projects a generic facet-painting key
  into one polygon collection per object layer;
* temporary geometry for painting, allocated in the callback's available storage.

Use Execution.call for pipeline cancellation, progress and diagnostics.
The legacy context supplies those operations directly.

Typical use
-----------

    ctx = api.post_perimeter_context(run_ctx_address)
    for layer in ctx.post_perimeter_object().layers():
        for island in layer.islands():
            for region_island in island.region_islands():
                root = ctx.post_perimeter_mutable_extrusion(region_island, RAW_EXTRUSION_ROLE_PERIMETER)
                if root is not None:
                    root.disable_sort()

Handles returned by this module are borrowed from the host and are valid only
for the current pipeline callback or legacy PluginBase.run() call.
"""

from __future__ import annotations

import ctypes
from typing import Iterator

from slic3r_api_generated import (
    PipelinePostPerimeterPayload,
    RAW_FACET_PAINTING_ENFORCER,
    RunCtxPostPerimeterGeneration,
    PluginRunContext,
    STEP_POST_PERIMETER,
)
from slic3r_datatree_views import (
    LayerIsland,
    LayerRegionIsland,
    Object,
    Print,
    project_painting_to_polygons as _project_painting_to_polygons,
)
from slic3r_extrusion_views import MutableExtrusionEntity
from slic3r_geometry_views import StoredExPolygonCollection, StoredPolygonCollection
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


@abi_requires_headers("steps/slic3r_step_post_perimeter.h")
class PostPerimeterObject:
    """
    High-level wrapper around the STEP_POST_PERIMETER payload.

    The context exposes the current print/object, the explicit callback that
    grants mutable access to one extrusion bucket, and helpers for projecting
    generic facet painting into per-layer polygon collections.
    """

    def __init__(self, api, payload, storage: int) -> None:
        """Borrow the object's callbacks and the storage used to project paint."""
        self.api = api
        self.payload = payload
        self._storage = storage

    def post_perimeter_print(self) -> Print:
        return Print(self.api, self.payload.print)

    def post_perimeter_object(self) -> Object:
        return Object(self.api, self.payload.object)

    def post_perimeter_mutable_extrusion(
        self, region_island: LayerRegionIsland, role: int
    ) -> MutableExtrusionEntity | None:
        if not self.payload.get_region_island_mutable_extrusion:
            return None
        handle = self.payload.get_region_island_mutable_extrusion(region_island.c_handle(), int(role))
        if not handle:
            return None
        return MutableExtrusionEntity(self.api, handle)

    def set_island_fill_areas(self, island: LayerIsland, areas: StoredExPolygonCollection | None) -> bool:
        if not self.payload.set_island_fill_areas:
            return False
        areas_handle = None if areas is None else areas.c_handle()
        return bool(self.payload.set_island_fill_areas(island.c_handle(), areas_handle))

    def set_island_fill_free_areas(self, island: LayerIsland, areas: StoredExPolygonCollection | None) -> bool:
        if not self.payload.set_island_fill_free_areas:
            return False
        areas_handle = None if areas is None else areas.c_handle()
        return bool(self.payload.set_island_fill_free_areas(island.c_handle(), areas_handle))

    @abi_requires_headers("slic3r_volume.h")
    def project_painting_to_polygons(
        self,
        paint_key: str,
        painting_value: int = RAW_FACET_PAINTING_ENFORCER,
    ) -> list[StoredPolygonCollection]:
        """
        Project one generic facet painting kind onto every object layer.

        The returned StoredPolygonCollection objects are owned by plugin
        storage. Keep them alive as long as Clipper operands reference them.
        Empty collections simply mean that the layer has no matching painted
        facets.
        """
        return _project_painting_to_polygons(
            self._storage,
            self.post_perimeter_object(),
            paint_key,
            painting_value,
        )


@abi_requires_headers("steps/slic3r_step_post_perimeter.h")
class PostPerimeterContext(PostPerimeterObject, PluginRunContextView):
    """Borrow the legacy run context together with its object record."""

    def __init__(self, api, common: PluginRunContext, payload_ptr) -> None:
        """Use the legacy storage for paint projection without taking ownership."""
        PluginRunContextView.__init__(self, api, common)
        PostPerimeterObject.__init__(self, api, payload_ptr.contents, self.plugin_storage())

    @classmethod
    def from_post_perimeter_run_context(cls, api, run_ctx_address: int) -> "PostPerimeterContext | None":
        """Return the legacy view for this step and a valid object, or None."""
        if not run_ctx_address:
            return None
        common = PluginRunContext.from_address(int(run_ctx_address))
        if common.step != STEP_POST_PERIMETER or not common.data:
            return None
        payload_ptr = ctypes.cast(common.data, ctypes.POINTER(RunCtxPostPerimeterGeneration))
        payload = payload_ptr.contents
        if not payload.print or not payload.object:
            return None
        return cls(api, common, payload_ptr)


@abi_requires_headers("steps/slic3r_step_post_perimeter.h")
class PostPerimeterBatch:
    """Borrow the assigned post-perimeter object records in host order."""

    def __init__(self, api, call, address: int) -> None:
        """Borrow the payload and use execution storage for paint projection."""
        self._api = api
        self._storage = call.execution_storage()
        self._batch = PipelinePostPerimeterPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of assigned records."""
        return self._batch.count

    def object_at(self, index: int) -> PostPerimeterObject:
        """Borrow the record at a valid index; reject out-of-range access."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return PostPerimeterObject(self._api, self._batch.objects[index], self._storage)

    def objects(self) -> Iterator[PostPerimeterObject]:
        """Yield the assigned objects in order while the payload is valid."""
        for index in range(self.object_count()):
            yield self.object_at(index)


__all__ = ["PostPerimeterBatch", "PostPerimeterContext", "PostPerimeterObject"]
