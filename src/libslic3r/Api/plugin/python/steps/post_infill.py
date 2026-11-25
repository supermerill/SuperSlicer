#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Pipeline providers get PostInfillBatch from Execution.payload and borrow
PostInfillObject through object_at(). Legacy providers use PostInfillContext.
The object views and borrowed mutable roots expire at callback return;
pipeline code reports diagnostics using Execution.call.
Python helper for STEP_POST_INFILL plugins.

Post-infill plugins run after infill pattern generation has written extrusion
trees into each LayerRegionIsland. They are cleanup or finishing passes: gap
fill, ironing preparation, local extrusion edits, or other algorithms that need
the final infill geometry as input.

Context contents
----------------

PostInfillContext exposes:

* read-only post_infill_print() and post_infill_object() views;
* data-tree helpers such as LayerIsland.get_or_create_region_island(), used
  after the plugin has resolved the destination extruder;
* post_infill_mutable_extrusion(), the explicit callback that borrows one infill-owned
  extrusion bucket from a LayerRegionIsland;
* plugin_storage(), cancellation, progress, warning, and error helpers.

Typical use
-----------

    ctx = api.post_infill_context(run_ctx_address)
    for layer in ctx.post_infill_object().layers():
        for island in layer.islands():
            region_island = island.get_or_create_region_island(list(island.regions()), extruder_id=0)
            if region_island is not None:
                root = ctx.post_infill_mutable_extrusion(region_island, RAW_EXTRUSION_ROLE_INTERNAL_INFILL)
                if root is not None:
                    # Edit the generated infill tree in place.
                    root.disable_reverse()

The mutable handle is borrowed from the host and remains valid only for the
current PluginBase.run() call. For infill, gap-fill, and ironing roles the
callback returns a root collection, creating an empty root when needed. It
returns None for roles owned by another step, such as perimeter or support
roles.
"""

from __future__ import annotations

import ctypes

from slic3r_api_generated import (
    PluginRunContext,
    RunCtxPostInfillGeneration, PipelinePostInfillPayload,
    STEP_POST_INFILL,
)
from slic3r_datatree_views import LayerRegionIsland, Object, Print
from slic3r_extrusion_views import MutableExtrusionEntity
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


@abi_requires_headers("steps/slic3r_step_post_infill.h")
class PostInfillObject:
    """
    High-level wrapper around the STEP_POST_INFILL payload.

    The object view keeps normal data-tree traversal read-only, then exposes the
    one host-approved mutation for this step: borrowing a mutable extrusion root
    for infill, gap-fill, or ironing output already present on a
    LayerRegionIsland.
    """

    def __init__(self, api, payload) -> None:
        """Borrow the object record and its callbacks, without owning their outputs."""
        self.api = api
        self.payload = payload

    def post_infill_print(self) -> Print:
        return Print(self.api, self.payload.print)

    def post_infill_object(self) -> Object:
        return Object(self.api, self.payload.object)

    def post_infill_mutable_extrusion(
        self, region_island: LayerRegionIsland, role: int
    ) -> MutableExtrusionEntity | None:
        handle = self.payload.get_region_island_mutable_extrusion(region_island.c_handle(), int(role))
        if not handle:
            return None
        return MutableExtrusionEntity(self.api, handle)


@abi_requires_headers("steps/slic3r_step_post_infill.h")
class PostInfillContext(PostInfillObject, PluginRunContextView):
    """Lend legacy diagnostics and storage beside the object record."""

    def __init__(self, api, common: PluginRunContext, payload_ptr) -> None:
        """Borrow the legacy context and the pointed-to object record."""
        PluginRunContextView.__init__(self, api, common)
        PostInfillObject.__init__(self, api, payload_ptr.contents)

    @classmethod
    def from_post_infill_run_context(cls, api, run_ctx_address: int) -> "PostInfillContext | None":
        """Check the legacy step and required object and mutation handles."""
        if not run_ctx_address:
            return None
        common = PluginRunContext.from_address(int(run_ctx_address))
        if common.step != STEP_POST_INFILL or not common.data:
            return None
        payload_ptr = ctypes.cast(common.data, ctypes.POINTER(RunCtxPostInfillGeneration))
        payload = payload_ptr.contents
        if not payload.print or not payload.object or not payload.get_region_island_mutable_extrusion:
            return None
        return cls(api, common, payload_ptr)


@abi_requires_headers("steps/slic3r_step_post_infill.h")
class PostInfillBatch:
    """Borrow the objects assigned to one pipeline callback."""

    def __init__(self, api, call, address: int) -> None:
        """Borrow the host array; report through Execution.call."""
        self._api = api
        self._record = PipelinePostInfillPayload.from_address(address)

    def object_count(self) -> int:
        """Return the number of objects in the batch."""
        return self._record.count

    def object_at(self, index: int) -> PostInfillObject:
        """Borrow the object at a valid index."""
        if not 0 <= index < self.object_count():
            raise IndexError(index)
        return PostInfillObject(self._api, self._record.objects[index])


__all__ = ["PostInfillBatch", "PostInfillContext", "PostInfillObject"]
