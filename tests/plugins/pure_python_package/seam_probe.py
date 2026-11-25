"""Exercise seam callbacks on a session shared by two native threads.

The test executable exports a bounded rendezvous. Calling it through CDLL
releases the GIL while a placement is waiting for a second caller.
"""

import ctypes
import weakref

from slic3r_api_generated import CPoint
from slic3r_pipeline import Session
from steps.seam_placer import SeamPlacerPlugin


class SeamProbe(SeamPlacerPlugin):
    """Echo the requested point, or give each worker its own diagnostic."""

    def __init__(self, api):
        """Bind the test executable's rendezvous export for the probe observations."""
        super().__init__("python.test.seam_placer")
        self.event = api.host.python_seam_probe_event
        self.event.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_longlong]
        self.event.restype = ctypes.c_int

    def create(self, call, batch):
        """Record the first two region inputs before returning state."""
        if batch.region_count() == 1:
            raise RuntimeError("initialization failed")
        assert batch.region_count() in (2, 3)
        assert self.event(5, batch.plan().c_handle().value, 0)
        assert self.event(0, batch.region_at(0).c_handle().value, batch.region_at(1).c_handle().value)
        state = Session()
        weakref.finalize(state, self.event, 4, id(state), 0)
        if batch.region_count() == 3:
            assert self.event(7, id(state), 0)
        return state

    def get_priority(self, call, session, loop, region):
        """Return the score associated with the borrowed region identity."""
        assert loop.c_handle().value and region.c_handle().value
        return float(self.event(8, region.c_handle().value, 0))

    def place_seam(self, call, session, loop, region, approach):
        """Use sentinel approaches to overlap two workers or fail; otherwise echo the requested position."""
        assert loop.c_handle().value and self.event(6, region.c_handle().value, 0)
        if approach.x in (11, 22):
            assert self.event(1, id(session), approach.x)
            assert self.event(2, id(session), approach.x)
            raise RuntimeError(f"seam failure {approach.x}")
        if approach.x == 33:
            raise RuntimeError("native thread seam failure")
        return CPoint(approach.x, approach.y)

    def destroy(self, call, session):
        """Record cleanup before the bridge drops its session reference."""
        assert self.event(3, id(session), 0)


class OrderingSeamProbe(SeamPlacerPlugin):
    """Return the first path point when invoked by real print ordering."""

    def __init__(self):
        """Register an alternative in the native seam selector."""
        super().__init__("python.test.seam_ordering", exclusive_group="seam_placer_plugin", priority=600)

    def create(self, call, batch):
        """Require a real plan and at least one region in the ordering batch."""
        assert batch.plan().group_count() > 0 and batch.region_count() > 0
        return Session()

    def get_priority(self, call, session, loop, region):
        """Do not prefer one region over its peers."""
        return 0.0

    def place_seam(self, call, session, loop, region, approach):
        """Report an entered placement and choose the first closed-loop point."""
        entity = loop
        while not entity.has_polyline():
            entity = entity.child(0)
        call.report_warning("Python seam ordering placed a loop")
        return entity.point(0)
