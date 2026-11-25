"""Exercise typed bridge providers and the dedicated client through the loader.

The provider writes recognizable replacement geometry into each borrowed output.
The consumer opens standalone and parented instances from a post-slicing call
and verifies that closing them does not release the consumer's outputs.
"""

import copy

from slic3r_api_generated import CPoint, STEP_POST_SLICING
from slic3r_geometry_views import (
    ExPolygon, MutableExPolygon, StoredExPolygon, StoredExPolygonCollection, StoredPolygon, StoredPolygonCollection,
    StoredPolyline, StoredPolylineCollection,
)
from slic3r_pipeline import PluginPipeline, Session
from steps.bridge_detector import BridgeDetectorPlugin


class BridgeProbe(BridgeDetectorPlugin):
    """Keep each detector's settings in its own state."""

    def __init__(self, api):
        """Register a provider preferred over the native default when active."""
        super().__init__("python.test.bridge_detector", priority=100001)
        self.api = api

    def create(self, call, inputs):
        """Check the input geometry and copy the numbers the detector needs."""
        assert inputs.lower_slices is not None
        assert (inputs.expolygon is None) != (inputs.expolygons is None)
        if inputs.expolygon is not None:
            assert inputs.expolygon.contour().size() == 4
        assert (inputs.spacing, inputs.precision) == (400, 25)
        if inputs.layer_id in (46, 47):
            subject = inputs.expolygon if inputs.expolygon is not None else inputs.expolygons
            call.report_warning(f"bridge inputs {subject.address} {inputs.lower_slices.address}")
        state = Session()
        state.layer = inputs.layer_id
        state.length = -1.0
        return state

    def detect_angle(self, call, detector, direction_override):
        """Return an empty result or a distinct error on the selected layers."""
        if detector.layer == 99:
            raise RuntimeError("bridge probe failed")
        return detector.layer != 5

    def get_angle(self, call, detector):
        """Return the probe angle or the empty-angle sentinel."""
        return -1.0 if detector.layer == 5 else 0.75

    def coverage(self, call, detector, angle, out):
        """Replace old polygons with two copies, or no polygons for a cantilever."""
        if detector.layer == 46:
            call.report_warning(f"bridge polygon output {out.address}")
        with StoredPolygonCollection(self.api, call.execution_storage()) as values:
            if detector.layer != 5:
                with StoredPolygon(self.api, call.execution_storage()) as polygon:
                    for point in (CPoint(0, 0), CPoint(100, 0), CPoint(0, 100)):
                        polygon.push_back(point)
                    values.push_back(polygon)
                    values.push_back(polygon)
            out.copy_from(values)
        return out.size()

    def unsupported_edges(self, call, detector, angle, out):
        """Replace old lines with three copies of a known path."""
        if detector.layer == 46:
            call.report_warning(f"bridge line output {out.address}")
        with StoredPolylineCollection(self.api, call.execution_storage()) as values:
            with StoredPolyline(self.api, call.execution_storage()) as line:
                line.push_back(CPoint(0, 0))
                line.push_back(CPoint(100, 0))
                for _ in range(3):
                    values.push_back(line)
            out.copy_from(values)
        return out.size()

    def set_max_bridge_length(self, call, detector, length):
        """Store the requested maximum length in this detector only."""
        detector.length = length

    def get_max_bridge_length(self, call, detector):
        """Return this detector's current maximum length."""
        return detector.length

    def set_layer_id(self, call, detector, layer_id):
        """Change this detector's layer only."""
        detector.layer = layer_id

    def get_layer_id(self, call, detector):
        """Return the layer stored in this detector."""
        return detector.layer

    def destroy(self, call, detector):
        """Record each destruction on its provider's call."""
        call.report_warning(f"bridge probe destroyed layer {detector.layer}")


class BridgeClientProbe(PluginPipeline):
    """Drive the Python client with real caller-owned geometry."""

    def __init__(self, api):
        """Register a post-slicing probe so the client gets a real parent."""
        super().__init__("python.test.bridge_client", STEP_POST_SLICING, exclusive_group="")
        self.api = api

    def pipeline_setup(self, execution):
        """Allocate the runner's empty state."""
        return Session()

    def pipeline_run(self, execution, session):
        """Check ownership, replacement, parent use, and separate detector values."""
        call = execution.call
        storage = call.execution_storage()
        manager = self.api.orchestrator_view()
        with StoredExPolygon(self.api, storage) as subject, StoredExPolygonCollection(self.api, storage) as lower, \
                StoredPolygonCollection(self.api, storage) as polygons, StoredPolylineCollection(self.api, storage) as lines:
            contour = MutableExPolygon(self.api, subject.c_handle()).contour_mutable()
            for point in (CPoint(0, 0), CPoint(4000, 0), CPoint(4000, 4000), CPoint(0, 4000)):
                contour.push_back(point)
            with StoredPolygon(self.api, storage) as old_polygon, StoredPolyline(self.api, storage) as old_line:
                old_polygon.insert_array(0, (CPoint(999, 999), CPoint(1099, 999), CPoint(999, 1099)))
                old_line.push_back(CPoint(999, 999))
                old_line.push_back(CPoint(1099, 999))
                polygons.push_back(old_polygon)
                lines.push_back(old_line)
                lines.push_back(old_line)
            assert (polygons.size(), lines.size()) == (1, 2)
            inputs = dict(expolygon=subject, lower_slices=lower, spacing=400, precision=25)
            with manager.create_bridge_detector(**inputs, layer_id=6, parent=call) as first:
                with manager.create_bridge_detector(**inputs, layer_id=5) as second:
                    assert first and second and first.detect_angle() and not second.detect_angle()
                    assert first.angle() == 0.75 and second.angle() == -1.0
                    first.set_max_bridge_length(3200)
                    assert first.max_bridge_length() == 3200 and second.max_bridge_length() == -1.0
                    first.set_layer_id(8)
                    assert first.layer_id() == 8 and second.layer_id() == 5
                    assert second.coverage(polygons) == 0 and polygons.size() == 0
                    with StoredPolygon(self.api, storage) as old_polygon:
                        old_polygon.insert_array(0, (CPoint(999, 999), CPoint(1099, 999), CPoint(999, 1099)))
                        polygons.push_back(old_polygon)
                    assert polygons.size() == 1 and polygons.view_at(0).front().x == 999
                    assert first.coverage(polygons) == 2 and first.unsupported_edges(lines) == 3
                    try:
                        copy.copy(first)
                    except TypeError:
                        pass
                    else:
                        raise AssertionError("detector ownership was copied")
                assert not second
                second.close()
            assert not first
            first.close()
            assert (polygons.size(), lines.size()) == (2, 3)
            assert all(value.front().x == 0 for value in polygons)
            assert all(value.front().x == 0 for value in lines)
            for invalid in ({}, {"expolygon": ExPolygon(object(), subject.c_handle())}):
                try:
                    manager.create_bridge_detector(**invalid, spacing=400, precision=25, layer_id=6)
                except ValueError:
                    pass
                else:
                    raise AssertionError("missing or foreign subject was accepted")
        call.report_warning("bridge Python client completed")
