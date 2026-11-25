#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Detect bridge directions and replace geometry outputs.

Providers derive from BridgeDetectorPlugin. Create a Session using borrowed
input geometry, copying what later calls need. A detector is used sequentially,
but other detectors can be in use at the same time. The host holds the state
until destroy. Output collections belong to the caller.

Consumers use OrchestratorView.create_bridge_detector and close the result
explicitly, even without a parent. Close before a supplied parent returns.
Output collections stay owned by the caller, but replacement invalidates
all element views borrowed before that operation.
The C queries also return empty values on a stopped call; an empty answer
does not by itself imply failure. Provider failures are reported to the host.
"""

import ctypes
import operator

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import BRIDGE_DETECTOR, BridgeDetectorCreateInput
from slic3r_geometry_views import (
    ExPolygon, ExPolygonCollection, PolygonCollection, PolylineCollection,
    StoredPolygonCollection, StoredPolylineCollection, _UniqueOwnerMixin,
)
from slic3r_pipeline import Session, _report_failure
from slic3r_run_context import PluginCall


@abi_requires_headers("slic3r_geometry.h")
class MutablePolygonCollection(PolygonCollection):
    """Borrow a mutable output without taking ownership."""

    def copy_from(self, source: PolygonCollection) -> None:
        """Replace all output polygons with a copy from the same host API."""
        if source.api is not self.api:
            raise ValueError("polygon source belongs to a different API")
        self.api.host.polygons_copy(self.c_handle(), source.c_handle())

    def clear(self) -> None:
        """Discard all polygons and invalidate prior element views."""
        self.api.host.polygons_clear(self.c_handle())


@abi_requires_headers("slic3r_geometry.h")
class MutablePolylineCollection(PolylineCollection):
    """Borrow a mutable output without taking ownership."""

    def copy_from(self, source: PolylineCollection) -> None:
        """Replace all output polylines with a copy from the same host API."""
        if source.api is not self.api:
            raise ValueError("polyline source belongs to a different API")
        self.api.host.polylines_copy(self.c_handle(), source.c_handle())

    def clear(self) -> None:
        """Discard all polylines and invalidate prior element views."""
        self.api.host.polylines_clear(self.c_handle())


@abi_requires_headers("slic3r_bridge_detector.h")
class BridgeDetectorInput:
    """Lend construction geometry and copy the numeric inputs."""

    def __init__(self, api, raw):
        """Borrow the preferred single polygon or the polygon collection."""
        self.expolygon = ExPolygon(api, raw.expolygon) if raw.expolygon else None
        self.expolygons = ExPolygonCollection(api, raw.expolygons) if not raw.expolygon and raw.expolygons else None
        self.lower_slices = ExPolygonCollection(api, raw.lower_slices) if raw.lower_slices else None
        self.spacing = int(raw.spacing)
        self.precision = int(raw.precision)
        self.layer_id = int(raw.layer_id)


@abi_requires_headers("steps/slic3r_step_bridge_detector.h", "slic3r_bridge_detector.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class BridgeDetectorPlugin(PluginBase):
    """Supply the typed operations used on a host-owned detector instance."""

    def __init__(self, plugin_id: str, **metadata):
        """Copy the provider descriptor with its fixed detector step."""
        super().__init__(plugin_id, BRIDGE_DETECTOR, **metadata)

    def create(self, call: PluginCall, inputs: BridgeDetectorInput) -> Session:
        """Initialize one owned session from the borrowed input geometry."""
        raise NotImplementedError

    def destroy(self, call: PluginCall, detector: Session) -> None:
        """Release resources the detector acquired in addition to its state."""

    def detect_angle(self, call: PluginCall, detector: Session, direction_override: float) -> bool:
        """Return whether a bridging direction was found."""
        raise NotImplementedError

    def coverage(self, call: PluginCall, detector: Session, angle: float, out: MutablePolygonCollection) -> int:
        """Replace the output polygons and return the number written."""
        raise NotImplementedError

    def unsupported_edges(self, call: PluginCall, detector: Session, angle: float,
                          out: MutablePolylineCollection) -> int:
        """Replace the output lines and return the number written."""
        raise NotImplementedError

    def get_angle(self, call: PluginCall, detector: Session) -> float:
        """Return the last angle or minus one when unavailable."""
        raise NotImplementedError

    def set_max_bridge_length(self, call: PluginCall, detector: Session, length: float) -> None:
        """Set the maximum eligible bridge length."""
        raise NotImplementedError

    def get_max_bridge_length(self, call: PluginCall, detector: Session) -> float:
        """Return the maximum length or minus one when unavailable."""
        raise NotImplementedError

    def set_layer_id(self, call: PluginCall, detector: Session, layer_id: int) -> None:
        """Set the layer identifier used for subsequent operations."""
        raise NotImplementedError

    def get_layer_id(self, call: PluginCall, detector: Session) -> int:
        """Return the layer identifier."""
        raise NotImplementedError

    def _slic3r_bridge_create(self, api, address, inputs):
        """Create and publish valid state, or report a failure without state."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            state = self.create(call, BridgeDetectorInput(api, BridgeDetectorCreateInput.from_address(inputs)))
            if not isinstance(state, Session):
                raise TypeError("bridge create must return a Session")
            return state
        except BaseException as exc:
            _report_failure(call, "bridge create", exc)
            return None

    def _slic3r_bridge_query(self, api, address, state, operation, *arguments):
        """Call one operation; report failure and let the loader return the C fallback."""
        call = PluginCall(api, address)
        try:
            if operation != "destroy":
                call.throw_if_cancelled()
            if operation in ("coverage", "unsupported_edges"):
                angle, output = arguments
                cls = MutablePolygonCollection if operation == "coverage" else MutablePolylineCollection
                view = cls(api, output)
                size = operator.index(getattr(self, operation)(call, state, angle, view))
                if size != view.size() or not 0 <= size <= 0xFFFFFFFF:
                    raise ValueError("bridge result must equal the number of items written")
                return size
            result = getattr(self, operation)(call, state, *arguments)
            if operation == "detect_angle" and not isinstance(result, bool):
                raise TypeError("detect_angle must return a bool")
            if operation in ("get_angle", "get_max_bridge_length", "get_layer_id") and result is None:
                raise TypeError(f"{operation} must return a number")
            return result
        except BaseException as exc:
            _report_failure(call, "bridge " + operation, exc)
            return None


@abi_requires_headers("slic3r_bridge_detector.h", "slic3r_orchestrator.h")
class BridgeDetector(_UniqueOwnerMixin):
    """Own one native detector; use it sequentially and close before its parent ends."""

    def __init__(self, api, instance, parent):
        """Adopt the result returned by the dedicated host factory."""
        self._api = api
        self._instance = instance
        self._parent = parent

    def __bool__(self) -> bool:
        """Return whether the detector has an open native instance."""
        return bool(self._instance.ctx)

    def __enter__(self):
        """Use the already acquired detector inside a with block."""
        return self

    def __exit__(self, *exc_info):
        """Release the instance without swallowing a consumer exception."""
        self.close()

    def close(self) -> None:
        """Destroy the instance once, even if the parent is stopped."""
        if self:
            self._api.host.bridge_detector_destroy(ctypes.byref(self._instance))

    def _query(self, name, *arguments):
        """Invoke one operation on the live detector and check the borrowed parent."""
        if not self:
            raise RuntimeError("bridge detector is closed")
        if self._parent is not None:
            self._parent.throw_if_cancelled()
        result = getattr(self._api.host, name)(ctypes.byref(self._instance), *arguments)
        if self._parent is not None:
            self._parent.throw_if_cancelled()
        return result

    def detect_angle(self, direction_override: float = -1.0) -> bool:
        """Detect a bridge direction, optionally using a supplied angle."""
        return bool(self._query("bridge_detector_detect_angle", direction_override))

    def angle(self) -> float:
        """Return the selected angle or minus one when unavailable."""
        return self._query("bridge_detector_get_angle")

    def coverage(self, out: StoredPolygonCollection, angle: float = -1.0) -> int:
        """Replace the caller's polygon collection and return its new count."""
        if not isinstance(out, StoredPolygonCollection) or out.api is not self._api or not out:
            raise ValueError("coverage needs a live polygon collection from the same API")
        return self._query("bridge_detector_coverage", angle, out.mutable_c_handle())

    def unsupported_edges(self, out: StoredPolylineCollection, angle: float = -1.0) -> int:
        """Replace the caller's polyline collection and return its new count."""
        if not isinstance(out, StoredPolylineCollection) or out.api is not self._api or not out:
            raise ValueError("unsupported edges need a live polyline collection from the same API")
        return self._query("bridge_detector_unsupported_edges", angle, out.mutable_c_handle())

    def set_max_bridge_length(self, length: float) -> None:
        """Set the maximum length for later queries."""
        self._query("bridge_detector_set_max_bridge_length", length)

    def max_bridge_length(self) -> float:
        """Read the current maximum bridge length."""
        return self._query("bridge_detector_get_max_bridge_length")

    def set_layer_id(self, layer_id: int) -> None:
        """Set the layer identifier for later queries."""
        self._query("bridge_detector_set_layer_id", layer_id)

    def layer_id(self) -> int:
        """Read the current layer identifier."""
        return self._query("bridge_detector_get_layer_id")
