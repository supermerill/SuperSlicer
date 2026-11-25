#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Encode a rendered thumbnail through one export-owned session.

A GCodeThumbnailPlugin transfers a Session from create, then supplies
one text result or, if implemented, one compressed image. None means
SKIPPED for either result. The Print and renderer are borrowed until
destroy. Image data returned by the renderer is copied. The native host destroys
the session before publishing a copied success or skipped result.

Clients call the dedicated orchestrator capability or encode function;
they do not acquire the encoder session. The optional parent is an
existing legacy run context.
"""

import ctypes

import slic3r_api_generated as raw
from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_datatree_views import Print
from slic3r_pipeline import Session, _report_failure
from slic3r_run_context import PluginCall, PluginCancelled, PluginRunContextView, _exception_snapshot
from steps.gcode_thumbnail_data import (
    GCodeThumbnailEncodedImage, GCodeThumbnailImage, GCodeThumbnailRendererView, GCodeThumbnailRequest,
)


_FORMATS = (raw.RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_PNG, raw.RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_JPG,
            raw.RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI)


@abi_requires_headers("slic3r_gcode_thumbnail.h", "steps/slic3r_step_gcode_thumbnail.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class GCodeThumbnailPlugin(PluginBase):
    """Publish text encoding and optional raw image encoding."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Register this provider's identity and fixed step."""
        super().__init__(plugin_id, raw.GCODE_THUMBNAIL, **metadata)

    def create(self, call: PluginCall, print: Print | None,
               renderer: GCodeThumbnailRendererView | None) -> Session:
        """Prepare one state borrowing any supplied Print or renderer."""
        raise NotImplementedError

    def encode(self, call: PluginCall, session: Session, request: GCodeThumbnailRequest) -> bytes | None:
        """Return an encoded comment block or None to skip."""
        raise NotImplementedError

    def encode_image(self, call: PluginCall, session: Session,
                     request: GCodeThumbnailRequest) -> GCodeThumbnailEncodedImage | None:
        """Return compressed image data or None to skip, if this operation is supplied."""
        raise NotImplementedError

    def destroy(self, call: PluginCall, session: Session) -> None:
        """Release extra resources, including when the encoding failed."""

    def _slic3r_thumbnail_hooks(self) -> int:
        """Advertise raw images only when encode_image is overridden."""
        return int(type(self).encode_image is not GCodeThumbnailPlugin.encode_image)

    def _slic3r_thumbnail_create(self, api, address, print_, renderer):
        """Lend optional inputs and transfer a valid state reference."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            state = self.create(call, Print(api, print_) if print_ else None,
                                GCodeThumbnailRendererView(renderer) if renderer else None)
            if not isinstance(state, Session):
                raise TypeError("thumbnail create must return a Session")
            return state
        except BaseException as exc:
            _report_failure(call, "thumbnail create", exc)
            return None

    def _slic3r_thumbnail_encode(self, api, address, session, request, image):
        """Return status, image metadata and the owned bytes or diagnostic."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            view = GCodeThumbnailRequest(raw.RawGcodeThumbnailRenderRequest.from_address(request))
            value = (self.encode_image if image else self.encode)(call, session, view)
            call.throw_if_cancelled()
            if value is None:
                return raw.RAW_GCODE_THUMBNAIL_STATUS_SKIPPED, 0, 0, 0, b""
            if image:
                if not isinstance(value, GCodeThumbnailEncodedImage):
                    raise TypeError("encode_image must return a GCodeThumbnailEncodedImage or None")
                if value.format not in _FORMATS:
                    raise ValueError("thumbnail has an unknown image format")
                if (value.width, value.height) != (view.width, view.height):
                    raise ValueError("thumbnail has unexpected dimensions")
                if not isinstance(value.data, bytes) or not value.data:
                    raise ValueError("thumbnail image must contain encoded bytes")
                return raw.RAW_GCODE_THUMBNAIL_STATUS_SUCCESS, value.format, view.width, view.height, value.data
            if not isinstance(value, bytes):
                raise TypeError("encode must return bytes or None")
            return raw.RAW_GCODE_THUMBNAIL_STATUS_SUCCESS, 0, 0, 0, value
        except BaseException as exc:
            message = b"" if isinstance(exc, PluginCancelled) and call.is_cancelled() else (
                _exception_snapshot(exc)[1] or type(exc).__name__).encode("utf-8", "backslashreplace")
            return raw.RAW_GCODE_THUMBNAIL_STATUS_ERROR, 0, 0, 0, message

    def _slic3r_thumbnail_destroy(self, api, address, state):
        """Run provider cleanup on the same call before releasing the state."""
        call = PluginCall(api, address)
        try:
            self.destroy(call, state)
        except BaseException as exc:
            _report_failure(call, "thumbnail destroy", exc)


def _provider(orchestrator, provider):
    """Resolve a named active encoder or check a borrowed view from this host."""
    from slic3r_orchestrator_views import PluginView

    plugin = orchestrator.find_plugin(provider) if isinstance(provider, str) else provider
    if (not isinstance(plugin, PluginView) or plugin.api is not orchestrator.api or
            plugin.orchestrator_address != orchestrator.address):
        raise ValueError("thumbnail provider must belong to this orchestrator")
    if not plugin:
        raise ValueError(f"Unknown or inactive GCODE_THUMBNAIL provider: {provider}")
    if plugin.step() != raw.GCODE_THUMBNAIL:
        raise ValueError(f"GCODE_THUMBNAIL provider expected, got {plugin.id()!r}")
    return plugin


def _thumbnail_supports_images(orchestrator, provider) -> bool:
    """Ask the host about the optional image callback without starting a session."""
    plugin = _provider(orchestrator, provider)
    status = orchestrator.api.host.orchestrator_gcode_thumbnail_supports_images(orchestrator.c_handle(), plugin.c_handle())
    if status < 0:
        raise RuntimeError(f"thumbnail capability query failed ({status})")
    return bool(status)


def _encode_thumbnail(orchestrator, provider, request, raw_image, print_, renderer, parent):
    """Borrow only the supplied legacy parent and copy the synchronous C result."""
    plugin = _provider(orchestrator, provider)
    if not isinstance(request, GCodeThumbnailRequest):
        raise TypeError("request must be a GCodeThumbnailRequest")
    if print_ is not None and (not isinstance(print_, Print) or print_.api is not orchestrator.api):
        raise ValueError("thumbnail Print must belong to this API")
    if renderer is not None and not isinstance(renderer, GCodeThumbnailRendererView):
        raise TypeError("renderer must be a GCodeThumbnailRendererView")
    if parent is not None and (not isinstance(parent, PluginRunContextView) or parent.api is not orchestrator.api):
        raise TypeError("parent must be a PluginRunContextView from this API or None")
    result = None
    received = False
    failure = None

    @raw.ORCHESTRATOR_EMIT_GCODE_THUMBNAIL
    def receive(_, pointer):
        """Copy the host output before the host releases its temporary record."""
        nonlocal result, received, failure
        try:
            received = True
            value = ctypes.cast(pointer, ctypes.POINTER(raw.RawGcodeThumbnailEncodedImageResult)).contents
            if value.status == raw.RAW_GCODE_THUMBNAIL_STATUS_ERROR:
                raise RuntimeError(value.error_message.decode("utf-8", "replace") if value.error_message else
                                   "thumbnail encode failed")
            if value.status == raw.RAW_GCODE_THUMBNAIL_STATUS_SKIPPED:
                return
            if value.status != raw.RAW_GCODE_THUMBNAIL_STATUS_SUCCESS:
                raise RuntimeError("thumbnail returned an invalid status")
            data = ctypes.string_at(value.bytes, value.bytes_size) if value.bytes_size else b""
            result = GCodeThumbnailEncodedImage(value.format, value.width, value.height, data) if raw_image else data
        except BaseException as exc:
            failure = _exception_snapshot(exc)[1] or type(exc).__name__

    status = orchestrator.api.host.orchestrator_encode_gcode_thumbnail(orchestrator.c_handle(), plugin.c_handle(),
        None if print_ is None else print_.c_handle(), None if renderer is None else renderer._renderer,
        None if parent is None else ctypes.byref(parent.common), ctypes.byref(request.raw), int(raw_image), None, receive)
    if status == raw.RAW_PLUGIN_EXECUTION_CANCELLED:
        raise PluginCancelled()
    if failure is not None:
        raise RuntimeError(failure)
    if status != raw.RAW_PLUGIN_EXECUTION_SUCCESS or not received:
        raise RuntimeError(f"thumbnail encode failed ({status})")
    return result


__all__ = ["GCodeThumbnailPlugin", "GCodeThumbnailEncodedImage", "GCodeThumbnailImage",
           "GCodeThumbnailRendererView", "GCodeThumbnailRequest"]
