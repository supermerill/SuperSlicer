"""Exercise thumbnail capability and encode through the installed loader.

The text and image providers expose different tables. A post-slicing
consumer lends its live call to one encode and checks both copied results.
"""

import ctypes
import weakref

import slic3r_api_generated as raw
from slic3r_pipeline import PluginCall, PluginPipeline, Session
from steps.gcode_thumbnail import GCodeThumbnailEncodedImage, GCodeThumbnailPlugin, GCodeThumbnailRequest


class TextThumbnailProbe(GCodeThumbnailPlugin):
    """Encode a simple block without advertising raw image support."""

    def __init__(self, api, plugin_id="python.test.thumbnail.text"):
        """Set a distinct id for the text-only or image-capable provider."""
        super().__init__(plugin_id)
        self.api = api

    def create(self, call, print, renderer):
        """Record an actual open, distinguishing nullable input views."""
        call.report_warning(f"thumbnail create {print is not None} {renderer is not None}")
        state = Session()
        state.renderer = renderer
        weakref.finalize(state, call.report_warning, "thumbnail state released")
        if renderer is not None and print is not None:
            address = ctypes.cast(renderer._renderer, ctypes.c_void_p).value
            call.report_warning(f"thumbnail inputs {print.c_handle().value} {address}")
            self.api.host.python_thumbnail_probe_created()
        return state

    def encode(self, call, state, request):
        """Return text, a skip, or a distinct error, selected by the request width."""
        if request.width == 7:
            raise RuntimeError("python codec failed")
        if request.width == 8:
            return None
        if request.width == 11:
            return b"native\0thumbnail"
        if request.width == 12:
            raise RuntimeError("native thumbnail failure")
        if state.renderer is not None:
            image = state.renderer.render(request)
            assert image is not None and image.width == request.width and image.height == request.height
        return bytes((request.width, 0, request.height))

    def destroy(self, call, state):
        """Report destruction on the provider's own call."""
        call.report_warning("thumbnail destroy")


class ImageThumbnailProbe(TextThumbnailProbe):
    """Publish the optional compressed image operation."""

    def __init__(self, api):
        """Register the image-capable alternative."""
        super().__init__(api, "python.test.thumbnail.image")

    def encode_image(self, call, state, request):
        """Return a compressed image or distinct malformed and skipped results."""
        if request.width == 7:
            raise RuntimeError("python image codec failed")
        if request.width == 8:
            return None
        return GCodeThumbnailEncodedImage(
            0 if request.width == 9 else raw.RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI,
            3 if request.width == 10 else request.width, request.height,
            bytes((request.width, 1, request.height)))


class ThumbnailClientProbe(PluginPipeline):
    """Drive the encode entry point with a live parent borrowed from the host."""

    def __init__(self, api):
        """Register a post-slicing consumer outside every exclusive group."""
        super().__init__("python.test.thumbnail.client", raw.STEP_POST_SLICING, exclusive_group="")
        self.api = api

    def pipeline_setup(self, execution):
        """Open an empty session for the encode checks."""
        return Session()

    def pipeline_run(self, execution, session):
        """Check capability, copied results, and typed parent validation."""
        parent = execution.call
        print_ = execution.payload.object_at(0).post_slicing_print()
        # The loader supplies the API for this live call and its borrowed Print.
        api = print_.api
        manager = api.orchestrator_view()
        image_id, text_id = "python.test.thumbnail.image", "python.test.thumbnail.text"
        assert manager.gcode_thumbnail_supports_images(image_id)
        assert not manager.gcode_thumbnail_supports_images(text_id)
        for identifier in ("JPG", "test.missing_thumbnail"):
            try:
                manager.gcode_thumbnail_supports_images(identifier)
            except ValueError as exc:
                assert identifier in str(exc)
            else:
                raise AssertionError("an unavailable encoder was queried")
        raw_request = raw.RawGcodeThumbnailRenderRequest()
        raw_request.struct_size = ctypes.sizeof(raw_request)
        raw_request.width, raw_request.height = 4, 3
        request = GCodeThumbnailRequest(raw_request)
        for operation in (manager.gcode_thumbnail_supports_images,
                          lambda identifier: manager.encode_gcode_thumbnail(identifier, request)):
            try:
                operation(text_id + "\0suffix")
            except ValueError as exc:
                assert str(exc) == "plugin id must not contain NUL"
            else:
                raise AssertionError("a NUL-truncated encoder identifier was accepted")
        text = manager.encode_gcode_thumbnail(text_id, request, print=print_, parent=parent)
        image = manager.encode_gcode_thumbnail(image_id, request, raw_image=True)
        assert text == b"\x04\0\x03"
        assert image == GCodeThumbnailEncodedImage(raw.RAW_GCODE_THUMBNAIL_ENCODED_FORMAT_QOI, 4, 3, b"\x04\x01\x03")
        try:
            other_parent = PluginCall(object(), parent.c_handle().value)
            manager.encode_gcode_thumbnail(text_id, request, print=print_, parent=other_parent)
        except TypeError:
            pass
        else:
            raise AssertionError("a call from another API was accepted as a thumbnail parent")
        parent.report_warning("thumbnail Python client completed")
