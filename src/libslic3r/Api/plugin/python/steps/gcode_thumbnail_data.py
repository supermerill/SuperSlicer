#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Thumbnail data views used by Python clients and providers.

Wrap a render request to validate and copy it. A borrowed renderer returns
an owned RGBA8 image. The image record for compressed data holds owned bytes
and metadata; it does not acquire or call an encoder.
"""

import ctypes
from dataclasses import dataclass

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import (
    RAW_GCODE_THUMBNAIL_BACKGROUND_SOLID,
    RAW_GCODE_THUMBNAIL_CAMERA_CUSTOM,
    RAW_GCODE_THUMBNAIL_COLOR_BY_FILAMENT,
    RAW_GCODE_THUMBNAIL_FRAMING_CUSTOM,
    RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT,
    RAW_GCODE_THUMBNAIL_PIXEL_FORMAT_RGBA8,
    RAW_GCODE_THUMBNAIL_PROJECTION_PERSPECTIVE,
    RAW_GCODE_THUMBNAIL_STATUS_SKIPPED,
    RAW_GCODE_THUMBNAIL_STATUS_SUCCESS,
    RawGcodeThumbnailImage,
    RawGcodeThumbnailRenderRequest,
    RawGcodeThumbnailRenderResult,
    RawGcodeThumbnailRenderer,
)


@dataclass(frozen=True)
class GCodeThumbnailRequest:
    """Owned snapshot of a render request; the ctypes value remains mutable."""

    raw: RawGcodeThumbnailRenderRequest

    def __post_init__(self) -> None:
        """Copy the record and reject invalid geometry dimensions, modes or flags."""
        if not isinstance(self.raw, RawGcodeThumbnailRenderRequest):
            raise TypeError("raw must be a RawGcodeThumbnailRenderRequest")
        request = RawGcodeThumbnailRenderRequest.from_buffer_copy(bytes(self.raw))
        object.__setattr__(self, "raw", request)
        if (
            request.struct_size < ctypes.sizeof(RawGcodeThumbnailRenderRequest)
            or not 0 < request.width <= 2048
            or not 0 < request.height <= 2048
            or not 0 <= request.camera <= RAW_GCODE_THUMBNAIL_CAMERA_CUSTOM
            or not 0 <= request.projection <= RAW_GCODE_THUMBNAIL_PROJECTION_PERSPECTIVE
            or not 0 <= request.framing <= RAW_GCODE_THUMBNAIL_FRAMING_CUSTOM
            or not 0 <= request.color_mode <= RAW_GCODE_THUMBNAIL_COLOR_BY_FILAMENT
            or not 0 <= request.background <= RAW_GCODE_THUMBNAIL_BACKGROUND_SOLID
            or request.show_bed not in (0, 1)
            or request.printable_only not in (0, 1)
            or request.parts_only not in (0, 1)
            or request.with_format_tag not in (0, 1)
            or any(request.reserved)
        ):
            raise ValueError("the G-code thumbnail render request is invalid")
        # Camera geometry is reserved: the renderer still uses automatic framing.

    @property
    def width(self) -> int:
        """Return the requested width in pixels."""
        return int(self.raw.width)

    @property
    def height(self) -> int:
        """Return the requested height in pixels."""
        return int(self.raw.height)


@dataclass(frozen=True)
class GCodeThumbnailImage:
    """Owned RGBA8 pixels, with row stride and origin."""

    pixels: bytes
    width: int
    height: int
    stride_bytes: int
    origin: int


@dataclass(frozen=True)
class GCodeThumbnailEncodedImage:
    """Owned compressed file bytes and their format and dimensions."""

    format: int
    width: int
    height: int
    data: bytes


@abi_requires_headers("slic3r_gcode_thumbnail.h")
class GCodeThumbnailRendererView:
    """Borrow a renderer and copy each returned image immediately."""

    def __init__(self, renderer=None) -> None:
        """Accept an absent renderer or borrow a complete one."""
        self._renderer = ctypes.cast(renderer, ctypes.POINTER(RawGcodeThumbnailRenderer)) if renderer else None
        if self._renderer:
            raw = self._renderer.contents
            if raw.struct_size < ctypes.sizeof(RawGcodeThumbnailRenderer) or not raw.render:
                raise ValueError("the G-code thumbnail renderer is incomplete")

    def valid(self) -> bool:
        """Return whether a renderer was supplied."""
        return bool(self._renderer)

    def render(self, request: GCodeThumbnailRequest) -> GCodeThumbnailImage | None:
        """Copy valid pixels, return None for a skipped render, or raise on failure."""
        if not isinstance(request, GCodeThumbnailRequest):
            raise TypeError("request must be a GCodeThumbnailRequest")
        if not self._renderer:
            return None
        result = RawGcodeThumbnailRenderResult()
        result.struct_size = ctypes.sizeof(result)
        result.image.struct_size = ctypes.sizeof(RawGcodeThumbnailImage)
        renderer = self._renderer.contents
        renderer.render(renderer.context, ctypes.byref(request.raw), ctypes.byref(result))
        if result.status == RAW_GCODE_THUMBNAIL_STATUS_SKIPPED:
            return None
        if result.status != RAW_GCODE_THUMBNAIL_STATUS_SUCCESS:
            message = result.error_message.decode("utf-8", errors="replace") if result.error_message else "thumbnail rendering failed"
            raise RuntimeError(message)
        image = result.image
        minimum_stride = image.width * 4
        required_size = (image.height - 1) * image.stride_bytes + minimum_stride if image.height else 0
        if (
            image.struct_size < ctypes.sizeof(RawGcodeThumbnailImage)
            or not image.pixels
            or image.width != request.width
            or image.height != request.height
            or image.stride_bytes < minimum_stride
            or image.pixel_format != RAW_GCODE_THUMBNAIL_PIXEL_FORMAT_RGBA8
            or not 0 <= image.origin <= RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT
            or required_size > image.pixels_size
        ):
            raise RuntimeError("the host returned an invalid RGBA8 thumbnail")
        return GCodeThumbnailImage(ctypes.string_at(image.pixels, required_size), image.width,
                                   image.height, image.stride_bytes, image.origin)


__all__ = ["GCodeThumbnailEncodedImage", "GCodeThumbnailImage", "GCodeThumbnailRendererView", "GCodeThumbnailRequest"]
