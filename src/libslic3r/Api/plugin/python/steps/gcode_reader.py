#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Read G-code chunks and probe a bounded prefix through separate callbacks.

Return a GCodeReaderPlugin from register_plugin. In read, iterate the source
to EOF, emit ordered copied values, then return the final state. In probe,
inspect only the supplied prefix and return a confidence from zero to one
hundred. Either operation can run without a Print. The source and emit
function borrow the current callback; the bytes and typed values are owned.

The dedicated client keeps a separate chunk buffer and callback state per
invocation. A consumer may retain copied events after the read.
"""

import ctypes as ct
import math
import operator
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass

import slic3r_api_generated as raw
from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_datatree_views import Print
from slic3r_pipeline import _report_failure
from slic3r_run_context import PluginCall, PluginCancelled, _exception_snapshot, _raise_exception_snapshot

# Standard global, integer and boolean slots follow GCodeStateTracker.hpp.
_ZERO_TARGET = frozenset(getattr(raw, "RAW_GCODE_READER_ITEM_" + name) for name in (
    "X", "Y", "Z", "FEEDRATE", "UNITS_MM", "XYZ_ABSOLUTE", "E_ABSOLUTE",
    "VOLUMETRIC", "ACTIVE_TOOL", "BED_TEMPERATURE", "CHAMBER_TEMPERATURE",
    "SPEED_FACTOR", "EXTRUSION_FACTOR", "ACCELERATION", "EXTRUSION_ROLE",
    "WIDTH", "HEIGHT", "LAYER", "OBJECT", "MARKER", "ARC_CENTER_X",
    "ARC_CENTER_Y", "ARC_CENTER_Z", "ARC_PLANE", "ARC_CLOCKWISE", "ARC_TURNS",
    "BED_TEMPERATURE_REACHED", "CHAMBER_TEMPERATURE_REACHED", "LINE_NUMBER",
    "READER_ID", "DIAGNOSTIC_TYPE", "MAX_LAYER_HEIGHT",
))
_BOOLEAN = frozenset(getattr(raw, "RAW_GCODE_READER_ITEM_" + name) for name in (
    "UNITS_MM", "XYZ_ABSOLUTE", "E_ABSOLUTE", "VOLUMETRIC", "ARC_CLOCKWISE",
))
_INTEGER = _BOOLEAN | frozenset(getattr(raw, "RAW_GCODE_READER_ITEM_" + name) for name in (
    "ACTIVE_TOOL", "TOOL_NOZZLE", "TOOL_FAN", "TOOL_E_AXIS", "EXTRUSION_ROLE",
    "LAYER", "OBJECT", "MARKER", "ARC_PLANE", "ARC_TURNS", "LINE_NUMBER",
    "READER_ID", "DIAGNOSTIC_TYPE",
))


@dataclass(frozen=True)
class GCodeReaderItem:
    """Copied scalar state, identified by type and target."""

    type: int
    target: int
    value: float


@dataclass(frozen=True)
class GCodeReaderEvent:
    """One copied action and its event-local items."""

    kind: int
    items: tuple[GCodeReaderItem, ...]


@dataclass(frozen=True)
class GCodeReaderState:
    """Copied complete state, without event-local items."""

    items: tuple[GCodeReaderItem, ...]


def _checked_items(items, kind=None):
    """Validate normalized scalar values and the required line and event tags."""
    items = tuple(items)
    if kind is not None and not raw.RAW_GCODE_READER_EVENT_STATE_UPDATE <= kind <= raw.RAW_GCODE_READER_EVENT_INVALIDATE:
        raise ValueError("the Reader emitted an unknown event kind")
    seen = {}
    for item in items:
        item_type, target = operator.index(item.type), operator.index(item.target)
        if not (0 < item_type <= raw.RAW_GCODE_READER_ITEM_MAX_LAYER_HEIGHT or
                raw.RAW_GCODE_READER_ITEM_CUSTOM_BEGIN <= item_type <= 0xFFFFFFFF):
            raise ValueError("unknown G-code Reader item type")
        if not 0 <= target <= 0xFFFFFFFF or not math.isfinite(item.value):
            raise ValueError("invalid G-code Reader scalar")
        # Marker and diagnostic tags also require the event-specific range checks below.
        if item_type not in (raw.RAW_GCODE_READER_ITEM_MARKER, raw.RAW_GCODE_READER_ITEM_DIAGNOSTIC_TYPE):
            if item_type in _ZERO_TARGET and target:
                raise ValueError("a G-code Reader global item has a nonzero target")
            if item_type in _INTEGER and not (0 <= item.value <= 0xFFFFFFFF and int(item.value) == item.value):
                raise ValueError("a G-code Reader integer item is not exactly representable")
            if item_type in _BOOLEAN and item.value > 1:
                raise ValueError("a G-code Reader boolean item must be zero or one")
        key = (item_type, target)
        if key in seen:
            raise ValueError("a G-code Reader item array contains a duplicate key")
        seen[key] = item.value
    for item_type, low, high, expected_kind, name in (
        (raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0xFFFFFFFF, None, "line number"),
        (raw.RAW_GCODE_READER_ITEM_READER_ID, 0, 0xFFFFFFFF, None, "identity"),
        (raw.RAW_GCODE_READER_ITEM_MARKER, raw.RAW_GCODE_READER_MARKER_SEAM,
         raw.RAW_GCODE_READER_MARKER_CUSTOM_GCODE, raw.RAW_GCODE_READER_EVENT_MARKER, "marker"),
        (raw.RAW_GCODE_READER_ITEM_DIAGNOSTIC_TYPE, raw.RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_COMMAND,
         raw.RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT, raw.RAW_GCODE_READER_EVENT_DIAGNOSTIC, "diagnostic"),
    ):
        values = [(target, value) for (item, target), value in seen.items() if item == item_type]
        if (item_type == raw.RAW_GCODE_READER_ITEM_LINE_NUMBER or
                expected_kind is not None and expected_kind == kind) and not values:
            raise ValueError(f"a G-code Reader state or event needs a {name}")
        if values and (len(values) != 1 or
                       any(target != 0 or not low <= value <= high or int(value) != value for target, value in values)):
            raise ValueError(f"a G-code Reader {name} must be a declared integral value at target zero")
        if values and expected_kind is not None and kind != expected_kind:
            raise ValueError(f"a G-code Reader state or event cannot contain an event-local {name}")
    return items


def _copied_items(record, kind=None):
    """Copy the borrowed record and reject NULL arrays with nonzero length."""
    if record.item_count and not record.items:
        raise ValueError("a G-code Reader item array is null")
    return _checked_items((GCodeReaderItem(item.type, item.target, item.value)
                           for item in (record.items[i] for i in range(record.item_count))), kind)


def _item_array(items, kind=None):
    """Keep one checked item array alive for a synchronous C callback."""
    items = _checked_items(items, kind)
    return (raw.RawGcodeReaderEventItem * len(items))(
        *(raw.RawGcodeReaderEventItem(operator.index(item.type), operator.index(item.target), item.value)
          for item in items))


def _callback_succeeded(call, result):
    """Prefer a stop to a callback error, and immediately copy any diagnosis."""
    call.throw_if_cancelled()
    if result.status != raw.RAW_GCODE_READER_STATUS_SUCCESS:
        text = result.error_message
        raise RuntimeError(text.decode("utf-8", "replace") if text else "G-code Reader callback failed")


class GCodeProbeSource:
    """Borrow the bounded chunk callbacks for one operation."""

    def __init__(self, api, call, record):
        """Keep the borrowed record and track when the source reaches EOF."""
        self._api = api
        self._call = call
        self._record = record
        self._eof = False
        self._failure = None

    def _check(self):
        """Prefer cancellation, otherwise rethrow the first callback failure."""
        self._call.throw_if_cancelled()
        if self._failure is not None:
            _raise_exception_snapshot(self._failure)

    def _remember(self, exc):
        """Keep the first failure without retaining borrowed callback frames."""
        if self._failure is None:
            self._failure = _exception_snapshot(exc)

    def print(self) -> Print | None:
        """Borrow the Print when one was supplied by the caller."""
        return Print(self._api, self._record.print) if self._record.print else None

    def chunks(self) -> Iterator[bytes]:
        """Copy each chunk before the next source call can invalidate it."""
        self._check()
        while not self._eof:
            self._check()
            try:
                chunk, result = raw.RawGcodeReaderChunk(), raw.RawGcodeReaderResult()
                self._record.get_next_chunk(self._record.callback_context, ct.byref(chunk), ct.byref(result))
                _callback_succeeded(self._call, result)
                address = ct.c_void_p.from_address(ct.addressof(chunk) + type(chunk).bytes.offset).value
                if bool(address) != bool(chunk.byte_count):
                    raise ValueError("invalid G-code Reader chunk pointer or size")
                if not address:
                    self._eof = True
                    return
                copied = ct.string_at(address, chunk.byte_count)
            except BaseException as exc:
                self._remember(exc)
                raise
            yield copied


class GCodeReadSource(GCodeProbeSource):
    """Borrow the input record for read, including the initial machine state."""

    def initial_state(self) -> GCodeReaderState:
        """Copy the initial state before the operation returns."""
        self._check()
        try:
            return GCodeReaderState(_copied_items(self._record.initial_state.contents))
        except BaseException as exc:
            self._remember(exc)
            raise


@abi_requires_headers("slic3r_gcode_reader.h", "steps/slic3r_step_gcode_reader.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class GCodeReaderPlugin(PluginBase):
    """Publish separate synchronous read and probe operations."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Set the fixed Reader role."""
        super().__init__(plugin_id, raw.GCODE_READER, **metadata)

    def read(self, call: PluginCall, source: GCodeReadSource,
             emit: Callable[[GCodeReaderEvent], None]) -> GCodeReaderState:
        """Read to EOF, emit ordered events and return the final state."""
        raise NotImplementedError

    def probe(self, call: PluginCall, prefix: GCodeProbeSource) -> int:
        """Return a confidence from zero to one hundred; zero means no evidence."""
        raise NotImplementedError

    def _slic3r_reader_run(self, api, address, inputs, probe):
        """Check the returned value and publish exactly one operation result."""
        call = PluginCall(api, address)
        record = raw.RunCtxGcodeReader.from_address(inputs)
        source = (GCodeProbeSource if probe else GCodeReadSource)(api, call, record)

        def emit(event):
            """Send a borrowed typed event to the host and abort on rejection."""
            source._check()
            try:
                if not isinstance(event, GCodeReaderEvent):
                    raise TypeError("emit requires a GCodeReaderEvent")
                items = _item_array(event.items, event.kind)
                value = raw.RawGcodeReaderEvent(event.kind, items, len(items))
                result = raw.RawGcodeReaderResult()
                record.emit_event(record.callback_context, ct.byref(value), ct.byref(result))
                _callback_succeeded(call, result)
            except BaseException as exc:
                source._remember(exc)
                raise

        try:
            call.throw_if_cancelled()
            result = raw.RawGcodeReaderResult()
            if probe:
                score = self.probe(call, source)
                source._check()
                if isinstance(score, bool):
                    raise ValueError("Reader probe confidence must be an integer from zero to one hundred")
                score = operator.index(score)
                if not 0 <= score <= 100:
                    raise ValueError("Reader probe confidence must be an integer from zero to one hundred")
                call.throw_if_cancelled()
                record.emit_probe(record.callback_context, score, ct.byref(result))
            else:
                state = self.read(call, source, emit)
                source._check()
                if not source._eof:
                    raise ValueError("the Reader published its final state before end-of-stream")
                if not isinstance(state, GCodeReaderState):
                    raise TypeError("read must return a GCodeReaderState")
                items = _item_array(state.items)
                value = raw.RawGcodeReaderState(items, len(items))
                call.throw_if_cancelled()
                record.emit_final_state(record.callback_context, ct.byref(value), ct.byref(result))
            _callback_succeeded(call, result)
            return True
        except BaseException as exc:
            if source._failure is not None and not call.is_cancelled():
                try:
                    _raise_exception_snapshot(source._failure)
                except BaseException as first:
                    exc = first
            if not call.is_cancelled() or isinstance(exc, PluginCancelled):
                _report_failure(call, "Reader probe" if probe else "Reader read", exc)
            return False


def _read_gcode(orchestrator, provider, chunks: Iterable[bytes], initial: GCodeReaderState,
                emit: Callable[[GCodeReaderEvent], None], print_, parent):
    """Select an explicit Reader and keep each borrowed input alive through its C call."""
    from slic3r_orchestrator_views import PluginView

    plugin = orchestrator.find_plugin(provider) if isinstance(provider, str) else provider
    if (not isinstance(plugin, PluginView) or plugin.api is not orchestrator.api or
            plugin.orchestrator_address != orchestrator.address):
        raise ValueError("Reader provider must belong to this orchestrator")
    if not plugin:
        raise RuntimeError(f"G-code Reader {provider!r} is not in the activation set")
    if plugin.step() != raw.GCODE_READER:
        raise ValueError("the selected plugin is not a G-code reader")
    if parent is not None and (not isinstance(parent, PluginCall) or parent._api is not orchestrator.api):
        raise ValueError("Reader parent must be a PluginCall from the same API")
    if print_ is not None and (not isinstance(print_, Print) or print_.api is not orchestrator.api):
        raise ValueError("Reader Print must come from the same API")
    if not isinstance(initial, GCodeReaderState):
        raise TypeError("initial must be a GCodeReaderState")
    items = _item_array(initial.items)
    state = raw.RawGcodeReaderState(items, len(items))
    pending = iter(chunks)
    exhausted = object()
    buffer = b""
    diagnostic = None
    eof = False
    final = None

    def fail(result, exc):
        """Retain the first failure and lend its encoded diagnostic through return."""
        nonlocal diagnostic
        if diagnostic is None:
            diagnostic = (_exception_snapshot(exc)[1] or type(exc).__name__).encode("utf-8", "backslashreplace")
        result.status = raw.RAW_GCODE_READER_STATUS_ERROR
        result.error_message = diagnostic

    def blocked(result):
        """Stop native retries before touching the source, consumer or final state."""
        if diagnostic is None and (parent is None or not parent.is_cancelled()):
            return False
        result.status = raw.RAW_GCODE_READER_STATUS_ERROR
        result.error_message = diagnostic
        return True

    @raw.GCODE_READER_GET_NEXT_CHUNK
    def next_chunk(_, chunk, result):
        """Return the next nonempty bytes or mark EOF, containing source exceptions."""
        nonlocal buffer, eof
        try:
            chunk.contents.bytes = None
            chunk.contents.byte_count = 0
            if blocked(result.contents):
                return
            if not eof:
                buffer = next(pending, exhausted)
                if buffer is exhausted:
                    eof = True
                elif isinstance(buffer, bytes) and buffer:
                    chunk.contents.bytes = buffer
                    chunk.contents.byte_count = len(buffer)
                else:
                    raise ValueError("Reader chunks must be nonempty bytes")
            result.contents.status = raw.RAW_GCODE_READER_STATUS_SUCCESS
        except BaseException as exc:
            fail(result.contents, exc)

    @raw.GCODE_READER_EMIT_EVENT
    def event_callback(_, event, result):
        """Copy and forward one event without unwinding across C."""
        try:
            if blocked(result.contents):
                return
            if final is not None:
                raise ValueError("the Reader emitted an event after its final state")
            value = event.contents
            emit(GCodeReaderEvent(value.kind, _copied_items(value, value.kind)))
            result.contents.status = raw.RAW_GCODE_READER_STATUS_SUCCESS
        except BaseException as exc:
            fail(result.contents, exc)

    @raw.GCODE_READER_EMIT_FINAL_STATE
    def final_callback(_, value, result):
        """Copy exactly one final state only if the source reached EOF."""
        nonlocal final
        try:
            if blocked(result.contents):
                return
            if not eof:
                raise ValueError("the Reader published its final state before end-of-stream")
            if final is not None:
                raise ValueError("the Reader published more than one final state")
            final = GCodeReaderState(_copied_items(value.contents))
            result.contents.status = raw.RAW_GCODE_READER_STATUS_SUCCESS
        except BaseException as exc:
            fail(result.contents, exc)

    record = raw.RunCtxGcodeReader()
    record.operation = raw.RAW_GCODE_READER_OPERATION_READ
    record.print = None if print_ is None else print_.c_handle()
    record.initial_state = ct.pointer(state)
    record.get_next_chunk, record.emit_event, record.emit_final_state = next_chunk, event_callback, final_callback
    result = orchestrator.api.host.orchestrator_read_gcode(orchestrator.c_handle(), plugin.c_handle(),
        None if parent is None else parent._handle, ct.byref(record))
    if result == raw.RAW_PLUGIN_EXECUTION_CANCELLED or (parent is not None and parent.is_cancelled()):
        raise PluginCancelled()
    if diagnostic is not None:
        raise RuntimeError(diagnostic.decode("utf-8"))
    if result == raw.RAW_PLUGIN_EXECUTION_INACTIVE:
        raise RuntimeError(f"G-code Reader {plugin.id()!r} is no longer active")
    if result != raw.RAW_PLUGIN_EXECUTION_SUCCESS:
        raise RuntimeError(f"G-code Reader {plugin.id()!r} failed ({result})")
    if final is None:
        raise RuntimeError("the Reader returned without a final state")
    return final
