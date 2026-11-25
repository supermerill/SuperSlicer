"""Exercise Reader operations and firmware results through installed providers.

The firmware runs a standalone read and a read parented to its own call.
The C++ witness drives firmware from a native worker and inspects copied
result bytes after the thread exits.
"""

import weakref

import slic3r_api_generated as raw
from slic3r_api import PluginBase
from slic3r_pipeline import Session
from steps.execution import GCodeContext
from steps.gcode_firmware import GCodeFirmwarePlugin, GCodeFirmwareView
from steps.gcode_reader import GCodeReaderEvent, GCodeReaderItem, GCodeReaderPlugin, GCodeReaderState


READER = "python.test.gcode_reader"
FIRMWARE = "python.test.gcode_firmware"


class ReaderProbe(GCodeReaderPlugin):
    """Validate chunk lifetime and emit one marker with a copied line cursor."""

    def __init__(self):
        """Use a stable explicit Reader identity."""
        super().__init__(READER)

    def read(self, call, source, emit):
        """Check that chunks survive source advance, including their NUL bytes."""
        initial = source.initial_state()
        line = next(item.value for item in initial.items if item.type == raw.RAW_GCODE_READER_ITEM_LINE_NUMBER)
        if line == 30:
            return initial
        if line in (31, 32, 33, 34, 35, 37, 38):
            return self._invalid_read(line, initial, source, emit)
        chunks = list(source.chunks())
        if b"; Python firmware export" in b"".join(chunks):
            assert source.print() is not None
            line = b"".join(chunks).count(b"\n")
            cursor = GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, line)
            emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_MARKER, (
                cursor, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_MARKER, 0, raw.RAW_GCODE_READER_MARKER_PAUSE_PRINT),
            )))
            call.report_warning("Python Reader consumed the native writer output")
            return GCodeReaderState(tuple(item for item in initial.items if item.type != cursor.type) + (cursor,))
        assert len(initial.items) == 1
        line = initial.items[0].value
        assert chunks == [b"G1 ", b"\0X4\n"]
        assert (source.print() is None) == (line == 7)
        result = GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, line + 1)
        emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_MARKER, (
            result, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_MARKER, 0, raw.RAW_GCODE_READER_MARKER_PAUSE_PRINT),
        )))
        return GCodeReaderState((result,))

    def _invalid_read(self, line, initial, source, emit):
        """Try to resume after a rejected event or source callback."""
        cursor = initial.items[0]
        if line == 32:
            list(source.chunks())
            return []
        if line == 35:
            list(source.chunks())
            return GCodeReaderState((cursor, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_UNITS_MM, 0, 2)))
        try:
            if line == 33:
                next(source.chunks())
            elif line == 34:
                emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_DIAGNOSTIC, (
                    cursor, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_DIAGNOSTIC_TYPE, 0, 1.5),
                )))
            elif line == 31:
                emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_STATE_UPDATE, (
                    cursor, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_X, 1, 0),
                )))
            else:
                emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_STATE_UPDATE, (
                    cursor, GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_ACTIVE_TOOL, 0, 1.5 if line == 37 else 2**32),
                )))
        except RuntimeError:
            pass
        except ValueError:
            pass
        for retry in (lambda: list(source.chunks()),
                      lambda: emit(GCodeReaderEvent(raw.RAW_GCODE_READER_EVENT_STATE_UPDATE, (cursor,)))):
            try:
                retry()
            except RuntimeError:
                pass
            except ValueError:
                pass
            else:
                raise AssertionError("Reader resumed after its first error")
        return initial

    def probe(self, call, prefix):
        """Inspect a bounded copy and return a valid zero confidence."""
        assert prefix.print() is None
        chunks = list(prefix.chunks())
        prefix_bytes = b"".join(chunks)
        if prefix_bytes == b"G1 \0X4\n":
            assert chunks == [b"G1 ", b"\0X4\n"]
            call.report_warning("Reader probe copied the exact prefix chunks")
        return {b";probe-bool\n": True, b";probe-negative\n": -1, b";probe-overflow\n": 101}.get(prefix_bytes, 0)


class FirmwareProbe(GCodeFirmwarePlugin):
    """Return recognizable text for ordered calls and one deliberate failure."""

    def __init__(self, api):
        """Register the provider as an alternative firmware."""
        super().__init__(FIRMWARE, exclusive_group="gcode_firmware_plugin")
        self.api = api

    def create(self, call, print, scripts):
        """Keep the Print identity for the borrowed session."""
        state = Session()
        state.print_address = print.c_handle().value
        state.call_address = call._handle.value
        state.scripts = scripts
        state.events = 0
        state.operations = []
        state.finished = False
        state.copied_footer_after_failure = False
        weakref.finalize(state, call.report_warning, "Python firmware state released")
        return state

    def begin_print(self, call, state, print, plan):
        """Read with and without a parent firmware call before producing a header."""
        assert print.c_handle().value == state.print_address and plan.c_handle().value
        assert call._handle.value == state.call_address
        manager = self.api.orchestrator_view()
        malformed = manager.find_plugin("test.reader.malformed_completion")
        if malformed:
            for mode, message in ((40, "without a final state"), (41, "more than one final state")):
                initial = GCodeReaderState((GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, mode),))
                events = []
                try:
                    manager.read_gcode(malformed, [b"G1 X1\n"], initial, events.append)
                except RuntimeError as exc:
                    assert message in str(exc)
                else:
                    raise AssertionError("malformed native Reader completion was accepted")
                assert not events
            call.report_warning("Python client checked both malformed native finals")
        for line, source_print, parent in ((7, None, None), (8, print, call)):
            events = []
            initial = GCodeReaderState((GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, line),))
            final = manager.read_gcode(READER, [b"G1 ", b"\0X4\n"], initial, events.append,
                                       print=source_print, parent=parent)
            assert final.items[0].value == line + 1
            assert len(events) == 1 and events[0].items[0] == final.items[0]
            assert events[0].items[1].value == raw.RAW_GCODE_READER_MARKER_PAUSE_PRINT
        if state.scripts is None:
            group = plan.group(0)
            layer = group.layer_group(0)
            tools = layer.tool_group(0)
            item = tools.extrusion(0)
            state.handles = tuple(view.c_handle().value for view in (group, layer, tools, item, item.root()))
            assert len(set(state.handles + (plan.c_handle().value, state.print_address))) == 7
            state.operations.append("begin_print")
            return "print\n"
        script = state.scripts.prepare(raw.GCODE_SCRIPT_TYPE_START_GCODE)
        return "; Python firmware export\n" + script.process("G90\nG1 X7 Y9 F600\n", 0)

    def begin_group(self, call, state, group):
        """Return the group header."""
        self._observe(state, "begin_group", group, 0)
        return "group\n" if state.scripts is None else ""

    def begin_layer(self, call, state, layer):
        """Return the layer header."""
        self._observe(state, "begin_layer", layer, 1)
        return "layer\n" if state.scripts is None else ""

    def begin_tool_group(self, call, state, tools):
        """Return the tool group header."""
        self._observe(state, "begin_tool_group", tools, 2)
        return "tool\n" if state.scripts is None else ""

    def write_extrusion(self, call, state, item):
        """Return text that includes an embedded NUL."""
        self._observe(state, "write_extrusion", item, 3)
        return "A\0B" if state.scripts is None else "G1 X8 Y8 F600\n"

    def write_event(self, call, state, root):
        """Exercise the error result without publishing text."""
        if state.scripts is None:
            self._observe(state, "write_event", root, 4)
            if not state.finished:
                return "event\n"
            state.events += 1
            if state.events == 1:
                raise RuntimeError("event failed")
            if state.events == 2:
                return b"bytes are not text"
            if state.events == 3:
                raise RuntimeError("native firmware failure")
            return "event\n"
        return ""

    def end_tool_group(self, call, state):
        """Return the exact footer for the first sequence, and a successful empty result later."""
        self._observe(state, "end_tool_group")
        return "end tool\n" if state.scripts is None and not state.finished else ""

    def end_layer(self, call, state):
        """Return the layer footer."""
        self._observe(state, "end_layer")
        return "end layer\n" if state.scripts is None else ""

    def end_group(self, call, state):
        """Return the group footer."""
        self._observe(state, "end_group")
        return "end group\n" if state.scripts is None else ""

    def end_print(self, call, state):
        """Return text that will be consumed after the calling thread exits."""
        assert call._handle.value == state.call_address
        if state.scripts is not None:
            return "end print\n"
        if state.finished:
            if not state.copied_footer_after_failure:
                state.copied_footer_after_failure = True
                return "end print\n"
            return "native\0text"
        self._observe(state, "end_print")
        assert state.operations == ["begin_print", "begin_group", "begin_layer", "begin_tool_group",
                                    "write_extrusion", "write_event", "end_tool_group", "end_layer",
                                    "end_group", "end_print"]
        state.finished = True
        return "end print\n"

    def _observe(self, state, operation, view=None, index=None):
        """Check each borrowed handle against the original plan and record the first sequence."""
        if state.scripts is None:
            if view is not None:
                assert view.c_handle().value == state.handles[index]
            if not state.finished:
                state.operations.append(operation)

    def reader_plugin_id(self, call, state):
        """Give the native writer the registered Reader id."""
        assert call._handle.value == state.call_address
        return READER

    def destroy(self, call, state):
        """Record cleanup on the firmware call."""
        call.report_warning("Python firmware destroyed")


class LegacyFirmwareLoanProbe(PluginBase):
    """Exercise a live firmware loan from the legacy writer context, which stays unchanged."""

    def __init__(self, api):
        """Observe the native writer without joining its selector."""
        super().__init__("python.test.legacy_firmware_loan", raw.STEP_GCODE, priority=100001, exclusive_group="")
        self.api = api

    def run(self, address):
        """Borrow the actual firmware table, invoke it and leave ownership with the host."""
        context = GCodeContext.from_gcode_run_context(self.api, address)
        assert context is not None
        firmware = context.gcode_firmware_handle()
        assert firmware == context.payload.firmware and not hasattr(context, "gcode_firmware")
        borrowed = GCodeFirmwareView(self.api, firmware)
        assert borrowed.reader_plugin_id() == READER and not hasattr(borrowed, "close")
        assert borrowed.end_print() == "end print\n"
        context.report_warning("legacy writer borrowed the installed firmware")
