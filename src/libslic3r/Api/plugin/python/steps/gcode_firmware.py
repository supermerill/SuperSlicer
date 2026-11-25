#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Supply firmware text for one host-owned export session.

Return a GCodeFirmwarePlugin from register_plugin. Create a Session from the
borrowed Print and optional script processor, then produce text in plan
order. Each callback borrows its views and is called sequentially on the
session. The host destroys the session after the writer returns. The loader
owns the encoded result until the next call or destruction.

Writers use the GCodeFirmwareView lent in their execution payload. This
view calls the borrowed instance with the firmware's own context and
copies each length-delimited answer before going back to the host.
"""

import ctypes

import slic3r_api_generated as raw
from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import GCODE_FIRMWARE
from slic3r_datatree_views import Print
from slic3r_extrusion_views import ExtrusionEntity
from slic3r_pipeline import Session, _report_failure
from slic3r_printing_plan_views import (
    PrintingExtrusion, PrintingGroup, PrintingLayerGroup, PrintingPlan, PrintingToolGroup,
)
from slic3r_run_context import PluginCall, PluginCancelled, _exception_snapshot
from steps.gcode_script import GCodeScriptConfig, GCodeScriptContext, GCodeScriptProcessorView


@abi_requires_headers("slic3r_gcode_firmware.h", "steps/slic3r_step_gcode_firmware.h",
                      "slic3r_gcode_script.h", "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class GCodeFirmwarePlugin(PluginBase):
    """Render the ordered plan to G-code without writing the output file."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Fix the firmware role and copy the provider descriptor."""
        super().__init__(plugin_id, GCODE_FIRMWARE, **metadata)

    def create(self, call: PluginCall, print: Print, scripts: GCodeScriptProcessorView | None) -> Session:
        """Prepare one state borrowing the Print and optional script processor."""
        raise NotImplementedError

    def destroy(self, call: PluginCall, session: Session) -> None:
        """Release any extra resources owned by the export session."""

    def begin_print(self, call: PluginCall, session: Session, print: Print, plan: PrintingPlan) -> str:
        """Return the print preamble, including opening events exactly once."""
        raise NotImplementedError

    def begin_group(self, call: PluginCall, session: Session, group: PrintingGroup) -> str:
        """Return the text that opens one ordered group."""
        raise NotImplementedError

    def begin_layer(self, call: PluginCall, session: Session, layer: PrintingLayerGroup) -> str:
        """Return the text that opens one layer group."""
        raise NotImplementedError

    def begin_tool_group(self, call: PluginCall, session: Session, tools: PrintingToolGroup) -> str:
        """Return the text that opens one tool group."""
        raise NotImplementedError

    def write_extrusion(self, call: PluginCall, session: Session, item: PrintingExtrusion) -> str:
        """Translate one ordered printing extrusion to text."""
        raise NotImplementedError

    def write_event(self, call: PluginCall, session: Session, root: ExtrusionEntity) -> str:
        """Translate one ordered event subtree to text."""
        raise NotImplementedError

    def end_tool_group(self, call: PluginCall, session: Session) -> str:
        """Return the text that closes the current tool group."""
        raise NotImplementedError

    def end_layer(self, call: PluginCall, session: Session) -> str:
        """Return the text that closes the current layer group."""
        raise NotImplementedError

    def end_group(self, call: PluginCall, session: Session) -> str:
        """Return the text that closes the current ordered group."""
        raise NotImplementedError

    def end_print(self, call: PluginCall, session: Session) -> str:
        """Return the final G-code for the print."""
        raise NotImplementedError

    def reader_plugin_id(self, call: PluginCall, session: Session) -> str:
        """Select the host's default Reader unless a provider id is returned."""
        return ""

    def _slic3r_firmware_create(self, api, address, print_, scripts):
        """Prepare and transfer valid state without letting an exception reach C."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            processor = GCodeScriptProcessorView(api, scripts) if scripts else None
            state = self.create(call, Print(api, print_), processor)
            if not isinstance(state, Session):
                raise TypeError("firmware create must return a Session")
            return state
        except BaseException as exc:
            _report_failure(call, "firmware create", exc)
            return None

    def _slic3r_firmware_text(self, api, address, state, operation, *handles):
        """Lend each operation's views and return encoded text or an encoded error."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            views = {
                "begin_print": (Print, PrintingPlan), "begin_group": (PrintingGroup,),
                "begin_layer": (PrintingLayerGroup,), "begin_tool_group": (PrintingToolGroup,),
                "write_extrusion": (PrintingExtrusion,), "write_event": (ExtrusionEntity,),
            }
            arguments = (cls(api, handle) for cls, handle in zip(views.get(operation, ()), handles))
            text = getattr(self, operation)(call, state, *arguments)
            if not isinstance(text, str):
                raise TypeError(f"{operation} must return str")
            call.throw_if_cancelled()
            return True, text.encode("utf-8")
        except BaseException as exc:
            if isinstance(exc, PluginCancelled) and call.is_cancelled():
                return False, b""
            return False, _exception_snapshot(exc)[1].encode("utf-8", "backslashreplace")

    def _slic3r_firmware_destroy(self, api, address, state):
        """Run cleanup even if export stopped, reporting any cleanup failure."""
        call = PluginCall(api, address)
        try:
            self.destroy(call, state)
        except BaseException as exc:
            _report_failure(call, "firmware destroy", exc)


@abi_requires_headers("slic3r_gcode_firmware.h", "slic3r_plugin_call_context.h")
class GCodeFirmwareView:
    """Borrow the writer's firmware instance without taking ownership."""

    def __init__(self, api, address):
        """Borrow only a complete instance with its provider call."""
        if not address:
            raise ValueError("firmware instance is incomplete")
        instance = ctypes.cast(address, ctypes.POINTER(raw.RawGcodeFirmwareInstance)).contents
        if (instance.struct_size < ctypes.sizeof(instance) or not instance.call
                or not instance.session or not instance.vtable):
            raise ValueError("firmware instance is incomplete")
        ops = instance.vtable.contents
        if ops.struct_size < ctypes.sizeof(ops):
            raise ValueError("firmware operation table is incomplete")
        self._api = api
        self._instance = instance
        self._ops = ops
        self._call = PluginCall(api, instance.call)

    def _text(self, name, *views) -> str:
        """Invoke the operation and immediately copy its result or diagnostic."""
        self._call.throw_if_cancelled()
        callback = getattr(self._ops, name)
        if not callback:
            raise ValueError(f"firmware operation {name} is missing")
        for view in views:
            if view.api is not self._api:
                raise ValueError("firmware arguments must belong to the same API")
        result = raw.RawGcodeFirmwareResult()
        result.struct_size = ctypes.sizeof(result)
        callback(self._instance.call, self._instance.session,
                 *(view.c_handle() for view in views), ctypes.byref(result))
        self._call.throw_if_cancelled()
        if result.status != raw.RAW_GCODE_FIRMWARE_STATUS_SUCCESS:
            diagnostic = result.error_message
            raise RuntimeError(diagnostic.decode("utf-8", "replace") if diagnostic else f"firmware {name} failed")
        if not result.text_size:
            return ""
        pointer = ctypes.c_void_p.from_address(ctypes.addressof(result) + type(result).text.offset).value
        if not pointer:
            raise RuntimeError("firmware returned a null text buffer")
        return ctypes.string_at(pointer, result.text_size).decode("utf-8")

    def begin_print(self, print: Print, plan: PrintingPlan) -> str:
        """Copy the preamble for this Print and ordered plan."""
        return self._text("begin_print", print, plan)

    def begin_group(self, group: PrintingGroup) -> str:
        """Copy the opening of one plan group."""
        return self._text("begin_group", group)

    def begin_layer(self, layer: PrintingLayerGroup) -> str:
        """Copy the opening of one layer group."""
        return self._text("begin_layer", layer)

    def begin_tool_group(self, tools: PrintingToolGroup) -> str:
        """Copy the opening of one tool group."""
        return self._text("begin_tool_group", tools)

    def write_extrusion(self, item: PrintingExtrusion) -> str:
        """Copy the text for one ordered extrusion."""
        return self._text("write_extrusion", item)

    def write_event(self, root: ExtrusionEntity) -> str:
        """Copy the text for one ordered event."""
        return self._text("write_event", root)

    def end_tool_group(self) -> str:
        """Copy the text ending the tool group."""
        return self._text("end_tool_group")

    def end_layer(self) -> str:
        """Copy the text ending the layer group."""
        return self._text("end_layer")

    def end_group(self) -> str:
        """Copy the text ending the plan group."""
        return self._text("end_group")

    def end_print(self) -> str:
        """Copy the text ending the print."""
        return self._text("end_print")

    def reader_plugin_id(self) -> str:
        """Copy the Reader id, empty when the firmware wants the default."""
        return self._text("reader_plugin_id")


__all__ = ["GCodeFirmwarePlugin", "GCodeFirmwareView", "GCodeScriptConfig",
           "GCodeScriptContext", "GCodeScriptProcessorView"]
