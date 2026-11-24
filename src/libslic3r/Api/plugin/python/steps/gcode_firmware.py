#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Borrow script data views without opening or calling a firmware provider.

Prepare a script with the host processor, edit the prepared configuration
without changing option types or sizes, then process text. Another prepare
invalidates all previously prepared views of that processor. Results are copied
before the host can reuse their buffer.
"""

import ctypes
import threading
import weakref

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import (
    EXTRUDER_ID_UNKNOWN, GCODE_SCRIPT_TYPE_INVALID, RAW_GCODE_SCRIPT_STATUS_SUCCESS,
    RawGcodeScriptProcessor, RawGcodeScriptResult, SLIC3R_CONFIG_OPTION_BOOL,
    SLIC3R_CONFIG_OPTION_FLOAT, SLIC3R_CONFIG_OPTION_FLOATS, SLIC3R_CONFIG_OPTION_INT,
    SLIC3R_CONFIG_OPTION_INTS, SLIC3R_CONFIG_OPTION_STRING,
)
from slic3r_datatree_views import Config, MutableConfig


def _address(handle) -> int:
    """Read a borrowed handle without taking ownership."""
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    if hasattr(handle, "address"):
        return int(handle.address)
    try:
        return int(handle)
    except (TypeError, ValueError):
        return int(ctypes.cast(handle, ctypes.c_void_p).value or 0)


@abi_requires_headers("slic3r_gcode_script.h", "slic3r_config.h", "slic3r_config_option.h")
class GCodeScriptConfig:
    """Borrow a prepared configuration with fixed option types and vector sizes."""

    def __init__(self, context: "GCodeScriptContext", handle) -> None:
        self._context = context
        self._config = MutableConfig(context.api, handle)

    def _option(self, key: str, expected_type: int, *, mutable: bool = False):
        """Check the prepared lifetime and type before borrowing an option."""
        self._context._validate()
        option = self._config.get_mutable(key) if mutable else self._config.get(key)
        if option is None:
            raise ValueError(f"unknown G-code script option: {key}")
        if option.type() != int(expected_type):
            raise TypeError(f"wrong type for G-code script option: {key}")
        return option

    def has(self, key: str) -> bool:
        self._context._validate()
        return self._config.has(key)

    def set_int(self, key: str, value: int) -> None:
        self._option(key, SLIC3R_CONFIG_OPTION_INT, mutable=True).set_int(value)

    def set_float(self, key: str, value: float) -> None:
        self._option(key, SLIC3R_CONFIG_OPTION_FLOAT, mutable=True).set_float(value)

    def set_bool(self, key: str, value: bool) -> None:
        self._option(key, SLIC3R_CONFIG_OPTION_BOOL, mutable=True).set_bool(value)

    def set_string(self, key: str, value: str) -> None:
        self._option(key, SLIC3R_CONFIG_OPTION_STRING, mutable=True).set_string(value)

    def set_floats(self, key: str, values) -> None:
        option = self._option(key, SLIC3R_CONFIG_OPTION_FLOATS, mutable=True)
        copied = [float(value) for value in values]
        if option.size() != len(copied):
            raise ValueError(f"wrong vector size for G-code script option: {key}")
        for index, value in enumerate(copied):
            option.set_float(value, index)

    def set_ints(self, key: str, values) -> None:
        option = self._option(key, SLIC3R_CONFIG_OPTION_INTS, mutable=True)
        copied = [int(value) for value in values]
        if option.size() != len(copied):
            raise ValueError(f"wrong vector size for G-code script option: {key}")
        for index, value in enumerate(copied):
            option.set_int(value, index)

    def get_int(self, key: str) -> int:
        return self._option(key, SLIC3R_CONFIG_OPTION_INT).get_int()

    def get_float(self, key: str) -> float:
        return self._option(key, SLIC3R_CONFIG_OPTION_FLOAT).get_float()

    def get_bool(self, key: str) -> bool:
        return self._option(key, SLIC3R_CONFIG_OPTION_BOOL).get_bool()

    def get_string(self, key: str) -> str:
        return self._option(key, SLIC3R_CONFIG_OPTION_STRING).get_string()

    def get_floats(self, key: str) -> list[float]:
        option = self._option(key, SLIC3R_CONFIG_OPTION_FLOATS)
        return [option.get_float(index) for index in range(option.size())]

    def get_ints(self, key: str) -> list[int]:
        option = self._option(key, SLIC3R_CONFIG_OPTION_INTS)
        return [option.get_int(index) for index in range(option.size())]


class _GCodeScriptProcessorState:
    """Share invalidation state between views of the same processor."""

    def __init__(self) -> None:
        self.generation = 0
        self.lock = threading.RLock()


_states = weakref.WeakValueDictionary()
_states_lock = threading.RLock()


def _state(address: int) -> _GCodeScriptProcessorState:
    """Share a lock and generation without owning the native processor."""
    with _states_lock:
        state = _states.get(address)
        if state is None:
            state = _GCodeScriptProcessorState()
            _states[address] = state
        return state


@abi_requires_headers("slic3r_gcode_script.h", "slic3r_config.h")
class GCodeScriptContext:
    """Borrow the configuration prepared for one generation of the processor."""

    def __init__(self, processor: "GCodeScriptProcessorView", config, generation: int):
        self.api = processor.api
        self._processor = processor
        self._config_address = _address(config)
        self._generation = generation

    def _validate(self) -> None:
        """Reject a view invalidated by another prepare."""
        if self._generation != self._processor._state.generation:
            raise RuntimeError("the G-code script context was invalidated by prepare()")

    def config(self) -> GCodeScriptConfig:
        self._validate()
        return GCodeScriptConfig(self, self._config_address)

    def process(self, script: str, current_extruder: int) -> str:
        """Process text and copy the host result before releasing the processor lock."""
        if not isinstance(script, str):
            raise TypeError("script must be a string")
        if not isinstance(current_extruder, int):
            raise TypeError("current extruder must be an integer")
        if current_extruder < EXTRUDER_ID_UNKNOWN or current_extruder > 0x7FFF:
            raise ValueError("current extruder must be UNKNOWN or fit in extruder_index_t")
        with self._processor._state.lock:
            self._validate()
            result = RawGcodeScriptResult()
            result.struct_size = ctypes.sizeof(result)
            processor = self._processor._pointer.contents
            processor.process(processor.context, script.encode("utf-8"), current_extruder, ctypes.byref(result))
            if result.status != RAW_GCODE_SCRIPT_STATUS_SUCCESS:
                message = result.error_message.decode("utf-8", errors="replace") if result.error_message else "the G-code script processor failed"
                raise RuntimeError(message)
            # Read the pointer rather than the c_char_p value, which stops at NUL.
            address = ctypes.c_void_p.from_address(ctypes.addressof(result) + type(result).text.offset).value
            if not address and result.text_size:
                raise RuntimeError("the G-code script processor returned invalid text")
            raw = ctypes.string_at(address, result.text_size) if address else b""
        return raw.decode("utf-8")


@abi_requires_headers("slic3r_gcode_script.h", "slic3r_config.h")
class GCodeScriptProcessorView:
    """Borrow a host script processor without taking control of its lifetime."""

    def __init__(self, api, processor=None) -> None:
        self.api = api
        self._pointer = ctypes.cast(processor, ctypes.POINTER(RawGcodeScriptProcessor)) if _address(processor) else ctypes.POINTER(RawGcodeScriptProcessor)()
        if self._pointer:
            value = self._pointer.contents
            if (value.struct_size < ctypes.sizeof(RawGcodeScriptProcessor)
                    or not value.context or not value.prepare or not value.process):
                raise ValueError("the G-code script processor is incomplete")
        self._state = _state(_address(self._pointer))

    def valid(self) -> bool:
        return bool(self._pointer)

    def prepare(self, script_type: int, producer_config: Config | None = None) -> GCodeScriptContext:
        """Prepare one script and invalidate every context produced earlier."""
        if not self.valid():
            raise RuntimeError("no G-code script processor is available")
        if int(script_type) == int(GCODE_SCRIPT_TYPE_INVALID):
            raise ValueError("a G-code script needs a valid type")
        if producer_config is not None:
            if not isinstance(producer_config, Config) or producer_config.api is not self.api:
                raise ValueError("producer_config must use this API instance")
        with self._state.lock:
            self._state.generation += 1
            generation = self._state.generation
            value = self._pointer.contents
            config = value.prepare(value.context, int(script_type),
                                   None if producer_config is None else producer_config.c_handle())
        if not _address(config):
            raise RuntimeError("the host could not prepare the G-code script context")
        return GCodeScriptContext(self, config, generation)


__all__ = ["GCodeScriptConfig", "GCodeScriptContext", "GCodeScriptProcessorView"]
