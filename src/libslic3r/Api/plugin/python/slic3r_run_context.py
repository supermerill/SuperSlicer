#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Borrow host context and allocation storage inside a plugin callback.

Pipeline hooks use PluginCall to observe a stop, report progress or borrow
execution storage. Execution also carries the particular step payload. For
ordered work with temporary allocations, call ``call.serial_for(0, count,
task)``. The host lends each task a scratch storage address and frees it
before the next task starts.

    PluginCall.serial_for
      plugin_call_parallel_for (one index, synchronous through CDLL)
        task (borrowed call and scratch)
      rethrow a copied task failure, or stop after the host joins

The call borrows its context and storage for the duration of the callback.
"""

from __future__ import annotations

import ctypes
from operator import index as index_value
import threading
from typing import Callable, Generic, TypeVar

from slic3r_api_generated import PLUGIN_CALL_TASK
from slic3r_abi import abi_requires_headers


def _address(handle) -> int:
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    return int(handle)


def _as_bytes(text: str) -> bytes:
    return text.encode("utf-8")


def _optional_bytes(text: str | None) -> bytes | None:
    return None if text is None else text.encode("utf-8")


class PluginCancelled(Exception):
    """
    Cooperative cancellation signal consumed by the Python plugin bridge.

    Plugins may raise it through ``throw_if_cancelled()`` to unwind nested
    Python code without reporting a plugin failure. It owns no native state.
    """

    __slic3r_plugin_cancelled__ = True


@abi_requires_headers("slic3r_plugin_call_context.h")
class PluginCall:
    """Borrow the opaque context for the current callback only."""

    def __init__(self, api, address: int) -> None:
        """Borrow the host API and the context at a nonzero address."""
        self._api = api
        self._handle = ctypes.c_void_p(address)

    def c_handle(self) -> ctypes.c_void_p:
        """Borrow the call handle for synchronous typed host operations."""
        return self._handle

    @abi_requires_headers("steps/slic3r_step_support_demand.h")
    def support_demand_get_island_mutable(self, island):
        """Borrow the island's editable demand or return None when the host refuses."""
        from slic3r_geometry_views import MutableExPolygonCollection

        handle = self._api.host.support_demand_get_island_mutable_v2(
            self._handle, ctypes.c_void_p(_address(island))
        )
        return None if not handle else MutableExPolygonCollection(self._api, handle)

    def is_cancelled(self) -> bool:
        """Return whether the Print or this execution has stopped."""
        return bool(self._api.host.plugin_call_is_cancelled(self._handle))

    def throw_if_cancelled(self) -> None:
        """Unwind Python work only when the host observes a stop."""
        if self.is_cancelled():
            raise PluginCancelled()

    def report_warning(self, message: str) -> None:
        """Copy a diagnostic to the host, escaping isolated surrogates."""
        self._api.host.plugin_call_report_warning(self._handle, message.encode("utf-8", "backslashreplace"))

    def report_error(self, message: str) -> None:
        """Stop this execution and copy its diagnostic, escaping isolated surrogates."""
        self._api.host.plugin_call_report_error(self._handle, message.encode("utf-8", "backslashreplace"))

    def report_progress(self, fraction: float, message: str | None = None) -> None:
        """Publish progress using the host's monotone fraction."""
        self._api.host.plugin_call_report_progress(self._handle, fraction, _optional_bytes(message))

    def execution_storage(self) -> int:
        """Borrow the storage address; the host releases remaining allocations after finalize."""
        return _address(self._api.host.plugin_call_execution_storage(self._handle))

    def serial_for(self, begin: int, end: int, task: Callable[[PluginCall, int, int], None]) -> None:
        """Call task with one host scratch per index; reject reversed or out-of-range bounds."""
        begin, end = index_value(begin), index_value(end)
        if not 0 <= begin <= end <= 0xFFFFFFFF:
            raise ValueError("Serial loop requires an ordered uint32 half-open range")
        failure = None

        def invoke(address, index, scratch, _user_data):
            """Copy failures before returning; traceback frames must not retain scratch allocations."""
            nonlocal failure
            try:
                call = PluginCall(self._api, address)
                call.throw_if_cancelled()
                task(call, index, scratch)
            except BaseException as exc:
                failure = _exception_snapshot(exc)
                _clear_exception_references(exc)

        callback = PLUGIN_CALL_TASK(invoke)
        for index in range(begin, end):
            self.throw_if_cancelled()
            # CDLL releases the GIL while the host lends scratch and joins the callback.
            status = self._api.host.plugin_call_parallel_for(self._handle, index, index + 1, callback, None)
            if failure is not None:
                self.throw_if_cancelled()
                _raise_exception_snapshot(failure)
            if status < 0:
                self.throw_if_cancelled()
                raise RuntimeError(f"Host serial loop failed ({status})")
        self.throw_if_cancelled()


PayloadT = TypeVar("PayloadT")


class Execution(Generic[PayloadT]):
    """Pair the borrowed context and the step-specific payload for a single callback."""

    def __init__(self, call: PluginCall, payload: PayloadT) -> None:
        """Store the views without taking ownership of any host data."""
        self._call = call
        self._payload = payload

    @property
    def call(self) -> PluginCall:
        """Return the context view borrowed for this callback."""
        return self._call

    @property
    def payload(self) -> PayloadT:
        """Return the step's payload view borrowed for this callback."""
        return self._payload


def _clear_exception_references(error: BaseException) -> None:
    """Release traceback frames, including chained exceptions, before scratch cleanup."""
    pending = [error]
    visited = set()
    while pending:
        current = pending.pop()
        identity = id(current)
        if identity in visited:
            continue
        visited.add(identity)
        # Read the built-in fields without invoking a user exception's hooks.
        cause = BaseException.__cause__.__get__(current)
        context = BaseException.__context__.__get__(current)
        if cause is not None:
            pending.append(cause)
        if context is not None:
            pending.append(context)

        traceback = BaseException.__traceback__.__get__(current)
        while traceback is not None:
            try:
                traceback.tb_frame.clear()
            except RuntimeError:
                # The callback frame is still executing. Its exception target
                # is cleared automatically when this except block ends.
                pass
            traceback = traceback.tb_next
        BaseException.__traceback__.__set__(current, None)
        BaseException.__cause__.__set__(current, None)
        BaseException.__context__.__set__(current, None)


def _exception_snapshot(error: BaseException) -> tuple[type[BaseException], str, bool]:
    """Copy only inert diagnostic data, never traceback locals or exception arguments."""
    try:
        message = str(error)
    except BaseException:
        message = "exception message could not be formatted"
    return type(error), message, isinstance(error, PluginCancelled)


def _raise_exception_snapshot(snapshot: tuple[type[BaseException], str, bool]) -> None:
    """Rebuild a safe exception after the host has destroyed worker scratch storage."""
    exception_type, message, cancelled = snapshot
    if cancelled:
        raise PluginCancelled(message)
    try:
        rebuilt = exception_type(message)
    except BaseException:
        rebuilt = RuntimeError(f"{exception_type.__name__}: {message}")
    raise rebuilt


__all__ = ["PluginCancelled"]
