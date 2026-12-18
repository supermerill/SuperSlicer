#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Implement a perimeter module called by the host while it walks a tree.

Derive from PerimeterModulePlugin, implement only the hooks needed and
return the instance from register_plugin. A start hook may return a
Session if end is implemented, or None. The host orders the hooks of
each tree; different trees may call the same instance at the same time.
Keep mutable state in the session. The call, tree and node expire when
the hook returns. Edit the tree only on the thread invoking its hook.

The native loader owns the table and calls the private adapters:
  _slic3r_module_start lends the tree and returns the optional session.
  _slic3r_module_node lends the tree, state and target for before or after.
  _slic3r_module_end lends the tree and state so the module can clean up.
The loader releases the session after end even if the hook fails.
"""

import ctypes

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import PERIMETER_GENERATION_MODULE, PerimeterGenerationContext, PerimeterNode
from slic3r_pipeline import Session, _report_failure
from slic3r_run_context import PluginCall
from steps.perimeter import PerimeterGenerationContextView, PerimeterNodeView


@abi_requires_headers("slic3r_perimeter_generation_module.h", "steps/slic3r_step_perimeter.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class PerimeterModulePlugin(PluginBase):
    """Publish only the implemented hooks of a host-managed perimeter module."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Copy the module descriptor with its fixed step."""
        super().__init__(plugin_id, PERIMETER_GENERATION_MODULE, **metadata)

    def start(self, call: PluginCall, tree: PerimeterGenerationContextView) -> Session | None:
        """Return no state by default."""
        return None

    def before(self, call: PluginCall, state: Session | None,
               tree: PerimeterGenerationContextView, node: PerimeterNodeView) -> None:
        """Leave the node unchanged before generation by default."""

    def after(self, call: PluginCall, state: Session | None,
              tree: PerimeterGenerationContextView, node: PerimeterNodeView) -> None:
        """Leave the generated node unchanged by default."""

    def end(self, call: PluginCall, state: Session | None, tree: PerimeterGenerationContextView) -> None:
        """Perform no explicit cleanup by default."""

    def _slic3r_module_hooks(self) -> int:
        """Encode implemented hooks in table order, without running them."""
        hooks = ("start", "before", "after", "end")
        return sum(1 << index for index, name in enumerate(hooks)
                   if getattr(type(self), name) is not getattr(PerimeterModulePlugin, name))

    def _slic3r_module_start(self, api, address: int, tree: int) -> Session | None:
        """Transfer a valid state or return None for a stateless or stopped tree."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            result = self.start(call, _tree_view(api, tree))
            if result is not None:
                if not isinstance(result, Session):
                    raise TypeError("Perimeter module start must return a Session or None")
                if type(self).end is PerimeterModulePlugin.end:
                    raise TypeError("Perimeter module start requires end when returning state")
            return result
        except BaseException as exc:
            _report_failure(call, "perimeter module start", exc)
            return None

    def _slic3r_module_node(self, api, address: int, tree: int, node: int, state: Session | None,
                            after: bool) -> None:
        """Run one node hook and report failures through the module's call."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            hook = self.after if after else self.before
            view = PerimeterNodeView(api, ctypes.cast(node, ctypes.POINTER(PerimeterNode)))
            hook(call, state, _tree_view(api, tree), view)
        except BaseException as exc:
            _report_failure(call, "perimeter module after" if after else "perimeter module before", exc)

    def _slic3r_module_end(self, api, address: int, tree: int, state: Session | None) -> None:
        """Run cleanup even on stop, preserving any previous failure."""
        call = PluginCall(api, address)
        try:
            self.end(call, state, _tree_view(api, tree))
        except BaseException as exc:
            _report_failure(call, "perimeter module end", exc)


def _tree_view(api, address: int) -> PerimeterGenerationContextView:
    """Borrow the host tree for just one hook."""
    return PerimeterGenerationContextView(api, ctypes.cast(address, ctypes.POINTER(PerimeterGenerationContext)))


__all__ = ["PerimeterModulePlugin"]
