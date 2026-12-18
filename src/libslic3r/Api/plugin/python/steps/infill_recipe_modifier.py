#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Edit the parameters of one host-owned infill recipe.

Return an InfillSurfaceRecipeModifierPlugin from register_plugin.
The loader calls _slic3r_recipe_modify, which lends the geometry and
writable recipe to modify. The next modifier sees those parameter edits.
Each recipe is processed in priority order; separate Prints may overlap.
The views and dispatcher context expire when modify returns.
"""

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
from slic3r_api_generated import INFILL_SURFACE_RECIPE_MODIFIER, RunCtxInfillSurfaceRecipeModifier
from slic3r_datatree_views import Object, Print
from slic3r_pipeline import _report_failure
from slic3r_run_context import PluginCall
from steps.infill_pattern import _surface_input


@abi_requires_headers("steps/slic3r_step_infill.h")
class InfillSurfaceRecipe:
    """Borrow one target and its writable parameters."""

    def __init__(self, api, address: int) -> None:
        """Expose geometry through views and parameters through the borrowed record."""
        self._record = RunCtxInfillSurfaceRecipeModifier.from_address(address)
        self.print = Print(api, self._record.print)
        self.object = Object(api, self._record.object)
        self.target = _surface_input(api, self._record)
        self.params = self._record.params.contents

    def resolve_pattern_id(self, plugin_id: str) -> int:
        """Resolve a provider name to a runtime pattern ID or the native invalid value."""
        return self._record.resolve_pattern_id(self._record.generate_infill_ctx, plugin_id.encode("utf-8"))

    def pattern_plugin_id(self, pattern_id: int) -> str | None:
        """Return the copied provider name, or None when unavailable."""
        name = self._record.pattern_plugin_id(self._record.generate_infill_ctx, pattern_id)
        return name.decode("utf-8") if name else None


@abi_requires_headers("slic3r_infill_recipe_modifier.h", "steps/slic3r_step_infill.h",
                      "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class InfillSurfaceRecipeModifierPlugin(PluginBase):
    """Publish a synchronous recipe edit, without a state lifecycle."""

    def __init__(self, plugin_id: str, **metadata) -> None:
        """Copy the provider descriptor with its fixed step."""
        super().__init__(plugin_id, INFILL_SURFACE_RECIPE_MODIFIER, **metadata)

    def modify(self, call: PluginCall, recipe: InfillSurfaceRecipe) -> bool:
        """Edit only recipe parameters and return whether the host may continue."""
        raise NotImplementedError

    def _slic3r_recipe_modify(self, api, address: int, recipe: int) -> bool:
        """Return the provider's success and contain failures within the callback."""
        call = PluginCall(api, address)
        try:
            call.throw_if_cancelled()
            result = self.modify(call, InfillSurfaceRecipe(api, recipe))
            if not isinstance(result, bool):
                raise TypeError("Infill recipe modify must return bool")
            return result and not call.is_cancelled()
        except BaseException as exc:
            _report_failure(call, "infill recipe modify", exc)
            return False


__all__ = ["InfillSurfaceRecipe", "InfillSurfaceRecipeModifierPlugin"]
