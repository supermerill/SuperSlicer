#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""This module lets Python code find plugins, describe selection settings and execute jobs.

The host is the slicer application. Orchestrator manages its plugins, objects
that perform slicing jobs. Construct OrchestratorView with the API object, then
find_plugin() obtains an enabled PluginView. Both references borrow application
objects and must not outlive the manager.

An exclusive group contains alternative plugins for one processing stage. Its
selector is a setting naming a member. register_exclusive_group() copies a
description while the member's package directory is current during loading.
register_selector_auto_choice() copies a setting key/value condition and
preferred member. The application retains these strings after the call.

Use the typed service methods, such as read_gcode() or
encode_gcode_thumbnail(), with the view that selected the provider. They
borrow inputs through return and copy results that need to outlive the call.
"""

from __future__ import annotations

import ctypes
from collections.abc import Callable, Iterable
from typing import TYPE_CHECKING

from slic3r_abi import abi_requires_headers
from slic3r_api_generated import (
    ConstStrings,
    ORCHESTRATOR_RUNTIME_ID_INVALID,
    RAW_CO_NONE,
    RawExclusiveGroupDef,
    RAW_CONTAINER_TYPE_PROJECT,
    RAW_OPTION_CATEGORY_SLICING,
    RAW_PRESET_TYPE_FFF_PRINT,
    STEP_NONE,
)
from slic3r_config_def_views import (
    ConfigOptionDefinition,
    ConfigOptionKey,
    option_definition,
    option_keys,
)

if TYPE_CHECKING:
    from slic3r_datatree_views import Print
    from slic3r_geometry_views import ExPolygon, ExPolygonCollection
    from slic3r_run_context import PluginCall
    from steps.bridge_detector import BridgeDetector
    from steps.gcode_reader import GCodeReaderEvent, GCodeReaderState
    from steps.gcode_thumbnail import GCodeThumbnailEncodedImage, GCodeThumbnailRendererView, GCodeThumbnailRequest


def _address(handle) -> int:
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    if hasattr(handle, "c_handle"):
        return _address(handle.c_handle())
    if hasattr(handle, "address"):
        return int(handle.address)
    return int(handle)


@abi_requires_headers("slic3r_orchestrator.h")
class PluginView:
    """Borrowed identity of one plugin registered in an orchestrator."""

    def __init__(self, api, orchestrator_handle, plugin_handle=0) -> None:
        self.api = api
        self.orchestrator_address = _address(orchestrator_handle)
        self.address = _address(plugin_handle)

    def valid(self) -> bool:
        return self.address != 0

    def c_handle(self) -> ctypes.c_void_p:
        return ctypes.c_void_p(self.address)

    def id(self) -> str:
        """Copy the stable plugin id, or return an empty string when invalid."""
        if not self.valid():
            return ""
        value = self.api.host.orchestrator_plugin_id(self.c_handle())
        return "" if not value else value.decode("utf-8", errors="replace")

    def step(self) -> int:
        """Return the registered step, or STEP_NONE for an invalid view."""
        if not self.valid():
            return int(STEP_NONE)
        return int(self.api.host.orchestrator_plugin_step(self.c_handle()))

    def __bool__(self) -> bool:
        return self.valid()


@abi_requires_headers("slic3r_orchestrator.h")
class OrchestratorView:
    """Borrowed orchestrator used to discover and execute plugin services."""

    def __init__(self, api, handle=None) -> None:
        self.api = api
        selected = api.orchestrator if handle is None else handle
        self.address = _address(selected)
        if not self.address:
            raise ValueError("orchestrator handle must not be null")

    def c_handle(self) -> ctypes.c_void_p:
        return ctypes.c_void_p(self.address)

    @abi_requires_headers("slic3r_orchestrator.h", "slic3r_bridge_detector.h")
    def create_bridge_detector(
        self, *, expolygon: ExPolygon | None = None, expolygons: ExPolygonCollection | None = None,
        lower_slices: ExPolygonCollection | None = None, spacing: int, precision: int,
        layer_id: int, parent: PluginCall | None = None,
    ) -> BridgeDetector:
        """Open a detector using this host's geometry and optional parent call."""
        from slic3r_api_generated import BridgeDetectorCreateInput
        from slic3r_geometry_views import ExPolygon, ExPolygonCollection
        from slic3r_run_context import PluginCall
        from steps.bridge_detector import BridgeDetector

        for value, kind in ((expolygon, ExPolygon), (expolygons, ExPolygonCollection),
                            (lower_slices, ExPolygonCollection)):
            if value is not None and (not isinstance(value, kind) or value.api is not self.api or not value):
                raise ValueError("bridge inputs must be live geometry from the same API")
        if expolygon is None and expolygons is None:
            raise ValueError("bridge detection needs a subject polygon or collection")
        if parent is not None:
            if not isinstance(parent, PluginCall) or parent._api is not self.api:
                raise ValueError("bridge parent must be a PluginCall from the same API")
            parent.throw_if_cancelled()
        raw = BridgeDetectorCreateInput(_address(expolygon), _address(expolygons), _address(lower_slices),
                                        spacing, precision, layer_id)
        handle = self.api.host.orchestrator_create_bridge_detector(
            self.c_handle(), None if parent is None else parent._handle, ctypes.byref(raw))
        result = BridgeDetector(self.api, handle, parent)
        if not result:
            if parent is not None:
                parent.throw_if_cancelled()
            raise RuntimeError("the host did not create a bridge detector")
        return result

    @abi_requires_headers("slic3r_orchestrator.h", "slic3r_gcode_reader.h", "steps/slic3r_step_gcode_reader.h")
    def read_gcode(
        self, provider: str | PluginView, chunks: Iterable[bytes], initial: GCodeReaderState,
        emit: Callable[[GCodeReaderEvent], None], *, print: Print | None = None,
        parent: PluginCall | None = None,
    ) -> GCodeReaderState:
        """Read through an explicit active provider; copy events and the final state."""
        from steps.gcode_reader import _read_gcode

        return _read_gcode(self, provider, chunks, initial, emit, print, parent)

    @abi_requires_headers("slic3r_orchestrator.h", "slic3r_gcode_thumbnail.h")
    def gcode_thumbnail_supports_images(self, provider: str | PluginView) -> bool:
        """Read the active provider's image capability without opening a session."""
        from steps.gcode_thumbnail import _thumbnail_supports_images

        return _thumbnail_supports_images(self, provider)

    @abi_requires_headers("slic3r_orchestrator.h", "slic3r_gcode_thumbnail.h")
    def encode_gcode_thumbnail(
        self, provider: str | PluginView, request: GCodeThumbnailRequest, *, raw_image: bool = False,
        print: Print | None = None, renderer: GCodeThumbnailRendererView | None = None,
        parent: PluginCall | None = None,
    ) -> bytes | GCodeThumbnailEncodedImage | None:
        """Encode and copy one thumbnail, or return None when the provider skips it."""
        from steps.gcode_thumbnail import _encode_thumbnail

        return _encode_thumbnail(self, provider, request, raw_image, print, renderer, parent)

    def register_activation_group(self, group_id: str, members: Iterable[str]) -> None:
        """Accumulate one solidarity declaration; strings are copied by the host."""
        names = [member.encode("utf-8") for member in members]
        array = (ctypes.c_char_p * len(names))(*names)
        values = ConstStrings(
            ctypes.cast(array, ctypes.POINTER(ctypes.c_void_p)), len(names)
        )
        if not self.api.host.orchestrator_register_activation_group(
            self.c_handle(), group_id.encode("utf-8"), values
        ):
            raise ValueError(
                f"cannot register activation group {group_id!r}: expected a "
                "nonempty id and at least two distinct nonempty members"
            )

    def register_step(self, namespaced_name: str, invalidates_step: int) -> int:
        """Register a metadata-only step and return its orchestrator-local id."""
        step = int(
            self.api.host.orchestrator_register_step(
                self.c_handle(), namespaced_name.encode("utf-8"), int(invalidates_step)
            )
        )
        if step == STEP_NONE:
            raise RuntimeError(
                f"dynamic step {namespaced_name!r} could not be registered"
            )
        return step

    @abi_requires_headers("slic3r_config_def.h")
    def register_exclusive_group(self, step, *, exclusive_group, declaring_plugin_id, label="", tooltip="",
                                 container_type=RAW_CONTAINER_TYPE_PROJECT, category=RAW_OPTION_CATEGORY_SLICING,
                                 option_preset_type=RAW_PRESET_TYPE_FFF_PRINT, ui_target_file="print.ui",
                                 ui_page="", ui_group="", option_key="", invalidates_step=None,
                                 strict_selection=False, read_with_one_provider=False, show_with_one_provider=False,
                                 provider_settings_rules=True, auto_value=False, value_when_absent=None, mode=None):
        """Copy a group description with optional visibility flags; return False for a duplicate and raise ValueError on rejection."""
        definition = RawExclusiveGroupDef()
        definition.struct_size = ctypes.sizeof(RawExclusiveGroupDef)
        encoded = {key: value.encode("utf-8") for key, value in (
            ("exclusive_group", exclusive_group), ("declaring_plugin_id", declaring_plugin_id),
            ("label", label), ("tooltip", tooltip), ("ui_target_file", ui_target_file or "print.ui"),
            ("ui_page", ui_page), ("ui_group", ui_group), ("option_key", option_key))}
        for key, value in encoded.items():
            setattr(definition, key, value)
        definition.container_type = int(container_type)
        definition.category = int(category)
        definition.option_preset_type = int(option_preset_type)
        definition.has_invalidates_step = int(invalidates_step is not None)
        definition.invalidates_step = STEP_NONE if invalidates_step is None else int(invalidates_step)
        definition.strict_selection = int(bool(strict_selection))
        definition.read_with_one_provider = int(bool(read_with_one_provider))
        definition.show_with_one_provider = int(bool(show_with_one_provider))
        definition.provider_settings_rules = int(bool(provider_settings_rules))
        definition.auto_value = int(bool(auto_value))
        absent = None if value_when_absent is None else value_when_absent.encode("utf-8")
        definition.has_value_when_absent = int(absent is not None)
        definition.value_when_absent = absent
        definition.has_mode = int(mode is not None)
        definition.mode = 0 if mode is None else int(mode)
        result = int(self.api.host.orchestrator_register_exclusive_group(self.c_handle(), int(step), ctypes.byref(definition)))
        if result < 0:
            raise ValueError("Cannot register step selector traits")
        return result == 1

    @abi_requires_headers("slic3r_config_def.h")
    def register_selector_auto_choice(self, step, exclusive_group, condition_key, condition_value, provider_id):
        """Copy a setting condition and preferred member; return False for a duplicate and raise ValueError on rejection."""
        encoded = [value.encode("utf-8") for value in (exclusive_group, condition_key, condition_value, provider_id)]
        result = int(self.api.host.orchestrator_register_selector_auto_choice(self.c_handle(), int(step), *encoded))
        if result < 0:
            raise ValueError("Cannot register selector automatic choice")
        return result == 1

    def step_name(self, step: int) -> str:
        """Copy a dynamic step name; built-in and unknown steps return empty."""
        value = self.api.host.orchestrator_step_name(self.c_handle(), int(step))
        return "" if not value else value.decode("utf-8", errors="replace")

    def register_runtime_id(self, id_type: str, namespaced_name: str) -> int:
        """Intern a stable name and return its orchestrator-local numeric id.

        Persist ``id_type`` and ``namespaced_name``, never the returned number.
        Separate types own independent numeric namespaces.
        """
        value = int(
            self.api.host.orchestrator_register_runtime_id(
                self.c_handle(), id_type.encode("utf-8"), namespaced_name.encode("utf-8")
            )
        )
        if value == int(ORCHESTRATOR_RUNTIME_ID_INVALID):
            raise ValueError(
                "runtime id registration failed: type and name must be nonempty "
                "and the registry must have free dynamic ids"
            )
        return value

    def runtime_id_name(self, id_type: str, runtime_id: int) -> str:
        """Copy the registered name, or return an empty string when unknown."""
        value = self.api.host.orchestrator_runtime_id_name(
            self.c_handle(), id_type.encode("utf-8"), int(runtime_id)
        )
        return "" if not value else value.decode("utf-8", errors="replace")

    @abi_requires_headers("slic3r_config_def.h")
    def option_keys(self, type_filter: int = RAW_CO_NONE) -> tuple[ConfigOptionKey, ...]:
        """Copy global option keys in stable order, optionally filtered by type."""
        return option_keys(self.api, type_filter)

    @abi_requires_headers("slic3r_config_def.h")
    def option_definition(self, key: str) -> ConfigOptionDefinition | None:
        """Copy a complete normalized definition, or return None when absent."""
        return option_definition(self.api, key)

    def find_plugin(self, plugin_id: str) -> PluginView:
        """Find an active plugin by exact id.

        An empty or unknown id, or a plugin outside the activation set
        established by the host, produces a false ``PluginView``.
        """
        if "\0" in plugin_id:
            raise ValueError("plugin id must not contain NUL")
        handle = self.api.host.orchestrator_find_plugin(
            self.c_handle(), plugin_id.encode("utf-8")
        )
        return PluginView(self.api, self.address, handle)

    def select_plugin(self, config, step: int, exclusive_group: str) -> PluginView:
        """Select the active provider configured for one exclusive group.

        ``config`` may be None. In that case, or when no selector exists, the
        host falls back to the active provider with normal priority ordering.
        """
        if config is not None and getattr(config, "api", self.api) is not self.api:
            raise ValueError("config must use this API instance")
        handle = self.api.host.orchestrator_select_plugin(
            self.c_handle(),
            ctypes.c_void_p(_address(config)),
            int(step),
            exclusive_group.encode("utf-8"),
        )
        return PluginView(self.api, self.address, handle)

__all__ = ["OrchestratorView", "PluginView"]
