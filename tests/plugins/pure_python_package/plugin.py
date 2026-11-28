"""Supply installed test providers for the native Python loader tests.

register_plugin returns providers for metadata, cleanup, pipeline sessions
and perimeter hook dispatch. The perimeter providers report tree events
to a bounded rendezvous exported by the test executable.
"""

import ctypes
import weakref

from slic3r_datatree_views import LayerSupportProperty
from slic3r_api import (
    PluginBase,
    PLUGIN_ERROR_GENERAL,
    PLUGIN_ERROR_OK,
    STEP_GCODE,
    STEP_POST_SLICING,
    STEP_ORDERING,
    run_context,
    store_error_message,
)
from slic3r_pipeline import Execution, PipelineStatus, PluginCancelled, PluginPipeline, Session, SKIP
from steps.perimeter_module import PerimeterModulePlugin
from steps.post_slicing import PostSlicingBatch


class ExternalPackageRootPlugin(PluginPipeline):
    """Provide a typed no-op from this installed package."""

    def __init__(self):
        """Register the stable identity used to confirm package discovery."""
        super().__init__(
            "python.external.package_root",
            STEP_POST_SLICING,
            name="External Python package root test",
            description="No-op plugin loaded from its own installed package.",
            priority=100001,
        )

    def pipeline_setup(self, execution):
        """Leave the sliced objects unchanged and open no session."""
        return SKIP


class ClearResultPlugin(PluginBase):
    def __init__(self, case):
        super().__init__(
            "python.test.clear." + case,
            STEP_GCODE,
            exclusive_group="",
        )
        self.case = case

    def setup(self, run_ctx_address, run_count):
        context = run_context(run_ctx_address)
        self.expected_handles = (context.print, context.plugin_storage)
        self.clear_calls = 0

    def clear(self, print_address, plugin_storage_address):
        if (print_address, plugin_storage_address) != self.expected_handles:
            raise RuntimeError("clear received different Print/storage handles from setup")
        self.clear_calls += 1
        if self.clear_calls > 1:
            return PLUGIN_ERROR_OK
        if self.case == "success":
            return PLUGIN_ERROR_OK
        if self.case == "none":
            return None
        if self.case == "error":
            # The returned id carries the failure text back to the host.
            return store_error_message("Python clear error: \u00e9chec")
        if self.case == "general":
            return PLUGIN_ERROR_GENERAL
        if self.case == "unknown_id":
            return 4242
        if self.case == "long_utf8":
            return store_error_message("\u00e9" * 300)
        if self.case == "exception":
            raise RuntimeError("Python clear exception: \u00e9chec")
        if self.case == "unprintable_exception":
            class UnprintableError(Exception):
                def __str__(self):
                    raise ValueError("cannot format exception")
            raise UnprintableError()
        if self.case == "bool":
            return True
        if self.case == "float":
            return 0.0
        if self.case == "str":
            return "0"
        if self.case == "bytes":
            return b""
        if self.case == "list":
            return [PLUGIN_ERROR_OK]
        if self.case == "tuple":
            return (PLUGIN_ERROR_OK,)
        if self.case == "negative":
            return -1
        if self.case == "overflow":
            return 2**31
        raise AssertionError("unknown clear fixture case: " + self.case)


class NoncallableClearPlugin(ClearResultPlugin):
    def __init__(self):
        super().__init__("noncallable")
        self.clear_accesses = None

    def setup(self, run_ctx_address, run_count):
        super().setup(run_ctx_address, run_count)
        self.clear_accesses = 0

    @property
    def clear(self):
        # Registration sees a callable; only the first access after setup fails.
        if self.clear_accesses is not None:
            self.clear_accesses += 1
            if self.clear_accesses == 1:
                return 42
        return self.clear_restored

    def clear_restored(self, print_address, plugin_storage_address):
        if (print_address, plugin_storage_address) != self.expected_handles:
            raise RuntimeError("clear received different Print/storage handles from setup")
        return PLUGIN_ERROR_OK


class FreezeCapabilityPlugin(PluginPipeline):
    """Try an object property edit during the ordering setup phase."""

    def __init__(self, api):
        """Borrow the ordering Print through the loader's API."""
        super().__init__("python.test.freeze.capability", STEP_ORDERING, exclusive_group="")
        self.api = api

    def pipeline_setup(self, execution):
        """Set a property when writable; when the native freeze refuses, add no second error."""
        properties = self.api.print(execution.payload.print).object(0).mutable_properties()
        try:
            properties.get_or_add(LayerSupportProperty).interface_id = 71
        except RuntimeError:
            if properties.valid():
                raise
        return Session()

    def pipeline_run(self, execution, session):
        """Emit a diagnostic so the caller can observe entry into run."""
        execution.call.report_warning("python freeze witness entered run")


class RegistrationLifetimeProbe(PluginPipeline):
    """Expose initialization and execution counts while remaining disabled at registration."""

    def __init__(self):
        """Create a counter without enabling the object or registering settings."""
        super().__init__("python.test.registration_lifetime", STEP_POST_SLICING, exclusive_group="")
        self.initializations = 0

    def initialize(self, storage_address):
        """Count initialization without retaining or changing application storage."""
        self.initializations += 1

    def pipeline_setup(self, execution):
        """Open an empty session without retaining the call or payload."""
        return Session()

    def pipeline_run(self, execution, session):
        """Report how often the retained Python object has initialized."""
        execution.call.report_warning(f"registration initializations: {self.initializations}")


class InitializationFailureProbe(PluginPipeline):
    """Provide a disabled plugin whose initializer raises an error with a known explanation."""

    def __init__(self):
        """Create a plugin without a selection group or default activation."""
        super().__init__("python.test.initialize.failure", STEP_POST_SLICING, exclusive_group="")

    def initialize(self, storage_address):
        """Raise the known initialization error without retaining or changing borrowed storage."""
        raise RuntimeError("Python initializer deliberate failure")


class MetadataProbe(PluginPipeline):
    """Expose plugin-description cases without a selection group or enabled execution."""

    def __init__(self, case):
        """Copy plugin descriptions and supply obsolete attributes only in the cases named for them."""
        plugin_id = "python.test.metadata." + case
        if case == "keyword":
            super().__init__(plugin_id, STEP_POST_SLICING, exclusive_group="",
                             exclusive_group_label="", exclusive_group_tooltip="Old tooltip")
        elif case == "positional_label":
            super().__init__(plugin_id, STEP_POST_SLICING, "Metadata", "", 0, None, None, None, "", "Old label")
        elif case == "positional":
            super().__init__(plugin_id, STEP_POST_SLICING, "Metadata", "", 0, None, None, None, "", "Old label", "Old tooltip")
        else:
            super().__init__(plugin_id, STEP_POST_SLICING, exclusive_group="")
        if case == "absent":
            del self.exclusive_group_priority
        elif case == "minimum":
            self.exclusive_group_priority = -(2**31)
        elif case == "maximum":
            self.exclusive_group_priority = 2**31 - 1
        elif case == "label":
            self.exclusive_group_label = "Old label"
        elif case == "tooltip":
            self.exclusive_group_tooltip = ""


class PipelineProbe(PluginPipeline[PostSlicingBatch, Session]):
    """Report the lifecycle and scratch order to the native runner test."""

    def __init__(self, case, api):
        """Keep the immutable requested outcome on the registered provider."""
        super().__init__("python.test.pipeline." + case, STEP_POST_SLICING, exclusive_group="")
        self.case = case
        self.api = api
        self.released = None

    def pipeline_setup(self, execution: Execution[PostSlicingBatch]) -> Session:
        """Record setup, then skip or publish a fresh session, optionally with a setup error."""
        call = execution.call
        call.report_warning("setup")
        if self.released is not None:
            assert self.released() is None, "the loader still owns the previous session"
            call.report_warning("previous session released")
        if self.case == "skip":
            return SKIP
        if self.case == "none":
            return None
        session = Session()
        session.indices = []
        if self.case in ("success", "cancel_after_setup", "error_then_finalize"):
            self.released = weakref.ref(session)
        if self.case == "setup_error":
            call.report_error("setup error after creating state")
        return session

    def pipeline_run(self, execution: Execution[PostSlicingBatch], session: Session) -> None:
        """Visit three tasks in order or raise the requested provider failure."""
        call = execution.call
        call.report_warning("run")
        if self.case == "false_cancel":
            raise PluginCancelled("not cancelled")
        if self.case in ("error", "error_then_finalize"):
            raise RuntimeError("run error")

        def visit(worker, index, scratch):
            """Check independently borrowed scratch and record its index."""
            worker.throw_if_cancelled()
            assert scratch and scratch != worker.execution_storage()
            if self.case == "overlap" and index == 1:
                # The test executable exports this bounded rendezvous. CDLL
                # releases the GIL, allowing the second Print to enter Python.
                rendezvous = self.api.host.python_pipeline_probe_rendezvous
                rendezvous.argtypes = []
                rendezvous.restype = ctypes.c_int32
                assert rendezvous() == 1, "second Print did not enter Python"
            session.indices.append(index)

        call.serial_for(1, 4, visit)

    def pipeline_finalize(
        self, execution: Execution[PostSlicingBatch], session: Session, status: PipelineStatus,
    ) -> None:
        """Record the host outcome and the indices left by joined tasks."""
        indices = ",".join(str(i) for i in session.indices)
        execution.call.report_warning(f"finalize:{status.name}:{indices}")
        if self.case in ("finalize_error", "error_then_finalize"):
            raise RuntimeError("finalize error")


class PerimeterModuleProbe(PerimeterModulePlugin):
    """Track a state per tree through concurrent node calls and cleanup."""

    def __init__(self, case, api):
        """Choose a scenario and bind the test executable's probe export."""
        super().__init__("python.test.module." + case)
        self.case = case
        self.event = api.host.python_module_probe_event
        self.event.argtypes = [ctypes.c_int32, ctypes.c_size_t, ctypes.c_void_p]
        self.event.restype = ctypes.c_int32

    def start(self, call, tree):
        """Return a session, a warning, or a failure before any state is transferred."""
        if self.case == "no_transfer":
            raise ValueError("module start failure")
        if self.case == "start_none":
            call.report_warning("module start returned None")
            return None
        state = Session()
        state.token = id(state)
        weakref.finalize(state, self.event, 4, state.token, None)
        assert self.event(0, state.token, tree.perimeter_generation_print().c_handle()) == 1
        if self.case == "after_transfer":
            call.report_error("module stop after transfer")
        return state

    def after(self, call, state, tree, node):
        """Hold the first depth in flight until another tree also enters Python."""
        if node.perimeter_idx() != 0:
            return
        if self.case == "start_none":
            assert state is None
            call.report_warning("module node received None")
            return
        token = state.token
        target = tree.perimeter_generation_print().c_handle()
        try:
            arrival = self.event(1, token, target)
            assert arrival != 0, "second module body did not arrive"
            if self.case == "error":
                raise RuntimeError("module node failure")
            call.throw_if_cancelled()
        finally:
            assert self.event(2, token, None) == 1

    def end(self, call, state, tree):
        """Record cleanup without using the tree once the hook returns."""
        if self.case == "start_none":
            assert state is None
            call.report_warning("module end received None")
            return
        assert self.event(3, state.token, tree.perimeter_generation_print().c_handle()) == 1


class StatelessModuleProbe(PerimeterModulePlugin):
    """Check that the host enters and ends a module with no start hook."""

    def __init__(self):
        """Register a stateless module without allocating a session."""
        super().__init__("python.test.module.stateless")

    def after(self, call, state, tree, node):
        """Verify the loader turns a null state into None."""
        assert state is None
        call.report_warning("stateless node")

    def end(self, call, state, tree):
        """Verify an entered stateless module is ended with None."""
        assert state is None
        call.report_warning("stateless end")


def register_plugin(api):
    """Return disabled plugins for execution and description checks through the normal loader."""
    from infill_generator_probe import InfillGeneratorProbe
    from infill_probe import make_providers
    from layer_edit_probe import LayerEditProbe
    from ported_steps_probe import make_view_providers
    from raw_steps_probe import make_raw_providers
    from seam_probe import OrderingSeamProbe, SeamProbe
    from bridge_probe import BridgeClientProbe, BridgeProbe
    from gcode_service_probe import FirmwareLoanProbe, FirmwareProbe, ReaderProbe
    from thumbnail_probe import ImageThumbnailProbe, TextThumbnailProbe, ThumbnailClientProbe
    from wipe_probe import WipeProbe
    from last_steps_probe import WipeManagerProbe, WriterProbe

    # The runtime only activates named production fixtures; these probes stay inactive.
    cases = (
        "success", "none", "error", "general", "unknown_id", "long_utf8",
        "exception", "unprintable_exception", "bool", "float", "str",
        "bytes", "list", "tuple", "negative", "overflow",
    )
    return [ExternalPackageRootPlugin(), *(ClearResultPlugin(case) for case in cases),
            NoncallableClearPlugin(), FreezeCapabilityPlugin(api), RegistrationLifetimeProbe(), InitializationFailureProbe(),
            *(PipelineProbe(case, api) for case in ("success", "skip", "none", "setup_error",
                                                    "false_cancel", "error", "finalize_error", "overlap",
                                                    "cancel_after_setup", "error_then_finalize")),
            *(MetadataProbe(case) for case in ("absent", "minimum", "maximum", "label", "tooltip", "positional", "positional_label", "keyword")),
            *(PerimeterModuleProbe(case, api) for case in
              ("success", "error", "cancel", "no_transfer", "after_transfer", "start_none")),
            StatelessModuleProbe(), *make_providers(api), InfillGeneratorProbe(), InfillGeneratorProbe(True),
            LayerEditProbe(False), LayerEditProbe(True),
            *make_view_providers(), *make_raw_providers(api), SeamProbe(api), OrderingSeamProbe(),
            BridgeProbe(api), BridgeClientProbe(api), FirmwareProbe(api), ReaderProbe(), FirmwareLoanProbe(),
            ImageThumbnailProbe(api), TextThumbnailProbe(api), ThumbnailClientProbe(api), WipeProbe(),
            WriterProbe(), WipeManagerProbe(), WipeManagerProbe(refuse=True)]
