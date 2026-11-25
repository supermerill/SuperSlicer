"""Provide the Python base for steps that run setup, run and finalize.

Return a PluginPipeline from register_plugin(api). Setup returns a Session
(possibly empty), or SKIP to skip both run and finalize. Keep business state
in Session, not on the provider; the same provider can serve several Prints.
Each hook borrows its Execution and its step payload until that hook returns.
Use Execution.call for cancellation, diagnostics, storage and ordered work.
Name the step's batch type in the PluginPipeline generic parameters so the
packager collects its header requirement, or declare that header with
abi_requires_headers on your provider class.
The native host enforces the required payload version at activation.

The native loader owns the published C table and the session reference held
between hooks. The private methods here translate Python hook outcomes for
that table and keep Python exceptions on this side of the C boundary.
"""

from __future__ import annotations

from enum import IntEnum
from typing import Generic, TypeVar

from slic3r_abi import abi_requires_headers
from slic3r_api import PluginBase
import slic3r_api_generated as _raw
from slic3r_api_generated import (
    STEP_PERIMETER, STEP_POST_PERIMETER, STEP_POST_SLICING, STEP_SURFACE_GENERATION,
)
from slic3r_run_context import Execution, PayloadT, PluginCall, PluginCancelled, _exception_snapshot
from steps.execution import GCodePayload, WipeTowerPayload
from steps.perimeter import PerimeterBatch
from steps.layer_height import LayerHeightBatch
from steps.post_infill import PostInfillBatch
from steps.post_perimeter import PostPerimeterBatch
from steps.post_slicing import PostSlicingBatch
from steps.surface_generation import SurfaceGenerationBatch
from steps.slicing import SlicingBatch


class Session:
    """Provider-owned state for one execution; an empty instance is valid."""


@abi_requires_headers("slic3r_pipeline_interface.h")
class _Skip:
    """Distinguish deliberate absence of work from a missing return value."""


SKIP = _Skip()
SessionT = TypeVar("SessionT", bound=Session)


@abi_requires_headers("slic3r_pipeline_interface.h")
class PipelineStatus(IntEnum):
    """The outcome supplied by the host to the finalize hook."""

    SUCCESS = 0
    SETUP_FAILED = 1
    RUN_FAILED = 2
    CANCELLED = 3


_PAYLOADS = {
    STEP_PERIMETER: PerimeterBatch,
    STEP_POST_PERIMETER: PostPerimeterBatch,
    STEP_POST_SLICING: PostSlicingBatch,
    STEP_SURFACE_GENERATION: SurfaceGenerationBatch,
    _raw.STEP_LAYER_HEIGHT: LayerHeightBatch,
    _raw.STEP_SLICING: SlicingBatch,
    _raw.STEP_POST_INFILL: PostInfillBatch,
    _raw.STEP_GCODE: GCodePayload,
    _raw.STEP_WIPETOWER: WipeTowerPayload,
}
_RAW_PAYLOADS = {
    _raw.STEP_PRE_PERIMETER: _raw.PipelinePrePerimeterPayload,
    _raw.STEP_SUPPORT_DEMAND: _raw.PipelineSupportDemandPayload,
    _raw.STEP_SKIRT_BRIM: _raw.RunCtxSkirtBrim,
    _raw.STEP_EXTRUSION_EDIT: _raw.RunCtxExtrusionEdition,
    _raw.STEP_ORDERING: _raw.RunCtxExtrusionOrdering,
    _raw.STEP_FINALIZE_SLICING: _raw.PipelineFinalizeSlicingPayload,
    _raw.STEP_SUPPORT_TOOLPATH: _raw.PipelineSupportToolpathPayload,
    _raw.STEP_SUPPORT: _raw.PipelineGenerateSupportPayload,
}
_STEP_NAMES = {value: name for name, value in vars(_raw).items()
               if name.startswith("STEP_") and isinstance(value, int)}


def _execution(api, call: PluginCall, step: int, payload: int) -> Execution:
    """Borrow the step's view or report which steps the SDK can interpret."""
    raw = _RAW_PAYLOADS.get(step)
    if raw is not None:
        return Execution(call, raw.from_address(payload))
    view = _PAYLOADS.get(step)
    if step == _raw.STEP_INFILL:
        # The infill batch needs the call and shares input view types with the pattern module.
        from steps.infill import InfillBatch
        view = InfillBatch
    if step == _raw.STEP_LAYER_EXTRUSION_EDIT:
        # Imported here to avoid a cycle: the layer editor base derives from PluginPipeline.
        from steps.layer_extrusion_edit import LayerEditBatch
        view = LayerEditBatch
    if view is None:
        supported = ", ".join(_STEP_NAMES[number] for number in
                              sorted((*_PAYLOADS, *_RAW_PAYLOADS, _raw.STEP_INFILL, _raw.STEP_LAYER_EXTRUSION_EDIT)))
        raise ValueError(f"Unsupported Python pipeline step {_STEP_NAMES.get(step, step)}; supported steps: {supported}")
    return Execution(call, view(api, call, payload))


@abi_requires_headers("slic3r_pipeline_interface.h", "slic3r_plugin_call_context.h", "slic3r_plugin_types.h")
class PluginPipeline(PluginBase, Generic[PayloadT, SessionT]):
    """Opt into the published pipeline and the payload determined by the registered step."""

    def pipeline_setup(self, execution: Execution[PayloadT]) -> SessionT | _Skip:
        """Create the state for run and finalize, or explicitly skip this execution."""
        raise NotImplementedError

    def pipeline_run(self, execution: Execution[PayloadT], session: SessionT) -> None:
        """Perform the assigned step work and join it before returning."""
        raise NotImplementedError

    def pipeline_finalize(
        self, execution: Execution[PayloadT], session: SessionT, status: PipelineStatus,
    ) -> None:
        """Release business resources that depend on the outcome, if any."""

    def _slic3r_pipeline_setup(self, api, step: int, address: int, payload: int):
        """Return the Session, or None for SKIP or an already reported failure or stop."""
        call = PluginCall(api, address)
        try:
            result = self.pipeline_setup(_execution(api, call, step, payload))
            if result is SKIP:
                return None
            if not isinstance(result, Session):
                raise TypeError("pipeline_setup must return Session or SKIP")
            return result
        except BaseException as exc:
            _report_failure(call, "pipeline_setup", exc)
            return None

    def _slic3r_pipeline_run(self, api, step: int, address: int, payload: int, session: Session) -> int:
        """Return the C run result and diagnose Python failures before returning."""
        call = PluginCall(api, address)
        try:
            if self.pipeline_run(_execution(api, call, step, payload), session) is not None:
                raise TypeError("pipeline_run must return None")
            return 0
        except BaseException as exc:
            return int(_report_failure(call, "pipeline_run", exc))

    def _slic3r_pipeline_finalize(
        self, api, step: int, address: int, payload: int, session: Session, status: int,
    ) -> None:
        """Run cleanup even after a stop, preserving the host's earlier failure or cancellation."""
        call = PluginCall(api, address)
        try:
            execution = _execution(api, call, step, payload)
            if self.pipeline_finalize(execution, session, PipelineStatus(status)) is not None:
                raise TypeError("pipeline_finalize must return None")
        except BaseException as exc:
            if status == PipelineStatus.SUCCESS:
                _report_failure(call, "pipeline_finalize", exc)


def _report_failure(call: PluginCall, phase: str, exc: BaseException) -> bool:
    """Report a failure unless this is cooperative unwinding of an observed stop."""
    if isinstance(exc, PluginCancelled) and call.is_cancelled():
        return False
    call.report_error(f"Python {phase} failed: {_exception_snapshot(exc)[1]}")
    return True


__all__ = ["Execution", "PipelineStatus", "PluginCall", "PluginCancelled", "PluginPipeline", "Session", "SKIP"]
