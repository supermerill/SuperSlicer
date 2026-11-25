"""Check the object batches created by the installed SDK for ported steps.

The native test lends a real record with one object to the pipeline runner.
The provider checks its view and reports completion before the record expires.
"""

from slic3r_api import STEP_LAYER_HEIGHT, STEP_POST_INFILL, STEP_SLICING
from slic3r_pipeline import PluginPipeline, Session
from steps.layer_height import LayerHeightBatch
from steps.post_infill import PostInfillBatch
from steps.slicing import SlicingBatch


_BATCHES = {
    STEP_LAYER_HEIGHT: ("layer_height", LayerHeightBatch),
    STEP_SLICING: ("slicing", SlicingBatch),
    STEP_POST_INFILL: ("post_infill", PostInfillBatch),
}


class StepViewProbe(PluginPipeline):
    """Read the object view with the same accessor names for all batches."""

    def __init__(self, step):
        """Name the provider after the typed step it verifies."""
        self.role, self.batch = _BATCHES[step]
        super().__init__("python.test.ported." + self.role, step)

    def pipeline_setup(self, execution):
        """Verify the batch and return an empty session."""
        assert isinstance(execution.payload, self.batch)
        return Session()

    def pipeline_run(self, execution, session):
        """Read the first assigned object and report that the callback ran."""
        assert execution.payload.object_count() == 1
        view = execution.payload.object_at(0)
        assert getattr(view, self.role + "_print")().c_handle().value
        assert getattr(view, self.role + "_object")().c_handle().value
        execution.call.report_warning("ported step: " + self.role)


def make_view_providers():
    """Return the inactive probes for selection by the native test."""
    return [StepViewProbe(step) for step in _BATCHES]
