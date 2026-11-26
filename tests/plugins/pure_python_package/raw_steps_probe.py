"""Verify the generated record lent by each minimal pipeline step.

The native test supplies one record of the real C type per step and runs
the loaded provider. The provider reads the first object or Print and
plan handles, then reports the role before returning.
"""

import slic3r_api_generated as raw
from slic3r_pipeline import PluginPipeline, Session


_RECORDS = {
    raw.STEP_PRE_PERIMETER: ("pre_perimeter", raw.PipelinePrePerimeterPayload),
    raw.STEP_SUPPORT_DEMAND: ("support_demand", raw.PipelineSupportDemandPayload),
    raw.STEP_SKIRT_BRIM: ("skirt_brim", raw.RunCtxSkirtBrim),
    raw.STEP_EXTRUSION_EDIT: ("extrusion_edit", raw.RunCtxExtrusionEdition),
    raw.STEP_ORDERING: ("ordering", raw.RunCtxExtrusionOrdering),
    raw.STEP_FINALIZE_SLICING: ("finalize_slicing", raw.PipelineFinalizeSlicingPayload),
    raw.STEP_SUPPORT_TOOLPATH: ("support_toolpath", raw.PipelineSupportToolpathPayload),
    raw.STEP_SUPPORT: ("support", raw.PipelineGenerateSupportPayload),
}


class RawStepProbe(PluginPipeline):
    """Read a native payload without constructing an additional SDK view."""

    def __init__(self, api, step):
        """Bind the host API, known record class and report name to the step."""
        self.api = api
        self.role, self.record = _RECORDS[step]
        super().__init__("python.test.raw." + self.role, step)

    def pipeline_setup(self, execution):
        """Create a session only if the generated payload type matches."""
        assert type(execution.payload) is self.record
        return Session()

    def pipeline_run(self, execution, session):
        """Read the correctly typed record and verify the borrowed input is present."""
        record = execution.payload
        if hasattr(record, "objects"):
            assert record.count == 1
            first = record.objects[0]
            assert first if self.role == "support_demand" else first.object
            if self.role == "finalize_slicing":
                # The native test lends a record whose object is not owned by the Print.
                final = self.api.finalize_slicing_context(execution.call, first)
                assert final.finalize_slicing_print().address == first.print
                assert not final.replace_infill_buckets([])
        else:
            assert record.print
            if self.role in ("ordering", "extrusion_edit"):
                assert record.plan
        execution.call.report_warning("raw step: " + self.role)


def make_raw_providers(api):
    """Return the providers that stay inactive for the native cases."""
    return [RawStepProbe(api, step) for step in _RECORDS]
