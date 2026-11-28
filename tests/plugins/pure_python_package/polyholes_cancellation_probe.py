"""Run the installed Polyholes algorithm with a test-owned stop observer.

The post-slicing callback receives a real host call. The observer counts
only cancellation checks with polygons alive in that call's storage;
the native test cancels the Print at the selected count.
"""

import ctypes
import importlib.util
from pathlib import Path
import sys

from slic3r_api_generated import STEP_POST_SLICING
from slic3r_pipeline import PluginPipeline, Session


class PolyholesCancellationProbe(PluginPipeline):
    """Run the packaged low-level implementation without registering settings twice."""

    def __init__(self, api):
        """Register an inactive post-slicing probe and borrow the loader API."""
        super().__init__("python.test.polyholes.cancellation", STEP_POST_SLICING, exclusive_group="")
        self.api = api
        self.poll = api.host.python_polyholes_probe_poll
        self.poll.argtypes = [ctypes.c_int32]
        self.poll.restype = None

    def pipeline_setup(self, execution):
        """Return a session owning its own instance of the installed algorithm."""
        name = "_slic3r_test_installed_polyholes"
        module = sys.modules.get(name)
        if module is None:
            path = Path(__file__).resolve().parent.parent / "python.polyholes" / "plugin.py"
            spec = importlib.util.spec_from_file_location(name, path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[name] = module
            try:
                spec.loader.exec_module(module)
            except BaseException:
                del sys.modules[name]
                raise
        state = Session()
        state.provider = module.PythonPolyholesPlugin(self.api)
        return state

    def pipeline_run(self, execution, session):
        """Run one object with the real call and intercept only its cancellation checks."""
        poll = self.poll
        api = self.api

        def run_object(call, index, _scratch):
            """Borrow the object's record and report the count of live polygons at each poll."""
            storage = call.execution_storage()

            class ObservedCall:
                """Forward work and cancellation to the real typed call."""

                def report_progress(self, fraction, message):
                    """Publish the original progress update unchanged."""
                    call.report_progress(fraction, message)

                def throw_if_cancelled(self):
                    """Let the test stop the Print before polling it through the real call."""
                    poll(api.storage_size(storage))
                    call.throw_if_cancelled()

            record = execution.payload.object_at(index).payload
            session.provider._run_polyholes(ObservedCall(), storage, record)

        execution.call.serial_for(0, execution.payload.object_count(), run_object)
