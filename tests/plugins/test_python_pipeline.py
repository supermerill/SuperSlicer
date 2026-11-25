"""Check translation of Python pipeline results and ordered scratch tasks.

Generate the SDK bindings in an owned temporary directory. A small host
double returns the same statuses as the C call context and supplies one
scratch address per callback. Native package tests separately exercise
registration and the real runner.

unittest
  |-- check setup, run and finalize result translation
  `-- check serial_for order, scratch lifetime boundary and failure propagation
"""

import ctypes
from importlib import import_module
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest


SDK = Path(__file__).resolve().parents[2] / "src/libslic3r/Api/plugin/python"


class Host:
    """Track the callback slots the SDK calls on a borrowed execution."""

    def __init__(self):
        """Start with a healthy execution and no diagnostics or active task."""
        self.stopped = False
        self.errors = []
        self.warnings = []
        self.indices = []
        self.in_task = False

    def plugin_call_is_cancelled(self, _call):
        """Return whether this execution has stopped."""
        return int(self.stopped)

    def plugin_call_report_error(self, _call, text):
        """Copy the failure and mark the execution stopped."""
        self.errors.append(text.decode("utf-8"))
        self.stopped = True

    def plugin_call_report_warning(self, _call, text):
        """Record the UTF-8 warning bytes delivered by the SDK."""
        self.warnings.append(text.decode("utf-8"))

    def plugin_call_parallel_for(self, call, begin, end, callback, user):
        """Lend a fresh scratch slot to one synchronous task."""
        assert end == begin + 1 and not self.in_task
        self.indices.append(begin)
        self.in_task = True
        try:
            callback(call, begin, 200 + begin, user)
        finally:
            self.in_task = False
        return 0


class PipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        """Import the SDK against bindings generated from the current headers."""
        sys.path.insert(0, str(SDK))
        cls.addClassCleanup(sys.path.remove, str(SDK))
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        code = import_module("generate_slic3r_api").generate()
        (Path(cls.directory.name) / "slic3r_api_generated.py").write_text(code, encoding="utf-8")
        sys.path.insert(0, cls.directory.name)
        cls.addClassCleanup(sys.path.remove, cls.directory.name)
        cls.sdk = import_module("slic3r_pipeline")
        cls.raw = import_module("slic3r_api_generated")

    def setUp(self):
        """Lend an empty post-slicing batch and a recording context to each test."""
        self.host = Host()
        self.api = SimpleNamespace(host=self.host)
        self.payload = self.raw.PipelinePostSlicingPayload()
        self.args = (self.api, self.raw.STEP_POST_SLICING, 123, ctypes.addressof(self.payload))

    def test_session_skip_and_invalid_setup_are_distinct(self):
        """A session reaches finalize, SKIP does not, and None is a diagnosed failure."""
        sdk = self.sdk
        events = []

        class Provider(sdk.PluginPipeline):
            """Return the selected setup outcome and record later transitions."""

            def pipeline_setup(self, execution):
                """Return the test outcome without altering the borrowed payload."""
                events.append(execution.payload.object_count())
                return self.result

            def pipeline_run(self, execution, session):
                """Record the exact session borrowed by run."""
                events.append(session)

            def pipeline_finalize(self, execution, session, status):
                """Record the session and outcome supplied by the bridge."""
                events.append((session, status))

        plugin = Provider("test.pipeline", self.raw.STEP_POST_SLICING)
        plugin.result = sdk.Session()
        session = plugin._slic3r_pipeline_setup(*self.args)
        self.assertIs(session, plugin.result)
        self.assertEqual(plugin._slic3r_pipeline_run(*self.args, session), 0)
        plugin._slic3r_pipeline_finalize(*self.args, session, 2)
        self.assertEqual(events, [0, session, (session, sdk.PipelineStatus.RUN_FAILED)])
        plugin.result = sdk.SKIP
        self.assertIsNone(plugin._slic3r_pipeline_setup(*self.args))
        self.assertEqual(self.host.errors, [])
        plugin.result = None
        self.assertIsNone(plugin._slic3r_pipeline_setup(*self.args))
        self.assertIn("must return Session or SKIP", self.host.errors[0])

    def test_plugin_cancelled_requires_host_stop(self):
        """The same exception fails a healthy run, but is a cooperative cancellation after a stop."""
        sdk = self.sdk

        class Provider(sdk.PluginPipeline):
            """Unwind run with the cancellation signal."""

            def pipeline_run(self, execution, session):
                """Raise the signal without changing context state."""
                raise sdk.PluginCancelled("probe")

        plugin = Provider("test.pipeline", self.raw.STEP_POST_SLICING)
        self.assertEqual(plugin._slic3r_pipeline_run(*self.args, sdk.Session()), 1)
        self.assertEqual(len(self.host.errors), 1)
        self.assertEqual(plugin._slic3r_pipeline_run(*self.args, sdk.Session()), 0)
        self.assertEqual(len(self.host.errors), 1)

    def test_serial_for_joins_before_rethrow_and_never_starts_later_indices(self):
        """A failed task returns to C before the SDK raises its copied error."""
        sdk = self.sdk
        seen = []

        def work(call, index, scratch):
            """Record the borrowed values and fail at index 3, before the last one."""
            self.assertTrue(self.host.in_task)
            seen.append((index, scratch, call.is_cancelled()))
            if index == 3:
                raise ValueError("task failed")

        call = sdk.PluginCall(self.api, 123)
        with self.assertRaisesRegex(ValueError, "task failed"):
            call.serial_for(2, 5, work)
        self.assertFalse(self.host.in_task)
        self.assertEqual(self.host.indices, [2, 3])
        self.assertEqual(seen, [(2, 202, False), (3, 203, False)])
        with self.assertRaises(ValueError):
            call.serial_for(0, 2**32, work)
        with self.assertRaises(ValueError):
            call.serial_for(5, 2, work)
        self.assertEqual(self.host.indices, [2, 3])

    def test_unsupported_step_names_the_available_payloads(self):
        """Diagnose an unsupported step before touching its payload."""
        plugin = self.sdk.PluginPipeline("test.unsupported", self.raw.STEP_EXPORT)
        self.assertIsNone(plugin._slic3r_pipeline_setup(self.api, self.raw.STEP_EXPORT, 123, 0))
        self.assertEqual(self.host.errors, [
            "Python pipeline_setup failed: Unsupported Python pipeline step STEP_EXPORT; "
            "supported steps: STEP_LAYER_HEIGHT, STEP_SLICING, STEP_POST_SLICING, STEP_PRE_PERIMETER, "
            "STEP_PERIMETER, STEP_POST_PERIMETER, STEP_SURFACE_GENERATION, STEP_SKIRT_BRIM, STEP_INFILL, "
            "STEP_POST_INFILL, STEP_SUPPORT_DEMAND, STEP_SUPPORT, STEP_SUPPORT_TOOLPATH, STEP_FINALIZE_SLICING, "
            "STEP_ORDERING, STEP_WIPETOWER, STEP_LAYER_EXTRUSION_EDIT, STEP_EXTRUSION_EDIT, STEP_GCODE"
        ])

    def test_diagnostics_escape_isolated_surrogates(self):
        """Keep the intended diagnostic instead of raising UnicodeEncodeError."""
        call = self.sdk.PluginCall(self.api, 123)
        call.report_warning("warning \ud800")
        call.report_error("error \udfff")
        self.assertEqual(self.host.warnings, [r"warning \ud800"])
        self.assertEqual(self.host.errors, [r"error \udfff"])


if __name__ == "__main__":
    unittest.main()
