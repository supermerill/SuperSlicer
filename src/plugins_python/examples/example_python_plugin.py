#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Minimal Python plugin example.

This plugin intentionally does not modify the print. It proves the full path:

1. SuperSlicer loads python_plugin_loader.dll from the plugin repository.
2. The loader imports this .py file.
3. This file returns a Python plugin object to the loader.
4. The loader registers a normal plugin_instance through the C ABI.
5. The host calls the pipeline hooks through the loader's private table.

The example runs after slicing and only reports progress once, so it is
safe to keep enabled while testing the loader.
"""

from slic3r_api import STEP_POST_SLICING
from slic3r_pipeline import Execution, PluginPipeline, Session
from steps.post_slicing import PostSlicingBatch


class ExamplePythonPlugin(PluginPipeline[PostSlicingBatch, Session]):
    def __init__(self):
        super().__init__(
            "python.example.noop",
            STEP_POST_SLICING,
            name="Python no-op example",
            description="Minimal Python plugin example that does not change print data.",
            priority=100000,
        )

    def pipeline_setup(self, execution: Execution[PostSlicingBatch]) -> Session:
        """Create an empty session for one post-slicing run."""
        return Session()

    def pipeline_run(self, execution: Execution[PostSlicingBatch], session: Session) -> None:
        """Observe cancellation and report completion without editing the Print."""
        execution.call.throw_if_cancelled()
        execution.call.report_progress(1.0, "Python example plugin")


def register_plugin(api):
    return ExamplePythonPlugin()
