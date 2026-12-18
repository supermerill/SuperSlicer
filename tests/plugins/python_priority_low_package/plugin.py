"""This package supplies a plugin with an invalid alternative preference to loader tests.

A plugin is a component loaded by the slicer application. An exclusive group
contains alternatives for one processing stage; group priority ranks those
alternatives and must fit a signed 32-bit integer.

The Python loader calls register_plugin(api) and reads the returned PluginPipeline
object's preference before registration. Tests inspect the resulting package error.

Call graph:
    register_plugin
        PluginPipeline
"""
from slic3r_api import STEP_POST_SLICING
from slic3r_pipeline import PluginPipeline


def register_plugin(api):
    """Return a disabled plugin with preference -(2**31)-1, which the loader rejects before registration."""
    return PluginPipeline("python.test.priority.low", STEP_POST_SLICING, exclusive_group="",
                      exclusive_group_priority=-(2**31) - 1)
