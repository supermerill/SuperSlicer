"""Supply a valid plugin fixture placed in a dot-prefixed directory that loaders must never load.

Because the plugin is valid and registrable, any registration or load report proves a loader
improperly loaded the dot-prefixed directory rather than failing on a broken package.
If invoked, register_plugin(api) registers a plugin whose pipeline_setup returns SKIP, with no
exclusive group and no settings.
"""

from slic3r_api import STEP_POST_SLICING
from slic3r_pipeline import PluginPipeline, SKIP


class HiddenTransactionPlugin(PluginPipeline):
    """Provide a registration witness that leaves sliced objects unchanged."""

    def pipeline_setup(self, execution):
        """Skip execution without opening a session or retaining inputs."""
        return SKIP


def register_plugin(api):
    """Return a new plugin without using or retaining the application API."""
    return HiddenTransactionPlugin("python.hidden.transaction", STEP_POST_SLICING, exclusive_group="")
