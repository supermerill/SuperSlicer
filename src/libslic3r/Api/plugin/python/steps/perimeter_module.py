#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Reject Python perimeter module publication with an explicit diagnostic.

The host accepts a typed interface for perimeter modules. The Python loader
does not publish that interface. These names let callers of the old helper
receive a diagnostic rather than produce callbacks which the host cannot use.
The Python perimeter generator uses a different context and remains supported.
"""

from slic3r_abi import abi_requires_headers

_UNAVAILABLE = "Python perimeter modules are unavailable: the Python loader does not expose the typed perimeter module interface."


class PublishedPerimeterGenerationModule:
    """Do not allocate callbacks that the host will not accept."""

    def __init__(self, *args, **kwargs):
        """Reject attempts to construct the old publication object."""
        raise RuntimeError(_UNAVAILABLE)


@abi_requires_headers("steps/slic3r_step_perimeter.h")
class PerimeterModuleContext:
    """Preserve the old entry points to report why publication is unavailable."""

    @classmethod
    def from_perimeter_module_run_context(cls, api, run_ctx_address):
        """Reject requests for a perimeter module context before reading the payload."""
        raise RuntimeError(_UNAVAILABLE)

    def publish(self, **hooks):
        """Reject publication without creating callback state."""
        raise RuntimeError(_UNAVAILABLE)


__all__ = ["PerimeterModuleContext", "PublishedPerimeterGenerationModule"]
