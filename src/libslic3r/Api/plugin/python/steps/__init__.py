#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Public imports for the Python slicing-step contexts and service adapters.

Import a context from this package when implementing the corresponding step.
Each context module documents the data borrowed for that call and the mutations
its callbacks permit. Service modules additionally provide session providers and
consumer views; importing them does not itself register or execute a plugin.
"""

from .layer_height import LayerConfigRange, LayerDescriptor
from .slicing import SlicingLayerRange, SlicingVolumeRegion
from .perimeter import PerimeterGenerationContextView, PerimeterIsland, PerimeterNodeView
from .gcode_script import (
    GCodeScriptConfig,
    GCodeScriptContext,
    GCodeScriptProcessorView,
)
from .gcode_thumbnail_data import (
    GCodeThumbnailEncodedImage,
    GCodeThumbnailImage,
    GCodeThumbnailRendererView,
    GCodeThumbnailRequest,
)
from .post_perimeter import PostPerimeterContext
from .execution import (
    ExtrusionEditContext,
    ExtrusionSimplificationContext,
    GCodeContext,
    InfillGroupingContext,
    LayerExtrusionEditContext,
    LayerStitchingContext,
    OrderingContext,
    FinalizeSlicingContext,
    PreInfillContext,
    PrePerimeterContext,
    SkirtBrimContext,
    SupportBatch,
    SupportObject,
    SupportDemandContext,
    SupportSpotContext,
    SupportToolpathBatch,
    SupportToolpathObject,
    WipeTowerContext,
)

__all__ = [
    "LayerConfigRange",
    "LayerDescriptor",
    "SlicingLayerRange",
    "SlicingVolumeRegion",
    "PerimeterIsland",
    "PerimeterGenerationContextView",
    "PerimeterNodeView",
    "GCodeScriptConfig",
    "GCodeScriptContext",
    "GCodeScriptProcessorView",
    "GCodeThumbnailEncodedImage",
    "GCodeThumbnailImage",
    "GCodeThumbnailRendererView",
    "GCodeThumbnailRequest",
    "PostPerimeterContext",
    "ExtrusionEditContext",
    "ExtrusionSimplificationContext",
    "GCodeContext",
    "InfillGroupingContext",
    "LayerExtrusionEditContext",
    "LayerStitchingContext",
    "OrderingContext",
    "FinalizeSlicingContext",
    "PreInfillContext",
    "PrePerimeterContext",
    "SkirtBrimContext",
    "SupportBatch",
    "SupportObject",
    "SupportDemandContext",
    "SupportSpotContext",
    "SupportToolpathBatch",
    "SupportToolpathObject",
    "WipeTowerContext",
]
