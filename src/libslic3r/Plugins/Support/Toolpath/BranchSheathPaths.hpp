///|/ SuperSlicer is released under the terms of the AGPLv3 or higher.
/* Tree branch toolpaths: the organic base paths of the legacy support, written with the plugin API only. The internal
   sparse support surfaces of each support layer, including bases and branch bodies, are fused into islands and classified. Sheath islands
   print the sheaths and anchors of the legacy tree_supports_generate_paths; thin elongated islands print one centreline (or
   one stationary deposit when too narrow for a line); blob islands print one stationary deposit at the contour centroid when the island contains it, else at the closest boundary point. Tests drive the algorithm
   through the support toolpath step with synthetic auxiliary layers, so only the entry point is public. */
#ifndef plugins_support_toolpath_branch_sheath_paths_hpp_
#define plugins_support_toolpath_branch_sheath_paths_hpp_

#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

namespace slic3r_api::Support::Toolpath {
// Generate sparse support sheaths, centrelines or stationary deposits in each support layer's base-tool support bucket.
void generate_branch_paths(PluginCall call, const run_ctx_support_toolpath &payload, storage_handle *scratch);
} // namespace slic3r_api::Support::Toolpath

#endif // plugins_support_toolpath_branch_sheath_paths_hpp_
