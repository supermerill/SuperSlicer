///|/ Copyright (c) SuperSlicer 2026 Durand Rémi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#ifndef plugins_bridgedetector_hpp_
#define plugins_bridgedetector_hpp_

#include "libslic3r/Api/plugin/c/slic3r_plugin.h"
#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"

namespace slic3r_api { namespace BridgeDetectorPlugin {

// Service plugin that exposes the native BridgeDetector implementation through
// the C plugin ABI. Other plugins ask the orchestrator to create a detector, then
// use the returned bridge_detector_instance handle.
class BridgeDetector
{
public:
    static BridgeDetector &instance(orchestrator_handle *orch);
    BridgeDetector(orchestrator_handle *orch) {}

    // Expose the service descriptor and entry points while borrowing this detector.
    plugin_instance c_instance() const;

    // Borrow the detector's immutable service descriptor without changing state or allocating.
    static const raw_plugin_descriptor *get_plugin_data_bridge(void *plugin_ctx) noexcept;
};

// Register the default bridge detector implementation. Hosts may later replace
// it by registering another BRIDGE_DETECTOR plugin with higher priority.
void register_bridge_detector_plugin(orchestrator_handle *orch);

}} // namespace slic3r_api::BridgeDetectorPlugin

#endif // plugins_bridgedetector_hpp_
