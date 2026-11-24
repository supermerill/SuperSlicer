///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher

// LayerInputCache supplies copied layer geometry to travel and wipe queries.
// Call get() with a public layer from the same stable print, the worker's
// storage and a cancellation token, or with a legacy run context. On the first lookup it finds the owning
// object (including the print's global auxiliary object), resolves the normal or
// auxiliary layer index, and calls build_input(). Later lookups use only the layer
// handle as a key: edits to the print do not refresh the copy.
// Use one cache per worker and one unchanged print. Returned references stay valid
// until the cache is destroyed; keep it alive while crossing tests or routers
// borrow its inputs. The cache owns these copies, not the print or run context.
// Example, with print, layer, scratch and call from the current worker:
//     LayerInputCache cache;
//     const Input &input = cache.get(print, layer, scratch, CancellationToken(call));
//     // Use *input.target while cache and the unchanged print remain alive.
#ifndef slic3r_plugins_layer_input_cache_hpp_
#define slic3r_plugins_layer_input_cache_hpp_

#include <map>
#include <stdexcept>
#include "AvoidCrossingInput.hpp"
#include "libslic3r/Api/plugin/cpp/DataTreeViews.hpp"
#include "libslic3r/Api/plugin/cpp/PluginCall.hpp"

namespace slic3r_api { namespace LayerExtrusionEdit { namespace AvoidCrossing {

class LayerInputCache
{
    std::map<const layer_handle *, Input> m_inputs;
public:
    // Get a copied input with storage and cancellation borrowed from a non-null legacy context.
    const Input &get(const Print &print, const Layer &layer, const plugin_run_context *ctx)
    {
        return get(print, layer, ctx->plugin_storage, CancellationToken(ctx));
    }

    // Get a copied input using task storage. Only misses scan the Print and can fail or observe cancellation.
    const Input &get(const Print &print, const Layer &layer, storage_handle *storage, CancellationToken cancellation)
    {
        const auto found = m_inputs.find(layer.handle());
        if (found != m_inputs.end())
            return found->second;
        // The final iteration resolves platter-space brim and skirt layers outside the object list.
        for (uint32_t object_idx = 0; object_idx <= print.object_count(); ++object_idx) {
            cancellation.throw_if_cancelled();
            const bool global_object = object_idx == print.object_count();
            const Object object = global_object ? print.auxiliary_object() : print.object(object_idx);
            if (object.handle() != layer.object().handle())
                continue;
            for (const bool auxiliary : {false, true}) {
                const uint32_t count = auxiliary ? object.auxiliary_layer_count() : object.layer_count();
                for (uint32_t idx = 0; idx < count; ++idx) {
                    cancellation.throw_if_cancelled();
                    const Layer candidate = auxiliary ? object.auxiliary_layer(idx) : object.layer(idx);
                    if (candidate.handle() == layer.handle())
                        return m_inputs.emplace(layer.handle(), build_input(
                            storage, print, {global_object ? 0 : object_idx, idx, auxiliary, global_object})).first->second;
                }
            }
        }
        throw std::runtime_error("A target layer is absent from the public print tree.");
    }
};

}}}
#endif
