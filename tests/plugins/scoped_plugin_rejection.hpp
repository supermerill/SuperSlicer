#ifndef test_plugins_scoped_plugin_rejection_hpp_
#define test_plugins_scoped_plugin_rejection_hpp_

#include <optional>
#include <string>

#include "libslic3r/Api/host/Orchestrator.hpp"

/*
Keep activation diagnostics local to tests that request an initially
inactive provider. For example, for an intentionally incomplete table:

    const ScopedPluginRejection rejection(host, id);
    CHECK_FALSE(host.set_plugin_active(id, true));

The guard withdraws that request and restores its original diagnostic.
It does not change the provider's interface or another provider's entry.
*/

namespace Slic3r::Test::Plugins {

class ScopedPluginRejection
{
public:
    // Borrow the host, copy the dedicated ID and save its existing diagnostic, if any.
    ScopedPluginRejection(Orchestrator &host, const std::string &id) : m_host(host), m_id(id)
    {
        const auto &blocked = host.blocked_plugin_activations();
        if (const auto previous = blocked.find(id); previous != blocked.end())
            m_previous = previous->second;
    }

    ScopedPluginRejection(const ScopedPluginRejection &) = delete;
    ScopedPluginRejection &operator=(const ScopedPluginRejection &) = delete;

    // Withdraw this request and restore only its original diagnostic state.
    ~ScopedPluginRejection()
    {
        m_host.set_plugin_active(m_id, false);
        // The host is mutable, but exposes diagnostics publicly only for reading.
        auto &blocked = const_cast<std::map<std::string, std::string> &>(m_host.blocked_plugin_activations());
        if (m_previous)
            blocked.insert_or_assign(m_id, std::move(*m_previous));
        else
            blocked.erase(m_id);
    }

private:
    Orchestrator &m_host;
    const std::string m_id;
    std::optional<std::string> m_previous;
};
}

#endif
