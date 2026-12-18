#ifndef slic3r_test_infill_pattern_session_hpp_
#define slic3r_test_infill_pattern_session_hpp_

#include "plugin_test_helpers.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Api/host/PluginCallContext.hpp"
#include "libslic3r/Api/plugin/c/slic3r_infill_pattern.h"

// Exercise a pattern table without the step registry:
//   PatternTestSession session(host, plugin, print);
//   session.prepare(batch);
//   session.generate(surface);
// Destroy the session before mutating Print data borrowed by the provider.
namespace Slic3r::Test::Plugins {

class PatternTestSession
{
public:
    // Borrow an admitted pattern and bind it to the test Print.
    PatternTestSession(Orchestrator &host, Plugin &plugin, Print &print)
        : m_scope(host, print), m_execution(host, plugin, print, INFILL_PATTERN, *host.find_run_context(&print)),
          m_table(*plugin.infill_pattern_interface()) {}
    // Release the provider state before destroying its execution storage.
    ~PatternTestSession() { finish(); }
    // Replace the session state using the borrowed preparation batch.
    int32_t prepare(const run_ctx_infill_pattern_init &batch)
    { finish(); return m_table.prepare(m_table.header.ctx, m_execution.handle(), &batch, &m_state); }
    // Generate using the currently owned state and the caller's output.
    int32_t generate(const run_ctx_infill_pattern &surface)
    { return m_table.generate(m_table.header.ctx, m_execution.handle(), m_state, &surface); }
    // Finish early before replacing inputs or checking unprepared generation.
    void finish()
    {
        if (m_state != nullptr) {
            m_table.finish(m_table.header.ctx, m_execution.handle(), m_state);
            m_state = nullptr;
        }
    }
    // Borrow the allocation storage for test outputs.
    storage_handle *storage() const { return m_execution.execution_storage(); }
    // Query whether the provider returned owned state.
    bool has_state() const { return m_state != nullptr; }
    // Inspect state owned by the session in tests that know its concrete type.
    const void *state() const { return m_state; }
private:
    ScopedPrintRun m_scope;
    PluginExecution m_execution;
    const raw_infill_pattern_interface &m_table;
    void *m_state = nullptr;
};
}
#endif
