#include <catch_main.hpp>

#include "profile_config_runtime.hpp"

/* Provide the arrange tests with configuration definitions before Catch runs them:
   the shared INI profiles contain options owned by plugins. See
   profile_config_runtime.hpp for the initialization sequence. */
namespace {

struct ArrangeTestRuntime : Catch::TestEventListenerBase {
    using Catch::TestEventListenerBase::TestEventListenerBase;

    // Populate process-wide configuration definitions and caches once before profile-loading tests run.
    void testRunStarting(const Catch::TestRunInfo &) override { Slic3r::Test::initialize_profile_config_definitions(); }
};

CATCH_REGISTER_LISTENER(ArrangeTestRuntime)

} // namespace
