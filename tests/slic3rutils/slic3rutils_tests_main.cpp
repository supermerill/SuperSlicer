#include <catch_main.hpp>

#include "profile_config_runtime.hpp"
#include "libslic3r/Updater/Http.hpp"

namespace {

// The arrange job tests load INI profiles that contain options owned by plugins.
struct Slic3rUtilsTestRuntime : Catch::TestEventListenerBase {
    using Catch::TestEventListenerBase::TestEventListenerBase;

    // Populate process-wide configuration definitions and caches once before profile-loading tests run.
    void testRunStarting(const Catch::TestRunInfo &) override { Slic3r::Test::initialize_profile_config_definitions(); }
};

CATCH_REGISTER_LISTENER(Slic3rUtilsTestRuntime)

} // namespace

TEST_CASE("Check SSL certificates paths", "[Http][NotWorking]") {
    
    Slic3r::Http g = Slic3r::Http::get("https://github.com/");
    
    unsigned status = 0;
    g.on_error([&status](std::string, std::string, unsigned http_status) {
        status = http_status;
    });
    
    g.on_complete([&status](std::string /* body */, unsigned http_status){
        status = http_status;
    });
    
    g.perform_sync();
    
    REQUIRE(status == 200);
}

TEST_CASE("Http digest authentication", "[Http][NotWorking]") {
    Slic3r::Http g = Slic3r::Http::get("https://jigsaw.w3.org/HTTP/Digest/");

    g.auth_digest("guest", "guest");

    unsigned status = 0;
    g.on_error([&status](std::string, std::string, unsigned http_status) {
        status = http_status;
    });

    g.on_complete([&status](std::string /* body */, unsigned http_status){
        status = http_status;
    });

    g.perform_sync();

    REQUIRE(status == 200);
}

TEST_CASE("Http basic authentication", "[Http][NotWorking]") {
    Slic3r::Http g = Slic3r::Http::get("https://jigsaw.w3.org/HTTP/Basic/");

    g.auth_basic("guest", "guest");

    unsigned status = 0;
    g.on_error([&status](std::string, std::string, unsigned http_status) {
        status = http_status;
    });

    g.on_complete([&status](std::string /* body */, unsigned http_status){
        status = http_status;
    });

    g.perform_sync();

    REQUIRE(status == 200);
}

