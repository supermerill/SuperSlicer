#include "catch2/catch.hpp"

#include <limits>
#include <utility>

#include "libslic3r/Semver.hpp"
#include "slic3r/Config/Version.hpp"


TEST_CASE("Check parsing and comparing of config versions", "[Version]") {
    using namespace Slic3r;

    GUI::Config::Version v;

    v.config_version     = *Semver::parse("1.1.2");
    v.min_slic3r_version = *Semver::parse("1.38.0");
    v.max_slic3r_version = Semver::inf();
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.38.0")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.38.0-alpha")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.37.0-alpha")));

    // Test the prerelease status.
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    // Unlike PrusaSlicer, a released SuperSlicer also loads a pre-release configuration within its range.
    v.config_version      = *Semver::parse("1.1.2-alpha");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    v.config_version      = *Semver::parse("1.1.2-alpha1");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    v.config_version      = *Semver::parse("1.1.2-beta");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-rc")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    v.config_version      = *Semver::parse("1.1.2-rc");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-rc")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    v.config_version      = *Semver::parse("1.1.2-rc2");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-alpha1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-beta1")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-rc")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0-rc2")));
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.39.0")));

    // Test the upper boundary.
    v.config_version     = *Semver::parse("1.1.2");
    v.max_slic3r_version = *Semver::parse("1.39.3-beta1");
    REQUIRE(v.is_slic3r_supported(*Semver::parse("1.38.0")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.38.0-alpha")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.38.0-alpha1")));
    REQUIRE(! v.is_slic3r_supported(*Semver::parse("1.37.0-alpha")));
}

// A copy owns its own prerelease and build metadata strings, so it compares and prints like the source.
TEST_CASE("Copied prerelease versions remain comparable", "[Version]")
{
    using Slic3r::Semver;
    const Semver copied_version = [] {
        const Semver source_version("2.7.63.4-beta-2026-08-19+build.19");
        return Semver(source_version);
    }();

    REQUIRE(copied_version == *Semver::parse("2.7.63.4-beta-2026-08-19"));
    REQUIRE(copied_version < *Semver::parse("2.7.63.4"));
    REQUIRE(copied_version.to_string() == "2.7.63.4-beta-2026-08-19+build.19");
}

// A copy owns separate counters and strings; a move hands them to its destination, which releases them with semver_free().
TEST_CASE("Constructed versions retain their counters through copy and move", "[Version]")
{
    using Slic3r::Semver;
    const Semver release(2, 7, 64, 3);
    REQUIRE(release.maj() == 2);
    REQUIRE(release.min() == 7);
    REQUIRE(release.counter() == 64);
    REQUIRE(release.patch() == 3);
    REQUIRE(release.prerelease() == nullptr);
    REQUIRE(release.metadata() == nullptr);
    REQUIRE(release.to_string() == "2.7.64.3");

    const Semver infinity = Semver::inf();
    const int max_counter = std::numeric_limits<int>::max();
    REQUIRE(infinity.maj() == max_counter);
    REQUIRE(infinity.min() == max_counter);
    REQUIRE(infinity.counter() == max_counter);
    REQUIRE(infinity.patch() == max_counter);
    const std::string max_text = std::to_string(max_counter);
    REQUIRE(infinity.to_string() == max_text + "." + max_text + "." + max_text + "." + max_text);
    REQUIRE(infinity > release);

    const Semver invalid = Semver::invalid();
    REQUIRE(invalid.maj() == -1);
    REQUIRE(invalid.min() == 0);
    REQUIRE(invalid.counter() == 0);
    REQUIRE(invalid.patch() == 0);
    REQUIRE(invalid.to_string() == "-1");
    REQUIRE(invalid < release);

    Semver copy_assigned(1, 0, 0, 0);
    Semver move_assigned(1, 0, 0, 0);
    {
        const Semver source(2, 7, 64, 3, std::optional<std::string>{"build.19"},
                            std::optional<std::string>{"beta"});
        const Semver expected(2, 7, 64, 3, "build.19", "beta");
        REQUIRE(source == expected);
        REQUIRE(expected.to_string() == "2.7.64.3-beta+build.19");
        REQUIRE(source < release);

        Semver copied(source);
        REQUIRE(copied.to_string() == "2.7.64.3-beta+build.19");
        copy_assigned = source;

        Semver moved(std::move(copied));
        REQUIRE(moved.to_string() == "2.7.64.3-beta+build.19");
        move_assigned = std::move(moved);
    }

    REQUIRE(copy_assigned.to_string() == "2.7.64.3-beta+build.19");
    REQUIRE(move_assigned == copy_assigned);
    REQUIRE(move_assigned.to_string() == "2.7.64.3-beta+build.19");
    REQUIRE(move_assigned.prerelease() != nullptr);
    REQUIRE(std::string(move_assigned.prerelease()) == "beta");
    REQUIRE(move_assigned.metadata() != nullptr);
    REQUIRE(std::string(move_assigned.metadata()) == "build.19");
}
