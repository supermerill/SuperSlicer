#include "catch2/catch.hpp"

#include <limits>
#include <utility>

#include "libslic3r/Semver.hpp"
#include "slic3r/Config/Version.hpp"

// These tests cover version parsing and configuration compatibility:
//   Numeric groups: accept 2 to 4 groups in 0..INT_MAX, reject overflow or malformed numbers,
//     and keep previous counters on failure.
//   C version lifecycle: preserve empty or filled results on failure, reuse for counters and
//     full versions, and allow repeated semver_free calls.
//   C++ wrapper: round-trip project versions through Semver::parse and to_string, reject
//     embedded NULs, and throw on invalid syntax in the constructor.
//   Configuration compatibility: check which releases Version::is_slic3r_supported accepts.

// Accept two to four numbers from zero through INT_MAX; reject INT_MAX + 1 to prevent overflow.
TEST_CASE("Semver validates decimal counters before replacing them", "[Version][Semver]")
{
    const int maximum = std::numeric_limits<int>::max();
    const std::string upper = "0.1.2." + std::to_string(maximum);
    const std::string overflow = "1." + std::to_string(static_cast<unsigned>(maximum) + 1);
    semver_t version{};
    CHECK(semver_count_version("0.1") == 2);
    CHECK(semver_count_version("0.1.2") == 3);
    CHECK(semver_count_version(upper.c_str()) == 4);
    REQUIRE(semver_parse_version(upper.c_str(), &version) == 0);
    REQUIRE(version.counter_size == 4);
    REQUIRE(version.counters != nullptr);
    CHECK(version.counters[0] == 0);
    CHECK(version.counters[1] == 1);
    CHECK(version.counters[2] == 2);
    CHECK(version.counters[3] == maximum);
    const int *original = version.counters;
    for (const char *text : {"", "1", "1.x", ".2", "1.", "1..2", "1.2.3.4.5", "1-beta+build",
                             "-1.2", "1.+2", "1. 2", overflow.c_str()}) {
        CAPTURE(text);
        CHECK(semver_count_version(text) == -1);
        CHECK(semver_parse_version(text, &version) == -1);
        CHECK(version.counters == original);
        CHECK(version.counter_size == 4);
        CHECK_FALSE(Slic3r::Semver::parse(text));
    }
    semver_free(&version);
}

// A failed parse must leave an empty or previously filled version unchanged.
// Reuse the same version to replace only the numbers, then the whole version, and free twice.
TEST_CASE("Semver preserves owned fields when parsing fails", "[Version][Semver]")
{
    semver_t version{};
    CHECK(semver_is_valid("1.x") == 1);
    CHECK(semver_parse("1-beta+build", &version) == -1);
    CHECK(version.counters == nullptr);
    CHECK(version.counter_size == 0);
    CHECK(version.metadata == nullptr);
    CHECK(version.prerelease == nullptr);
    REQUIRE(semver_parse("1.2-beta+build", &version) == 0);
    const semver_t original = version;
    for (const char *text : {"1.x-beta+build", "1.2-", "1.2+", "1.2-+build", "1.2-a..b", "1.2-.a",
                             "1.2-a.+build", "1.2+build.", "1.2+.build", "1.2+a..b", "1.2+a+b"}) {
        CAPTURE(text);
        CHECK(semver_parse(text, &version) == -1);
        CHECK(version.counters == original.counters);
        CHECK(version.counter_size == 2);
        CHECK(version.metadata == original.metadata);
        CHECK(version.prerelease == original.prerelease);
    }
    REQUIRE(semver_parse_version("3.4.5", &version) == 0);
    REQUIRE(version.counter_size == 3);
    CHECK(version.counters[2] == 5);
    REQUIRE(version.metadata != nullptr);
    REQUIRE(version.prerelease != nullptr);
    CHECK(std::string(version.metadata) == "build");
    CHECK(std::string(version.prerelease) == "beta");
    REQUIRE(semver_parse("4.5", &version) == 0);
    CHECK(version.metadata == nullptr);
    CHECK(version.prerelease == nullptr);
    semver_free(&version);
    semver_free(&version);
    CHECK(version.counters == nullptr);
    CHECK(version.counter_size == 0);
}

// Check that project version strings parse and format back unchanged, and reject invalid input.
TEST_CASE("Semver round trips complete project versions", "[Version][Semver]")
{
    for (const char *text : {"1.2", "3.0.0.0-alpha+UNKNOWN", "2.0.1-susi3",
                             "2.7.63.4-beta-2026-08-19+build.19", "1.2+build-19"}) {
        CAPTURE(text);
        const std::optional<Slic3r::Semver> parsed = Slic3r::Semver::parse(text);
        REQUIRE(parsed);
        CHECK(parsed->to_string() == text);
    }
    // The C parser would stop at the NUL byte and miss the trailing x.
    CHECK_FALSE(Slic3r::Semver::parse(std::string("1.2\0x", 5)));
    CHECK_THROWS_AS(Slic3r::Semver("1..2"), std::runtime_error);
}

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
