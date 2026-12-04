// Validate the common ABI rules without loading a library. Package parsing
// must preserve literal header paths and never infer ABI from build versions.
#include <catch2/catch.hpp>
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include "libslic3r/Plugins/PluginApiCompatibility.hpp"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_infill.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_perimeter.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_post_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_surface_generation.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_finalize_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_layer_height.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_slicing.h"
#include "libslic3r/Api/plugin/c/steps/slic3r_step_support_toolpath.h"

using namespace Slic3r;

extern "C" int test_plugin_api_headers_c(void);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_INFILL_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_INFILL_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_PERIMETER_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_SLICING_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_POST_SLICING_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_SURFACE_GENERATION_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_SURFACE_GENERATION_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MAJOR == 3u);
static_assert(SLIC3R_PLUGIN_API_STEP_FINALIZE_SLICING_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_LAYER_HEIGHT_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_SLICING_MAJOR == 2u);
static_assert(SLIC3R_PLUGIN_API_STEP_SLICING_MINOR == 0u);
static_assert(SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MAJOR == 3u);
static_assert(SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH_MINOR == 0u);

namespace {
const std::string plugin_types_abi = "[abi]\nslic3r_plugin_types.h=" +
    std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) + "." +
    std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR) + "\n";
const std::string plugin_types_abi_line = plugin_types_abi.substr(sizeof("[abi]\n") - 1);
}
// Maxima retain every selected source even when no compatible plugin remains.
TEST_CASE("Dynamic contract maxima retain failed providers until user deactivation", "[plugins][contracts]")
{
    PluginContractDeclaration low{"fixture.low", {{"fixture.payload", 1}}, std::nullopt, false};
    PluginContractDeclaration high{"fixture.high", {{"fixture.payload", 2}}, std::nullopt, true};
    PluginContractDeclaration equal{"fixture.equal", {{"fixture.payload", 2}}, std::nullopt, false};
    PluginContractResolution result = resolve_plugin_contracts({low, high, equal});
    CHECK(result.contracts.at("fixture.payload").version == 2);
    CHECK(result.contracts.at("fixture.payload").sources.size() == 2);
    CHECK(result.incompatible.count("fixture.low") == 1);
    CHECK(result.incompatible.at("fixture.low").find("fixture.high") != std::string::npos);
    CHECK(result.incompatible.at("fixture.low").find("fixture.equal") != std::string::npos);
    CHECK(result.incompatible.at("fixture.low").find("initialization failed") != std::string::npos);
    result = resolve_plugin_contracts({low});
    CHECK(result.contracts.at("fixture.payload").version == 1);
    CHECK(result.incompatible.empty());
    high.runtime = {{"fixture.payload", 3}};
    result = resolve_plugin_contracts({low, high});
    CHECK(result.incompatible.at("fixture.high").find("manifest/runtime") != std::string::npos);
    CHECK(result.contracts.at("fixture.payload").version == 3);
    CHECK_FALSE(validate_plugin_contracts({{"fixture.payload", 0}}).empty());
    CHECK_FALSE(validate_plugin_contracts({{"slic3r_plugin_types.h", 1}}).empty());
}

// Requested built-in seeds remain authoritative even when a higher package fails.
TEST_CASE("Requested built-ins take precedence over package maxima", "[plugins][contracts]")
{
    const PluginContractTable builtin = {{"fixture.payload", {1,
        {{"builtin.first", ContractSourceKind::Builtin}, {"builtin.second", ContractSourceKind::Builtin}}}}};
    const PluginContractDeclaration low{"package.low", {{"fixture.payload", 1}}, std::nullopt, false};
    const PluginContractDeclaration high{"package.high", {{"fixture.payload", 2}}, std::nullopt, true};
    PluginContractResolution result = resolve_plugin_contracts({low, high}, builtin);
    CHECK(result.contracts.at("fixture.payload").version == 1);
    CHECK(result.contracts.at("fixture.payload").sources.size() == 2);
    CHECK(result.incompatible.count("package.low") == 0);
    REQUIRE(result.incompatible.count("package.high") == 1);
    CHECK(result.incompatible.at("package.high").find("builtin.first") != std::string::npos);
    CHECK(result.incompatible.at("package.high").find("builtin.second") != std::string::npos);
    CHECK(result.incompatible.at("package.high").find("declares 2") != std::string::npos);
    CHECK(result.incompatible.at("package.high").find("Disable the built-in plugin(s)") != std::string::npos);
    CHECK(result.incompatible.at("package.high").find("update 'package.high'") != std::string::npos);
    // No requested built-in means no built-in seed, so even failed packages set maxima.
    result = resolve_plugin_contracts({low, high});
    CHECK(result.contracts.at("fixture.payload").version == 2);
    CHECK(result.incompatible.count("package.low") == 1);
}

TEST_CASE("Compiled host contract seeds reject differing package versions", "[plugins][contracts]")
{
    const PluginContractTable host = {{"fixture.fixed_payload", {2, {{"", ContractSourceKind::Host}}}}};
    const PluginContractResolution result = resolve_plugin_contracts({
        {"package.low", {{"fixture.fixed_payload", 1}}, std::nullopt, false},
        {"package.high", {{"fixture.fixed_payload", 3}}, std::nullopt, false}}, host);
    CHECK(result.contracts.at("fixture.fixed_payload").version == 2);
    REQUIRE(result.incompatible.size() == 2);
    for (const auto &[id, message] : result.incompatible) {
        CHECK(message.find("from host") != std::string::npos);
        CHECK(message.find("Update '" + id + "'") != std::string::npos);
        CHECK(message.find("Disable") == std::string::npos);
    }
}

// Resolve each name independently rather than selecting a compatible clique.
TEST_CASE("Dynamic contract cycles can reject every provider", "[plugins][contracts]")
{
    const PluginContractResolution result = resolve_plugin_contracts({
        {"a", {{"fixture.a", 2}, {"fixture.b", 1}}, std::nullopt, false},
        {"b", {{"fixture.b", 2}, {"fixture.c", 1}}, std::nullopt, false},
        {"c", {{"fixture.c", 2}, {"fixture.a", 1}}, std::nullopt, false}});
    CHECK(result.incompatible.size() == 3);
    CHECK(result.contracts.size() == 3);
    for (const auto &[name, entry] : result.contracts) CHECK(entry.version == 2);
}

TEST_CASE("Package shared contracts parse literal names and reject invalid versions", "[plugins][contracts][repository]")
{
    const std::string prefix = "[plugin]\npackage_version=1\nslicer_version=1\n" + plugin_types_abi;
    for (const std::string &section : {std::string(""), std::string("[contracts]\nfixture.payload=1\n"),
             std::string("[contracts]\nfixture.payload=0\n"), std::string("[contracts]\nslic3r_plugin_types.h=1\n"),
             std::string("[contracts]\nfixture.payload=1\nfixture.payload=2\n")}) {
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + section, metadata, error));
        CHECK(metadata.compatibility.compatible() == (section.empty() || section == "[contracts]\nfixture.payload=1\n"));
        if (!metadata.compatibility.compatible()) {
            CHECK(metadata.compatibility.message().find("Section [contracts]") != std::string::npos);
            CHECK(metadata.compatibility.message().find("Section [abi]") == std::string::npos);
        }
    }
}

// Check the additive extrusion contract without changing public structure sizes or the two legacy flag bits.
TEST_CASE("Extrusion rotation publishes minor 1.1 and refuses later requirements",
          "[plugins][abi][rotation]")
{
    const auto &contracts = host_plugin_api_contracts();
    const auto found = std::find_if(contracts.begin(), contracts.end(),
        [](const PluginApiRequirement &entry) { return entry.header == "slic3r_extrusion_entity.h"; });
    REQUIRE(found != contracts.end());
    CHECK(found->version.major == 1);
    CHECK(found->version.minor == 1);
    for (const char *version : {"1.0", "1.1", "1.2"}) {
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(std::string("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n"
            "[abi]\nslic3r_plugin_types.h=") + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) + "." +
            std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR) +
            "\nslic3r_extrusion_entity.h=" + version + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == (std::string(version) != "1.2"));
    }
}

TEST_CASE("Package ABI diagnostics identify the manifest section key and invalid value", "[plugins][abi][repository]")
{
    const std::string declaration = GENERATE(std::string(""),
        std::string("[abi]\n"),
        std::string("[abi]\nslic3r_plugin_types.h=bad.version\n"),
        plugin_types_abi + plugin_types_abi_line);
    const boost::filesystem::path path = boost::filesystem::temp_directory_path() /
        boost::filesystem::unique_path("plugin-version-%%%%-%%%%.ini");
    {
        boost::nowide::ofstream stream(path.string());
        stream << "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" << declaration;
    }
    PluginPackageMetadata metadata;
    std::string error;
    const bool parsed = read_plugin_package_metadata(path.string(), metadata, error);
    boost::filesystem::remove(path);
    REQUIRE(parsed);
    const std::string diagnostic = metadata.compatibility.message();
    CHECK(diagnostic.find(path.string()) != std::string::npos);
    CHECK(diagnostic.find("[abi]") != std::string::npos);
    CHECK(diagnostic.find("slic3r_plugin_types.h") != std::string::npos);
    if (declaration.empty())
        CHECK(diagnostic.find("Missing [abi] section") != std::string::npos);
    if (declaration.find("bad.version") != std::string::npos) {
        CHECK(diagnostic.find("bad.version") != std::string::npos);
        CHECK(diagnostic.find("major.minor") != std::string::npos);
    }
    if (declaration == plugin_types_abi + plugin_types_abi_line) {
        CHECK(diagnostic.find("line 6") != std::string::npos);
        CHECK(diagnostic.find(plugin_types_abi_line.substr(0, plugin_types_abi_line.size() - 1)) != std::string::npos);
    }
}

TEST_CASE("Package ABI uses literal header names and ignores the build version", "[plugins][abi][repository]")
{
    for (const std::string &slicer : {std::string("1.0.0"), std::string("9999.0.0")}) {
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=" + slicer +
            "\n" + plugin_types_abi + "steps/slic3r_step_post_perimeter.h=2.0\nfuture.h=0.0\n", metadata, error));
        CHECK(metadata.compatibility.compatible());
        REQUIRE(metadata.abi.size() == 3);
        CHECK(metadata.abi[1].header == "steps/slic3r_step_post_perimeter.h");
        CHECK(metadata.slicer_version == slicer);
    }
}

// Reject the old major and a newer minor for either perimeter boundary.
TEST_CASE("Perimeter boundaries require the typed package ABI", "[plugins][abi][repository]")
{
    const std::string header = GENERATE(std::string("pre_perimeter"), std::string("post_perimeter"));
    const std::string version = GENERATE(std::string("1.0"), std::string("1.1"), std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_" + header + ".h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Require the typed post-slicing major without accepting a future minor.
TEST_CASE("Post-slicing requires the typed package ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("1.0"), std::string("1.1"), std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_post_slicing.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Check that the package manifest selects the version with the explicit call.
TEST_CASE("Surface generation package requirements select the explicit callback ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("1.0"), std::string("1.1"), std::string("1.2"),
                                         std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_surface_generation.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Require the typed-only finalization layout at its current major and minor.
TEST_CASE("Finalize slicing accepts only current package requirements", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("2.0"), std::string("2.1"), std::string("3.0"), std::string("3.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_finalize_slicing.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "3.0"));
}

// Require the typed layer-height major without accepting a future minor.
TEST_CASE("Layer height requires the typed package ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("1.0"), std::string("1.1"), std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_layer_height.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Parse test-owned package descriptions against the compiled header-version table without loading plugin code.
TEST_CASE("Orchestrator package requirements accept 6.0 and reject other versions", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("3.5"), std::string("4.0"), std::string("4.1"),
                                         std::string("5.0"), std::string("5.1"), std::string("5.2"),
                                         std::string("6.0"), std::string("6.1"), std::string("7.0"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "slic3r_orchestrator.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "6.0"));
}

// Check additive data-tree requirements against the host's compiled version table.
TEST_CASE("Data tree package requirements accept 5.1 through 5.7 and reject 5.8", "[plugins][abi][data-tree]")
{
    const std::string version = GENERATE(std::string("5.1"), std::string("5.2"), std::string("5.3"),
        std::string("5.4"), std::string("5.5"), std::string("5.6"), std::string("5.7"), std::string("5.8"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "slic3r_data_tree.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version != "5.8"));
}

TEST_CASE("Package ABI rejects missing invalid and conflicting requirements", "[plugins][abi][repository]")
{
    const std::string abi = GENERATE(std::string(""), std::string("[abi]\n"),
        std::string("[abi]\nslic3r_plugin_types.h=0.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=2.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=2.4\n"),
        std::string("[abi]\nslic3r_plugin_types.h=3.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=4.2\n"),
        std::string("[abi]\nslic3r_plugin_types.h=5.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=5.1\n"),
        std::string("[abi]\nslic3r_plugin_types.h=6.0\nslic3r_orchestrator.h=5.1\n"),
        std::string("[abi]\nslic3r_plugin_types.h=8.0\n"),
        "[abi]\nslic3r_plugin_types.h=" + std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) + "." +
            std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR + 1) + "\n",
        plugin_types_abi + "future.h=1.0\n",
        plugin_types_abi + plugin_types_abi_line,
        std::string("[abi]\nslic3r_plugin_types.h=1.0.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=-1.0\n"),
        std::string("[abi]\nslic3r_plugin_types.h=65536.0\n"));
    PluginPackageMetadata metadata;
    std::string error;
    parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" + abi, metadata, error);
    CHECK(metadata.compatibility.status == PluginApiCompatibilityStatus::Incompatible);
    CHECK_FALSE(metadata.compatibility.message().empty());
}

TEST_CASE("Clipper 2.2 rejects 1.x and future minors", "[plugins][abi][clipper]")
{
    // The 2.x union takes a fill rule. Version 2.2 includes native polygon operations and ring detours.
    const std::vector<PluginApiRequirement> &host = host_plugin_api_contracts();
    const std::vector<PluginApiRequirement>::const_iterator clipper = std::find_if(host.begin(), host.end(),
        [](const PluginApiRequirement &contract) { return contract.header == "slic3r_clipper.h"; });
    REQUIRE(clipper != host.end());
    CHECK(clipper->version.major == 2);
    CHECK(clipper->version.minor == 2);

    for (const char *version : {"1.0", "1.3", "1.65535"}) {
        PluginPackageMetadata metadata;
        std::string error;
        parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
            plugin_types_abi + "slic3r_clipper.h=" + version + "\n", metadata, error);
        CHECK(metadata.compatibility.status == PluginApiCompatibilityStatus::Incompatible);
        CHECK(metadata.compatibility.message().find("slic3r_clipper.h") != std::string::npos);
    }
    // Earlier minors remain compatible; packages requiring new functions from future minors do not.
    for (const char *version : {"2.0", "2.1", "2.2", "2.3", "2.4"}) {
        PluginPackageMetadata current;
        std::string error;
        REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
            plugin_types_abi + "slic3r_clipper.h=" + version + "\n", current, error));
        const std::string required_version(version);
        CHECK(current.compatibility.compatible() == (required_version != "2.3" && required_version != "2.4"));
    }
}

TEST_CASE("Volume API 3.0 includes NoTravel and rejects older majors and future minors", "[plugins][abi][volume]")
{
    const std::vector<PluginApiRequirement> &host = host_plugin_api_contracts();
    const std::vector<PluginApiRequirement>::const_iterator volume = std::find_if(host.begin(), host.end(),
        [](const PluginApiRequirement &contract) { return contract.header == "slic3r_volume.h"; });
    REQUIRE(volume != host.end());
    CHECK(volume->version.major == 3);
    CHECK(volume->version.minor == 0);

    for (const char *version : {"1.0", "1.2", "1.65535", "2.0", "2.1", "2.2", "2.3"}) {
        PluginPackageMetadata metadata;
        std::string error;
        parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
            plugin_types_abi + "slic3r_volume.h=" + version + "\n", metadata, error);
        CHECK(metadata.compatibility.status == PluginApiCompatibilityStatus::Incompatible);
        CHECK(metadata.compatibility.message().find("slic3r_volume.h") != std::string::npos);
    }
    // Admit the current major and minor, not a future minor.
    for (const char *version : {"3.0", "3.1"}) {
        PluginPackageMetadata current;
        std::string error;
        REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
            plugin_types_abi + "slic3r_volume.h=" + version + "\n", current, error));
        CHECK(current.compatibility.compatible() == (std::string_view(version) == "3.0"));
    }
}

// Require the typed slicing major without accepting a future minor.
TEST_CASE("Slicing requires the typed package ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("1.0"), std::string("1.1"), std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_slicing.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Accept only the supported major and minor for the support batch.
TEST_CASE("Support requires the typed package ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("1.3"), std::string("1.4"), std::string("2.0"), std::string("2.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_support.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "2.0"));
}

// Accept only the supported major and minor for the indexed toolpath batch.
TEST_CASE("Support toolpath requires the typed package ABI", "[plugins][abi][repository]")
{
    const std::string version = GENERATE(std::string("2.0"), std::string("2.1"), std::string("3.0"), std::string("3.1"));
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=2.7.63.0\n" +
        plugin_types_abi + "steps/slic3r_step_support_toolpath.h=" + version + "\n", metadata, error));
    CHECK(metadata.compatibility.compatible() == (version == "3.0"));
}

TEST_CASE("DLL and package validators share the same contract registry", "[plugins][abi][loader]")
{
    const std::vector<PluginApiRequirement> &host = host_plugin_api_contracts();
    std::vector<slic3r_major_minor_version> table;
    for (const PluginApiRequirement &contract : host)
        table.push_back(contract.version);
    CHECK(validate_plugin_api_table(table).compatible());
    CHECK(validate_plugin_api_requirements(host).compatible());
    table.resize(1);
    CHECK(validate_plugin_api_table(table).compatible());
    table.resize(host.size() + 10);
    CHECK(validate_plugin_api_table(table).compatible());
    table.back() = {1, 0};
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {0, 0});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR});
    CHECK(validate_plugin_api_table(table).compatible());
    table.assign(1, {4, 2});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {3, 0});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {2, 0});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {2, 4});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {6, 0});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {5, 0});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {5, 1});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table.assign(1, {SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR + 1});
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    CHECK(PluginPackageMetadata{}.compatibility.status == PluginApiCompatibilityStatus::NotChecked);
}

// Check that the call-context requirement is accepted both in package metadata and in the binary API table.
TEST_CASE("Plugin call context has an independent 1.0 ABI", "[plugins][abi]")
{
    std::vector<slic3r_major_minor_version> table(SLIC3R_PLUGIN_API_COUNT);
    table[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {
        SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
    table[SLIC3R_PLUGIN_API_PLUGIN_CALL_CONTEXT] = {1, 0};
    CHECK(validate_plugin_api_table(table).compatible());
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "slic3r_plugin_call_context.h=1.0\n", metadata, error));
    CHECK(metadata.compatibility.compatible());
}

TEST_CASE("Pipeline interface has an independent 1.0 ABI", "[plugins][abi][pipeline-v2]")
{
    static_assert(SLIC3R_PLUGIN_API_PIPELINE_INTERFACE == 63);
    std::vector<slic3r_major_minor_version> table(SLIC3R_PLUGIN_API_COUNT);
    table[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {
        SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
    table[SLIC3R_PLUGIN_API_PIPELINE_INTERFACE] = {1, 0};
    CHECK(validate_plugin_api_table(table).compatible());
    table[SLIC3R_PLUGIN_API_PIPELINE_INTERFACE] = {1, 1};
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    table[SLIC3R_PLUGIN_API_PIPELINE_INTERFACE] = {2, 0};
    CHECK_FALSE(validate_plugin_api_table(table).compatible());
    PluginPackageMetadata metadata;
    std::string error;
    REQUIRE(parse_plugin_package_metadata("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "slic3r_pipeline_interface.h=1.0\n", metadata, error));
    CHECK(metadata.compatibility.compatible());
}

// Check version negotiation through the static id table and the package manifest.
TEST_CASE("Perimeter module interface has an independent 2.0 ABI", "[plugins][abi][perimeter]")
{
    static_assert(SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE == 64);
    std::vector<slic3r_major_minor_version> table(SLIC3R_PLUGIN_API_COUNT);
    table[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {
        SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
    const std::string prefix = "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "slic3r_perimeter_generation_module.h=";
    for (const slic3r_major_minor_version version : {slic3r_major_minor_version{1, 0}, {1, 1}, {2, 0}, {2, 1}}) {
        const bool expected = version.major == 2 && version.minor == 0;
        table[SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE] = version;
        CHECK(validate_plugin_api_table(table).compatible() == expected);
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + std::to_string(version.major) + "." +
            std::to_string(version.minor) + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == expected);
    }
}

// Check that only versions supported by the new additive slot are accepted.
TEST_CASE("Infill services have independent 1.0 ABIs", "[plugins][abi][infill]")
{
    static_assert(SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER == 66);
    std::vector<slic3r_major_minor_version> table(SLIC3R_PLUGIN_API_COUNT);
    table[SLIC3R_PLUGIN_API_PLUGIN_TYPES] = {
        SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR, SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR};
    const bool pattern = GENERATE(false, true);
    const auto slot = pattern ? SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE : SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER;
    const std::string prefix = "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + (pattern ? "slic3r_infill_pattern.h=" : "slic3r_infill_recipe_modifier.h=");
    for (const slic3r_major_minor_version version : {slic3r_major_minor_version{1, 0}, {1, 1}, {2, 0}}) {
        const bool expected = version.major == 1 && version.minor == 0;
        table[slot] = version;
        CHECK(validate_plugin_api_table(table).compatible() == expected);
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + std::to_string(version.major) + "." +
            std::to_string(version.minor) + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == expected);
    }
}

// Verify that changed island callbacks require the same major.
TEST_CASE("Perimeter 2.0 rejects legacy island callbacks", "[plugins][abi][perimeter]")
{
    const std::string prefix = "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "steps/slic3r_step_perimeter.h=";
    for (const char *version : {"1.0", "1.1", "1.2", "2.0", "2.1"}) {
        CAPTURE(version);
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + version + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == (std::string_view(version) == "2.0"));
    }
}

// Refuse callers whose emission callbacks lack the island permission.
TEST_CASE("Infill 3.0 refuses old emission callbacks", "[plugins][abi][infill]")
{
    const std::string prefix = "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "steps/slic3r_step_infill.h=";
    for (const char *version : {"1.0", "2.0", "2.1", "2.2", "3.0", "3.1"}) {
        CAPTURE(version);
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + version + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == (std::string_view(version) == "3.0"));
    }
}

// Require a typed batch and reject old majors and future minors.
TEST_CASE("Layer extrusion edit requires the typed package ABI", "[plugins][abi][layer-extrusion-edit]")
{
    const std::string prefix = "[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n" +
        plugin_types_abi + "steps/slic3r_step_layer_extrusion_edit.h=";
    for (const char *version : {"1.0", "1.1", "1.2", "1.3", "2.0", "2.1"}) {
        CAPTURE(version);
        PluginPackageMetadata metadata;
        std::string error;
        REQUIRE(parse_plugin_package_metadata(prefix + version + "\n", metadata, error));
        CHECK(metadata.compatibility.compatible() == (std::string_view(version) == "2.0"));
    }
}

TEST_CASE("Volume, run context, call context and clipper headers compile as C", "[plugins][abi][c-headers]")
{
    REQUIRE(test_plugin_api_headers_c() == 1);
}

TEST_CASE("Fan policy and timing declare independent public ABI requirements", "[plugins][abi][fan-policy]")
{
    for (const char *header : {"slic3r_fan_policy.h", "slic3r_printing_layer_time.h"}) {
        INFO(header);
        PluginPackageMetadata metadata;
        std::string error;
        const std::string prefix = std::string("[plugin]\npackage_version=1.0.0\nslicer_version=1.0.0\n[abi]\nslic3r_plugin_types.h=") +
            std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MAJOR) + "." +
            std::to_string(SLIC3R_PLUGIN_API_PLUGIN_TYPES_MINOR) + "\n" + header + "=";
        const std::string major = std::string(header) == "slic3r_fan_policy.h" ? "2" : "1";
        REQUIRE(parse_plugin_package_metadata(prefix + major + ".0\n", metadata, error));
        CHECK(metadata.compatibility.compatible());
        REQUIRE(parse_plugin_package_metadata(prefix + major + ".1\n", metadata, error));
        CHECK_FALSE(metadata.compatibility.compatible());
        const std::string incompatible_major = major == "2" ? "1" : "2";
        REQUIRE(parse_plugin_package_metadata(prefix + incompatible_major + ".0\n", metadata, error));
        CHECK_FALSE(metadata.compatibility.compatible());
    }
}
