// Shared ABI registry and package manifest reader. Both native loading and the
// package manager use the same named contracts; slicer_version is descriptive.
// An unread remote package is NotChecked. Once read, missing or invalid ABI
// metadata is Incompatible, never an implicit promise of compatibility.
#ifndef slic3r_PluginApiCompatibility_hpp_
#define slic3r_PluginApiCompatibility_hpp_

#include <optional>
#include <map>
#include <string>
#include <vector>
#include "libslic3r/Api/plugin/c/slic3r_plugin_types.h"

namespace Slic3r {
struct PluginApiRequirement {
    std::string header;
    slic3r_major_minor_version version{};
};
enum class PluginApiCompatibilityStatus { NotChecked, Compatible, Incompatible };
struct PluginApiIssue {
    std::string header;
    slic3r_major_minor_version required{};
    std::optional<slic3r_major_minor_version> available;
    std::string detail;
};
struct PluginApiCompatibility {
    PluginApiCompatibilityStatus status = PluginApiCompatibilityStatus::NotChecked;
    std::vector<PluginApiIssue> issues;
    // Combine diagnostics for logs/tooltips without discarding structured data.
    std::string message() const;
    bool compatible() const { return status == PluginApiCompatibilityStatus::Compatible; }
};
struct PluginPackageMetadata {
    std::string package_version;
    std::string slicer_version;
    std::vector<PluginApiRequirement> abi;
    std::map<std::string, uint32_t> contracts;
    PluginApiCompatibility compatibility;
};

enum class ContractSourceKind { Host, Builtin, Manifest, Runtime };
struct ContractSource {
    // Host: empty; Builtin: plugin ID; Manifest: package ID. Runtime uses a
    // package ID in resolution/loading or the plugin ID during initialization.
    std::string plugin_id;
    ContractSourceKind kind = ContractSourceKind::Manifest;
};
struct ResolvedPluginContract {
    uint32_t version = 0;
    std::vector<ContractSource> sources;
};
using PluginContractTable = std::map<std::string, ResolvedPluginContract>;
struct PluginContractDeclaration {
    std::string plugin_id;
    std::map<std::string, uint32_t> manifest;
    std::optional<std::map<std::string, uint32_t>> runtime;
    bool initialization_failed = false;
};
struct PluginContractResolution {
    PluginContractTable contracts;
    std::map<std::string, std::string> incompatible;
};

// Keep host/requested-built-in seeds authoritative, then resolve maxima for
// unseeded names over the complete selected package set, including failures.
// Rejections never shrink the source set; the caller filters built-ins by intent.
PluginContractResolution resolve_plugin_contracts(const std::vector<PluginContractDeclaration> &active,
                                                 const PluginContractTable &seeds = {});
// Validate names, positive versions and separation from host-owned static names.
std::string validate_plugin_contracts(const std::map<std::string, uint32_t> &contracts);

// Numeric order matches the public DLL table. Names remain stable in INI files.
const std::vector<PluginApiRequirement> &host_plugin_api_contracts();
// Require the vtable contract, ignore 0.0 entries, and compare named contracts.
PluginApiCompatibility validate_plugin_api_requirements(const std::vector<PluginApiRequirement> &requirements);
// Adapt the dense DLL export to the same validator without indexing past host data.
PluginApiCompatibility validate_plugin_api_table(const std::vector<slic3r_major_minor_version> &versions);
// Read the plugin identity and ABI together. Invalid ABI is retained in the
// result; false means the INI/identity itself could not be read. No code is loaded.
bool read_plugin_package_metadata(const std::string &path, PluginPackageMetadata &metadata, std::string &error);
// Parse in-memory INI text for tools/tests. Header names containing dots are literal.
bool parse_plugin_package_metadata(const std::string &text, PluginPackageMetadata &metadata, std::string &error);
}
#endif
