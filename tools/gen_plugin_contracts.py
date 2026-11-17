"""Validate shared-header contract macros and maintain the SDK's guarded list.

Each contract is one function-like macro definition:
    /* Protect the example payload's layout and field meanings. */
    #define SLIC3R_PLUGIN_CONTRACT_EXAMPLE_PAYLOAD(F) F("example.payload", 1)
SLIC3R_CONTRACT_NAME and SLIC3R_CONTRACT_VERSION extract its two literals.
Including its header selects the contract for the runtime export and offline
record. Other definitions with this prefix and `// @contract` comments are invalid.
Only SLIC3R_PLUGIN_CONTRACT_ENTRY in slic3r_plugin_register_version.h is exempt.
Immediately before the definition, a nonempty adjacent comment explains which
payload layouts and meanings the version protects. Blank separators and empty
comments do not satisfy that rule.
The committed include has no versions of its own, so external SDK users use the
versions of the headers they compile against.
The SDK root includes C and C++ payload headers. --package-root scans a package's
own headers instead and rejects names or suffixes already supplied by the SDK.

    main()
        scan() validates function-like definitions and static-name collisions
        render() orders unique contracts for --write or --check
"""
import argparse
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
NAME = r"[a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)+"


def has_protection_comment(lines, index):
    """Check for adjacent explanatory text in a line-comment or block-comment group."""
    if index == 0:
        return False
    previous = lines[index - 1].strip()
    if previous.startswith("//"):
        if previous[2:].strip().startswith("@contract"):
            return False
        text = []
        for line in reversed(lines[:index]):
            line = line.strip()
            if not line.startswith("//"):
                break
            content = line[2:].strip(" /\t")
            if content and not content.startswith("@contract"):
                text.append(content)
        return bool(text)
    if previous.endswith("*/"):
        prefix = "\n".join(lines[:index]).rstrip()
        opening = prefix.rfind("/*")
        if opening >= 0:
            content = prefix[opening + 2:-2]
            return "*/" not in content and any(line.strip(" *\t") for line in content.splitlines())
    return False


def scan(root, static_entries):
    """Return sorted unique contracts; reject ambiguous macros and declarations."""
    static_names = set(re.findall(r'^SLIC3R_PLUGIN_API_VERSION_ENTRY\([A-Z0-9_]+,\s*"([^"]+)"\)',
                                 static_entries.read_text(encoding="utf-8"), re.MULTILINE))
    contracts, suffixes = {}, {}
    paths = list(root.rglob("*.h")) + list(root.rglob("*.hpp"))
    for path in sorted(set(paths)):
        lines = path.read_text(encoding="utf-8").splitlines()
        static_header = any(re.match(r"[ \t]*#[ \t]*define[ \t]+SLIC3R_PLUGIN_API_\w+_MAJOR\b", line) for line in lines)
        for index, line in enumerate(lines):
            if "@contract" in line:
                raise ValueError(f"{path}:{index + 1}: invalid contract declaration")
            definition = re.match(r"[ \t]*#[ \t]*define[ \t]+SLIC3R_PLUGIN_CONTRACT_(\w+)\b", line)
            if not definition:
                continue
            if definition[1] == "ENTRY" and path.name == "slic3r_plugin_register_version.h":
                continue
            if static_header:
                raise ValueError(f"{path}:{index + 1}: a statically versioned header cannot declare a dynamic contract")
            match = re.fullmatch(
                r'[ \t]*#[ \t]*define[ \t]+SLIC3R_PLUGIN_CONTRACT_(\w+)\([ \t]*F[ \t]*\)[ \t]+F[ \t]*\([ \t]*"([^"]*)"[ \t]*,[ \t]*([0-9]+)[ \t]*\)[ \t]*', line)
            if not match:
                raise ValueError(f"{path}:{index + 1}: invalid contract declaration")
            if not has_protection_comment(lines, index):
                raise ValueError(f"{path}:{index + 1}: a contract needs a comment above it saying what its version protects")
            macro_suffix, name, value = match.groups()
            version = int(value)
            if not re.fullmatch(NAME, name) or not 0 < version <= 0xffffffff or name in static_names:
                raise ValueError(f"{path}:{index + 1}: invalid or static contract {name}={value}")
            suffix = name.upper().replace(".", "_")
            if macro_suffix != suffix:
                raise ValueError(f"{path}:{index + 1}: contract macro suffix must match name")
            if name in contracts and contracts[name] != version:
                raise ValueError(f"{path}:{index + 1}: conflicting contract versions: {name}")
            if suffix in suffixes and suffixes[suffix] != name:
                raise ValueError(f"{path}:{index + 1}: conflicting contract macro: {suffix}")
            contracts[name], suffixes[suffix] = version, name
    return dict(sorted(contracts.items()))


def render(contracts, sdk=True):
    """Produce a repeatable include evaluated after the package's public headers."""
    lines = ["/* Generated by tools/gen_plugin_contracts.py. Define SLIC3R_PLUGIN_CONTRACT_ENTRY",
             "   before inclusion; only headers already included contribute entries. */"]
    if sdk:
        lines.append(f"#define SLIC3R_PLUGIN_SDK_CONTRACT_COUNT {len(contracts)}")
    for name in contracts:
        suffix = name.upper().replace(".", "_")
        lines += [f"#ifdef SLIC3R_PLUGIN_CONTRACT_{suffix}",
                  f'SLIC3R_PLUGIN_CONTRACT_ENTRY({suffix})', "#endif"]
    return "\n".join(lines) + "\n"


def main():
    """Write or check the SDK include, optionally printing the tooling catalogue."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT / "src/libslic3r/Api/plugin")
    parser.add_argument("--package-root", type=Path, help="Scan package headers instead of the SDK; requires --output")
    parser.add_argument("--static-entries", type=Path, default=ROOT / "src/libslic3r/Api/plugin/c/slic3r_plugin_api_version_entries.inc")
    parser.add_argument("--output", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--write", action="store_true")
    mode.add_argument("--check", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    sdk = scan(args.root, args.static_entries)
    contracts = sdk
    if args.package_root is not None:
        if args.output is None:
            parser.error("--package-root requires --output")
        contracts = scan(args.package_root, args.static_entries)
        sdk_suffixes = {name.upper().replace(".", "_") for name in sdk}
        for name in contracts:
            if name in sdk or name.upper().replace(".", "_") in sdk_suffixes:
                parser.error(f"Package contract collides with SDK name or suffix: {name}")
    if args.output is None:
        args.output = ROOT / "src/libslic3r/Api/plugin/c/slic3r_plugin_contract_entries.inc"
    text = render(contracts, sdk=args.package_root is None)
    if args.write:
        args.output.write_text(text, encoding="utf-8", newline="\n")
    if args.check and (not args.output.exists() or args.output.read_text(encoding="utf-8") != text):
        parser.exit(1, "Contract entries differ; run tools/gen_plugin_contracts.py --write\n")
    if args.json:
        print(json.dumps({"contracts": [{"name": n, "version": v} for n, v in contracts.items()]}))


if __name__ == "__main__":
    main()
