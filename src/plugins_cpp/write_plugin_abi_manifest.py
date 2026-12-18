"""Build version.ini from immutable header and shared-contract requirements.

Native records use independent bounded delimiters and the same include guards
as runtime exports. Python requirements come from the selected-header analyzer.
Every input is validated before an atomic manifest publication; no plugin code
is imported or loaded.

    main()
        --binary: read_binary_abi() and read_binary_contracts() call parse_binary_*()
        --abi: read_ini_contracts() (base, then analyzer) and read_ini_abi() call parse_ini_*()
        ConfigParser.write() writes [abi] and [contracts] to a temporary file.
        main() closes the temporary file and replaces the output with it.
    assemble_plugin.py calls the parse_*() functions on in-memory data.
"""
from __future__ import annotations
import argparse
import configparser
from pathlib import Path
import re

BEGIN = b"SLIC3R_ABI_MANIFEST_V1_BEGIN\n"
END = b"SLIC3R_ABI_MANIFEST_V1_END\n\0"
CONTRACT_BEGIN = b"SLIC3R_CONTRACT_MANIFEST_V1_BEGIN\n"
CONTRACT_END = b"SLIC3R_CONTRACT_MANIFEST_V1_END\n\0"
MAX_RECORD = 1024 * 1024

def read_binary_contracts(path: Path) -> dict[str, int]:
    """Read the optional guarded contract record without executing package code."""
    return parse_binary_contracts(path.read_bytes())

def parse_binary_contracts(data: bytes) -> dict[str, int]:
    """Return shared interface versions, or {} without a record; reject bad or repeated records."""
    if CONTRACT_BEGIN not in data:
        return {}
    if data.count(CONTRACT_BEGIN) != 1:
        raise ValueError("Expected exactly one contract metadata record")
    start = data.index(CONTRACT_BEGIN) + len(CONTRACT_BEGIN)
    stop = data.find(CONTRACT_END, start, start + MAX_RECORD)
    if stop < 0:
        raise ValueError("Truncated or oversized contract metadata record")
    result = {}
    for line in data[start:stop].decode("ascii").splitlines():
        match = re.fullmatch(r"([a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)+)=([0-9]+)", line)
        if not match or match[1] in result or not 0 < int(match[2]) <= 0xffffffff:
            raise ValueError(f"Duplicate or invalid contract entry: {line}")
        result[match[1]] = int(match[2])
    return result

def read_ini_contracts(path: Path) -> dict[str, int]:
    """Read [contracts] from a manifest or analyzer file, returning {} if unreadable or absent."""
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    config.read(path, encoding="utf-8")
    return parse_ini_contracts(dict(config.items("contracts")) if config.has_section("contracts") else {})

def parse_ini_contracts(section: dict[str, str]) -> dict[str, int]:
    """Validate shared interface names and parse ASCII-digit versions in 1..4294967295."""
    result = {}
    for name, value in section.items():
        if not re.fullmatch(r"[a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)+", name) or not re.fullmatch(r"[0-9]+", value) or not 0 < int(value) <= 0xffffffff:
            raise ValueError(f"Invalid contract entry: {name}={value}")
        result[name] = int(value)
    return result

def read_binary_abi(path: Path) -> dict[str, tuple[int, int]]:
    """Read the header versions required by a single native image."""
    return parse_binary_abi(path.read_bytes())

def parse_binary_abi(data: bytes) -> dict[str, tuple[int, int]]:
    """Return the header versions from exactly one well-formed native record."""
    if data.count(BEGIN) != 1:
        raise ValueError("Expected exactly one ABI metadata record")
    start = data.index(BEGIN) + len(BEGIN)
    stop = data.find(END, start, start + MAX_RECORD)
    if stop < 0:
        raise ValueError("Truncated or oversized ABI metadata record")
    result = {}
    for line in data[start:stop].decode("ascii").splitlines():
        match = re.fullmatch(r"([A-Za-z0-9_/]+\.h)=([0-9]+)[uUlL]*\.([0-9]+)[uUlL]*", line)
        if not match:
            raise ValueError(f"Invalid ABI record entry: {line}")
        name, major, minor = match.groups()
        if name in result or max(int(major), int(minor)) > 65535:
            raise ValueError(f"Duplicate or invalid ABI entry: {name}")
        result[name] = (int(major), int(minor))
    return result

def read_ini_abi(path: Path) -> dict[str, tuple[int, int]]:
    """Read the header versions selected by the Python analyzer."""
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    with path.open(encoding="utf-8") as stream:
        config.read_file(stream)
    return parse_ini_abi(dict(config["abi"]))

def parse_ini_abi(section: dict[str, str]) -> dict[str, tuple[int, int]]:
    """Validate and convert each header version value to a pair of unsigned 16-bit integers."""
    result = {}
    for name, value in section.items():
        if not re.fullmatch(r"[0-9]+\.[0-9]+", value):
            raise ValueError(f"Invalid ABI version: {name}")
        version = tuple(map(int, value.split(".")))
        if max(version) > 65535:
            raise ValueError(f"ABI version out of range: {name}")
        result[name] = version
    return result

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--abi", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    versions = read_binary_abi(args.binary) if args.binary else {}
    contracts = read_binary_contracts(args.binary) if args.binary else {}
    if args.abi:
        for name, version in read_ini_contracts(args.base).items():
            if name in contracts and contracts[name] != version:
                raise ValueError(f"Conflicting contract version: {name}")
            contracts[name] = version
    if args.abi:
        for name, version in read_ini_contracts(args.abi).items():
            if name in contracts and contracts[name] != version:
                raise ValueError(f"Conflicting contract version: {name}")
            contracts[name] = version
        for name, version in read_ini_abi(args.abi).items():
            old = versions.get(name)
            if old and old != (0, 0) and version != (0, 0) and old[0] != version[0]:
                raise ValueError(f"Conflicting ABI major: {name}")
            versions[name] = max(old or (0, 0), version)
    if versions.get("slic3r_plugin_types.h", (0, 0))[0] == 0:
        raise ValueError("Missing mandatory vtable ABI")
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    with args.base.open(encoding="utf-8") as stream:
        config.read_file(stream)
    config["abi"] = {name: f"{v[0]}.{v[1]}" for name, v in sorted(versions.items()) if v != (0, 0)}
    config["contracts"] = {name: str(version) for name, version in sorted(contracts.items())}
    # Write only once every input has been validated, then atomically publish.
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as stream:
        config.write(stream)
    temporary.replace(args.output)

if __name__ == "__main__":
    main()
