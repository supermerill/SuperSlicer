"""Combine specific native plugin ZIPs for authors distributing one universal ZIP.

    python -B src/plugins_cpp/assemble_plugin.py -o dist demo_1.2_3.0_linux_arm64.zip demo_1.2_3.0_macos_x86_64.zip

Only the named targets appear in dist/demo_1.2_3.0_universal.zip. No build,
network access or plugin execution is needed. All decompressed contents are held
in memory, so they must fit there; the output ZIP is written to disk. The script
uses only the Python standard library and parsers from write_plugin_abi_manifest.py.

To preserve metadata, description.ini and version.ini must match across targets
in every section, explicit key and value. Names are case-sensitive. [DEFAULT]
is an ordinary section: there is no inheritance or value interpolation.

    assemble validates input names and sorts by target; the first target supplies common bytes.
        check_identity checks the id and version fields shared with the image builder.
        read_package checks one specific native library and its metadata.
            read_contents also serves the image builder for native and Python packages.
                add_path indexes both original and installed names, including parents.
                parse_ini preserves case and treats every section as independent.
            check_library compares available versions and requirements with version.ini.
                native_images checks headers and separates Mach-O images by CPU.
                check_windows reads Windows version resources without loading the DLL.
        assemble compares each package's common files and INIs with the first package.
        ZipFile writes a temporary ZIP in the output directory.
        assemble closes it, then replaces the destination; a failure removes the temporary ZIP.
"""
import argparse
import ctypes
import os
from pathlib import Path
import re
import stat
import struct
import tempfile
import zipfile
import zlib

import write_plugin_abi_manifest as manifest


LIBRARIES = {"windows": "plugin.dll", "linux": "plugin.so", "macos": "plugin.dylib"}
SUFFIX = r"[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*"
VERSION = re.compile(rf"([0-9]+(?:\.[0-9]+){{1,3}})(?:-{SUFFIX})?(?:\+{SUFFIX})?")
LOWER = str.maketrans("ABCDEFGHIJKLMNOPQRSTUVWXYZ", "abcdefghijklmnopqrstuvwxyz")
DEVICE = re.compile(r"con|prn|aux|nul|conin\$|conout\$|(?:com|lpt)[1-9¹²³]")


def add_path(index, path, directory):
    """Record a path and its parents in the index, rejecting unsafe names and collisions.

    Allows identical directory references. Uses ASCII case folding; the index may
    already be modified if ValueError is raised.
    """
    parent = ""
    parts = path.split("/")
    for i, part in enumerate(parts):
        lower = part.translate(LOWER)
        if (not part or part.endswith((".", " ")) or re.search(r"[:\\\0]", part)
                or DEVICE.fullmatch(lower.split(".", 1)[0].rstrip(" "))):
            raise ValueError(f"unsafe path {path!r}")
        folder = directory or i < len(parts) - 1
        key = parent + lower
        if key in index and (not folder or index[key] != (part, True)):
            raise ValueError(f"path collision: {path}")
        index[key] = (part, folder)
        parent = key + "/"


def parse_ini(data):
    """Parse UTF-8 INI text with explicit sections and literal key=value lines.

    Strips surrounding spaces, rejects duplicates, and performs no inheritance or
    interpolation.
    """
    sections = {}
    section = None
    for line in data.decode("utf-8").split("\n"):
        line = line.strip()
        if not line or line.startswith(("#", ";")):
            continue
        if line.startswith("["):
            if not line.endswith("]"):
                raise ValueError(f"invalid section: {line}")
            name = line[1:-1].strip()
            if not name or name in sections:
                raise ValueError(f"invalid or duplicate section: {name}")
            section = sections[name] = {}
        else:
            key, sep, value = line.partition("=")
            key = key.strip()
            if section is None or not key or not sep or key in section:
                raise ValueError(f"invalid or duplicate key: {key}")
            section[key] = value.strip()
    return sections


def native_images(data, target):
    """Return all images for the requested CPU, using the header rules of PluginPackageBinary.cpp.

    Raises ValueError or struct.error on a bad format; does not verify that the
    library can load.
    """
    system, cpu = target.split("_", 1)
    arm = cpu == "arm64"
    if system == "linux":
        if (len(data) >= 64 and data.startswith(b"\x7fELF\x02\x01")
                and struct.unpack_from("<H", data, 18)[0] == (183 if arm else 62)):
            return [data]
    elif system == "windows":
        # The DOS header points to the PE signature and optional header.
        offset, = struct.unpack_from("<I", data, 60)
        signature, machine, size, magic = struct.unpack_from("<4sH14xH2xH", data, offset)
        if (data.startswith(b"MZ") and offset >= 64 and signature == b"PE\0\0"
                and machine == (0xaa64 if arm else 0x8664) and magic == 0x20b
                and 112 <= size <= len(data) - offset - 24):
            return [data]
    elif len(data) >= 32:
        expected = 0x0100000c if arm else 0x01000007
        if data.startswith(struct.pack("<II", 0xfeedfacf, expected)):
            return [data]
        # Fat tables are big endian. Validate even unselected slices before using any range.
        magic, count = struct.unpack_from(">II", data)
        if magic in (0xcafebabe, 0xcafebabf) and 1 <= count <= 16:
            entry = struct.Struct(">I4xQQ8x" if magic == 0xcafebabf else ">I4xII4x")
            ranges = []
            images = []
            for i in range(count):
                machine, start, size = entry.unpack_from(data, 8 + i * entry.size)
                end = start + size
                if (start < 8 + count * entry.size or size < 32 or end > len(data)
                        or any(start < b and a < end for a, b in ranges)
                        or struct.unpack_from("<II", data, start) != (0xfeedfacf, machine)):
                    raise ValueError("invalid Mach-O slice")
                ranges.append((start, end))
                if machine == expected:
                    images.append(data[start:end])
            if images:
                return images
    raise ValueError("wrong binary format or CPU")


def check_windows(data, versions, output):
    """On Windows, compare non-empty VERSIONINFO strings of the first translation with versions.

    Reads a temporary copy, ignores missing resources or strings, and raises
    ValueError on mismatch.
    """
    api = ctypes.windll.version
    # Windows requires a filename. Give it only a private copy, never an archive path.
    with tempfile.TemporaryDirectory(dir=output) as directory:
        path = Path(directory, "plugin.dll").resolve()
        path.write_bytes(data)
        size = api.GetFileVersionInfoSizeW(str(path), None)
        if not size:
            return
        buffer = ctypes.create_string_buffer(size)
        if not api.GetFileVersionInfoW(str(path), 0, size, buffer):
            raise ValueError("cannot read VERSIONINFO")
    pointer = ctypes.c_void_p()
    length = ctypes.c_uint()
    args = ctypes.byref(pointer), ctypes.byref(length)
    if api.VerQueryValueW(buffer, r"\VarFileInfo\Translation", *args) and length.value >= 4:
        lang, page = struct.unpack("<HH", ctypes.string_at(pointer, 4))
        for key, expected in zip(("ProductVersion", "SlicerVersion"), versions):
            query = fr"\StringFileInfo\{lang:04x}{page:04x}\{key}"
            if api.VerQueryValueW(buffer, query, *args) and length.value > 1:
                if ctypes.wstring_at(pointer) != expected:
                    raise ValueError(f"VERSIONINFO {key} mismatch")


def check_library(data, target, versions, ini, output):
    """Verify portable version records across the binary and native ABI requirements for the CPU.

    Requires matching versions, a non-zero major for slic3r_plugin_types.h, the same
    major and a sufficient minor for each header used, and equal shared-interface
    versions in version.ini.
    """
    images = native_images(data, target)
    if os.name == "nt" and target.startswith("windows_"):
        check_windows(data, versions, output)
    # PluginBinaryMetadata.hpp stores two fixed-size strings after the magic and format number.
    for match in re.finditer(b"SLIC3R_PLUGIN_V1\x01\0\0\0", data):
        if match.end() + 128 > len(data):
            continue
        fields = struct.unpack_from("<64s64s", data, match.end())
        if all(b"\0" in field for field in fields):
            for field, expected in zip(fields, versions):
                value = field.partition(b"\0")[0]
                if value and value != expected.encode():
                    raise ValueError("embedded version mismatch")

    abi = manifest.parse_ini_abi(ini.get("abi", {}))
    contracts = manifest.parse_ini_contracts(ini.get("contracts", {}))
    if not abi.get("slic3r_plugin_types.h", (0, 0))[0]:
        raise ValueError("version.ini: missing mandatory ABI")
    # The Python bridge may add headers or require a higher minor version of the same major.
    for image in images:
        if manifest.BEGIN in image:
            for name, required in manifest.parse_binary_abi(image).items():
                actual = abi.get(name, (0, 0))
                if required != (0, 0) and (actual[0] != required[0] or actual < required):
                    raise ValueError(f"version.ini: incompatible ABI for {name}")
        for name, version in manifest.parse_binary_contracts(image).items():
            if contracts.get(name) != version:
                raise ValueError(f"version.ini: incompatible contract {name}")


def read_contents(path, identity, target):
    """Check paths and metadata, returning common files, parsed INIs and bin/<target> entries.

    The image builder passes 'universal' when the payload source ends in .py.
    """
    prefix = f"bin/{target}/"
    script = target == "universal"
    library = "plugin.py" if script else LIBRARIES[target.split("_")[0]]
    common, native, source, projected = {}, {}, {}, {}
    with zipfile.ZipFile(path) as archive:
        for item in archive.infolist():
            # zipfile can truncate at NUL or change backslashes before exposing filename.
            name = item.orig_filename
            if name != item.filename:
                raise ValueError(f"invalid ZIP entry {name!r}")
            # Without the UTF-8 flag zipfile decodes as CP437, but the repository reads UTF-8 bytes.
            if not item.flag_bits & 0x800:
                name = name.encode("cp437").decode("utf-8")
            directory = name.endswith("/")
            kind = stat.S_IFMT(item.external_attr >> 16)
            if (kind not in (0, stat.S_IFDIR if directory else stat.S_IFREG)
                    or (not directory and item.external_attr & 0x10) or (directory and item.file_size)
                    or item.compress_type not in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED)):
                raise ValueError(f"invalid ZIP entry {name!r}")
            original = name[:-1] if directory else name
            add_path(source, original, directory)
            data = archive.read(item)
            if not script and name in ("bin/", prefix):
                continue
            private = not script and name.startswith(prefix)
            local = original[len(prefix):] if private else original
            add_path(projected, local, directory)
            root = local.split("/", 1)[0].translate(LOWER)
            # The Python loader prefers a root script named after the package.
            if script and local.translate(LOWER) == identity[0].translate(LOWER) + ".py" and local != library:
                raise ValueError(f"invalid plugin layout: {name}")
            if ((not private and root == "bin") or (root == "plugin.py" and (not script or local != library or directory))
                    or (root in LIBRARIES.values() and (not private or local != library or directory))
                    or (root in ("description.ini", "version.ini", "changelog.json")
                        and (private or local != root or directory))):
                raise ValueError(f"invalid plugin layout: {name}")
            (native if private else common)[name] = data

    # Omit only common parent directories created by their children. Keep empty ones and native trees.
    parents = {name[:i + 1] for name in common for i, char in enumerate(name[:-1]) if char == "/"}
    for parent in parents:
        common.pop(parent, None)

    logical = {}
    for name in ("description.ini", "version.ini"):
        if name not in common:
            raise ValueError(f"missing {name}")
        try:
            logical[name] = parse_ini(common[name])
        except ValueError as error:
            raise ValueError(f"{name}: {error}") from error
    if "vendor" in logical["description.ini"]:
        raise ValueError("description.ini: unexpected vendor section")
    if logical["description.ini"].get("plugin", {}).get("id") != identity[0]:
        raise ValueError("description.ini: id mismatch")
    ini = logical["version.ini"]
    for key, expected in zip(("package_version", "slicer_version"), identity[1:]):
        if ini.get("plugin", {}).get(key) != expected:
            raise ValueError(f"version.ini: {key} mismatch")
    entry = library if script else prefix + library
    if entry not in (common if script else native):
        raise ValueError(f"missing {entry}")
    return common, logical, native


def read_package(path, identity, target, output):
    """Read one specific ZIP and check its binary against the advertised target and versions."""
    common, logical, native = read_contents(path, identity, target)
    prefix = f"bin/{target}/"
    library = LIBRARIES[target.split("_")[0]]
    ini = logical["version.ini"]
    try:
        check_library(native[prefix + library], target, identity[1:], ini, output)
    except (ValueError, struct.error) as error:
        raise ValueError(f"{prefix}{library} / version.ini: {error}") from error
    return common, logical, native


def check_identity(identity, path):
    """Check the id and two versions, using path only to identify errors.

    Versions allow up to 255 characters and signed 32-bit nonnegative numeric
    components. This does not check the tighter limits of native binary records.
    """
    package, version, slicer = identity
    if not re.fullmatch(r"[A-Za-z0-9_-]+(?:\.[A-Za-z0-9_-]+)*", package) or package.endswith(".slicer_version"):
        raise ValueError(f"invalid specific package name: {path}")
    for value in (version, slicer):
        number = VERSION.fullmatch(value)
        if not number or len(value) > 255 or max(map(int, number[1].split("."))) > 2147483647:
            raise ValueError(f"invalid version: {path}")


def assemble(paths, output):
    """Validate target archives of one build, publish the combined ZIP and return its path."""
    if not paths:
        raise ValueError("expected at least one specific package")
    packages = {}
    for path in paths:
        match = re.fullmatch(r"([a-zA-Z0-9_.-]+)_([^_]+)_([^_]+)_((?:windows|linux|macos)_(?:x86_64|arm64))\.zip", path.name)
        if not match:
            raise ValueError(f"invalid specific package name: {path}")
        candidate = match.groups()[:3]
        check_identity(candidate, path)
        if not packages:
            identity = candidate
        elif identity != candidate:
            raise ValueError(f"different builds: {paths[0]} and {path}")
        if match[4] in packages:
            raise ValueError(f"repeated target: {packages[match[4]]} and {path}")
        packages[match[4]] = path

    output.mkdir(parents=True, exist_ok=True)
    natives = {}
    for target, path in sorted(packages.items()):
        try:
            common, logical, native = read_package(path, identity, target, output)
        except (ValueError, OSError, RuntimeError, zipfile.BadZipFile, zlib.error, EOFError) as error:
            raise ValueError(f"{path}: {error}") from error
        if not natives:
            baseline, metadata, source = common, logical, target
        else:
            for name in sorted(common.keys() | baseline.keys()):
                if name in logical:
                    same = logical[name] == metadata[name]
                else:
                    same = common.get(name) == baseline.get(name)
                if not same:
                    raise ValueError(f"{name} missing or different: {source} and {target}")
        natives.update(native)

    destination = output / ("_".join(identity) + "_universal.zip")
    temporary = tempfile.NamedTemporaryFile(dir=output, delete=False)
    try:
        with temporary, zipfile.ZipFile(temporary, "w") as archive:
            for group in (baseline, natives):
                for name, data in sorted(group.items()):
                    entry = zipfile.ZipInfo(name)
                    entry.create_system = 3
                    entry.external_attr = (0o40755 << 16 | 0x10) if name.endswith("/") else 0o100644 << 16
                    archive.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED)
        Path(temporary.name).replace(destination)
    finally:
        Path(temporary.name).unlink(missing_ok=True)
    return destination


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-o", "--output", type=Path, required=True, help="output directory")
    parser.add_argument("packages", type=Path, nargs="+", help="specific native ZIPs")
    args = parser.parse_args()
    try:
        print(assemble(args.packages, args.output))
    except (OSError, ValueError, zipfile.LargeZipFile) as error:
        parser.error(str(error))
