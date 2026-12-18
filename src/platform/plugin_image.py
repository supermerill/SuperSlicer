"""Assemble and verify the plugin part of a distribution from one CMake build.

After gettext compiles translations, the Linux and macOS image scripts copy the
source resources. Overlay removes stray ZIPs, copies the generated defaults and
listed archives into resources/plugins, and writes a macOS record outside the
bundle: JSON [zstd filename, [four SHA-256 hashes]] for the original and
prepared executable, then the original and embedded library. A later failure
does not undo those writes. Check reads the image and record without repairing
them. Both modes compare translations with the compiled source-tree files;
neither copies them.

main: select the build and image paths supplied by the packaging script.
    verify: check prepared binaries, plugin packages and translations.
        image_file: keep checked files inside the extracted tree.
        check_macho: check the executable and its embedded libraries on macOS.
        mac_files: compute the four hashes that verify saves or compares.
        packages: check the build manifest against the producers and defaults.
            check_identity: validate the package id and both versions.
            read_contents: check archive paths, installed names and package metadata.
            check_macho: follow each architecture's dynamic dependencies.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import plistlib
import re
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plugins_cpp"))
from assemble_plugin import LIBRARIES, check_identity, parse_ini, read_contents


MACOS_VERSION = "15.0"


def equal(actual, expected, location):
    """Raise ValueError if the value at location differs from the expected value."""
    if actual != expected:
        raise ValueError(f"{location}: expected {expected!r}, got {actual!r}")


def digest(path):
    """Return a file's SHA-256 hex digest; reject non-files and symlinks at the leaf."""
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Expected regular file: {path}")
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def mac_files(app, built, zstd):
    """Return original and bundled hashes, rejecting extra libraries or a changed copy of zstd."""
    frameworks = app / "Frameworks"
    equal({p.name for p in frameworks.iterdir()}, {zstd.name}, frameworks)
    # Record order: built executable, prepared executable, source zstd, embedded zstd.
    hashes = [digest(path) for path in (built, app / "MacOS" / app.parent.stem, zstd, frameworks / zstd.name)]
    equal(hashes[3], hashes[2], frameworks / zstd.name)
    return hashes


def minimum(text, file):
    """Reject missing macOS deployment minima and slices requiring a newer OS than the distribution."""
    match = re.search(r"\b(?:minos|version)\s+(\d+(?:\.\d+){0,2})\s", text + "\n")
    if not match or not re.search(r"platform\s+(?:MACOS|1)\b|LC_VERSION_MIN_MACOSX", text, re.I):
        raise ValueError(f"{file}: missing macOS deployment minimum")
    version = [int(x) for x in match[1].split(".")]
    maximum = [int(x) for x in MACOS_VERSION.split(".")]
    if version + [0] * (3 - len(version)) > maximum + [0] * (3 - len(maximum)):
        raise ValueError(f"{file}: requires macOS {match[1]}, maximum is {MACOS_VERSION}")


def check_macho(binary, arch, app, plugin=False):
    """Check the requested architecture, slice minima and dependencies.

    Dependencies must resolve inside Contents, or inside the extracted plugin
    directory when plugin=True, except /usr/lib/ and /System/Library/.
    Before copying Homebrew's zstd library, BuildMacOSImage.sh passes app=None
    to check only architectures and deployment minima, not the original links.
    """
    pending = [(binary, arch)]
    allowed = [app.resolve()] if app else []
    if plugin:
        allowed.append(binary.parent.resolve())
    seen = set()
    while pending:
        file, required = pending.pop()
        slices = subprocess.check_output(["lipo", "-archs", file], text=True).split()
        if required not in slices:
            raise ValueError(f"{file}: missing {required}, found {slices}")
        for cpu in slices:
            if (file, cpu) in seen:
                continue
            seen.add((file, cpu))
            label = f"{file} ({cpu})"
            build = subprocess.check_output(["vtool", "-arch", cpu, "-show-build", file], text=True)
            commands = subprocess.check_output(["otool", "-arch", cpu, "-l", file], text=True)
            # Older binaries record the minimum in a separate command omitted by vtool -show-build.
            if "LC_VERSION_MIN_MACOSX" in commands:
                build = "LC_VERSION_MIN_MACOSX" + commands.split("LC_VERSION_MIN_MACOSX", 1)[1]
            minimum(build, label)
            if app is None:
                continue  # Inspect zstd's dependencies only after copying it into the bundle.
            roots = {"@executable_path": app / "MacOS", "@loader_path": file.parent}
            paths = []
            links = []
            for block in commands.split("Load command "):
                cmd = re.search(r"\bcmd (LC_\w+)", block)
                if not cmd or cmd[1] == "LC_ID_DYLIB":
                    continue
                if cmd[1] != "LC_RPATH" and not cmd[1].endswith("_DYLIB"):
                    continue
                field = re.search(r"\b(?:name|path) (.+?) \(offset ", block)
                if not field:
                    raise ValueError(f"{label}: unreadable {cmd[1]} load command: {block.strip()}")
                name = field[1]
                if "libpython" in name.lower() or "python.framework" in name.lower():
                    raise ValueError(f"{label}: Python dependency {name}")
                if name.startswith(("/usr/lib/", "/System/Library/")) and ".." not in Path(name).parts:
                    continue
                if cmd[1] == "LC_RPATH":
                    paths.append(inside(allowed, roots, name, label))
                else:
                    links.append(name)
            for name in links:
                if name.startswith("@rpath/"):
                    # Search the directories declared by this binary's LC_RPATH commands.
                    choices = [(p / name[7:]).resolve() for p in paths]
                else:
                    choices = [inside(allowed, roots, name, label)]
                target = next((p for p in choices if any(r in p.parents for r in allowed) and p.is_file()), None)
                if target is None:
                    raise ValueError(f"{label}: unresolved dependency {name}")
                pending.append((target, cpu))


def inside(allowed, roots, name, label):
    """Resolve a loader or executable path within the permitted directories or raise ValueError."""
    prefix, _, suffix = name.partition("/")
    root = roots.get(prefix)
    if root is not None:
        path = (root / suffix).resolve()
        if any(r in (path, *path.parents) for r in allowed):
            return path
    raise ValueError(f"{label}: external path {name}")


def packages(args):
    """Check id|package version|slicer version|payload path rows against defaults and archives.

    Return a mapping from image filenames to the build files to copy or compare.
    """
    defaults = parse_ini(args.defaults.read_bytes())
    installed, exact = {}, {}
    files = {"default_activated.ini": args.defaults}
    mac = args.platform == "macos"
    if mac:
        for section in defaults:
            for key, value in defaults[section].items():
                if any(x == "python" or x.startswith("python.") for x in (key, value)):
                    raise ValueError(f"Python not allowed in Mac defaults: {key}")
    versions = set()
    ids = set()
    has_scripts = False
    for line in args.manifest.read_text(encoding="utf-8").splitlines():
        package, version, slicer, payload = line.split("|")
        source = Path(payload)
        identity = package, version, slicer
        check_identity(identity, line)
        if package in ids or not source.is_absolute() or not source.is_file():
            raise ValueError(f"Invalid or duplicate package: {line}")
        ids.add(package)
        versions.add(slicer)
        script = source.suffix == ".py"
        has_scripts |= script
        target = "universal" if script else f"{args.platform}_{args.arch}"
        name = f"{package}_{version}_{slicer}_{target}.zip"
        path = args.packages / name
        files[name] = path
        selection = {package: version, package + ".slicer_version": slicer}
        installed.update(selection)
        common, metadata, native = read_contents(path, identity, target)
        pinned = metadata["description.ini"]["plugin"].get("bundled_exact") == "1"
        if package == "python":
            equal(pinned, True, f"{path}: bundled_exact")
            if script or not {"python/slic3r_api.py", "python/slic3r_api_generated.py"} <= common.keys():
                raise ValueError(f"Missing native Python bridge or runtime modules: {path}")
        if pinned:
            exact.update(selection)
        prefix = f"bin/{target}/"
        library = LIBRARIES[args.platform]
        data = common["plugin.py"] if script else native[prefix + library]
        equal(hashlib.sha256(data).hexdigest(), digest(source), path)
        if mac:
            if any(m.startswith("python/") or m.lower().endswith(".py") for m in (*common, *native)):
                raise ValueError(f"Python in Mac package {path}")
            # Rebuild the installed layout so dependencies of plugin.dylib resolve beside it.
            with tempfile.TemporaryDirectory(dir=args.manifest.parent) as work:
                for member, content in native.items():
                    if not member.endswith("/"):
                        dest = Path(work) / member[len(prefix):]
                        dest.parent.mkdir(parents=True, exist_ok=True)
                        dest.write_bytes(content)
                check_macho(Path(work) / library, args.arch, args.image_root / "Contents", plugin=True)
    equal(len(versions), 1, args.manifest)
    if has_scripts and "python" not in ids:
        raise ValueError("Python scripts require the native Python bridge")
    equal(dict(defaults["installed"]), installed, "installed")
    equal(dict(defaults["bundled_exact"]), exact, "bundled_exact")
    for provider, package in defaults["plugin_packages"].items():
        if package not in ids:
            raise ValueError(f"Missing package {package}")
        equal(defaults["activated"][provider], "1", provider)
    return files


def image_file(root, path):
    """Reject links and files reached through a directory outside the image."""
    if path.is_symlink() or not path.is_file() or root.resolve() not in path.resolve().parents:
        raise ValueError(f"Expected regular file within {root}: {path}")
    return path


def verify(args):
    """Validate binaries, update plugin files in overlay mode, then check outputs.

    Overlay mode writes only the macOS record and resources/plugins; a later
    failure does not undo them.
    """
    if not os.access(image_file(args.image_root, args.executable), os.X_OK):
        raise ValueError(f"Missing executable: {args.executable}")
    if args.platform == "linux":
        module = image_file(args.image_root, args.image_root / "bin/OCCTWrapper.so")
        equal(digest(module), digest(args.occt), "OCCTWrapper.so")
        if args.built:
            equal(digest(args.executable), digest(args.built), args.executable)
    elif args.platform == "macos":
        for item in args.image_root.rglob("*"):
            if item.name.lower() in ("python.framework", "python") or item.suffix.lower() == ".py":
                raise ValueError(f"Python runtime in image: {item}")
        app = args.image_root / "Contents"
        plist = image_file(args.image_root, app / "Info.plist")
        equal(plistlib.loads(plist.read_bytes())["LSMinimumSystemVersion"], MACOS_VERSION, "Info.plist")
        check_macho(args.executable, args.arch, app)
        for library in (app / "Frameworks").iterdir():
            check_macho(image_file(args.image_root, library), args.arch, app)
        if args.mode == "overlay":
            hashes = mac_files(app, args.built, args.zstd)
            args.record.write_text(json.dumps([args.zstd.name, hashes]), encoding="utf-8")
        else:
            name, hashes = json.loads(args.record.read_text(encoding="utf-8"))
            if args.built:
                equal(mac_files(app, args.built, args.zstd), hashes, args.record)
            equal({p.name for p in (app / "Frameworks").iterdir()}, {name}, args.record)
            equal(digest(args.executable), hashes[1], args.executable)
            equal(digest(app / "Frameworks" / name), hashes[3], name)
    destination = args.resources / "plugins"
    if destination.is_symlink() or args.image_root.resolve() not in destination.resolve().parents:
        raise ValueError(f"Plugin directory outside image: {destination}")
    files = packages(args)
    if args.mode == "overlay":
        destination.mkdir(exist_ok=True)
        # Source resources may include locally built ZIPs outside this configuration.
        for item in destination.iterdir():
            if item.suffix.lower() == ".zip" and item.name not in files:
                item.unlink()
        for name, source in files.items():
            if (destination / name).is_symlink():
                raise ValueError(f"Unexpected symlink: {destination / name}")
            shutil.copyfile(source, destination / name)
    # README.md is optional, comes from source resources and is not checked.
    equal({p.name for p in destination.iterdir() if p.name != "README.md" or not p.is_file()}, set(files), destination)
    for name, source in files.items():
        equal(digest(destination / name), digest(source), destination / name)
    languages = list((args.source_resources / "localization").glob("*/Slic3r.po"))
    if not languages:
        raise ValueError(f"No source languages in {args.source_resources}")
    for po in languages:
        mo = po.with_name(args.app_key + ".mo")
        if not mo.stat().st_size:
            raise ValueError(f"Empty translation: {mo}")
        copy = image_file(args.image_root, args.resources / mo.relative_to(args.source_resources))
        equal(digest(copy), digest(mo), mo)


def main():
    """Use only the supplied configuration's inputs and original or extracted image paths."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("overlay", "check"), required=True)
    parser.add_argument("--platform", choices=("macos", "linux"), required=True)
    parser.add_argument("--app-key", required=True)
    parser.add_argument("--arch", choices=("arm64", "x86_64"), required=True)
    for name in ("image-root", "executable", "manifest", "defaults", "packages", "resources", "source-resources"):
        parser.add_argument("--" + name, type=Path, required=True)
    for name in ("built", "occt", "record", "zstd"):
        parser.add_argument("--" + name, type=Path)
    args = parser.parse_args()
    required = ["occt"] if args.platform == "linux" else ["record"]
    if args.platform == "macos" and (args.mode == "overlay" or args.built or args.zstd):
        required.extend(("built", "zstd"))
    missing = ["--" + name for name in required if not getattr(args, name)]
    if missing:
        parser.error(f"{args.platform} {args.mode} requires: {', '.join(missing)}")
    verify(args)


if __name__ == "__main__":
    main()
