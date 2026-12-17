"""Exercise the distribution checks without loading binaries or running a native packager.

    ImageTests.setUp: create a small build with two native packages and a translation.
        add_package: write a manifest row, defaults and matching archive.
    test_overlay: compare staging with its inputs before and after changing one file.
        verify: inspect staging and producer files in the private directory.
    test_outside_image: redirect the executable with a symlink or Windows junction.
    test_linux_driver: prepare and publish with local stand-ins for downloads and AppImage.
    test_macho: supply simulated architecture, deployment and dependency information.
        check_macho: inspect simulated tool output without invoking Apple tools.
    test_selection..test_zip_directory_link: call packages() for layout, paths and bridge rules.
    test_python_zip: call write_package() to verify reproducible Python ZIPs.
    test_mac_packages..test_required_paths: test macOS hashes, libraries, Python ban and args.
"""

import configparser
import os
from pathlib import Path
import plistlib
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/platform"))
sys.path.insert(0, str(ROOT / "src/plugins_cpp"))
import plugin_image as image
from package_python_zip import write_package


class ImageTests(unittest.TestCase):
    def setUp(self):
        """Create distinct build and image roots with matching native payloads."""
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        root = Path(work.name)
        self.root = root
        self.args = a = SimpleNamespace(
            image_root=root / "image", resources=root / "image/resources", source_resources=root / "source",
            executable=root / "image/bin/slicer", built=root / "slicer", occt=root / "OCCTWrapper.so",
            manifest=root / "list", defaults=root / "defaults.ini", packages=root / "packages",
            mode="overlay", platform="linux", app_key="Slic3r", arch="arm64")
        a.packages.mkdir()
        a.executable.parent.mkdir(parents=True)
        self.dest = a.resources / "plugins"
        self.dest.mkdir(parents=True)
        (self.dest / "README.md").touch()
        self.module = a.executable.parent / a.occt.name
        for path in (a.executable, a.built, a.occt, self.module):
            path.write_bytes(b"binary")
            path.chmod(0o755)
        for directory in (a.resources, a.source_resources):
            language = directory / "localization/fr"
            language.mkdir(parents=True)
            (language / "Slic3r.mo").write_bytes(b"translated")
        (a.source_resources / "localization/fr/Slic3r.po").touch()
        self.ini = configparser.ConfigParser()
        self.ini.read_string("[installed]\n[bundled_exact]\n[activated]\nfeature=1\n[plugin_packages]\nfeature=demo\n")
        self.add_package("demo")
        self.add_package("other")

    def add_package(self, name, member="plugin.so", exact=False):
        """Write one internally consistent package, including version punctuation and optional exact selection."""
        a = self.args
        folder = self.root / name
        folder.mkdir(exist_ok=True)
        payload = folder / member
        payload.write_bytes(name.encode())
        (folder / "description.ini").write_text(f"[plugin]\nid={name}\nbundled_exact={int(exact)}\n")
        (folder / "version.ini").write_text("[plugin]\npackage_version=1.0\nslicer_version=3.0-alpha+tag\n")
        with a.manifest.open("a", encoding="utf-8") as stream:
            stream.write(f"{name}|1.0|3.0-alpha+tag|{payload}\n")
        for section in ("installed", "bundled_exact") if exact else ("installed",):
            self.ini[section][name] = "1.0"
            self.ini[section][name + ".slicer_version"] = "3.0-alpha+tag"
        with a.defaults.open("w", encoding="utf-8") as stream:
            self.ini.write(stream)
        variant = "universal" if member == "plugin.py" else f"{a.platform}_{a.arch}"
        if variant != "universal":
            member = f"bin/{variant}/{member}"
            (folder / member).parent.mkdir(parents=True, exist_ok=True)
            (folder / member).write_bytes(payload.read_bytes())
        archive = a.packages / f"{name}_1.0_3.0-alpha+tag_{variant}.zip"
        members = [member, "description.ini", "version.ini"]
        if name == "python":
            (folder / "python").mkdir()
            for module in ("slic3r_api.py", "slic3r_api_generated.py"):
                (folder / "python" / module).write_bytes(b"module")
            members.append("python")
        write_package(folder, archive, members)
        return archive

    def test_overlay(self):
        """Accept exact and script packages; reject stale, missing and altered files after assembly."""
        self.add_package("python", exact=True)
        self.add_package("python.example.noop", "plugin.py")
        (self.dest / "old.zip").touch()
        image.verify(self.args)
        self.assertFalse((self.dest / "old.zip").exists())
        self.args.mode = "check"
        image.verify(self.args)
        for path in (self.module, self.args.executable, self.args.resources / "localization/fr/Slic3r.mo",
                     self.dest / "default_activated.ini", next(self.dest.glob("*.zip")),
                     self.root / "demo/plugin.so", next(self.args.packages.glob("*.zip"))):
            with self.subTest(path=path):
                original = path.read_bytes()
                path.unlink()
                with self.assertRaises((ValueError, OSError)):
                    image.verify(self.args)
                path.write_bytes(b"replacement")
                path.chmod(0o755)
                with self.assertRaises((ValueError, zipfile.BadZipFile)):
                    image.verify(self.args)
                path.write_bytes(original)
        (self.args.packages / "old.zip").touch()
        image.verify(self.args)
        (self.dest / "old.zip").touch()
        with self.assertRaises(ValueError):
            image.verify(self.args)

    def test_selection(self):
        """Reject mismatched versions, duplicate ids and absent providers."""
        a = self.args
        lines = a.manifest.read_text()
        for changed in (lines + lines, lines.replace("|1.0|", "|2.0|")):
            a.manifest.write_text(changed)
            with self.assertRaises((ValueError, OSError)):
                image.packages(a)
        a.manifest.write_text(lines)
        a.defaults.write_text(a.defaults.read_text().replace("feature = demo", "feature = missing"))
        with self.assertRaisesRegex(ValueError, "Missing package"):
            image.packages(a)

    @unittest.skipUnless(sys.platform == "linux", "requires Linux shell and file tools")
    def test_linux_driver(self):
        """Publish from a simulated multiconfig layout and leave staging intact."""
        a = self.args
        build = self.root / "build"
        gen = build / "src/generated-resources"
        (gen / "plugins").mkdir(parents=True)
        a.defaults.rename(gen / "plugins/default_activated.ini")
        a.manifest.rename(gen / "plugin-packages-Release.txt")
        (build / "Release/bin").mkdir(parents=True)
        a.built.rename(build / "Release/bin/slicer")
        (build / "src/Release").mkdir()
        a.occt.rename(build / "src/Release/OCCTWrapper.so")
        (build / "Release/resources").mkdir()
        a.packages.rename(build / "Release/resources/plugins")
        a.source_resources.rename(self.root / "resources")
        # Use the real checker but avoid downloading vendor profiles and AppImage tools.
        platform = self.root / "src/platform"
        platform.mkdir(parents=True)
        (platform / "download_vendor_bundles.py").touch()
        (platform / "plugin_image.py").symlink_to(image.__file__)
        driver = (ROOT / "src/platform/unix/BuildLinuxImage.sh.in").read_text()
        for key, value in dict(CMAKE_CONFIGURATION_TYPES="Debug;Release", SLIC3R_GTK="3",
                               SLIC3R_APP_CMD="slicer", SLIC3R_APP_KEY="Slic3r", GCODEVIEWER_APP_CMD="viewer",
                               Python3_EXECUTABLE=sys.executable, _image_arch=a.arch,
                               _image_resources="${config}/resources").items():
            driver = driver.replace(f"@{key}@", value)
        command = ["bash", "-c", driver, "image"]
        options = dict(cwd=build, env=dict(os.environ, SLIC3R_IMAGE_CONFIG="Release"),
                       capture_output=True, text=True, timeout=30)
        tool = build / "src/build_appimage.sh"
        tool.write_text("echo patched > bin/slicer\necho output > Slic3r_ubu64.AppImage\n")
        subprocess.run(command + ["-a"], check=True, **options)
        stage = build / "package"
        snapshot = self.root / "original"
        shutil.copytree(stage, snapshot, symlinks=True)
        subprocess.run(command + ["-i"], check=True, **options)
        self.assertTrue((build / "Slic3r-linux-x64-GTK3.tgz").stat().st_size)
        self.assertTrue((build / "Slic3r-linux-x64-GTK3.AppImage").stat().st_size)
        for failure in ("exit 7", "touch Slic3r_ubu64.AppImage"):
            tool.write_text(failure)
            self.assertNotEqual(subprocess.run(command + ["-i"], **options).returncode, 0)
        subprocess.run(["diff", "-r", snapshot, stage], check=True, timeout=30)
        (stage / "bin/slicer").write_bytes(b"stale")
        result = subprocess.run(command + ["-i"], **options)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Invalid staging", result.stderr)

    def test_outside_image(self):
        """A Linux extraction cannot borrow an executable or a directory from the build tree."""
        a = self.args
        image.verify(a)
        a.mode = "check"
        a.built = None
        outside = self.root / "external"
        a.executable.rename(outside)
        try:
            a.executable.symlink_to(outside)
        except OSError as error:
            # ERROR_PRIVILEGE_NOT_HELD (1314) means this account cannot create a symlink.
            if getattr(error, "winerror", None) != 1314:
                raise
            # Windows without symlink privileges can still redirect the parent through a junction.
            folder = a.executable.parent
            other = self.root / "external-bin"
            folder.rename(other)
            outside.rename(other / a.executable.name)
            subprocess.run(["cmd", "/c", "mklink", "/J", folder, other], check=True)
            self.addCleanup(folder.rmdir)
        with self.assertRaisesRegex(ValueError, "regular file within"):
            image.verify(a)

    def test_entry_points(self):
        """Allow Python helpers but reject a second entry point or a target directory."""
        self.add_package("python", exact=True)
        archive = self.add_package("script", "plugin.py")
        with zipfile.ZipFile(archive, "a") as package:
            package.writestr("other.py", b"helper")
        image.packages(self.args)
        initial = archive.read_bytes()
        for extra in ("script.py", "plugin.so", "plugin.dylib", "plugin.dll", "bin/linux_arm64/plugin.so"):
            with self.subTest(extra=extra):
                archive.write_bytes(initial)
                with zipfile.ZipFile(archive, "a") as package:
                    package.writestr(extra, b"extra")
                with self.assertRaisesRegex(ValueError, "invalid plugin layout"):
                    image.packages(self.args)

    def test_archive_paths(self):
        """Reject unsafe paths and collisions while allowing helper modules and resource files."""
        archive = next(self.args.packages.glob("*.zip"))
        with zipfile.ZipFile(archive, "a") as package:
            package.writestr("helpers/", b"")
            package.writestr("helpers/tool.py", b"helper")
            # Only ASCII case folds in the installed path index.
            package.writestr("helpers/caf\u00e9.txt", b"normalized")
            package.writestr("helpers/cafe\u0301.txt", b"decomposed")
        image.packages(self.args)
        original = archive.read_bytes()
        for extra in ("/absolute", "C:/file", "dir//file", "./file", "a/../file",
                      "helpers", "Helpers/tool.py", "helpers/tool.py/subfile", "dir\\file", "bin/linux_arm64/helpers/tool.py"):
            with self.subTest(extra=extra):
                archive.write_bytes(original)
                with zipfile.ZipFile(archive, "a") as package:
                    # Preserve the raw backslash even on Windows, where ZipInfo converts it to a slash.
                    member = zipfile.ZipInfo(extra)
                    member.filename = extra
                    package.writestr(member, b"unexpected")
                with self.assertRaisesRegex(ValueError, "unsafe path|path collision|invalid ZIP entry"):
                    image.packages(self.args)

    def test_directory_attributes(self):
        """Reject payload attributes declaring a DOS or Unix directory or a Unix symlink."""
        archive = next(self.args.packages.glob("*.zip"))
        with zipfile.ZipFile(archive) as package:
            members = [(info, package.read(info)) for info in package.infolist()]
        original = next(info.external_attr for info, _ in members if info.filename.endswith("/plugin.so"))
        # 0x10 marks a DOS directory. The high bits encode a Unix directory (S_IFDIR) or symbolic link (S_IFLNK).
        for flag in (original | 0x10, 0o040000 << 16, 0o120777 << 16):
            with self.subTest(flag=flag), zipfile.ZipFile(archive, "w") as package:
                for info, data in members:
                    if info.filename.endswith("/plugin.so"):
                        info.external_attr = flag
                    package.writestr(info, data)
            with self.assertRaisesRegex(ValueError, "invalid ZIP entry"):
                image.packages(self.args)

    def test_exact_bridge(self):
        """Reject a bridge with bundled_exact=0 even when the defaults also omit it from [bundled_exact]."""
        a = self.args
        self.add_package("python", exact=False)
        with self.assertRaisesRegex(ValueError, "bundled_exact"):
            image.packages(a)

    def test_bridge_modules(self):
        """Require a native bridge with both runtime modules when scripts are selected."""
        self.add_package("script", "plugin.py")
        with self.assertRaisesRegex(ValueError, "require the native Python bridge"):
            image.packages(self.args)
        archive = self.add_package("python", exact=True)
        image.packages(self.args)
        folder = self.root / "python"
        for module in ("slic3r_api.py", "slic3r_api_generated.py"):
            write_package(folder, archive, ["bin", "description.ini", "version.ini", "python/" + module])
            with self.assertRaisesRegex(ValueError, "runtime modules"):
                image.packages(self.args)

    @unittest.skipIf(os.name == "nt", "requires directory symlinks")
    def test_zip_directory_link(self):
        """Reject links before enumerating either the package root or a selected directory."""
        link = self.root / "link"
        link.symlink_to(self.root / "demo", target_is_directory=True)
        for folder, member in ((self.root, "link"), (link, "bin")):
            with self.assertRaisesRegex(ValueError, "Unexpected link"):
                write_package(folder, self.root / "linked.zip", [member])

    def test_python_zip(self):
        """Changing timestamps does not change archive bytes, but changing a member does."""
        archive = self.add_package("script", "plugin.py")
        initial = archive.read_bytes()
        folder = self.root / "script"
        members = ["plugin.py", "description.ini", "version.ini"]
        (folder / "plugin.py").touch()
        write_package(folder, archive, members)
        self.assertEqual(archive.read_bytes(), initial)
        (folder / "plugin.py").write_text("changed")
        write_package(folder, archive, members)
        self.assertNotEqual(archive.read_bytes(), initial)
        with self.assertRaises(OSError):
            write_package(folder, archive, ["missing"])
        self.assertFalse(archive.with_suffix(".zip.tmp").exists())
        with zipfile.ZipFile(archive) as result:
            self.assertEqual(result.read("plugin.py"), b"changed")
            self.assertEqual(result.namelist(), members)
            for entry in result.infolist():
                self.assertEqual(entry.date_time, (1980, 1, 1, 0, 0, 0))
                self.assertEqual((entry.external_attr >> 16) & 0o7777, 0o644)
                self.assertEqual(entry.compress_type, zipfile.ZIP_DEFLATED)

    def test_mac_packages(self):
        """Reject Python selections in defaults and .py files in ZIPs on macOS."""
        a = self.args
        a.platform = "macos"
        a.manifest.unlink()
        for package in ("demo", "other"):
            self.add_package(package, "plugin.dylib")
        with patch.object(image, "check_macho"):
            image.packages(a)
            for name in ("python", "python.example.noop"):
                manifest = a.manifest.read_bytes()
                defaults = a.defaults.read_bytes()
                archive = self.add_package(name, "plugin.dylib" if name == "python" else "plugin.py")
                with self.assertRaises(ValueError) as error:
                    image.packages(a)
                self.assertEqual(str(error.exception), f"Python not allowed in Mac defaults: {name}")
                archive.unlink()
                a.manifest.write_bytes(manifest)
                a.defaults.write_bytes(defaults)
                self.ini.clear()
                self.ini.read_string(defaults.decode())
            archive = next(a.packages.glob("demo_*macos_arm64.zip"))
            original = archive.read_bytes()
            for member in ("extra.py", "bin/macos_arm64/extra.py"):
                archive.write_bytes(original)
                with zipfile.ZipFile(archive, "a") as package:
                    package.writestr(member, b"helper")
                with self.assertRaisesRegex(ValueError, "Python in Mac package"):
                    image.packages(a)

    def test_mac_neighbor(self):
        """Resolve @loader_path in the extracted variant and reject an absent neighbor."""
        a = self.args
        a.platform = "macos"
        a.manifest.unlink()
        archive = self.add_package("demo", "plugin.dylib")
        self.add_package("other", "plugin.dylib")
        build = "platform MACOS\nminos 15.0"
        dependency = ["arm64", build, "cmd LC_LOAD_DYLIB\nname @loader_path/helper.dylib (offset 24)"]
        leaf = ["arm64", build, ""]
        with patch.object(image.subprocess, "check_output", side_effect=dependency):
            with self.assertRaisesRegex(ValueError, "unresolved dependency"):
                image.packages(a)
        with zipfile.ZipFile(archive, "a") as package:
            package.writestr("bin/macos_arm64/helper.dylib", b"helper")
        with patch.object(image.subprocess, "check_output", side_effect=dependency + leaf + leaf):
            image.packages(a)

    @patch.object(image, "check_macho")
    def test_mac_extraction(self, inspect):
        """Verify an extracted app from record hashes without passing build paths."""
        a = self.args
        a.platform = "macos"
        a.manifest.unlink()
        for package in ("demo", "other"):
            self.add_package(package, "plugin.dylib")
        a.image_root = self.root / "Slic3r.app"
        app = a.image_root / "Contents"
        (app / "Frameworks").mkdir(parents=True)
        (app / "MacOS").mkdir()
        (app / "Info.plist").write_bytes(plistlib.dumps({"LSMinimumSystemVersion": "15.0"}))
        a.resources = app / "Resources"
        (self.root / "image/resources").rename(a.resources)
        a.executable = app / "MacOS/Slic3r"
        a.executable.write_bytes(b"prepared")
        a.executable.chmod(0o755)
        a.record = self.root / "record.json"
        a.zstd = self.root / "libzstd.dylib"
        lib = app / "Frameworks" / a.zstd.name
        for path in (lib, a.zstd):
            path.write_bytes(b"zstd")
        image.verify(a)
        a.mode, a.built, a.zstd = "check", None, None
        inspect.reset_mock()
        image.verify(a)
        inspect.assert_any_call(a.executable, a.arch, app)
        inspect.assert_any_call(lib, a.arch, app)
        helper = a.resources / "extra.py"
        helper.touch()
        with self.assertRaisesRegex(ValueError, "Python runtime in image"):
            image.verify(a)
        helper.unlink()
        for path in (a.executable, lib, a.record):
            with self.subTest(path=path):
                original = path.read_bytes()
                if path != a.record:
                    path.write_bytes(b"changed")
                    with self.assertRaises(ValueError):
                        image.verify(a)
                path.unlink()
                with self.assertRaises((ValueError, FileNotFoundError)):
                    image.verify(a)
                path.write_bytes(original)
                path.chmod(0o755)
        image.verify(a)

    def test_mac_library(self):
        """Reject a missing or mismatched copy, then detect when both copies changed together."""
        app = self.root / "Example.app/Contents"
        (app / "Frameworks").mkdir(parents=True)
        (app / "MacOS").mkdir()
        (app / "MacOS/Example").touch()
        lib = app / "Frameworks" / self.args.occt.name
        lib.write_bytes(self.args.occt.read_bytes())
        original = image.mac_files(app, self.args.built, self.args.occt)
        lib.unlink()
        with self.assertRaises(ValueError):
            image.mac_files(app, self.args.built, self.args.occt)
        lib.write_bytes(b"replacement")
        with self.assertRaisesRegex(ValueError, "Frameworks"):
            image.mac_files(app, self.args.built, self.args.occt)
        self.args.occt.write_bytes(lib.read_bytes())
        changed = image.mac_files(app, self.args.built, self.args.occt)
        with self.assertRaisesRegex(ValueError, "record"):
            image.equal(changed, original, "record")

    def test_required_paths(self):
        """Report missing platform arguments before attempting to open any input."""
        common = [sys.executable, "-B", image.__file__, "--mode", "overlay", "--app-key", "Slic3r", "--arch", "arm64"]
        for name in ("image-root", "executable", "manifest", "defaults", "packages", "resources", "source-resources"):
            common.extend(["--" + name, str(self.root)])
        for platform, expected in (("macos", "--record, --built, --zstd"), ("linux", "--occt")):
            result = subprocess.run(common + ["--platform", platform], capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 2)
            self.assertIn(f"{platform} overlay requires: {expected}", result.stderr)

    def test_macho(self):
        """Simulate absent architectures, incompatible slices and external load paths."""
        build = "platform MACOS\nminos 15.0\nsdk 16.0"
        with patch.object(image.subprocess, "check_output", side_effect=["arm64", build, ""]):
            image.check_macho(self.args.built, "arm64", self.root)
        with patch.object(image.subprocess, "check_output", side_effect=["arm64", build, "cmd LC_LOAD_DYLIB\nbad name"]):
            with self.assertRaisesRegex(ValueError, "unreadable LC_LOAD_DYLIB"):
                image.check_macho(self.args.built, "arm64", self.root)
        for output in (["x86_64"], ["arm64", build.replace("15.0", "15.1"), ""],
                       ["arm64", build, "cmd LC_LOAD_DYLIB\nname /opt/brew/lib.dylib (offset 24)"],
                       ["arm64", build, "cmd LC_LOAD_DYLIB\nname /usr/lib/libpython.dylib (offset 24)"]):
            with patch.object(image.subprocess, "check_output", side_effect=output), self.assertRaises(ValueError):
                image.check_macho(self.args.built, "arm64", self.root)


if __name__ == "__main__":
    unittest.main()
