"""Check plugin ZIP publication and the optional changelog validator without loading the plugins.

ChangelogPackagingTests
    test_native_and_python_cmake_packages_refresh_changelog_only_changes builds
        two small packages, then reads their ZIPs after changes to notes, resources,
        private libraries and versions. Reconfiguration must also refresh CPU probes.
"""
from pathlib import Path
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[2]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src/plugins_cpp"))
import package_plugin_changelog as changelog


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class ChangelogPackagingTests(unittest.TestCase):
    def test_native_and_python_cmake_packages_refresh_changelog_only_changes(self):
        """Check repackaging, obsolete-file removal and prior notes kept on invalid notes."""
        # A tiny standalone project exercises the production packaging helpers
        # without linking or rebuilding the slicer. All generated files are temporary.
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "native.cpp").write_text(
                '#define SLIC3R_PLUGIN_EXPORTS\n'
                '#include "libslic3r/Api/plugin/c/slic3r_plugin.h"\n'
                '#include "libslic3r/Api/plugin/c/slic3r_plugin_register_version.h"\n'
                '#ifdef LINK_HELPER\nextern "C" int private_value();\n'
                'int value = private_value();\n#endif\n', encoding="utf-8")
            (root / "helper.cpp").write_text('extern "C" int private_value() { return 7; }\n', encoding="utf-8")
            (root / "plugin.py").write_text("# Packaging fixture\n", encoding="utf-8")
            (root / "locale").mkdir()
            (root / "default.ini").write_text("[installed]\n", encoding="utf-8")
            (root / "abi.ini").write_text("[abi]\nslic3r_plugin_types.h=1.0\n", encoding="utf-8")
            api_dir = ROOT / "src/libslic3r/Api/plugin/python"
            api_generator = load_module("changelog_test_abi_generator", api_dir / "generate_slic3r_api.py")
            (root / "abi-catalog.json").write_text(api_generator.generate_abi_catalog(), encoding="utf-8")
            (root / "CMakeLists.txt").write_text(f'''cmake_minimum_required(VERSION 3.20)
project(ChangelogPackaging LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(SLIC3R_VERSION_FULL "99.0.0")
set(SLIC3R_RC_VERSION_DOTS "99.0.0")
set(SLIC3R_BUILD_RESOURCES_DIR "${{CMAKE_BINARY_DIR}}/resources")
set(SLIC3R_GENERATED_DEFAULT_ACTIVATED_FILE "${{CMAKE_SOURCE_DIR}}/default.ini")
set(SLIC3R_PYTHON_ABI_MANIFEST "${{CMAKE_SOURCE_DIR}}/abi.ini")
set(SLIC3R_PYTHON_ABI_CATALOG "${{CMAKE_SOURCE_DIR}}/abi-catalog.json")
set(SLIC3R_PYTHON_API_DIR "{api_dir.as_posix()}")
add_custom_target(Slic3r)
add_custom_target(slic3r_python_api_generated)
include("{ROOT.as_posix()}/src/plugins_cpp/PluginPackage.cmake")
file(WRITE "${{CMAKE_BINARY_DIR}}/variant.txt" "${{SLIC3R_PLUGIN_TARGET}}")
add_library(native SHARED native.cpp)
target_include_directories(native PRIVATE "{ROOT.as_posix()}/src")
if (NOT OMIT_EXTRAS)
    add_library(private_helper SHARED helper.cpp)
    set_target_properties(private_helper PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
    target_compile_definitions(native PRIVATE LINK_HELPER)
    target_link_libraries(native PRIVATE private_helper)
    add_custom_command(TARGET native POST_BUILD
        COMMAND "${{CMAKE_COMMAND}}" -E make_directory "$<TARGET_FILE_DIR:native>/assets"
        COMMAND "${{CMAKE_COMMAND}}" -E touch "$<TARGET_FILE_DIR:native>/assets/icon.txt"
        COMMAND "${{CMAKE_COMMAND}}" -E touch "$<TARGET_FILE_DIR:native>/notice.txt")
    slic3r_package_plugin(native native VERSION 1.0.0 CHANGELOG notes.json
        FILES notice.txt assets PRIVATE_LIBRARIES private_helper)
else()
    slic3r_package_plugin(native native VERSION 1.1.0 CHANGELOG notes.json)
endif()
slic3r_package_python_plugin(script script plugin.py VERSION 1.0.0 CHANGELOG notes.json)
''', encoding="utf-8")
            env = {("Path" if key.upper() == "PATH" and os.name == "nt" else key): value
                   for key, value in os.environ.items()}
            env["MSBUILDDISABLENODEREUSE"] = "1"
            for index, (message, translation) in enumerate((
                ("Initial notes", "Original"),
                ("Updated without a code change", "Original"),
                ("Updated without a code change", "Updated"),
            )):
                # First change only the notes, then update a translation and
                # remove an obsolete resource.
                if index != 2:
                    contents = json.dumps({"format_version": 1, "versions": {"1.0.0": [message]}}).encode()
                    (root / "notes.json").write_bytes(contents)
                if index != 1:
                    (root / "locale/message.txt").write_text(translation, encoding="utf-8")
                obsolete = root / "locale/obsolete.txt"
                if index == 0:
                    obsolete.write_text("obsolete", encoding="utf-8")
                elif index == 2:
                    obsolete.unlink()
                if index == 0:
                    configured = subprocess.run(["cmake", "-S", str(root), "-B", str(root / "build")],
                                                env=env, capture_output=True, text=True, timeout=900)
                    self.assertEqual(configured.returncode, 0, configured.stdout + configured.stderr)
                variant = (root / "build/variant.txt").read_text()
                packages = {"native_package": f"native_1.0.0_99.0.0_{variant}.zip",
                            "script": "script_1.0.0_99.0.0_universal.zip"}
                for target in packages:
                    build = ["cmake", "--build", str(root / "build"), "--target", target, "--config", "Debug"]
                    if os.name == "nt":
                        # Visual Studio leaves parallel worker nodes attached to
                        # build trees below %TEMP%, locking the fixture before
                        # the next packaging pass can inspect the same archive.
                        build += ["--", "/m:1", "/nr:false", "/v:minimal"]
                    compiled = subprocess.run(build, env=env, capture_output=True, text=True, timeout=1800)
                    self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
                for package in packages.values():
                    with zipfile.ZipFile(root / "build/resources/plugins" / package) as archive:
                        self.assertEqual(archive.read("changelog.json"), contents)
                        self.assertEqual(archive.read("locale/message.txt"), translation.encode())
                        self.assertEqual("locale/obsolete.txt" in archive.namelist(), index != 2)
                        if package.startswith("native_"):
                            self.assertTrue(any(name.startswith(f"bin/{variant}/plugin.") for name in archive.namelist()))
                            self.assertIn("notice.txt", archive.namelist())
                            self.assertIn("assets/icon.txt", archive.namelist())
                            helpers = [name for name in archive.namelist() if "private_helper" in name]
                            self.assertEqual(len(helpers), 1)
                            self.assertTrue(helpers[0].startswith(f"bin/{variant}/"))
                        else:
                            self.assertIn("plugin.py", archive.namelist())
                            self.assertFalse(any(name.startswith("bin/") for name in archive.namelist()))
            (root / "notes.json").write_text("invalid", encoding="utf-8")
            for target, package in packages.items():
                failed = subprocess.run(["cmake", "--build", str(root / "build"), "--target", target,
                                         "--config", "Debug"], env=env, capture_output=True, text=True, timeout=1800)
                self.assertNotEqual(failed.returncode, 0)
                with zipfile.ZipFile(root / "build/resources/plugins" / package) as archive:
                    self.assertEqual(archive.read("changelog.json"), contents)

            # Reuse the same producer and configuration with contradictory CPU
            # probe results so the target changes; only this producer's old ZIP
            # should be removed.
            output = root / "build/resources/plugins"
            foreign = output / f"native_0.9.0_99.0.0_{variant}.zip"
            foreign.write_bytes(b"not owned")
            (root / "notes.json").write_bytes(contents)
            configured = subprocess.run(["cmake", "-S", str(root), "-B", str(root / "build"),
                                         "-DOMIT_EXTRAS=ON", "-DSLIC3R_PLUGIN_X64=ON", "-DSLIC3R_PLUGIN_ARM64=ON"],
                                        env=env, capture_output=True, text=True, timeout=900)
            self.assertEqual(configured.returncode, 0, configured.stdout + configured.stderr)
            self.assertEqual((root / "build/variant.txt").read_text(), variant)
            rebuilt = subprocess.run(["cmake", "--build", str(root / "build"), "--target", "native_package",
                                      "--config", "Debug"], env=env, capture_output=True, text=True, timeout=1800)
            self.assertEqual(rebuilt.returncode, 0, rebuilt.stdout + rebuilt.stderr)
            self.assertFalse((output / packages["native_package"]).exists())
            self.assertEqual(foreign.read_bytes(), b"not owned")
            with zipfile.ZipFile(output / f"native_1.1.0_99.0.0_{variant}.zip") as archive:
                self.assertNotIn("notice.txt", archive.namelist())
                self.assertNotIn("assets/icon.txt", archive.namelist())
                self.assertFalse(any("private_helper" in name for name in archive.namelist()))

    def test_schema_and_duplicates(self):
        good = b'{"format_version":1,"versions":{"1.0.0":[],"2.7.63.1":["Notes"]}}'
        self.assertEqual(changelog.validate(good)["versions"]["1.0.0"], [])
        for bad in (
            b'{"format_version":2,"versions":{}}',
            b'{"format_version":1,"format_version":1,"versions":{}}',
            b'{"format_version":1,"versions":{"1.0.0":[],"1.0.0":[]}}',
            b'{"format_version":1,"versions":{"bad":[]}}',
            b'{"format_version":1,"versions":{"1.0.0":[12]}}',
            b'{"format_version":1,"versions":{"1.0.0":["\\ud800"]}}',
            b' ' * (changelog.MAX_SIZE + 1),
        ):
            with self.subTest(bad=bad[:100]), self.assertRaises((ValueError, UnicodeError)):
                changelog.validate(bad)

    def test_copy_update_and_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            source, output = (Path(directory) / name for name in ("source.json", "changelog.json"))
            command = [sys.executable, changelog.__file__, "--source", str(source), "--output", str(output)]
            for message in ("Initial", "Updated"):
                contents = json.dumps({"format_version": 1, "versions": {"1.0.0": [message]}}).encode()
                source.write_bytes(contents)
                subprocess.run(command, check=True, capture_output=True)
                self.assertEqual(output.read_bytes(), contents)
            source.write_text("invalid", encoding="utf-8")
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(str(source), result.stderr)
            self.assertEqual(output.read_bytes(), contents)

    def test_every_bundled_plugin_has_a_release_file(self):
        # A native plugin is a src/plugins_cpp directory with its CMakeLists.txt; a Python
        # plugin is a module under src/plugins_python. Each one has exactly one changelog.
        native_plugins = {path.parent for path in (ROOT / "src/plugins_cpp").glob("*/CMakeLists.txt")}
        native = list((ROOT / "src/plugins_cpp").glob("*/changelog.json"))
        python_plugins = {path.with_suffix("") for path in (ROOT / "src/plugins_python").rglob("*.py")}
        python = list((ROOT / "src/plugins_python").rglob("*.changelog.json"))
        self.assertTrue(native_plugins)
        self.assertTrue(python_plugins)
        self.assertEqual({path.parent for path in native}, native_plugins)
        self.assertEqual({path.with_name(path.name[:-len(".changelog.json")]) for path in python}, python_plugins)
        for path in native + python:
            self.assertTrue(changelog.validate(path.read_bytes())["versions"])


if __name__ == "__main__":
    unittest.main()
