"""Cache compatibility across the independent nightly, Debug and RC entry points."""

from pathlib import Path
import unittest

try:
    import yaml
except ImportError:
    yaml = None


ROOT = Path(__file__).resolve().parents[2]


@unittest.skipIf(yaml is None, "Install PyYAML to validate workflow contracts")
class UnixDependencyTests(unittest.TestCase):
    def load(self, path):
        return yaml.load((ROOT / path).read_text(encoding="utf-8"), Loader=yaml.BaseLoader)

    def check_cache(self, platform, *recipes):
        steps = self.load(f"actions/{platform}-deps/action.yml")["runs"]["steps"]
        restore, save = [s for s in steps if s.get("uses", "").startswith("actions/cache")]
        self.assertEqual("actions/cache/restore@v4", restore["uses"])
        self.assertEqual("actions/cache/save@v4", save["uses"])
        self.assertNotIn("restore-keys", restore["with"])
        self.assertEqual("deps/build/destdir", restore["with"]["path"])
        self.assertEqual(restore["with"]["path"], save["with"]["path"])
        self.assertEqual("${{ steps.cache-action.outputs.cache-primary-key }}", save["with"]["key"])
        key = restore["with"]["key"]
        for component in ("steps.tools.outputs.id", "inputs.debug", "hashFiles(", "deps/CMakeLists.txt",
                          "deps/+*/**", "deps/autobuild.cmake", "cmake/modules/**", f"deps/{platform}.sh", *recipes):
            self.assertIn(component, key)
        for unrelated in ("version.inc", "BuildMacOS.sh", "BuildLinux.sh", "github.sha", "github.ref"):
            self.assertNotIn(unrelated, key)
        self.assertIn("steps.cache-action.outputs.cache-hit != 'true'", save["if"])
        return steps, restore, save

    def test_macos_cache_hit_skips_all_dependency_tools(self):
        steps, restore, save = self.check_cache("macos")
        self.assertEqual("${{ inputs.restore-only }}", restore["with"]["fail-on-cache-miss"])
        self.assertIn("inputs.restore-only != 'true'", save["if"])
        for command in ("brew install", "automake-1.16.5", "./BuildMacOS.sh"):
            build = next(s for s in steps if command in s.get("run", ""))
            self.assertLess(steps.index(restore), steps.index(build))
            self.assertLess(steps.index(build), steps.index(save))
            self.assertEqual(save["if"], build["if"])

    def test_macos_producer_and_consumer_agree_on_image_and_configuration(self):
        for arch, image in (("", "macos-15-intel"), ("_arm", "macos-15")):
            for variant in ("", "_rc", "_debug"):
                with self.subTest(arch=arch, variant=variant):
                    jobs = self.load(f"workflows/ccpp_mac{arch}{variant}.yml")["jobs"]
                    self.assertEqual("build_dep", jobs["build"]["needs"])
                    for job in ("build_dep", "build"):
                        self.assertEqual(image, jobs[job]["runs-on"])
                        checkout, deps = jobs[job]["steps"][:2]
                        self.assertEqual("actions/checkout@v4", checkout["uses"])
                        self.assertEqual("./.github/actions/macos-deps", deps["uses"])
                        inputs = deps.get("with", {})
                        self.assertEqual(variant == "_debug", inputs.get("debug", "false") == "true")
                        self.assertEqual(job == "build", inputs.get("restore-only", "false") == "true")
                    self.assertEqual(jobs["build_dep"]["steps"][0], jobs["build"]["steps"][0])

    def test_linux_separates_gtk_and_debug_and_saves_before_application_build(self):
        steps, restore, save = self.check_cache("linux", "inputs.gtk", "src/platform/unix/linux.d/debian")
        build = next(s for s in steps if "./BuildLinux.sh \"$flags\"" in s.get("run", ""))
        self.assertLess(steps.index(restore), steps.index(build))
        self.assertLess(steps.index(build), steps.index(save))
        self.assertEqual(save["if"], build["if"])
        for gtk in ("gtk2", "gtk3"):
            for variant in ("", "_rc", "_debug"):
                with self.subTest(gtk=gtk, variant=variant):
                    job = self.load(f"workflows/ccpp_ubuntu_{gtk}{variant}.yml")["jobs"]["build"]
                    checkout, deps, application = job["steps"][:3]
                    self.assertEqual("actions/checkout@v4", checkout["uses"])
                    self.assertIn("github.sha", checkout["with"]["ref"])
                    self.assertEqual("./.github/actions/linux-deps", deps["uses"])
                    self.assertEqual(gtk, deps["with"]["gtk"])
                    flags = application["run"].split()[-1]
                    self.assertEqual(gtk == "gtk2", "g" in flags)
                    self.assertEqual(variant == "_debug", deps["with"].get("debug", "false") == "true")
                    self.assertEqual(variant == "_debug", "b" in flags)
                    self.assertNotIn("d", flags)
