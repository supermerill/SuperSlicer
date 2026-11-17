"""Check guarded SDK contract generation and offline records without loading DLLs.

Fixtures live under build/temp so contract macros and malformed records are isolated
from the SDK. The real-header check keeps the committed include reproducible.

    ContractGeneratorTests
        generator.scan() validates function-like contract macros
        generator.render() produces a deterministic SDK include
        manifest.read_binary_contracts() reads the selected package record
"""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src/plugins_cpp"))
import write_plugin_abi_manifest as manifest

spec = importlib.util.spec_from_file_location("contract_generator", ROOT / "tools/gen_plugin_contracts.py")
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)
PROTECTION = "// Protect the fixture payload's layout and field meanings.\n"


class ContractGeneratorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        """Keep all annotation and package fixtures within the repository."""
        (ROOT / "build/temp").mkdir(parents=True, exist_ok=True)

    def test_committed_entries_match_real_headers(self):
        subprocess.run([sys.executable, str(ROOT / "tools/gen_plugin_contracts.py"), "--check"], check=True)
        contracts = generator.scan(ROOT / "src/libslic3r/Api/plugin",
            ROOT / "src/libslic3r/Api/plugin/c/slic3r_plugin_api_version_entries.inc")
        self.assertEqual(contracts["bridge_preparation.surface"], 1)
        self.assertEqual(contracts["slic3r.printing_plan.extrusion_scope"], 1)

    def test_package_mode_checks_collisions_and_drift(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            sdk, private = root / "sdk", root / "private"
            sdk.mkdir()
            private.mkdir()
            static = root / "static.inc"
            static.write_text("")
            (sdk / "first.h").write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_FIRST(F) F("fixture.first", 1)\n')
            (private / "second.hpp").write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_SECOND(F) F("fixture.second", 2)\n')
            contracts = generator.scan(private, static)
            self.assertEqual(contracts, {"fixture.second": 2})
            output = root / "entries.inc"
            output.write_text(generator.render(contracts, sdk=False))
            command = [sys.executable, str(ROOT / "tools/gen_plugin_contracts.py"), "--root", str(sdk),
                       "--package-root", str(private), "--static-entries", str(static), "--output", str(output), "--check"]
            subprocess.run(command, check=True, capture_output=True)
            self.assertNotIn("SLIC3R_PLUGIN_SDK_CONTRACT_COUNT", output.read_text())
            (private / "second.hpp").write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_THIRD(F) F("fixture.third", 3)\n')
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            for name, suffix in (("fixture.first", "FIXTURE_FIRST"), ("fixture.first_part", "FIXTURE_FIRST_PART")):
                (sdk / "first.h").write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_FIRST_PART(F) F("fixture.first.part", 1)\n' +
                    PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_FIRST(F) F("fixture.first", 1)\n')
                (private / "second.hpp").write_text(PROTECTION + f'#define SLIC3R_PLUGIN_CONTRACT_{suffix}(F) F("{name}", 1)\n')
                result = subprocess.run(command[:-1] + ["--write"], capture_output=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(b"collides with SDK", result.stderr)

    def test_validation_duplicates_and_order(self):
        (ROOT / "build/temp").mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            static = root / "static.inc"
            static.write_text('SLIC3R_PLUGIN_API_VERSION_ENTRY(PLUGIN, "slic3r_plugin.h")\n')
            first, second = root / "first.h", root / "second.h"
            first.write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_Z_PAYLOAD(F) F("z.payload", 2)\n' +
                             PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_A_PAYLOAD(F) F("a.payload", 1)\n')
            second.write_text(PROTECTION + '#define SLIC3R_PLUGIN_CONTRACT_A_PAYLOAD(F) F("a.payload", 1)\n')
            contracts = generator.scan(root, static)
            self.assertEqual(list(contracts), ["a.payload", "z.payload"])
            rendered = generator.render(contracts)
            self.assertIn("#define SLIC3R_PLUGIN_SDK_CONTRACT_COUNT 2\n", rendered)
            self.assertIn('#ifdef SLIC3R_PLUGIN_CONTRACT_A_PAYLOAD\nSLIC3R_PLUGIN_CONTRACT_ENTRY(A_PAYLOAD)', rendered)
            self.assertEqual(rendered, generator.render(generator.scan(root, static)))
            for name, suffix, version in (("a.payload", "A_PAYLOAD", 2),
                                          ("bad-name.payload", "BAD_NAME_PAYLOAD", 1),
                                          ("a.payload", "A_PAYLOAD", 0),
                                          ("a.payload", "A_PAYLOAD", 4294967296),
                                          ("a.payload", "OTHER", 1),
                                          ("slic3r_plugin.h", "SLIC3R_PLUGIN_H", 1)):
                with self.subTest(name=name, suffix=suffix, version=version):
                    second.write_text(PROTECTION + f'#define SLIC3R_PLUGIN_CONTRACT_{suffix}(F) F("{name}", {version})\n')
                    with self.assertRaises(ValueError):
                        generator.scan(root, static)

    def test_contract_definitions_require_an_adjacent_nonempty_protection_comment(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            static, header = root / "static.inc", root / "payload.h"
            static.write_text("")
            for comment, accepted in (("", False), (PROTECTION + "\n", False),
                                      ("/* Protect the payload layout and meanings. */\n", True),
                                      ("/*\n * Protect the payload layout and meanings.\n */\n", True),
                                      (PROTECTION, True), (PROTECTION + "//\n", True),
                                      ("//\n", False), ("/**/\n", False),
                                      ("/*\n *\n */\n", False)):
                with self.subTest(comment=comment):
                    header.write_text(comment + '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD(F) F("fixture.payload", 1)\n')
                    if accepted:
                        self.assertEqual(generator.scan(root, static), {"fixture.payload": 1})
                    else:
                        with self.assertRaises(ValueError) as error:
                            generator.scan(root, static)
                        self.assertIn(str(header) + ":", str(error.exception))
                        self.assertIn("a contract needs a comment above it saying what its version protects", str(error.exception))

    def test_function_macro_is_the_only_name_and_version_source(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            static, header = root / "static.inc", root / "payload.h"
            static.write_text("")
            for literal, expected in (("1", 1), ("2", 2), ("4294967295", 0xffffffff)):
                header.write_text(PROTECTION + f'#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD( F ) F ( "fixture.payload" , {literal} )\n')
                self.assertEqual(generator.scan(root, static), {"fixture.payload": expected})
            for invalid in ("// @contract fixture.payload 1\n#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD 1u\n",
                            "#define SLIC3R_PLUGIN_CONTRACT_WRONG 1u // @contract fixture.payload\n",
                            '#define SLIC3R_PLUGIN_CONTRACT_WRONG(F) F("fixture.payload", 1)\n',
                            '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD(F) F("fixture.payload", 1u)\n',
                            '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD 1\n',
                            '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD(G) G("fixture.payload", 1)\n'):
                with self.subTest(invalid=invalid):
                    header.write_text(PROTECTION + invalid)
                    with self.assertRaises(ValueError) as error:
                        generator.scan(root, static)
                    self.assertIn(str(header) + ":2:", str(error.exception))

    def test_entry_macro_is_exempt_only_in_the_register_header(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            static = root / "static.inc"
            static.write_text("")
            register = root / "slic3r_plugin_register_version.h"
            register.write_text('#define SLIC3R_PLUGIN_CONTRACT_ENTRY(suffix) count++\n')
            self.assertEqual(generator.scan(root, static), {})
            other = root / "other.h"
            other.write_text(register.read_text())
            with self.assertRaises(ValueError):
                generator.scan(root, static)

    def test_offline_records_are_optional_bounded_and_exact(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            binary = Path(directory) / "plugin.dll"
            binary.write_bytes(b"old package")
            self.assertEqual(manifest.read_binary_contracts(binary), {})
            record = manifest.CONTRACT_BEGIN + b"fixture.payload=2\n" + manifest.CONTRACT_END
            binary.write_bytes(record)
            self.assertEqual(manifest.read_binary_contracts(binary), {"fixture.payload": 2})
            for invalid in (record + record, record[:-1], manifest.CONTRACT_BEGIN + b"fixture.payload=2u\n" + manifest.CONTRACT_END,
                            manifest.CONTRACT_BEGIN + b"fixture.payload=0\n" + manifest.CONTRACT_END,
                            manifest.CONTRACT_BEGIN + b"fixture.payload=1\nfixture.payload=1\n" + manifest.CONTRACT_END):
                binary.write_bytes(invalid)
                with self.assertRaises(ValueError):
                    manifest.read_binary_contracts(binary)

    def test_packager_writes_native_and_python_selected_contracts(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            binary, base, abi, output = [root / name for name in ("plugin.dll", "base.ini", "abi.ini", "version.ini")]
            base.write_text("[plugin]\npackage_version=1\nslicer_version=1\n")
            binary.write_bytes(manifest.BEGIN + b"slic3r_plugin_types.h=4.0\n" + manifest.END +
                               manifest.CONTRACT_BEGIN + b"fixture.payload=2\n" + manifest.CONTRACT_END)
            subprocess.run([sys.executable, manifest.__file__, "--base", str(base), "--binary", str(binary),
                            "--output", str(output)], check=True)
            self.assertEqual(manifest.read_ini_contracts(output), manifest.read_binary_contracts(binary))
            abi.write_text("[abi]\nslic3r_plugin_types.h=4.0\n[contracts]\nfixture.python_payload=3\n")
            subprocess.run([sys.executable, manifest.__file__, "--base", str(base), "--abi", str(abi),
                            "--output", str(output)], check=True)
            self.assertEqual(manifest.read_ini_contracts(output), {"fixture.python_payload": 3})

    def test_static_header_cannot_declare_a_dynamic_contract(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            static = root / "static.inc"
            static.write_text("")
            header = root / "payload.h"
            header.write_text('#define SLIC3R_PLUGIN_API_FIXTURE_MAJOR 1u\n' + PROTECTION +
                '#define SLIC3R_PLUGIN_CONTRACT_FIXTURE_PAYLOAD(F) F("fixture.payload", 1)\n')
            with self.assertRaises(ValueError) as error:
                generator.scan(root, static)
            self.assertIn(str(header) + ":3:", str(error.exception))
            self.assertIn("statically versioned", str(error.exception))

    def test_python_base_contracts_merge_and_reject_conflicting_versions(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build/temp") as directory:
            root = Path(directory)
            base, abi, output = [root / name for name in ("base.ini", "abi.ini", "version.ini")]
            base.write_text("[plugin]\npackage_version=1\nslicer_version=1\n[contracts]\nfixture.local=2\nfixture.shared=3\n")
            abi.write_text("[abi]\nslic3r_plugin_types.h=4.0\n[contracts]\nfixture.sdk=1\nfixture.shared=3\n")
            command = [sys.executable, manifest.__file__, "--base", str(base), "--abi", str(abi), "--output", str(output)]
            subprocess.run(command, check=True)
            self.assertEqual(manifest.read_ini_contracts(output), {"fixture.local": 2, "fixture.sdk": 1, "fixture.shared": 3})
            abi.write_text("[abi]\nslic3r_plugin_types.h=4.0\n[contracts]\nfixture.local=4\n")
            result = subprocess.run(command, capture_output=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(b"Conflicting contract version: fixture.local", result.stderr)


if __name__ == "__main__":
    unittest.main()
