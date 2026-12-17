"""Exercise the distribution command without loading the synthetic libraries.

    CTest supplies the C++ test executable and, on Windows when built, the bridge ZIP.
    AssemblyTests runs each test in a temporary working directory created by setUp.
        package writes specific ZIPs with controlled headers, metadata and resources.
        run_tool runs the command, checking exit status and expected failure diagnostics.
        test_reader runs a hidden Catch2 case of test_plugin_repository.cpp in that directory.
        test_windows_versions uses the bridge ZIP to check DLL version resources.
"""
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import zipfile


TOOL = Path(__file__).resolve().parents[2] / "src/plugins_cpp/assemble_plugin.py"
PREFIX = "example_one_1.2+abc_2.7.64.0-alpha+test_"
LINUX = "linux_arm64"
MAC = "macos_x86_64"
VERSION = (b"[plugin]\npackage_version=1.2+abc\nslicer_version=2.7.64.0-alpha+test\n"
           b"[abi]\nslic3r_plugin_types.h=99.2\nextra.h=1.0\n[contracts]\nexample.feature=3\n")
DESCRIPTION = b"[plugin]\nid=example_one\nname=100% example\n[DEFAULT]\nCase=A\ncase=B\n"
FORMATTED = {"version.ini": VERSION.replace(b"=", b" = "),
             "description.ini": b"; comment\r\n" + DESCRIPTION.replace(b"\n", b"\r\n")}
RECORDS = (struct.pack("<16sI64s64s", b"SLIC3R_PLUGIN_V1", 1, b"1.2+abc", b"2.7.64.0-alpha+test")
           + b"SLIC3R_ABI_MANIFEST_V1_BEGIN\nslic3r_plugin_types.h=99.1\nSLIC3R_ABI_MANIFEST_V1_END\n\0"
           + b"SLIC3R_CONTRACT_MANIFEST_V1_BEGIN\nexample.feature=3\nSLIC3R_CONTRACT_MANIFEST_V1_END\n\0")
ELF = struct.pack("<6s12xH44x", b"\x7fELF\x02\x01", 183) + RECORDS
TRANSLATION = "locale/fr.mo"


def fat(wide=False):
    """Make two disjoint Mach-O images with separate copies of the native records."""
    header = struct.pack(">II", 0xcafebabf if wide else 0xcafebabe, 2)
    images = b""
    for cpu in (0x01000007, 0x0100000c):
        image = struct.pack("<II24x", 0xfeedfacf, cpu) + RECORDS
        header += struct.pack(">I4xQQ8x" if wide else ">I4xII4x", cpu, 80 + len(images), len(image))
        images += image
    return header.ljust(80, b"\0") + images


class AssemblyTests(unittest.TestCase):
    def setUp(self):
        """Keep the archives and any output from the C++ reader together for cleanup."""
        directory = tempfile.TemporaryDirectory(dir=Path.cwd())
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.output = self.root / (PREFIX + "universal.zip")

    def package(self, target, changes=None, prefix=PREFIX):
        """Write a specific ZIP, replacing or removing the entries named by the test."""
        path = self.root / (prefix + target + ".zip")
        base = f"bin/{target}/"
        files = {"description.ini": DESCRIPTION, "version.ini": VERSION, TRANSLATION: b"translation",
                 "helper.py": b"module", "python/plugin.py": b"runtime", base + "lib/helper": target.encode(),
                 base + "empty/": b""}
        if target == MAC:
            files[base + "plugin.dylib"] = fat()
        else:
            files[base + "plugin.so"] = ELF
        files.update(changes or {})
        with zipfile.ZipFile(path, "w") as archive:
            for name, data in files.items():
                if data is not None:
                    archive.writestr(name, data)
        return path

    def run_tool(self, *paths, failure=None):
        """Require success or an explicit refusal naming the expected conflict."""
        result = subprocess.run([sys.executable, "-B", TOOL, "-o", self.root, *paths],
                                capture_output=True, text=True)
        if failure is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertIn(failure, result.stderr)

    def test_reader(self):
        """Compare installed trees on both supplied targets and reject the other Mac CPU."""
        files = {**FORMATTED, "locale/été雪": "café雪".encode()}
        linux = self.package(LINUX, files)
        mac = self.package(MAC, files)
        # Clear the UTF-8 flag in both headers without changing the bytes read by the C++ reader.
        data = bytearray(linux.read_bytes())
        name = "locale/été雪".encode()
        for offset in (data.index(name) - 30 + 6, data.rindex(name) - 46 + 8):
            self.assertEqual(struct.unpack_from("<H", data, offset)[0], 0x800)
            struct.pack_into("<H", data, offset, 0)
        linux.write_bytes(data)
        self.run_tool(linux, mac)
        subprocess.run([READER, "[.plugin-assembler-reader]"], cwd=self.root, check=True)

    def test_stable(self):
        """Vary INI formatting and argument order without changing the selected common bytes."""
        linux = self.package(LINUX, {**FORMATTED, "locale/": b"", "empty/": b""})
        mac = self.package(MAC, {"empty/": b""})
        self.run_tool(mac, linux)
        before = self.output.read_bytes()
        self.run_tool(linux, mac)
        self.assertEqual(before, self.output.read_bytes())
        with zipfile.ZipFile(self.output) as archive:
            for name, data in FORMATTED.items():
                self.assertEqual(archive.read(name), data)
            self.assertIn("empty/", archive.namelist())
            self.assertEqual(archive.namelist().count(TRANSLATION), 1)

    def test_partial(self):
        """Rebuilding with either fat table width drops the omitted Linux target."""
        for wide in (False, True):
            mac = self.package(MAC, {f"bin/{MAC}/plugin.dylib": fat(wide)})
            self.run_tool(self.package(LINUX), mac)
            with zipfile.ZipFile(self.output) as archive:
                self.assertIn(f"bin/{LINUX}/plugin.so", archive.namelist())
            self.run_tool(mac)
            with zipfile.ZipFile(self.output) as archive:
                self.assertEqual([n for n in archive.namelist() if n.startswith("bin/")],
                                 [f"bin/{MAC}/{n}" for n in ("empty/", "lib/helper", "plugin.dylib")])

    def test_conflicts(self):
        """Reject different common files and requirements without replacing a published result."""
        linux = self.package(LINUX)
        self.run_tool(linux)
        before = self.output.read_bytes()
        for name, value in [(TRANSLATION, None), (TRANSLATION, b"other"), ("empty/", b""),
                            ("description.ini", DESCRIPTION.replace(b"Case=A", b"Case=C")),
                            ("version.ini", VERSION.replace(b"99.2", b"99.3")),
                            ("version.ini", VERSION + b"other.feature=1\n")]:
            with self.subTest(name=name, value=value):
                self.run_tool(linux, self.package(MAC, {name: value}),
                              failure=f"{name} missing or different: {LINUX} and {MAC}")
                self.assertEqual(before, self.output.read_bytes())
        self.run_tool(self.output, failure="specific")
        self.run_tool(linux, linux, failure="repeated")
        self.run_tool(linux, self.package(MAC, prefix=PREFIX.replace("+abc", "+abd")), failure="different builds")
        for version in ("1", "1.2.3.4.5", "1.2+bad..build", "2147483648.0"):
            self.run_tool(self.package(MAC, prefix=PREFIX.replace("1.2+abc", version)), failure="invalid version")

    def test_publication_failure(self):
        """Force replacement to fail and check that no temporary ZIP remains."""
        package = self.package(LINUX)
        self.output.mkdir()
        self.run_tool(package, failure=self.output.name)
        self.assertTrue(self.output.is_dir())
        self.assertEqual(set(self.root.iterdir()), {package, self.output})

    def test_windows_versions(self):
        """Change each bridge DLL version separately and require rejection before replacement."""
        if not BRIDGE:
            self.skipTest("No Windows bridge configured")
        self.run_tool(BRIDGE)
        published, = self.root.glob("*_universal.zip")
        before = published.read_bytes()
        altered = self.root / BRIDGE.name
        for field in ("ProductVersion", "SlicerVersion"):
            with zipfile.ZipFile(BRIDGE) as source, zipfile.ZipFile(altered, "w") as archive:
                for name in source.namelist():
                    data = source.read(name)
                    if name.endswith("/plugin.dll"):
                        # The UTF-16 value follows the key at a four-byte boundary in VERSIONINFO.
                        key = (field + "\0").encode("utf-16le")
                        start = (data.index(key) + len(key) + 3) & ~3
                        self.assertIn(data[start], b"0123456789")
                        data = data[:start] + b"X" + data[start + 1:]
                    archive.writestr(name, data)
            self.run_tool(altered, failure=f"VERSIONINFO {field} mismatch")
            self.assertEqual(published.read_bytes(), before)

    def test_binary(self):
        """Reject inconsistent CPU declarations, versions, header requirements and shared interfaces."""
        # A PE32+ header for x86-64 must not pass as Arm64, even with a matching ZIP layout.
        pe = struct.pack("<2s58xI4sH14xH2xH110x", b"MZ", 64, b"PE\0\0", 0x8664, 112, 0x20b)
        dll = "bin/windows_arm64/plugin.dll"
        self.run_tool(self.package("windows_arm64", {"bin/windows_arm64/plugin.so": None, dll: pe}),
                      failure="wrong binary format or CPU")
        pe32 = struct.pack("<2s58xI4sH14xH2xH110x", b"MZ", 64, b"PE\0\0", 0xaa64, 112, 0x10b)
        self.run_tool(self.package("windows_arm64", {"bin/windows_arm64/plugin.so": None, dll: pe32}),
                      failure="wrong binary format or CPU")
        elf = f"bin/{LINUX}/plugin.so"
        for data in (ELF[:18] + b">" + ELF[19:], ELF[:4] + b"\x01" + ELF[5:], fat(), ELF.replace(b"+abc", b"+abd"),
                     ELF.replace(b"99.1", b"99.3"), ELF.replace(b"feature=3", b"feature=4")):
            self.run_tool(self.package(LINUX, {elf: data}), failure=elf)
        dylib = f"bin/{MAC}/plugin.dylib"
        arm = struct.pack("<II24x", 0xfeedfacf, 0x0100000c)
        arm_fat = struct.pack(">III4xII4x", 0xcafebabe, 1, 0x0100000c, 28, len(arm)) + arm
        for data in (arm, arm_fat, struct.pack("<II24x", 0xfeedface, 0x01000007), fat()[:-1], fat(True)[:80]):
            self.run_tool(self.package(MAC, {dylib: data}), failure=dylib)
        for value in (VERSION.replace(b"+abc", b"+abd"), VERSION.replace(b"99.2", b"bad"),
                      VERSION.replace(b"feature=3", b"feature=0"), VERSION.replace(b"[plugin]", b"[DEFAULT]"),
                      VERSION.replace(b"feature=3", "feature=٣".encode())):
            self.run_tool(self.package(LINUX, {"version.ini": value}), failure="version.ini")
        for name, data in FORMATTED.items():
            self.run_tool(self.package(LINUX, {name: data + b"[extra]\n[broken=value\n"}), failure="invalid section")

    def test_inventory(self):
        """Check original names and types, plus collisions after removing the target prefix."""
        link = zipfile.ZipInfo("link")
        link.external_attr = 0o120777 << 16
        for name in ("../escape", "a//b", "a:stream", "NUL.txt", "a./b", link,
                     "plugin.py", "plugin.dll", "bin/other/foo", "Locale/other", "locale",
                     f"bin/{LINUX}/Locale/text", f"bin/{LINUX}/locale", f"bin/{LINUX}/{TRANSLATION}"):
            with self.subTest(name=name):
                self.run_tool(self.package(LINUX, {name: b"x"}), failure=LINUX)
        # Patch after writing so ZipInfo does not normalize NUL or backslashes.
        # Update the local header and the central directory to keep names consistent.
        for replacement in (b"bad\0entry", b"bad\\entry", b"helper.py", b"bad\xffentry"):
            path = self.package(LINUX, {"bad-entry": b"x"})
            path.write_bytes(path.read_bytes().replace(b"bad-entry", replacement))
            self.run_tool(path, failure=LINUX)
        path = self.package(LINUX)
        path.write_bytes(path.read_bytes().replace(b"translation", b"translatioN"))
        self.run_tool(path, failure="CRC")
        self.run_tool(self.package(LINUX, {f"bin/{LINUX}/plugin.so": None}), failure="missing")


if __name__ == "__main__":
    READER = Path(sys.argv.pop(1)).resolve()
    BRIDGE = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and sys.argv[1].endswith(".zip") else None
    unittest.main()
