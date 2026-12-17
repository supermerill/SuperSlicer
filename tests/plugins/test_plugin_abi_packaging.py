"""Check plugin ABI declarations and packaging without loading a native DLL.

Fixtures generate ctypes declarations and ABI catalogues from the real public
headers, then inspect callback signatures, constants, dependency requirements
and package manifests. Temporary package files belong to each fixture. These
checks do not establish that an external plugin library can be loaded or sliced.
Package fixtures compare version requirements with public header identities and
supported versions, catching missing requirements and incompatible versions
independently of platform library loading.

Representative direct calls in the generated mesh-query declaration test:

    test_mesh_query_plain_types_callbacks_and_diagnostics_are_generated()
        |-- generator.generate()
        |-- exec() [evaluate generated Python declarations only]
        `-- generator.generate_abi_catalog()

Host export list check:

    test_host_exports() compares generate_slic3r_api.py --host-export-names
    output against SLIC3R_HOST_API names matched directly in the public headers.

The generated callbacks are exercised with controlled Python functions; their
execution is not a call into the native host. Header-requirement tests also check
that surface edits, flow wrappers and model instance numbering declare their data-tree
dependency.
"""
import importlib.util
import json
from pathlib import Path
import sys
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src/plugins_cpp"))
sys.path.insert(0, str(ROOT / "src/libslic3r/Api/plugin/python"))
import write_plugin_abi_manifest as manifest
from slic3r_abi import ABI_HEADERS_ATTRIBUTE, abi_requires_headers


def load_python_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class AbiPackagingTests(unittest.TestCase):
    def test_host_exports(self):
        """Compare --host-export-names output with SLIC3R_HOST_API names in public headers."""
        expected = []
        for path in self.generator.HEADER_ROOT.rglob("*.h"):
            # Read names directly, independently of the generator's type parser.
            text = re.sub(r"/\*.*?\*/|//[^\n]*|^\s*#.*?$", " ", path.read_text(encoding="utf-8"), flags=re.S | re.M)
            expected.extend(re.findall(r"\bSLIC3R_HOST_API\b[^;()]*?\b([A-Za-z_]\w*)\s*\(", text))
        names = subprocess.check_output([sys.executable, "-B", self.generator.__file__, "--host-export-names"],
                                        text=True, timeout=30)
        self.assertTrue(expected)
        self.assertEqual(names.splitlines(), sorted(expected))

    def test_shared_contracts_follow_python_header_selection(self):
        namespace = {}
        exec(self.generator.generate(), namespace)
        self.assertEqual(namespace["SLIC3R_PLUGIN_CONTRACT_BRIDGE_PREPARATION_SURFACE"], ("bridge_preparation.surface", 2))
        self.assertEqual(namespace["FAN_POLICY_CONTEXT_PROPERTY_NAME"], "slic3r.printing_tool.fan_context")
        self.assertEqual(namespace["PRINTING_LAYER_TIME_PROPERTY_NAME"], "slic3r.printing_layer.time")
        # Read the same catalogue consumed by the analyzer; unrelated headers
        # contribute no contracts to a package's selected requirements.
        with tempfile.TemporaryDirectory() as directory:
            catalog, _path = self._write_catalog(Path(directory))
            selected = catalog.close_requirements({"slic3r_bridge.h"})
            text = self.analyzer.serialize_manifest(selected, catalog)
            self.assertIn("bridge_preparation.surface = 2", text)
            self.assertIn("support.pipeline_state = 1", text)
            text = self.analyzer.serialize_manifest(catalog.close_requirements(set()), catalog)
            self.assertNotIn("bridge_preparation.surface", text)

    @classmethod
    def setUpClass(cls):
        generator_path = ROOT / "src/libslic3r/Api/plugin/python/generate_slic3r_api.py"
        analyzer_path = ROOT / "src/libslic3r/Api/plugin/python/generate_python_plugin_abi.py"
        cls.generator = load_python_module("abi_generator", generator_path)
        cls.analyzer = load_python_module("python_plugin_abi_generator", analyzer_path)

    def test_mesh_query_plain_types_callbacks_and_diagnostics_are_generated(self):
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        cancel = namespace["MeshQueryCancel"]
        self.assertEqual([field[0] for field in cancel._fields_],
                         ["context", "is_cancelled"])
        self.assertEqual(ctypes.sizeof(cancel), 2 * ctypes.sizeof(ctypes.c_void_p))
        callback_type = cancel._fields_[1][1]
        callback = callback_type(lambda context: 1)
        self.assertEqual(cancel(None, callback).is_cancelled(None), 1)
        self.assertEqual(ctypes.sizeof(namespace["MeshQueryDiagnostic"]), 512)
        self.assertEqual(ctypes.sizeof(namespace["MeshQueryRay"]), 64)
        catalog = self.generator.generate_abi_catalog()
        self.assertIn("slic3r_mesh_queries.h", catalog)
        self.assertIn("slic3r_geometry_types.h", catalog)

    def test_python_abi_decorator_preserves_and_composes_targets(self):
        def binding():
            return 42

        original = binding
        binding = abi_requires_headers(" first.h ", "first.h")(binding)
        binding = abi_requires_headers("steps/second.h")(binding)
        self.assertIs(binding, original)
        self.assertEqual(binding(), 42)
        self.assertEqual(getattr(binding, ABI_HEADERS_ATTRIBUTE), ("first.h", "steps/second.h"))

        @abi_requires_headers("class.h")
        class Binding:
            @abi_requires_headers("method.h")
            def method(self):
                return 7

        self.assertEqual(getattr(Binding, ABI_HEADERS_ATTRIBUTE), ("class.h",))
        self.assertEqual(getattr(Binding.method, ABI_HEADERS_ATTRIBUTE), ("method.h",))
        self.assertEqual(Binding().method(), 7)
        with self.assertRaises(ValueError):
            abi_requires_headers()
        with self.assertRaises(ValueError):
            abi_requires_headers("")

    def test_native_registration_details_are_not_exposed(self):
        """Keep descriptor internals out of generated Python bindings."""
        namespace = {}
        exec(self.generator.generate(), namespace)
        self.assertNotIn("PLUGIN_CLEAR", namespace)
        self.assertNotIn("PLUGIN_GET_PLUGIN_DATA", namespace)
        self.assertNotIn("RawPluginDescriptor", namespace)
        for symbol in ("PLUGIN_SETUP", "PLUGIN_SETUP_RUN", "PLUGIN_RUN", "PluginRunContext"):
            self.assertNotIn(symbol, namespace)
        catalog = json.loads(self.generator.generate_abi_catalog())
        self.assertNotIn("PLUGIN_CLEAR", catalog["python_symbols"])
        self.assertNotIn("PLUGIN_GET_PLUGIN_DATA", catalog["python_symbols"])
        self.assertNotIn("RawPluginDescriptor", catalog["python_symbols"])

    def test_error_id_contract(self):
        """Check diagnostic constants, initialization return type and the headers that define generated manager functions."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        self.assertEqual(namespace["PLUGIN_ERROR_OK"], 0)
        self.assertEqual(namespace["PLUGIN_ERROR_GENERAL"], 1)
        catalog = json.loads(self.generator.generate_abi_catalog())
        for symbol in ("PLUGIN_ERROR_OK", "PLUGIN_ERROR_GENERAL"):
            self.assertEqual(catalog["python_symbols"][symbol], ["slic3r_plugin_types.h"])
        self.assertEqual(catalog["headers"]["slic3r_plugin_types.h"]["version"], [7, 0])
        self.assertNotIn("slic3r_plugin_run_context.h", catalog["headers"])
        self.assertNotIn("SLIC3R_PLUGIN_API_PLUGIN_RUN_CONTEXT", namespace)
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_STEP_SUPPORT_TOOLPATH"], 58)
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_STEP_GCODE_EXPORT"], 59)
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_FAN_POLICY"], 60)
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_PRINTING_LAYER_TIME"], 61)
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_PLUGIN_CALL_CONTEXT"], 62)
        self.assertEqual(catalog["headers"]["slic3r_config_def.h"]["version"], [1, 7])
        self.assertEqual(catalog["headers"]["slic3r_orchestrator.h"]["version"], [6, 0])
        self.assertEqual(catalog["headers"]["slic3r_def.h"]["version"], [1, 8])
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_PIPELINE_INTERFACE"], 63)
        self.assertEqual(catalog["headers"]["slic3r_pipeline_interface.h"]["version"], [1, 0])
        self.assertIn("slic3r_plugin_call_context.h", catalog["headers"]["slic3r_pipeline_interface.h"]["dependencies"])
        self.assertNotIn("RawPipelineInterface", catalog["python_symbols"])
        self.assertNotIn("RawPipelineInterface", namespace)
        self.assertEqual(namespace["PLUGIN_INITIALIZE"]._restype_, ctypes.c_int32)
        self.assertEqual(namespace["PLUGIN_INITIALIZE"]._argtypes_, (ctypes.c_void_p,))
        self.assertEqual(self.generator.ctype_expr("raw_plugin_log_level", set(), {}), "ctypes.c_int")
        self.assertIn("RawExclusiveGroupDef", namespace)
        for name in ("orchestrator_is_plugin_registered", "orchestrator_send_log"):
            self.assertIn("slic3r_orchestrator.h", catalog["c_functions"][name])
        for name in ("orchestrator_report_plugin_initialization_failure", "orchestrator_report_plugin_registration_warning",
                     "orchestrator_execute_plugin", "orchestrator_plugin_is_cancelled",
                     "orchestrator_plugin_report_warning", "orchestrator_plugin_report_error",
                     "orchestrator_plugin_report_progress"):
            self.assertNotIn(name, catalog["c_functions"])

    def test_plugin_call_context_contract(self):
        """Check the generated worker callback and ownership of the C exports in the ABI catalog."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        header = "slic3r_plugin_call_context.h"
        catalog = json.loads(self.generator.generate_abi_catalog())
        self.assertEqual(catalog["headers"][header]["version"], [1, 0])
        callback = namespace[self.generator.callback_name("plugin_call_task_fn")]
        self.assertIsNone(callback._restype_)
        self.assertEqual(callback._argtypes_, (ctypes.c_void_p, ctypes.c_uint32, ctypes.c_void_p, ctypes.c_void_p))
        for name in ("is_cancelled", "report_warning", "report_error", "report_progress",
                     "execution_storage", "parallel_for"):
            self.assertEqual(catalog["c_functions"]["plugin_call_" + name], [header])

    def test_perimeter_module_contract(self):
        """Check the ABI slot, generated hook signatures and manifest of the typed module."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        header = "slic3r_perimeter_generation_module.h"
        catalog = json.loads(self.generator.generate_abi_catalog())
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_PERIMETER_GENERATION_MODULE"], 64)
        self.assertEqual(catalog["headers"][header]["version"], [2, 0])
        self.assertIn(header + " = 2.0\n", self.generator.generate_abi_manifest())
        context = ctypes.POINTER(namespace["PerimeterGenerationContext"])
        node = ctypes.POINTER(namespace["PerimeterNode"])
        expected = {
            "start": (ctypes.c_void_p, (ctypes.c_void_p, ctypes.c_void_p, context)),
            "node": (None, (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, context, node)),
            "end": (None, (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, context)),
        }
        for hook, (result, args) in expected.items():
            callback_name = self.generator.callback_name(f"raw_perimeter_generation_module_{hook}_fn")
            callback = namespace[callback_name]
            self.assertEqual(callback._restype_, result)
            self.assertEqual(callback._argtypes_, args)
        self.assertEqual(
            [name for name, _ in namespace["RawPerimeterGenerationModuleInterface"]._fields_],
            ["header", "start", "before", "after", "end"],
        )

    def test_infill_pattern_interface_contract(self):
        """Check the independent pattern slot and generated session table."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        header = "slic3r_infill_pattern.h"
        catalog = json.loads(self.generator.generate_abi_catalog())
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_INFILL_PATTERN_INTERFACE"], 65)
        self.assertEqual(catalog["headers"][header]["version"], [1, 0])
        self.assertIn(header + " = 1.0\n", self.generator.generate_abi_manifest())
        fields = namespace["RawInfillPatternInterface"]._fields_
        self.assertEqual([name for name, _ in fields], ["header", "requires_preparation", "prepare", "generate", "finish"])
        self.assertIs(fields[1][1], ctypes.c_bool)

    def test_infill_recipe_modifier_contract(self):
        """Check the additive slot, ctypes callback and inferred manifest contract."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        header = "slic3r_infill_recipe_modifier.h"
        catalog = json.loads(self.generator.generate_abi_catalog())
        self.assertEqual(namespace["SLIC3R_PLUGIN_API_INFILL_RECIPE_MODIFIER"], 66)
        self.assertEqual(catalog["headers"][header]["version"], [1, 0])
        self.assertIn(header + " = 1.0\n", self.generator.generate_abi_manifest())
        callback = namespace[self.generator.callback_name("raw_infill_recipe_modify_fn")]
        self.assertEqual(callback._restype_, ctypes.c_int32)
        self.assertEqual(callback._argtypes_, (
            ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(namespace["RunCtxInfillSurfaceRecipeModifier"])))
        self.assertEqual([name for name, _ in namespace["RawInfillSurfaceRecipeModifierInterface"]._fields_],
                         ["header", "modify"])

    def test_perimeter_island_batch(self):
        """Keep the batch layout and include the explicit island call ABI in the manifest."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        island = namespace["RunCtxGeneratePerimeter"]
        batch = namespace["PipelinePerimeterPayload"]
        self.assertEqual(batch._fields_, [("count", ctypes.c_uint32), ("islands", ctypes.POINTER(island))])
        self.assertEqual([name for name, _ in island._fields_],
                         ["print", "object", "layer", "island", "host_context", "run_region_group",
                          "set_region_island_extrusion", "run_island"])
        self.assertIn("steps/slic3r_step_perimeter.h = 2.0\n", self.generator.generate_abi_manifest())

    def test_infill_object_batch(self):
        """Check that infill keeps its record layout while requiring the new body signature."""
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        record = namespace["RunCtxGenerateInfill"]
        batch = namespace["PipelineInfillPayload"]
        self.assertEqual(batch._fields_, [("count", ctypes.c_uint32), ("objects", ctypes.POINTER(record))])
        self.assertEqual(
            [name for name, _ in record._fields_],
            ["print", "object", "host_context", "resolve_pattern_id", "pattern_plugin_id",
             "generate_pattern", "modify_surface_recipe", "append_region_island_extrusion",
             "report_pattern_assignments", "run_island"],
        )
        callback = record._fields_[-1][1]
        self.assertEqual(callback._restype_, ctypes.c_int32)
        # Forward C struct tags are opaque in generated callback signatures.
        self.assertEqual(callback._argtypes_[:4], (ctypes.c_void_p,) * 4)
        body = callback._argtypes_[4]
        self.assertEqual(body._restype_, ctypes.c_int32)
        self.assertEqual(body._argtypes_, (ctypes.c_void_p,) * 3)
        append = dict(record._fields_)["append_region_island_extrusion"]
        self.assertEqual(append._restype_, ctypes.c_int32)
        self.assertEqual(append._argtypes_, (ctypes.c_void_p, ctypes.c_void_p,
                                             ctypes.c_int32, ctypes.c_void_p))
        header = "steps/slic3r_step_infill.h"
        self.assertEqual(json.loads(self.generator.generate_abi_catalog())["headers"][header]["version"], [3, 0])
        self.assertIn(header + " = 3.0\n", self.generator.generate_abi_manifest())

    # Verify the generated batch wraps the unchanged per-group record.
    def test_layer_extrusion_edit_batch(self):
        import ctypes
        namespace = {}
        exec(self.generator.generate(), namespace)
        record = namespace["RunCtxLayerExtrusionEdition"]
        self.assertEqual(namespace["RunCtxLayerExtrusionEditionBatch"]._fields_, [
            ("count", ctypes.c_uint32),
            ("groups", ctypes.POINTER(record)),
        ])
        self.assertEqual([name for name, _ in record._fields_],
                         ["print", "plan", "group", "layer_group", "group_idx", "layer_group_idx"])
        header = "steps/slic3r_step_layer_extrusion_edit.h"
        self.assertEqual(json.loads(self.generator.generate_abi_catalog())["headers"][header]["version"], [2, 0])
        self.assertIn(header + " = 2.0\n", self.generator.generate_abi_manifest())

    def test_minimal_layer_editor_generates_its_pipeline_requirements(self):
        """Package a subclass that does not directly import the general pipeline base."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            entry = root / "editor.py"
            entry.write_text(
                "from steps.layer_extrusion_edit import LayerExtrusionEditPlugin\n"
                "class Editor(LayerExtrusionEditPlugin):\n"
                "    def edit_group(self, call, group, session, scratch): pass\n",
                encoding="utf-8",
            )
            output = root / "abi.ini"
            subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                            "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                            "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
            abi = manifest.read_ini_abi(output)
            self.assertEqual(abi["slic3r_pipeline_interface.h"], (1, 0))
            self.assertEqual(abi["slic3r_plugin_call_context.h"], (1, 0))
            self.assertEqual(abi["steps/slic3r_step_layer_extrusion_edit.h"], (2, 0))

    def test_union_and_failed_generation_never_publish_partial_output(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            binary, base, abi, output = (root / name for name in ("plugin.dll", "base.ini", "abi.ini", "version.ini"))
            binary.write_bytes(manifest.BEGIN + b"slic3r_plugin_types.h=1.0\nslic3r_extrusion_entity.h=0.0\n" + manifest.END)
            base.write_text("[plugin]\npackage_version=1.0.0\nslicer_version=999.0.0\n", encoding="utf-8")
            abi.write_text("[abi]\nslic3r_extrusion_entity.h=1.0\n", encoding="utf-8")
            command = [sys.executable, manifest.__file__, "--base", str(base), "--binary", str(binary),
                       "--abi", str(abi), "--output", str(output)]
            subprocess.run(command, check=True, capture_output=True)
            self.assertEqual(manifest.read_ini_abi(output), {
                "slic3r_plugin_types.h": (1, 0), "slic3r_extrusion_entity.h": (1, 0)})
            previous = output.read_bytes()
            binary.write_bytes(b"missing metadata")
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertEqual(output.read_bytes(), previous)

    def test_record_validation(self):
        good = manifest.BEGIN + b"slic3r_plugin_types.h=1u.0u\n" + manifest.END
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "plugin.dll"
            binary.write_bytes(b"not an executable" + good)
            self.assertEqual(manifest.read_binary_abi(binary), {"slic3r_plugin_types.h": (1, 0)})
            for bad in (b"", good + good, good[:-1], manifest.BEGIN + b"a.h=1.0\na.h=1.0\n" + manifest.END):
                binary.write_bytes(bad)
                with self.assertRaises(ValueError):
                    manifest.read_binary_abi(binary)

    def test_python_header_coverage(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "abi.ini"
            output.write_text(self.generator.generate_abi_manifest(), encoding="utf-8")
            versions = manifest.read_ini_abi(output)
            self.assertEqual(versions["slic3r_plugin_types.h"], (7, 0))
            self.assertNotIn("slic3r_pipeline_interface.h", versions)
            for header in self.generator.header_paths():
                if re.search(r"^#define SLIC3R_PLUGIN_API_\w+_MAJOR\s+\d+", header.read_text(encoding="utf-8"), re.MULTILINE):
                    self.assertIn(header.relative_to(self.generator.HEADER_ROOT).as_posix(), versions)

            first = self.generator.generate_abi_catalog()
            self.assertEqual(first, self.generator.generate_abi_catalog())
            catalog = json.loads(first)
            self.assertEqual(catalog["headers"]["steps/slic3r_step_support.h"]["version"], [2, 0])
            self.assertIn("steps/slic3r_step_support.h", catalog["python_symbols"]["PipelineGenerateSupportPayload"])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_support_toolpath.h"]["version"], [3, 0])
            self.assertIn("steps/slic3r_step_support_toolpath.h", catalog["python_symbols"]["RunCtxSupportToolpath"])
            self.assertIn("slic3r_extrusion_entity.h", catalog["c_functions"]["extrusion_is_loop"])
            self.assertIn("slic3r_geometry.h", catalog["python_symbols"]["CPoint"])
            self.assertIn("slic3r_plugin_types.h", catalog["python_symbols"]["PLUGIN_INITIALIZE"])
            self.assertIn("slic3r_slicing_step.h", catalog["python_symbols"]["STEP_ORDERING"])
            seam_header = "steps/slic3r_step_seam_placer.h"
            self.assertEqual(catalog["headers"][seam_header]["version"], [4, 0])
            self.assertIn(
                seam_header, catalog["python_symbols"]["RawSeamPlacerInterface"],
            )
            self.assertNotIn("RawSeamPlacerInstance", catalog["python_symbols"])
            self.assertEqual(catalog["headers"]["slic3r_orchestrator.h"]["version"], [6, 0])
            self.assertEqual(catalog["headers"]["slic3r_bridge_detector.h"]["version"], [2, 0])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_bridge_detector.h"]["version"], [2, 0])
            self.assertEqual(catalog["python_symbols"]["BridgeDetectorCreateInput"], ["slic3r_bridge_detector.h"])
            self.assertIn("slic3r_orchestrator.h", catalog["c_functions"]["orchestrator_create_bridge_detector"])
            self.assertIn("slic3r_orchestrator.h", catalog["c_functions"]["orchestrator_read_gcode"])
            for name in ("orchestrator_encode_gcode_thumbnail",
                         "orchestrator_gcode_thumbnail_supports_images"):
                self.assertIn("slic3r_orchestrator.h", catalog["c_functions"][name])
            for name in ("destroy", "detect_angle", "coverage", "unsupported_edges", "get_angle",
                         "set_max_bridge_length", "get_max_bridge_length", "set_layer_id", "get_layer_id"):
                self.assertEqual(catalog["c_functions"]["bridge_detector_" + name], ["slic3r_bridge_detector.h"])
            self.assertEqual(catalog["headers"]["slic3r_gcode_thumbnail.h"]["version"], [3, 0])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_gcode_thumbnail.h"]["version"], [2, 0])
            self.assertIn("RawGcodeThumbnailRenderer", catalog["python_symbols"])
            self.assertNotIn("RawGcodeThumbnailEncoderInstance", catalog["python_symbols"])
            self.assertEqual(catalog["headers"]["slic3r_gcode_firmware.h"]["version"], [7, 0])
            self.assertEqual(catalog["headers"]["slic3r_gcode_reader.h"]["version"], [3, 0])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_gcode.h"]["version"], [8, 0])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_gcode_firmware.h"]["version"], [7, 0])
            self.assertNotIn("RawGcodeReaderInterface", catalog["python_symbols"])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_wipetower.h"]["version"], [4, 0])
            self.assertEqual(catalog["headers"]["steps/slic3r_step_wipe_tower_wipe.h"]["version"], [3, 0])
            self.assertIn("steps/slic3r_step_wipe_tower_wipe.h",
                          catalog["headers"]["steps/slic3r_step_wipetower.h"]["dependencies"])
            self.assertIn("CWipeTowerRequest", catalog["python_symbols"])
            self.assertNotIn("RawWipeTowerWipeInterface", catalog["python_symbols"])
            for header, symbol, version in (("slic3r_fan_policy.h", "CFanPolicyContext", [2, 0]),
                                            ("slic3r_printing_layer_time.h", "CPrintingLayerTimeProperty", [1, 0])):
                self.assertEqual(catalog["headers"][header]["version"], version)
                self.assertEqual(catalog["headers"][header]["dependencies"], [])
                self.assertEqual(catalog["headers"][header].get("contracts", {}), {})
                self.assertEqual(catalog["python_symbols"][symbol], [header])
            self.assertNotIn(
                "slic3r_gcode_thumbnail.h",
                catalog["headers"]["steps/slic3r_step_gcode.h"]["dependencies"],
            )
            self.assertEqual(
                catalog["headers"]["slic3r_extrusion_entity.h"]["dependencies"],
                sorted(catalog["headers"]["slic3r_extrusion_entity.h"]["dependencies"]))

    def test_high_level_helpers_declare_their_native_contracts(self):
        """Check wrapper dependencies, and that the C detour function is listed under slic3r_clipper.h."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            catalog, _catalog_path = self._write_catalog(Path(directory))
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            for symbol, header in (("fan_policy_context_key", "slic3r_fan_policy.h"),
                                   ("printing_layer_time_property_key", "slic3r_printing_layer_time.h"),
                                   ("validate_fan_policy_context", "slic3r_fan_policy.h"),
                                   ("validate_printing_layer_time", "slic3r_printing_layer_time.h")):
                self.assertIn(header, bindings.symbols[symbol])

            for method in (
                "path_count",
                "bounding_box",
            ):
                with self.subTest(method=method):
                    self.assertIn("slic3r_clipper.h", bindings.methods[method])

            for method in (
                "empty",
                "slice_to_polygons",
                "slice_to_expolygons",
                "is_model_part",
                "is_negative",
                "is_modifier",
                "is_support_enforcer",
                "is_support_blocker",
                "is_support_modifier",
                "is_support_column",
                "is_no_support_zone",
                "is_support_interface_column",
                "is_support_geometry_modifier",
                "is_seam_position",
                "is_brim",
                "is_fdm_support_painted",
                "is_seam_painted",
                "is_mm_painted",
            ):
                with self.subTest(method=method):
                    self.assertIn("slic3r_volume.h", bindings.methods[method])

            # The ExPolygon slicing runs its post-processing through the Clipper and geometry API.
            for headers in (
                bindings.methods["slice_to_expolygons"],
                bindings.class_methods[("SlicingObject", "slice_volume_to_expolygons")],
            ):
                for header in ("slic3r_volume.h", "slic3r_clipper.h", "slic3r_geometry.h", "slic3r_utils.h"):
                    self.assertIn(header, headers)

            self.assertIn(
                "slic3r_volume.h",
                bindings.symbols["project_painting_to_polygons"],
            )
            self.assertNotIn("GCodeFirmwareSession", bindings.symbols)
            self.assertNotIn("GCodeFirmwareContext", bindings.symbols)
            self.assertIn(
                "slic3r_gcode_script.h",
                bindings.symbols["GCodeScriptProcessorView"],
            )
            self.assertNotIn("gcode_firmware", bindings.methods)

            for surface_type in (
                "MutableSurface",
                "StoredSurface",
                "StoredSurfaceCollection",
            ):
                with self.subTest(surface_type=surface_type):
                    self.assertIn(
                        "slic3r_data_tree.h",
                        bindings.symbols[surface_type],
                    )

            for surface_method in (
                "has_any_flag",
                "has_all_flags",
                "copy_properties_from",
                "append_like",
                "append_like_move",
                "mutable_at",
                "back_mutable",
            ):
                with self.subTest(surface_method=surface_method):
                    self.assertIn(
                        "slic3r_data_tree.h",
                        bindings.methods[surface_method],
                    )

            for data_tree_method in (
                "bridging_flow",
                "bottom_z",
                "convex_hull_bounding_box",
                "copy_from",
                "curled_line",
                "curled_line_count",
                "curled_lines",
                "flow",
                "instance_count",
                "instance_shift",
                "object",
                "region",
                "region_count",
                "regions",
            ):
                with self.subTest(data_tree_method=data_tree_method):
                    self.assertIn(
                        "slic3r_data_tree.h",
                        bindings.methods[data_tree_method],
                    )

            for config_symbol in ("ConfigPoint", "GraphData"):
                with self.subTest(config_symbol=config_symbol):
                    self.assertIn(
                        "slic3r_config_option.h",
                        bindings.symbols[config_symbol],
                    )

            for config_method in (
                "bool_or_default",
                "computed_float_or_default",
                "effective_float_or_percent_or_default",
                "float_or_default",
                "float_or_percent_or_default",
                "get_point",
                "get_string",
                "graph",
                "graph_or_default",
                "int_or_default",
                "point_or_default",
                "string_or_default",
                "vector_bool_or_default",
                "vector_effective_float_or_percent_or_default",
                "vector_float_or_default",
                "vector_float_or_percent_or_default",
                "vector_graph_or_default",
                "vector_int_or_default",
                "vector_point_or_default",
                "vector_string_or_default",
            ):
                with self.subTest(config_method=config_method):
                    self.assertIn(
                        "slic3r_config_option.h",
                        bindings.methods[config_method],
                    )

            self.assertIn("slic3r_geometry.h", bindings.symbols["LineDistancer"])
            for geometry_helper in (
                "convex_hull",
                "expolygons_to_polylines",
            ):
                with self.subTest(geometry_helper=geometry_helper):
                    self.assertIn(
                        "slic3r_geometry.h",
                        bindings.symbols[geometry_helper],
                    )

            self.assertIn("slic3r_clipper.h",
                          catalog.c_functions["clipper_detour_polyline_expolygons"])
            for clipper_helper in (
                "clipper_clip_expolygons_with_subject_bbox",
                "clipper_diff_ex",
                "clipper_diff_polyline_expolygons",
                "clipper_detour_polyline_expolygons",
                "clipper_expand",
                "clipper_intersection_ex",
                "clipper_intersection_polyline_expolygons",
                "clipper_split_polyline_expolygons",
                "clipper_variable_offset_inner",
                "clipper_variable_offset_inner_ex",
            ):
                with self.subTest(clipper_helper=clipper_helper):
                    self.assertIn(
                        "slic3r_clipper.h",
                        bindings.symbols[clipper_helper],
                    )

            for visitor in (
                "ExtrusionTreeVisitorBase",
                "ExtrusionTreeConstVisitor",
                "ExtrusionTreeVisitor",
            ):
                with self.subTest(visitor=visitor):
                    self.assertIn(
                        "slic3r_extrusion_entity.h",
                        bindings.symbols[visitor],
                    )
                    self.assertIn(
                        "slic3r_extrusion_property.h",
                        bindings.symbols[visitor],
                    )

            self.assertIn(
                "slic3r_orchestrator.h",
                bindings.symbols["PluginPropertyKey"],
            )
            for layer_helper in (
                "layer_adhesion_property",
                "layer_has_adhesion_kind",
                "layer_is_brim",
                "layer_is_normal_skirt",
                "layer_is_skirt_first_layer_only",
            ):
                with self.subTest(layer_helper=layer_helper):
                    self.assertIn(
                        "slic3r_data_tree.h",
                        bindings.symbols[layer_helper],
                    )

            for region_method in ("lookup_at_point",):
                with self.subTest(region_method=region_method):
                    self.assertIn(
                        "slic3r_data_tree.h",
                        bindings.methods[region_method],
                    )

            for perimeter_method in ("region_settings", "perimeter_flow"):
                with self.subTest(perimeter_method=perimeter_method):
                    self.assertIn(
                        "steps/slic3r_step_perimeter.h",
                        bindings.methods[perimeter_method],
                    )

            for orchestrator_symbol in ("OrchestratorView", "PluginView"):
                with self.subTest(orchestrator_symbol=orchestrator_symbol):
                    self.assertIn(
                        "slic3r_orchestrator.h",
                        bindings.symbols[orchestrator_symbol],
                    )
            self.assertIn("slic3r_bridge_detector.h", bindings.symbols["BridgeDetector"])
            self.assertIn("slic3r_bridge_detector.h", bindings.methods["create_bridge_detector"])

            execution_methods = {
            }
            for method, header in execution_methods.items():
                with self.subTest(execution_method=method):
                    self.assertIn(header, bindings.methods[method])
            for role, record, accessor in (
                ("pre_infill", "RunCtxPrepareInfill", "pre_infill_context"),
                ("infill_group", "RunCtxGroupInfillRegions", "infill_grouping_context"),
                ("support_spot", "RunCtxDetectSupportSpots", "support_spot_context"),
            ):
                with self.subTest(unwired_step=role):
                    header = f"steps/slic3r_step_{role}.h"
                    self.assertEqual(catalog.headers[header]["version"], [2, 0])
                    self.assertIn(header, catalog.python_symbols[record])
                    self.assertNotIn(accessor, bindings.methods)
            for name in ("SupportBatch", "SupportObject"):
                self.assertIn("steps/slic3r_step_support.h", bindings.symbols[name])
            for name in ("SupportToolpathBatch", "SupportToolpathObject"):
                self.assertIn("steps/slic3r_step_support_toolpath.h", bindings.symbols[name])

            self.assertIn("slic3r_plugin_call_context.h",
                          bindings.method_requirements("PluginCall", "serial_for"))
            self.assertNotIn("PluginProgress", bindings.symbols)
            self.assertNotIn("parallel_for_storage_with_progress", bindings.symbols)

            auxiliary_headers = bindings.symbols[
                "build_auxiliary_layer_regions_from_subject"
            ]
            for header in (
                "slic3r_clipper.h",
                "slic3r_config.h",
                "slic3r_config_option.h",
                "slic3r_data_tree.h",
                "slic3r_geometry.h",
                "slic3r_volume.h",
            ):
                with self.subTest(auxiliary_header=header):
                    self.assertIn(header, auxiliary_headers)

            print_helper_headers = {
                "slic3r_config.h",
                "slic3r_config_option.h",
                "slic3r_data_tree.h",
            }
            for helper_name in (
                "object_extruders",
                "collect_object_printing_extruders",
                "collect_print_extruders_for_skirt",
                "get_object_first_layer_height",
                "get_min_first_layer_height",
                "e_per_mm",
            ):
                with self.subTest(print_helper=helper_name):
                    self.assertTrue(
                        print_helper_headers.issubset(bindings.symbols[helper_name])
                    )
                    self.assertTrue(
                        print_helper_headers.issubset(bindings.methods[helper_name])
                    )
            self.assertIn("slic3r_def.h", bindings.symbols["check_z_step"])
            self.assertIn("slic3r_def.h", bindings.methods["check_z_step"])
            self.assertNotIn("slic3r_print_helpers.h", catalog.headers)

            # The private v3 fixture must not supply symbols to shipped Python packages.
            for seam_symbol in (
                "SeamPlacer",
                "SeamPlacerContext",
                "SeamPlacerSession",
                "make_seam_placer_instance",
            ):
                with self.subTest(seam_symbol=seam_symbol):
                    self.assertNotIn(seam_symbol, bindings.symbols)
            self.assertNotIn("seam_placer_context", bindings.methods)
            self.assertNotIn("seam_placer_plan", bindings.methods)
            self.assertNotIn("publish_seam_placer", bindings.methods)
            self.assertIn("steps/slic3r_step_seam_placer.h", bindings.methods["place_seam"])

    def test_auxiliary_fill_surface_mutator_abi(self):
        """Surface writes and object queries declare the current data-tree API."""
        with tempfile.TemporaryDirectory() as directory:
            catalog, _catalog_path = self._write_catalog(Path(directory))
            self.assertEqual(catalog.headers["slic3r_data_tree.h"]["version"], [5, 7])
            self.assertIn("slic3r_data_tree.h", catalog.c_functions["layer_region_island_set_fill_surfaces"])
            for function in ("object_has_model", "object_get_support_flow", "object_get_region_flow",
                              "object_get_support_flow_mm", "object_get_region_flow_mm",
                              "print_get_default_region_config",
                              "print_get_default_object_config", "print_resolve_default_region_config",
                              "surface_collection_set_type", "surface_collection_set_bridge_angle"):
                self.assertIn("slic3r_data_tree.h", catalog.c_functions[function])
            bindings = self.analyzer.build_binding_index(ROOT / "src/libslic3r/Api/plugin/python", catalog)
            self.assertIn("slic3r_data_tree.h", bindings.methods["has_model"])
            for method in ("set_fill_surfaces", "support_flow", "region_flow", "support_flow_mm", "region_flow_mm", "set_type", "set_bridge_angle", "default_region_config", "default_object_config"):
                self.assertIn("slic3r_data_tree.h", bindings.methods[method])

    def test_property_reference_abi(self):
        """Property references bind edit() and view() to their owner's header, not to the other owner's."""
        data_tree = "slic3r_data_tree.h"
        extrusion = "slic3r_extrusion_property.h"
        with tempfile.TemporaryDirectory() as directory:
            catalog, _catalog_path = self._write_catalog(Path(directory))
            bindings = self.analyzer.build_binding_index(ROOT / "src/libslic3r/Api/plugin/python", catalog)
            for owner, method, header, other in (
                ("ConstPluginProperties", "view", data_tree, extrusion),
                ("PluginProperties", "edit", data_tree, extrusion),
                ("ExtrusionPropertyReadMixin", "view", extrusion, data_tree),
                ("ExtrusionPropertyMutableMixin", "edit", extrusion, data_tree),
            ):
                with self.subTest(owner=owner, method=method):
                    self.assertIn(header, bindings.class_methods[(owner, method)])
                    self.assertNotIn(other, bindings.class_methods[(owner, method)])
            self.assertIn(data_tree, bindings.symbols["_plugin_property_data_functions"])
            self.assertIn(extrusion, bindings.symbols["_extrusion_property_data_functions"])

    def _write_catalog(self, root):
        catalog_path = root / "catalog.json"
        catalog_path.write_text(self.generator.generate_abi_catalog(), encoding="utf-8")
        return self.analyzer.AbiCatalog.load(catalog_path), catalog_path

    def test_python_plugin_analysis_combines_raw_symbols_wrappers_and_local_imports(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            catalog, _catalog_path = self._write_catalog(root)
            runtime.joinpath("slic3r_api.py").write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('slic3r_config.h')\n"
                "def wrapped(): pass\n"
                "class First:\n"
                " @abi_requires_headers('slic3r_geometry.h')\n"
                " def touch(self): pass\n"
                "class Second:\n"
                " @abi_requires_headers('slic3r_extrusion_entity.h')\n"
                " def touch(self): pass\n",
                encoding="utf-8")
            runtime.joinpath("slic3r_geometry_views.py").write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('slic3r_geometry.h')\n"
                "class GeometryView: pass\n",
                encoding="utf-8")
            runtime.joinpath("slic3r_abi.py").write_text("def abi_requires_headers(*headers): pass\n", encoding="utf-8")
            root.joinpath("helper.py").write_text(
                "from slic3r_api import CPoint\n"
                "def use_type(value: CPoint): return value\n", encoding="utf-8")
            root.joinpath("relative_helper.py").write_text(
                "from slic3r_api import STEP_ORDERING\n"
                "def ordering_step(): return STEP_ORDERING\n", encoding="utf-8")
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import wrapped as wrapped_alias\n"
                "from slic3r_geometry_views import GeometryView\n"
                "from helper import use_type\n"
                "from .relative_helper import ordering_step\n"
                "def register_plugin(api):\n"
                " wrapped_alias()\n"
                " GeometryView()\n"
                " api.host.extrusion_is_loop(0)\n"
                " unknown.touch()\n",
                encoding="utf-8")

            bindings = self.analyzer.build_binding_index(runtime, catalog)
            requirements = self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            self.assertTrue({
                "slic3r_plugin_types.h",
                "slic3r_config.h",
                "slic3r_geometry.h",
                "slic3r_extrusion_entity.h",
                "slic3r_slicing_step.h",
            }.issubset(requirements))

    def test_typed_context_methods_require_only_their_own_context(self):
        """Require the typed header for storage, status and diagnostic operations."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            self.assertIn("steps/slic3r_step_support_demand.h",
                          bindings.method_requirements("PluginCall", "support_demand_get_island_mutable"))
            for method in (
                "execution_storage",
                "is_cancelled",
                "report_warning",
                "report_error",
                "report_progress",
            ):
                with self.subTest(method=method):
                    self.assertEqual(bindings.method_requirements("PluginCall", method),
                                     {"slic3r_plugin_call_context.h"})

    def test_python_script_views_do_not_require_encoder_or_firmware_contracts(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import GCodeScriptContext, GCodeScriptProcessorView\n"
                "def create():\n"
                " return GCodeScriptContext, GCodeScriptProcessorView\n",
                encoding="utf-8",
            )
            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )
            self.assertIn("slic3r_plugin_types.h", requirements)
            self.assertIn("slic3r_gcode_script.h", requirements)
            self.assertNotIn("slic3r_gcode_firmware.h", requirements)
            self.assertNotIn("steps/slic3r_step_gcode_firmware.h", requirements)
            self.assertNotIn("steps/slic3r_step_seam_placer.h", requirements)
            self.assertNotIn("slic3r_bridge_detector.h", requirements)

    def test_typed_non_firmware_methods_do_not_require_firmware_contracts(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import ConfigOption, Print, PrintingPlan\n"
                "def inspect(print_view: Print, option: ConfigOption, plan: PrintingPlan):\n"
                " print_view.config()\n"
                " option.get_int()\n"
                " plan.valid()\n",
                encoding="utf-8",
            )

            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )

            self.assertIn("slic3r_config_option.h", requirements)
            self.assertIn("slic3r_printing_plan.h", requirements)
            self.assertNotIn("slic3r_gcode_script.h", requirements)
            self.assertNotIn("slic3r_gcode_firmware.h", requirements)
            self.assertNotIn("steps/slic3r_step_gcode_firmware.h", requirements)

    def test_object_constructor_receiver_requires_data_tree(self):
        """Check the manifest when the only data-tree operation is a direct Object method call."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import Object\n"
                "def inspect(api, handle):\n"
                "    return Object(api, handle).has_model()\n",
                encoding="utf-8",
            )
            requirements = self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            manifest = self.analyzer.serialize_manifest(requirements, catalog)
            self.assertIn("slic3r_data_tree.h = 5.7", manifest.splitlines())

    def test_model_instance_numbers_requires_plan_and_data_tree(self):
        """Verify the public import and manifest for a script that only numbers model instances."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            generated = root / "slic3r_api_generated.py"
            generated.write_text(self.generator.generate(), encoding="utf-8")
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import model_instance_numbers\n"
                "def inspect(plan):\n"
                "    return model_instance_numbers(plan)\n",
                encoding="utf-8",
            )
            result = subprocess.run(
                [sys.executable, "-I", "-B", "-c",
                 "import sys; sys.path[:0] = sys.argv[1:3]; import plugin; "
                 "assert callable(plugin.model_instance_numbers)",
                 str(runtime), str(root)],
                capture_output=True, text=True, timeout=30,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            requirements = self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            manifest = self.analyzer.serialize_manifest(requirements, catalog)
            self.assertIn("slic3r_printing_plan.h = 7.0", manifest.splitlines())
            self.assertIn("slic3r_data_tree.h = 5.7", manifest.splitlines())

    def test_unknown_computed_receiver_does_not_require_data_tree(self):
        """Do not select SDK methods by name when a local factory's return type is unknown."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "class LocalObject:\n"
                "    def has_model(self):\n"
                "        return False\n"
                "def make_local_object():\n"
                "    return LocalObject()\n"
                "make_local_object().has_model()\n",
                encoding="utf-8",
            )
            requirements = self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            manifest = self.analyzer.serialize_manifest(requirements, catalog)
            self.assertNotIn("slic3r_data_tree.h", manifest)

    def test_printing_plan_iterator_items_keep_their_receiver_type(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import PrintingPlan\n"
                "def inspect(plan: PrintingPlan):\n"
                " for group in plan.groups():\n"
                "  group.valid()\n"
                " groups = plan.groups()\n"
                " for assigned_group in groups:\n"
                "  assigned_group.valid()\n"
                " for direct_group in plan:\n"
                "  direct_group.valid()\n",
                encoding="utf-8",
            )

            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )

            self.assertIn("slic3r_printing_plan.h", requirements)
            self.assertNotIn("slic3r_gcode_script.h", requirements)
            self.assertNotIn("slic3r_gcode_firmware.h", requirements)
            self.assertNotIn("steps/slic3r_step_gcode_firmware.h", requirements)

    def test_printing_plan_comprehensions_do_not_require_firmware_contracts(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        expressions = {
            "list": "[group.valid() for group in plan.groups()]",
            "set": "{group.valid() for group in plan.groups()}",
            "dict": "{group.address: group.valid() for group in plan.groups()}",
            "generator": "(group.valid() for group in plan.groups())",
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            for kind, expression in expressions.items():
                with self.subTest(comprehension=kind):
                    entry.write_text(
                        "from slic3r_api import PrintingPlan\n"
                        "def inspect(plan: PrintingPlan):\n"
                        f" return {expression}\n",
                        encoding="utf-8",
                    )
                    requirements = self.analyzer.analyze_plugin(
                        entry, root, catalog, bindings
                    )
                    self.assertIn("slic3r_printing_plan.h", requirements)
                    unexpected = requirements.intersection({
                        "slic3r_gcode_script.h",
                        "slic3r_gcode_firmware.h",
                        "steps/slic3r_step_gcode_firmware.h",
                    })
                    self.assertFalse(unexpected, f"unrelated contracts: {sorted(unexpected)}")

    def test_possibly_empty_loop_preserves_unknown_receiver_requirements(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import PrintingPlan\n"
                "def inspect(plan: PrintingPlan, fallback):\n"
                " value = fallback\n"
                " for value in plan.groups():\n"
                "  pass\n"
                " return value.valid()\n",
                encoding="utf-8",
            )
            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )

            # An empty plan leaves value equal to the unknown fallback, which
            # may be a script view. Retain that possible contract.
            self.assertIn("slic3r_printing_plan.h", requirements)
            missing = {
                "slic3r_gcode_script.h",
            }.difference(requirements)
            self.assertFalse(missing, f"fallback contracts omitted: {sorted(missing)}")

    def test_unknown_reassignment_discards_the_previous_receiver_type(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('slic3r_geometry.h')\n"
                "class First:\n"
                " def touch(self): pass\n"
                "@abi_requires_headers('slic3r_extrusion_entity.h')\n"
                "class Second:\n"
                " def touch(self): pass\n",
                encoding="utf-8",
            )
            runtime.joinpath("slic3r_abi.py").write_text(
                "def abi_requires_headers(*headers): pass\n", encoding="utf-8"
            )
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import First\n"
                "def inspect(value: First, other):\n"
                " value = other\n"
                " value.touch()\n",
                encoding="utf-8",
            )

            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )

            self.assertIn("slic3r_geometry.h", requirements)
            self.assertIn("slic3r_extrusion_entity.h", requirements)

    def test_conditional_branches_merge_receiver_types_conservatively(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('slic3r_geometry.h')\n"
                "class First:\n"
                " def touch(self): pass\n"
                "@abi_requires_headers('slic3r_extrusion_entity.h')\n"
                "class Second:\n"
                " def touch(self): pass\n",
                encoding="utf-8",
            )
            runtime.joinpath("slic3r_abi.py").write_text(
                "def abi_requires_headers(*headers): pass\n", encoding="utf-8"
            )
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            cases = {
                "unknown_if_branch": (
                    "def inspect(value: First, unknown, condition):\n"
                    " if condition:\n"
                    "  value = unknown\n"
                    " else:\n"
                    "  value = First()\n"
                    " value.touch()\n",
                    {"slic3r_geometry.h", "slic3r_extrusion_entity.h"},
                ),
                "two_known_branches": (
                    "def inspect(value: First, condition):\n"
                    " if condition:\n"
                    "  value = First()\n"
                    " else:\n"
                    "  value = Second()\n"
                    " value.touch()\n",
                    {"slic3r_geometry.h", "slic3r_extrusion_entity.h"},
                ),
                "missing_else": (
                    "def inspect(value: First, unknown, condition):\n"
                    " if condition:\n"
                    "  value = unknown\n"
                    " value.touch()\n",
                    {"slic3r_geometry.h", "slic3r_extrusion_entity.h"},
                ),
                "nested_elif": (
                    "def inspect(value: First, unknown, first, second):\n"
                    " if first:\n"
                    "  if second:\n"
                    "   value = Second()\n"
                    "  else:\n"
                    "   value = First()\n"
                    " elif second:\n"
                    "  value = unknown\n"
                    " else:\n"
                    "  value = First()\n"
                    " value.touch()\n",
                    {"slic3r_geometry.h", "slic3r_extrusion_entity.h"},
                ),
                "unchanged_receiver": (
                    "def inspect(value: First, unknown, condition):\n"
                    " if condition:\n"
                    "  other = unknown\n"
                    " else:\n"
                    "  other = unknown\n"
                    " value.touch()\n",
                    {"slic3r_geometry.h"},
                ),
            }
            for name, (source, expected) in cases.items():
                with self.subTest(branches=name):
                    entry.write_text(
                        "from slic3r_api import First, Second\n" + source,
                        encoding="utf-8",
                    )
                    requirements = self.analyzer.analyze_plugin(
                        entry, root, catalog, bindings
                    )
                    branch_contracts = requirements.intersection({
                        "slic3r_geometry.h",
                        "slic3r_extrusion_entity.h",
                    })
                    self.assertEqual(branch_contracts, expected)

    def test_conditional_branches_merge_iterable_item_types(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text(
                "from slic3r_api import PrintingPlan\n"
                "def inspect(plan: PrintingPlan, unknown, condition):\n"
                " if condition:\n"
                "  groups = plan.groups()\n"
                " else:\n"
                "  groups = unknown\n"
                " for group in groups:\n"
                "  group.valid()\n",
                encoding="utf-8",
            )

            requirements = self.analyzer.analyze_plugin(
                entry, root, catalog, bindings
            )

            self.assertIn("slic3r_printing_plan.h", requirements)
            self.assertIn("slic3r_gcode_script.h", requirements)

    def test_ambiguous_dunder_init_call_is_ignored(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text("", encoding="utf-8")
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            self.assertNotIn("__init__", bindings.methods)
            entry = root / "plugin.py"
            entry.write_text(
                "class Local:\n"
                " def __init__(self): pass\n"
                "def run(value):\n"
                " value.__init__()\n",
                encoding="utf-8",
            )
            self.assertEqual(
                self.analyzer.analyze_plugin(entry, root, catalog, bindings),
                {"slic3r_plugin_types.h"},
            )

    def test_python_plugin_dynamic_access_requires_an_explicit_override(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text("", encoding="utf-8")
            runtime.joinpath("slic3r_abi.py").write_text("def abi_requires_headers(*headers): pass\n", encoding="utf-8")
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text("def run(api, name):\n getattr(api.host, name)()\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, r"plugin\.py:2:2: dynamic plugin API access"):
                self.analyzer.analyze_plugin(entry, root, catalog, bindings)

            entry.write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('slic3r_geometry.h')\n"
                "def run(api, name):\n getattr(api.host, name)()\n",
                encoding="utf-8")
            requirements = self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            self.assertIn("slic3r_geometry.h", requirements)

    def test_failed_python_analysis_does_not_replace_a_valid_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text("", encoding="utf-8")
            runtime.joinpath("slic3r_abi.py").write_text("def abi_requires_headers(*headers): pass\n", encoding="utf-8")
            _catalog, catalog_path = self._write_catalog(root)
            entry = root / "plugin.py"
            entry.write_text("def run(api, name):\n getattr(api.host, name)()\n", encoding="utf-8")
            output = root / "abi.ini"
            output.write_text("previous valid manifest\n", encoding="utf-8")
            command = [
                sys.executable,
                str(ROOT / "src/libslic3r/Api/plugin/python/generate_python_plugin_abi.py"),
                "--entry", str(entry),
                "--source-root", str(root),
                "--runtime-root", str(runtime),
                "--catalog", str(catalog_path),
                "--output", str(output),
            ]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertRegex(result.stderr, r"plugin\.py:2:2: dynamic plugin API access")
            self.assertEqual(output.read_text(encoding="utf-8"), "previous valid manifest\n")

    def test_python_plugin_rejects_star_import_and_unknown_decorator_header(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            runtime = root / "runtime"
            runtime.mkdir()
            runtime.joinpath("slic3r_api.py").write_text("", encoding="utf-8")
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry = root / "plugin.py"
            entry.write_text("from slic3r_api import *\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "wildcard imports"):
                self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            entry.write_text(
                "from slic3r_abi import abi_requires_headers\n"
                "@abi_requires_headers('missing.h')\n"
                "def run(): pass\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "unknown C ABI header 'missing.h'"):
                self.analyzer.analyze_plugin(entry, root, catalog, bindings)
            entry.write_text("from slic3r_api import missing_binding\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "unknown Python plugin API symbol 'missing_binding'"):
                self.analyzer.analyze_plugin(entry, root, catalog, bindings)

            runtime.joinpath("slic3r_api.py").write_text(
                "class Binding:\n"
                " def method_only(self): pass\n",
                encoding="utf-8",
            )
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            entry.write_text("from slic3r_api import method_only\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "unknown Python plugin API symbol 'method_only'"):
                self.analyzer.analyze_plugin(entry, root, catalog, bindings)

    def test_minimal_generated_payloads_generate_step_headers(self):
        """Generate a manifest from the named raw record, not a hand-written manifest."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        cases = (
            ("PipelinePrePerimeterPayload", "pre_perimeter", (2, 0)),
            ("PipelineSupportDemandPayload", "support_demand", (3, 0)),
            ("RunCtxSkirtBrim", "skirt_brim", (2, 0)),
            ("RunCtxExtrusionEdition", "extrusion_edit", (2, 0)),
            ("RunCtxExtrusionOrdering", "ordering", (2, 0)),
            ("PipelineFinalizeSlicingPayload", "finalize_slicing", (3, 0)),
            ("PipelineSupportToolpathPayload", "support_toolpath", (3, 0)),
            ("PipelineGenerateSupportPayload", "support", (2, 0)),
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            for record, role, version in cases:
                with self.subTest(role=role):
                    entry = root / "plugin.py"
                    entry.write_text(
                        "from slic3r_pipeline import PluginPipeline\n"
                        f"from slic3r_api_generated import {record}\n"
                        "class Provider(PluginPipeline):\n"
                        "    def pipeline_run(self, execution, session):\n"
                        f"        assert isinstance(execution.payload, {record})\n",
                        encoding="utf-8",
                    )
                    output = root / "abi.ini"
                    subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                                    "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                                    "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
                    self.assertEqual(manifest.read_ini_abi(output)[f"steps/slic3r_step_{role}.h"], version)

    def test_minimal_seam_provider_generates_its_step_header(self):
        """Require the seam table version through a provider base import."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            entry = root / "plugin.py"
            entry.write_text("from steps.seam_placer import SeamPlacerPlugin\n"
                             "class Provider(SeamPlacerPlugin): pass\n", encoding="utf-8")
            output = root / "abi.ini"
            subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                            "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                            "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
            requirements = manifest.read_ini_abi(output)
            self.assertEqual(requirements["steps/slic3r_step_seam_placer.h"], (4, 0))
            self.assertEqual(requirements["slic3r_plugin_call_context.h"], (1, 0))

    def test_bridge_provider_and_client_generate_distinct_requirements(self):
        """Require the provider table only in packages that publish it."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            entry = root / "plugin.py"
            output = root / "abi.ini"
            cases = (
                ("from steps.bridge_detector import BridgeDetectorPlugin\n"
                 "class Provider(BridgeDetectorPlugin): pass\n", True),
                ("from slic3r_orchestrator_views import OrchestratorView\n"
                 "def open_detector(api, subject):\n"
                 "    return OrchestratorView(api).create_bridge_detector("
                 "expolygon=subject, spacing=400, precision=25, layer_id=6)\n", False),
            )
            for source, provider in cases:
                with self.subTest(provider=provider):
                    entry.write_text(source, encoding="utf-8")
                    subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                                    "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                                    "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
                    requirements = manifest.read_ini_abi(output)
                    self.assertEqual(requirements["slic3r_bridge_detector.h"], (2, 0))
                    if provider:
                        self.assertEqual(requirements["steps/slic3r_step_bridge_detector.h"], (2, 0))
                    else:
                        self.assertNotIn("steps/slic3r_step_bridge_detector.h", requirements)
                        self.assertEqual(requirements["slic3r_orchestrator.h"], (6, 0))

    def test_firmware_and_reader_roles_generate_service_requirements(self):
        """Resolve each typed provider's step and data headers from its base class."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        cases = (("gcode_firmware", "GCodeFirmwarePlugin", (7, 0), (7, 0)),
                 ("gcode_reader", "GCodeReaderPlugin", (4, 0), (3, 0)))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            for role, symbol, step, data in cases:
                with self.subTest(role=role):
                    entry, output = root / "plugin.py", root / "abi.ini"
                    entry.write_text(f"from steps.{role} import {symbol}\nclass Provider({symbol}): pass\n",
                                     encoding="utf-8")
                    subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                                    "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                                    "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
                    requirements = manifest.read_ini_abi(output)
                    self.assertEqual(requirements[f"steps/slic3r_step_{role}.h"], step)
                    self.assertEqual(requirements[f"slic3r_{role}.h"], data)

    def test_reader_thumbnail_clients_and_wipe_provider_generate_minimal_manifests(self):
        """Generate the requirements for dedicated clients and the wipe provider."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        cases = (
            ("reader", "    return view.read_gcode('reader', chunks, state, emit)\n"),
            ("thumbnail", "    view.gcode_thumbnail_supports_images('encoder')\n"
                          "    return view.encode_gcode_thumbnail('encoder', state)\n"),
            ("wipe_tower_wipe", None),
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            for role, body in cases:
                with self.subTest(role=role):
                    entry, output = root / "plugin.py", root / "abi.ini"
                    source = ("from steps.wipe_tower import WipeTowerWipePlugin\n"
                              "class Provider(WipeTowerWipePlugin): pass\n" if body is None else
                              "from slic3r_orchestrator_views import OrchestratorView\n"
                              "def dispatch(view: OrchestratorView, chunks, state, emit):\n" + body)
                    entry.write_text(source, encoding="utf-8")
                    subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                                    "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                                    "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
                    requirements = manifest.read_ini_abi(output)
                    if body is None:
                        self.assertEqual(requirements["steps/slic3r_step_wipe_tower_wipe.h"], (3, 0))
                        self.assertNotIn("steps/slic3r_step_wipetower.h", requirements)
                    else:
                        self.assertEqual(requirements["slic3r_orchestrator.h"], (6, 0))
                        self.assertEqual(requirements[f"slic3r_gcode_{role}.h"], (3, 0))
                        self.assertNotIn("steps/slic3r_step_gcode_firmware.h", requirements)
                        self.assertNotIn("steps/slic3r_step_gcode_thumbnail.h", requirements)

    def test_writer_and_wipe_steps_generate_borrowed_payload_requirements(self):
        """Declare the data used by each pipeline payload without publishing a provider table."""
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        cases = (("GCodePayload", "gcode", (8, 0)), ("WipeTowerPayload", "wipetower", (4, 0)))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            _catalog, catalog = self._write_catalog(root)
            for symbol, step, version in cases:
                with self.subTest(step=step):
                    entry, output = root / "plugin.py", root / "abi.ini"
                    entry.write_text("from slic3r_pipeline import PluginPipeline, Session\n"
                                     f"from steps.execution import {symbol}\n"
                                     f"class Provider(PluginPipeline[{symbol}, Session]): pass\n",
                                     encoding="utf-8")
                    subprocess.run([sys.executable, str(runtime / "generate_python_plugin_abi.py"),
                                    "--entry", str(entry), "--source-root", str(root), "--runtime-root", str(runtime),
                                    "--catalog", str(catalog), "--output", str(output)], check=True, capture_output=True)
                    requirements = manifest.read_ini_abi(output)
                    self.assertEqual(requirements[f"steps/slic3r_step_{step}.h"], version)
                    if step == "gcode":
                        self.assertEqual(requirements["slic3r_gcode_firmware.h"], (7, 0))
                    else:
                        self.assertEqual(requirements["steps/slic3r_step_wipe_tower_wipe.h"], (3, 0))
                    self.assertEqual(requirements["slic3r_pipeline_interface.h"], (1, 0))

    def test_repository_python_plugins_generate_targeted_manifests(self):
        runtime = ROOT / "src/libslic3r/Api/plugin/python"
        plugins = ROOT / "src/plugins_python"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            catalog, _catalog_path = self._write_catalog(root)
            bindings = self.analyzer.build_binding_index(runtime, catalog)
            full_count = len(catalog.headers)
            self.assertEqual(bindings.symbols["SKIP"], {"slic3r_pipeline_interface.h"})
            self.assertEqual(catalog.headers["steps/slic3r_step_surface_generation.h"]["version"], [2, 0])
            self.assertEqual(catalog.headers["steps/slic3r_step_post_infill.h"]["version"], [2, 0])
            entries = [
                (plugins / "examples/example_python_plugin.py", "steps/slic3r_step_post_slicing.h"),
                (plugins / "polyholes/polyholes_low_level.py", "steps/slic3r_step_post_slicing.h"),
                (plugins / "polyholes/polyholes_high_level.py", "steps/slic3r_step_post_slicing.h"),
                (plugins / "perimeter/simple_perimeter_generator.py", "steps/slic3r_step_perimeter.h"),
                (plugins / "perimeter/hairy_object.py", "steps/slic3r_step_post_perimeter.h"),
                (
                    plugins / "surface/initial_typed_surface_builder.py",
                    "steps/slic3r_step_surface_generation.h",
                ),
            ]
            for entry, expected_step in entries:
                with self.subTest(entry=entry.name):
                    requirements = self.analyzer.analyze_plugin(entry, plugins, catalog, bindings)
                    self.assertIn("slic3r_plugin_types.h", requirements)
                    self.assertIn("slic3r_pipeline_interface.h", requirements)
                    self.assertIn("slic3r_plugin_call_context.h", requirements)
                    self.assertLess(len(requirements), full_count)
                    if expected_step is not None:
                        self.assertIn(expected_step, requirements)

            perimeter_requirements = self.analyzer.analyze_plugin(
                plugins / "perimeter/simple_perimeter_generator.py",
                plugins,
                catalog,
                bindings,
            )
            self.assertIn("steps/slic3r_step_perimeter.h", perimeter_requirements)
            self.assertTrue({
                "steps/slic3r_step_layer_height.h",
                "steps/slic3r_step_post_infill.h",
                "steps/slic3r_step_post_perimeter.h",
                "steps/slic3r_step_post_slicing.h",
                "steps/slic3r_step_slicing.h",
                "steps/slic3r_step_surface_generation.h",
            }.isdisjoint(perimeter_requirements))


if __name__ == "__main__":
    unittest.main()
