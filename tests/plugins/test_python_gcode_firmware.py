"""Check Python G-code service data and the generated client call boundary.

The Reader tests drive supplied callbacks and check copied items and malformed
responses. The writer view uses the firmware's borrowed call, not the writer's
own context. The thumbnail data tests keep copied pixels after renderer return.
The installed-provider and session-lifetime witnesses live in the native tests.
"""

import ctypes
import importlib
import importlib.util
from pathlib import Path
import sys
import tempfile
import types
import unittest


ROOT = Path(__file__).resolve().parents[2]
RUNTIME = ROOT / "src/libslic3r/Api/plugin/python"
sys.dont_write_bytecode = True
sys.path.insert(0, str(RUNTIME))


def load_python_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class PythonGCodeFirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        generator = load_python_module(
            "gcode_firmware_test_api_generator", RUNTIME / "generate_slic3r_api.py"
        )
        cls.generated_directory = tempfile.TemporaryDirectory()
        generated_path = Path(cls.generated_directory.name) / "slic3r_api_generated.py"
        generated_path.write_text(generator.generate(), encoding="utf-8")
        sys.path.insert(0, cls.generated_directory.name)
        cls.generated = importlib.import_module("slic3r_api_generated")
        cls.reader_service = importlib.import_module("steps.gcode_reader")
        cls.orchestrator_views = importlib.import_module("slic3r_orchestrator_views")
        cls.firmware = importlib.import_module("steps.gcode_firmware")
        cls.script_views = importlib.import_module("steps.gcode_firmware")
        cls.thumbnail_data = importlib.import_module("steps.gcode_thumbnail")
        cls.datatree = importlib.import_module("slic3r_datatree_views")
        cls.extrusion = importlib.import_module("slic3r_extrusion_views")
        cls.plan = importlib.import_module("slic3r_printing_plan_views")
        cls.execution = importlib.import_module("steps.execution")

    @classmethod
    def tearDownClass(cls):
        sys.path.remove(cls.generated_directory.name)
        cls.generated_directory.cleanup()

    def test_reader_identity_and_custom_range_constants_are_generated(self):
        """Keep generated Python Reader identifiers aligned with the C API version."""
        self.assertEqual(self.generated.SLIC3R_PLUGIN_API_GCODE_READER_MAJOR, 3)
        self.assertEqual(self.generated.SLIC3R_PLUGIN_API_GCODE_READER_MINOR, 0)
        self.assertEqual(self.generated.RAW_GCODE_READER_MARKER_SEAM, 1)
        self.assertEqual(self.generated.RAW_GCODE_READER_MARKER_CUSTOM_GCODE, 4)
        self.assertNotIn("source", dict(self.generated.RawGcodeReaderEvent._fields_))
        self.assertGreater(
            self.generated.RAW_GCODE_READER_ITEM_READER_ID,
            self.generated.RAW_GCODE_READER_ITEM_LINE_NUMBER,
        )
        self.assertEqual(
            self.generated.RAW_GCODE_READER_ITEM_CUSTOM_BEGIN,
            0x80000000,
        )

    def test_reader_marker_is_typed_and_event_only(self):
        generated = self.generated
        items = (generated.RawGcodeReaderEventItem * 2)(
            generated.RawGcodeReaderEventItem(
                generated.RAW_GCODE_READER_ITEM_MARKER,
                0,
                generated.RAW_GCODE_READER_MARKER_PAUSE_PRINT,
            ),
            generated.RawGcodeReaderEventItem(
                generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 1.0
            ),
        )
        event = generated.RawGcodeReaderEvent(
            generated.RAW_GCODE_READER_EVENT_MARKER, items, len(items)
        )
        copied = self.reader_service._copied_items(event, event.kind)
        self.assertEqual(copied[0].value, generated.RAW_GCODE_READER_MARKER_PAUSE_PRINT)

        with self.assertRaisesRegex(ValueError, "event-local marker"):
            self.reader_service._copied_items(event)

        line_only = (generated.RawGcodeReaderEventItem * 1)(
            generated.RawGcodeReaderEventItem(
                generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 1.0
            )
        )
        missing = generated.RawGcodeReaderEvent(
            generated.RAW_GCODE_READER_EVENT_MARKER, line_only, len(line_only)
        )
        with self.assertRaisesRegex(ValueError, "needs a marker"):
            self.reader_service._copied_items(missing, missing.kind)

    def test_reader_diagnostic_is_typed_and_event_only(self):
        generated = self.generated
        for diagnostic_type in range(
            generated.RAW_GCODE_READER_DIAGNOSTIC_UNKNOWN_COMMAND,
            generated.RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT + 1,
        ):
            items = (generated.RawGcodeReaderEventItem * 2)(
                generated.RawGcodeReaderEventItem(
                    generated.RAW_GCODE_READER_ITEM_DIAGNOSTIC_TYPE,
                    0,
                    diagnostic_type,
                ),
                generated.RawGcodeReaderEventItem(
                    generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 1.0
                ),
            )
            event = generated.RawGcodeReaderEvent(
                generated.RAW_GCODE_READER_EVENT_DIAGNOSTIC, items, len(items)
            )
            copied = self.reader_service._copied_items(event, event.kind)
            self.assertEqual(copied[0].value, diagnostic_type)

        with self.assertRaisesRegex(ValueError, "event-local diagnostic"):
            self.reader_service._copied_items(event)

        line_only = (generated.RawGcodeReaderEventItem * 1)(
            generated.RawGcodeReaderEventItem(
                generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 1.0
            )
        )
        missing = generated.RawGcodeReaderEvent(
            generated.RAW_GCODE_READER_EVENT_DIAGNOSTIC,
            line_only,
            len(line_only),
        )
        with self.assertRaisesRegex(ValueError, "needs a diagnostic"):
            self.reader_service._copied_items(missing, missing.kind)

        items[0].target = 1
        with self.assertRaisesRegex(ValueError, "diagnostic"):
            self.reader_service._copied_items(event, event.kind)
        items[0].target = 0
        items[0].value = 1.5
        with self.assertRaisesRegex(ValueError, "diagnostic"):
            self.reader_service._copied_items(event, event.kind)
        items[0].value = (
            generated.RAW_GCODE_READER_DIAGNOSTIC_UNSUPPORTED_STATE_EFFECT + 1
        )
        with self.assertRaisesRegex(ValueError, "diagnostic must be a declared integral value"):
            self.reader_service._copied_items(event, event.kind)

    def test_reader_service_routes_through_the_dedicated_orchestrator(self):
        """Drive the supplied callbacks and check the exact dedicated C record."""
        seen = {}
        generated = self.generated

        class Host:
            def orchestrator_find_plugin(self, _orchestrator, plugin_id):
                seen["id"] = plugin_id.decode("utf-8")
                return 21 if seen["id"] == "gcode.reader.test" else 0

            @staticmethod
            def orchestrator_plugin_step(_plugin):
                return generated.GCODE_READER

            def orchestrator_read_gcode(self, _orchestrator, _plugin, parent, record):
                payload = record._obj
                self_outer.assertIsNone(parent)
                self_outer.assertFalse(payload.print)
                self_outer.assertFalse(payload.emit_probe)
                self_outer.assertEqual(payload.operation, generated.RAW_GCODE_READER_OPERATION_READ)
                chunks = []
                while True:
                    chunk = generated.RawGcodeReaderChunk()
                    result = generated.RawGcodeReaderResult()
                    payload.get_next_chunk(
                        payload.callback_context,
                        ctypes.byref(chunk),
                        ctypes.byref(result),
                    )
                    self_outer.assertEqual(
                        result.status, generated.RAW_GCODE_READER_STATUS_SUCCESS
                    )
                    if not chunk.bytes and chunk.byte_count == 0:
                        break
                    pointer = ctypes.c_void_p.from_address(ctypes.addressof(chunk) + type(chunk).bytes.offset).value
                    chunks.append(ctypes.string_at(pointer, chunk.byte_count))
                seen["text"] = b"".join(chunks)
                result = generated.RawGcodeReaderResult()
                payload.emit_final_state(
                    payload.callback_context,
                    payload.initial_state,
                    ctypes.byref(result),
                )
                self_outer.assertEqual(
                    result.status, generated.RAW_GCODE_READER_STATUS_SUCCESS
                )
                return generated.RAW_PLUGIN_EXECUTION_SUCCESS

        self_outer = self
        api = types.SimpleNamespace(orchestrator=ctypes.c_void_p(1), host=Host())
        service = self.orchestrator_views.OrchestratorView(api)
        initial = self.reader_service.GCodeReaderState((
            self.reader_service.GCodeReaderItem(self.generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 7.0),))

        self.assertEqual(
            service.read_gcode("gcode.reader.test", (b"G1 ", b"X4\n"), initial, self.fail), initial
        )
        self.assertEqual(seen, {"id": "gcode.reader.test", "text": b"G1 X4\n"})

    def test_reader_service_callback_contract_is_absent_from_generated_api(self):
        self.assertFalse(hasattr(self.generated, "RawGcodeReaderService"))
        self.assertFalse(hasattr(self.generated, "GCODE_READER_SERVICE_READ"))
        self.assertFalse(hasattr(self.generated, "RawGcodeReaderInterface"))
        self.assertNotIn("reader_service", dict(self.generated.RawGcodeFirmwareInstance._fields_))

    def test_firmware_context_no_longer_carries_the_thumbnail_renderer(self):
        """Thumbnails are rendered by the exporter, so the firmware context has no renderer."""
        self.assertNotIn("thumbnail_renderer", dict(self.generated.RawGcodeFirmwareInstance._fields_))
        self.assertFalse(hasattr(self.firmware.GCodeFirmwareView, "thumbnail_renderer"))

    def test_reader_service_rejects_selection_and_completion_errors(self):
        generated = self.generated
        initial = self.reader_service.GCodeReaderState((
            self.reader_service.GCodeReaderItem(generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0.0),))

        class Host:
            selected = ""
            execution_status = generated.RAW_PLUGIN_EXECUTION_SUCCESS

            def orchestrator_find_plugin(self, _orchestrator, plugin_id):
                self.selected = plugin_id.decode("utf-8")
                return 0 if self.selected == "missing" else 31

            def orchestrator_plugin_step(self, _plugin):
                return 999 if self.selected == "wrong.step" else generated.GCODE_READER

            def orchestrator_read_gcode(self, _orchestrator, _plugin, _parent, _record):
                return self.execution_status

            def orchestrator_plugin_id(self, _plugin):
                return self.selected.encode()

        host = Host()
        api = types.SimpleNamespace(orchestrator=ctypes.c_void_p(1), host=host)
        service = self.orchestrator_views.OrchestratorView(api)

        with self.assertRaisesRegex(RuntimeError, "activation set"):
            service.read_gcode("missing", [], initial, self.fail)
        with self.assertRaisesRegex(ValueError, "not a G-code reader"):
            service.read_gcode("wrong.step", [], initial, self.fail)
        with self.assertRaisesRegex(RuntimeError, "without a final state"):
            service.read_gcode("valid.reader", [], initial, self.fail)

        host.execution_status = generated.RAW_PLUGIN_EXECUTION_INACTIVE
        with self.assertRaisesRegex(RuntimeError, "no longer active"):
            service.read_gcode("valid.reader", [], initial, self.fail)

    def test_reader_service_rejects_premature_and_duplicate_final_states(self):
        generated = self.generated
        initial = self.reader_service.GCodeReaderState((
            self.reader_service.GCodeReaderItem(generated.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0.0),))

        class Host:
            mode = "premature"

            @staticmethod
            def orchestrator_find_plugin(_orchestrator, _plugin_id):
                return 41

            @staticmethod
            def orchestrator_plugin_step(_plugin):
                return generated.GCODE_READER

            def orchestrator_read_gcode(self, _orchestrator, _plugin, _parent, record):
                payload = record._obj
                result = generated.RawGcodeReaderResult()
                if self.mode == "premature":
                    payload.emit_final_state(
                        payload.callback_context,
                        payload.initial_state,
                        ctypes.byref(result),
                    )
                    return generated.RAW_PLUGIN_EXECUTION_SUCCESS

                while True:
                    chunk = generated.RawGcodeReaderChunk()
                    payload.get_next_chunk(
                        payload.callback_context,
                        ctypes.byref(chunk),
                        ctypes.byref(result),
                    )
                    if not chunk.bytes and chunk.byte_count == 0:
                        break
                payload.emit_final_state(
                    payload.callback_context,
                    payload.initial_state,
                    ctypes.byref(result),
                )
                payload.emit_final_state(
                    payload.callback_context,
                    payload.initial_state,
                    ctypes.byref(result),
                )
                return generated.RAW_PLUGIN_EXECUTION_SUCCESS

        host = Host()
        api = types.SimpleNamespace(orchestrator=ctypes.c_void_p(1), host=host)
        service = self.orchestrator_views.OrchestratorView(api)
        with self.assertRaisesRegex(RuntimeError, "before end-of-stream"):
            service.read_gcode("reader", [b"G1 X1\n"], initial, self.fail)

        host.mode = "duplicate"
        with self.assertRaisesRegex(RuntimeError, "more than one final state"):
            service.read_gcode("reader", [b"G1 X1\n"], initial, self.fail)

    def test_reader_client_does_not_resume_after_consumer_failure(self):
        """Contain a native provider that ignores callback status after rejection."""
        raw = self.generated
        statuses, forwarded, pulls = [], [], []

        class Host:
            def orchestrator_find_plugin(self, *_):
                return 1

            def orchestrator_plugin_step(self, *_):
                return raw.GCODE_READER

            def orchestrator_read_gcode(self, _host, _plugin, _parent, record):
                """Try every callback after the consumer rejects the first event."""
                payload = record._obj
                result = raw.RawGcodeReaderResult()
                initial = payload.initial_state.contents
                event = raw.RawGcodeReaderEvent(raw.RAW_GCODE_READER_EVENT_STATE_UPDATE,
                                               initial.items, initial.item_count)
                output = raw.RawGcodeReaderChunk()
                for callback, argument in ((payload.emit_event, ctypes.byref(event)),
                                           (payload.get_next_chunk, ctypes.byref(output)),
                                           (payload.emit_event, ctypes.byref(event)),
                                           (payload.emit_final_state, payload.initial_state)):
                    callback(None, argument, ctypes.byref(result))
                    statuses.append(result.status)
                return raw.RAW_PLUGIN_EXECUTION_SUCCESS

        def chunks():
            """Count any undesired advance of the chunk source."""
            pulls.append("next")
            yield b"G1 X1\n"

        def reject(event):
            """Reject the first event and record each unexpected retry."""
            forwarded.append(event)
            raise RuntimeError("first consumer failure")

        api = types.SimpleNamespace(host=Host(), orchestrator=1)
        state = self.reader_service.GCodeReaderState((
            self.reader_service.GCodeReaderItem(raw.RAW_GCODE_READER_ITEM_LINE_NUMBER, 0, 0),))
        with self.assertRaisesRegex(RuntimeError, "^first consumer failure$"):
            self.orchestrator_views.OrchestratorView(api).read_gcode("reader", chunks(), state, reject)
        self.assertEqual(statuses, [raw.RAW_GCODE_READER_STATUS_ERROR] * 4)
        self.assertEqual(len(forwarded), 1)
        self.assertEqual(pulls, [])

    def test_thumbnail_result_is_copied_and_parameters_are_explicit(self):
        pixels = (ctypes.c_uint8 * 8)(*range(8))
        seen = []

        def render(_context, request, result):
            seen.append((request.contents.width, request.contents.height, request.contents.show_bed))
            result.contents.status = self.generated.RAW_GCODE_THUMBNAIL_STATUS_SUCCESS
            result.contents.image.struct_size = ctypes.sizeof(
                self.generated.RawGcodeThumbnailImage
            )
            result.contents.image.pixels = ctypes.cast(
                pixels, ctypes.POINTER(ctypes.c_uint8)
            )
            result.contents.image.pixels_size = len(pixels)
            result.contents.image.width = 2
            result.contents.image.height = 1
            result.contents.image.stride_bytes = 8
            result.contents.image.pixel_format = (
                self.generated.RAW_GCODE_THUMBNAIL_PIXEL_FORMAT_RGBA8
            )
            result.contents.image.origin = (
                self.generated.RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT
            )

        callback = self.generated.GCODE_THUMBNAIL_RENDER(render)
        raw = self.generated.RawGcodeThumbnailRenderer()
        raw.struct_size = ctypes.sizeof(raw)
        raw.render = callback
        request = self.generated.RawGcodeThumbnailRenderRequest()
        request.struct_size = ctypes.sizeof(request)
        request.width = 2
        request.height = 1
        request.show_bed = True
        wrapped = self.thumbnail_data.GCodeThumbnailRequest(request)
        view = self.thumbnail_data.GCodeThumbnailRendererView(ctypes.pointer(raw))
        first = view.render(wrapped)
        pixels[0] = 99
        self.assertEqual(first.pixels, bytes(range(8)))
        self.assertEqual(first.origin, self.generated.RAW_GCODE_THUMBNAIL_ORIGIN_TOP_LEFT)
        self.assertEqual(seen, [(2, 1, 1)])
        self.assertIsNone(self.thumbnail_data.GCodeThumbnailRendererView(None).render(wrapped))

    def test_thumbnail_request_owns_its_ctypes_snapshot_and_validates_custom_pose(self):
        raw = self.generated.RawGcodeThumbnailRenderRequest()
        raw.struct_size = ctypes.sizeof(raw)
        raw.width = 32
        raw.height = 16
        raw.custom_scale = 1.0
        request = self.thumbnail_data.GCodeThumbnailRequest(raw)
        raw.width = 99
        self.assertEqual(request.width, 32)

        invalid = self.generated.RawGcodeThumbnailRenderRequest()
        invalid.struct_size = ctypes.sizeof(invalid)
        invalid.height = 16
        with self.assertRaisesRegex(ValueError, "render request is invalid"):
            self.thumbnail_data.GCodeThumbnailRequest(invalid)

        custom = self.generated.RawGcodeThumbnailRenderRequest()
        custom.struct_size = ctypes.sizeof(custom)
        custom.width = 32
        custom.height = 16
        custom.camera = self.generated.RAW_GCODE_THUMBNAIL_CAMERA_CUSTOM
        custom.camera_up.z = 1.0
        custom.custom_scale = 1.0
        self.thumbnail_data.GCodeThumbnailRequest(custom)  # Reserved camera fields are ignored.

    def test_explicit_thumbnail_provider_errors_do_not_encode(self):
        """Lookup an explicit id and reject empty, unknown, inactive or wrong-role inputs."""
        looked_up = []
        generated = self.generated

        class Host:
            def orchestrator_find_plugin(self, _manager, identifier):
                looked_up.append(identifier)
                return 42 if identifier == b"wrong.role" else 0

            def orchestrator_plugin_id(self, _plugin):
                return b"wrong.role"

            def orchestrator_plugin_step(self, _plugin):
                return generated.GCODE_READER

        api = types.SimpleNamespace(host=Host(), orchestrator=ctypes.c_void_p(1))
        manager = self.orchestrator_views.OrchestratorView(api)
        for identifier, diagnostic in (("", "provider"), ("JPG", "JPG"),
                                       ("missing.encoder", "missing.encoder"), ("wrong.role", "wrong.role")):
            with self.subTest(provider=identifier):
                with self.assertRaisesRegex(ValueError, diagnostic):
                    manager.gcode_thumbnail_supports_images(identifier)
        self.assertEqual(looked_up, [b"", b"JPG", b"missing.encoder", b"wrong.role"])
        for operation in (manager.gcode_thumbnail_supports_images,
                          lambda identifier: manager.read_gcode(identifier, (), None, self.fail)):
            with self.assertRaisesRegex(ValueError, "NUL"):
                operation("wrong.role\0suffix")
        self.assertEqual(looked_up, [b"", b"JPG", b"missing.encoder", b"wrong.role"])

    def test_thumbnail_wrappers_declare_minimal_contracts(self):
        header_attribute = "__slic3r_abi_headers__"
        self.assertIn(
            "slic3r_gcode_thumbnail.h",
            getattr(self.thumbnail_data.GCodeThumbnailRendererView, header_attribute),
        )
        self.assertIn(
            "slic3r_gcode_thumbnail.h",
            getattr(self.orchestrator_views.OrchestratorView.encode_gcode_thumbnail, header_attribute),
        )
        self.assertIn(
            "steps/slic3r_step_gcode_thumbnail.h",
            getattr(self.thumbnail_data.GCodeThumbnailPlugin, header_attribute),
        )

    def test_thumbnail_sdk_keeps_data_without_encoder_operations(self):
        """Keep renderer data and specific calls without exposing the legacy encoder instance."""
        self.assertTrue(hasattr(self.thumbnail_data, "GCodeThumbnailRendererView"))
        self.assertTrue(hasattr(self.thumbnail_data, "GCodeThumbnailEncodedImage"))
        self.assertFalse(hasattr(self.thumbnail_data, "GCodeThumbnailEncoder"))
        self.assertFalse(hasattr(self.generated, "RawGcodeThumbnailEncoderInstance"))
        self.assertFalse(hasattr(self.generated, "RunCtxGcodeThumbnail"))

    def setUp(self):
        self.api = types.SimpleNamespace(host=types.SimpleNamespace())

    def test_gcode_context_rejects_incomplete_firmware_operation_table(self):
        """The legacy handle must not let a truncated table reach an operation."""
        ops = self.generated.RawGcodeFirmwareVtable()
        ops.struct_size = ctypes.sizeof(ops) - 1
        instance = self.generated.RawGcodeFirmwareInstance(0, 17, ctypes.pointer(ops), 19)
        instance.struct_size = ctypes.sizeof(instance)
        self.api.host.plugin_call_is_cancelled = lambda call: False
        payload = self.generated.RunCtxGenerateGcode()
        payload.print = ctypes.c_void_p(1)
        payload.plan = ctypes.c_void_p(2)
        payload.firmware = ctypes.addressof(instance)
        payload.output_path = b"out.gcode"

        @self.generated.GCODE_PUBLISH_READER_SOURCE_PATH
        def publish_reader_source(_context, _path):
            return 1

        payload.publish_reader_source_path = publish_reader_source
        common = self.generated.PluginRunContext()
        common.step = self.generated.STEP_GCODE
        common.data = ctypes.addressof(payload)
        context = self.execution.GCodeContext.from_gcode_run_context(self.api, ctypes.addressof(common))
        self.assertEqual(context.gcode_firmware_handle(), ctypes.addressof(instance))
        self.assertFalse(hasattr(context, "gcode_firmware"))
        with self.assertRaisesRegex(ValueError, "operation table is incomplete"):
            self.firmware.GCodeFirmwareView(self.api, context.gcode_firmware_handle())

    def test_script_processor_copies_text_and_invalidates_old_context(self):
        output = ctypes.create_string_buffer(b"script\0result")
        config_address = 401

        def prepare(_context, _script_type, _producer):
            return config_address

        def process(_context, _script, _extruder, result):
            result.contents.status = self.generated.RAW_GCODE_SCRIPT_STATUS_SUCCESS
            result.contents.text = ctypes.cast(output, ctypes.c_char_p)
            result.contents.text_size = len(b"script\0result")

        prepare_callback = self.generated.GCODE_SCRIPT_PREPARE(prepare)
        process_callback = self.generated.GCODE_SCRIPT_PROCESS(process)
        raw = self.generated.RawGcodeScriptProcessor(
            ctypes.sizeof(self.generated.RawGcodeScriptProcessor),
            ctypes.c_void_p(99),
            prepare_callback,
            process_callback,
        )
        processor = self.script_views.GCodeScriptProcessorView(
            self.api, ctypes.pointer(raw)
        )
        first = processor.prepare(self.generated.GCODE_SCRIPT_TYPE_START_GCODE)
        self.assertEqual(first.process("start", 0), "script\0result")
        second = processor.prepare(self.generated.GCODE_SCRIPT_TYPE_END_GCODE)
        with self.assertRaisesRegex(RuntimeError, "invalidated"):
            first.process("stale", 0)
        self.assertEqual(second.process("end", 1), "script\0result")

    def test_script_processor_invalidation_is_shared_between_views(self):
        output = ctypes.create_string_buffer(b"shared")

        def prepare(_context, script_type, _producer):
            return 500 + int(script_type)

        def process(_context, _script, _extruder, result):
            result.contents.status = self.generated.RAW_GCODE_SCRIPT_STATUS_SUCCESS
            result.contents.text = ctypes.cast(output, ctypes.c_char_p)
            result.contents.text_size = len(b"shared")

        prepare_callback = self.generated.GCODE_SCRIPT_PREPARE(prepare)
        process_callback = self.generated.GCODE_SCRIPT_PROCESS(process)
        raw = self.generated.RawGcodeScriptProcessor(
            ctypes.sizeof(self.generated.RawGcodeScriptProcessor),
            ctypes.c_void_p(99),
            prepare_callback,
            process_callback,
        )
        first_view = self.script_views.GCodeScriptProcessorView(
            self.api, ctypes.pointer(raw)
        )
        second_view = self.script_views.GCodeScriptProcessorView(
            self.api, ctypes.pointer(raw)
        )

        stale = first_view.prepare(self.generated.GCODE_SCRIPT_TYPE_START_GCODE)
        current = second_view.prepare(self.generated.GCODE_SCRIPT_TYPE_END_GCODE)

        with self.assertRaisesRegex(RuntimeError, "invalidated"):
            stale.process("stale", 0)
        self.assertEqual(current.process("current", 0), "shared")

    def test_incomplete_firmware_instance_is_rejected(self):
        """Reject an empty loan without entering an operation."""
        instance = self.generated.RawGcodeFirmwareInstance()
        with self.assertRaisesRegex(ValueError, "incomplete"):
            self.firmware.GCodeFirmwareView(self.api, ctypes.addressof(instance))

if __name__ == "__main__":
    unittest.main()
