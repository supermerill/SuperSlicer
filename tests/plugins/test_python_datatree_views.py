"""Check the Python wrappers for borrowed data-tree handles.

A controlled fake C library supplies object, layer and instance answers. Tests
call the public Python views and check the arguments, optional values and copied
results, including projections of instance-owned auxiliary layers. No native
Print or slicing job is created; the fixture owns the fake handles and restores
the API binding after use.
Hull-bound checks verify value copying and a visible failure when the host cannot
provide geometry, without substituting empty bounds for an ordering coordinate.
Auxiliary-layer rollback tests verify that a failed assignment requests removal
of the new layer. Cleanup errors must not hide the original error.

Representative direct calls (branches are not a timeline):

    test_layer_region_flows_and_region_island_iteration()
        |-- self.make_api()
        |-- self.views.LayerRegion()
        |-- layer_region.flow()
        |-- layer_region.bridging_flow()
        |-- self.views.LayerRegionIsland()
        `-- region_island.region_count()
"""

import copy
import ctypes
import importlib
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch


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


def address(handle):
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    return int(handle)


class DataTreeHost:
    def __init__(self, generated):
        self.generated = generated
        self.flow_calls = []
        self.bridge_calls = []
        self.region_island_calls = []
        self.curled = [
            generated.CCurledLine(
                generated.CPoint(10, 20), generated.CPoint(30, 40), 0.5
            ),
            generated.CCurledLine(
                generated.CPoint(50, 60), generated.CPoint(70, 80), 1.5
            ),
        ]
        self.freed = []

    def storage_new_config(self, storage):
        self.config_storage = address(storage)
        return 801

    def storage_free(self, storage, handle):
        self.freed.append((address(storage), address(handle)))
        return 1

    def layer_region_get_flow(self, region, role):
        self.flow_calls.append((address(region), int(role)))
        return self.generated.CFlow()

    def layer_region_get_bridging_flow(self, region, role):
        self.bridge_calls.append((address(region), int(role)))
        return self.generated.CFlow()

    def layer_region_island_count_region(self, region_island):
        return 2

    def layer_region_island_get_region(self, region_island, idx):
        return 200 + int(idx)

    def layer_island_get_or_create_region_island(
        self, island, _regions, region_count, extruder_id
    ):
        self.region_island_calls.append(
            (address(island), int(region_count), int(extruder_id))
        )
        return 701

    def layer_get_height(self, layer):
        return 40

    def layer_get_print_z(self, layer):
        return 140

    def layer_get_object(self, layer):
        return 300

    def layer_count_curled_line(self, layer):
        return len(self.curled)

    def layer_get_curled_line(self, layer, idx):
        return self.curled[int(idx)]

    def object_count_instance(self, obj):
        return 2

    def object_get_instance_shift(self, obj, idx):
        shifts = ((1000, 2000), (3000, 4000))
        return self.generated.CPoint(*shifts[int(idx)])


class PythonDataTreeViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        generator = load_python_module(
            "datatree_test_api_generator", RUNTIME / "generate_slic3r_api.py"
        )
        cls.generated_directory = tempfile.TemporaryDirectory()
        generated_path = (
            Path(cls.generated_directory.name) / "slic3r_api_generated.py"
        )
        generated_path.write_text(generator.generate(), encoding="utf-8")
        sys.path.insert(0, cls.generated_directory.name)
        cls.generated = importlib.import_module("slic3r_api_generated")
        cls.views = importlib.import_module("slic3r_datatree_views")

    @classmethod
    def tearDownClass(cls):
        sys.path.remove(cls.generated_directory.name)
        cls.generated_directory.cleanup()

    def make_api(self):
        return type("Api", (), {"host": DataTreeHost(self.generated)})()

    def test_island_perimeter_slices_borrow_the_host_collection(self):
        """Verify that the read-only island view preserves the host collection handle."""
        api = self.make_api()
        calls = []

        def perimeter_slices(island):
            """Record the queried island and return its borrowed collection address."""
            calls.append(address(island))
            return 902

        api.host.layer_island_get_perimeter_slices = perimeter_slices
        collection = self.views.LayerIsland(api, 901).perimeter_slices()
        self.assertEqual(collection.address, 902)
        self.assertEqual(calls, [901])

    def test_layer_instance_payload_is_typed_and_exported(self):
        """Verify the public instance marker preserves its zero-index ABI payload."""
        payload = self.views.LayerInstanceProperty()
        payload.object_instance_idx = 0
        payload.reserved = 0
        self.assertEqual(payload.property_type, 16)
        self.assertEqual(ctypes.sizeof(payload), 8)
        self.assertEqual(ctypes.alignment(payload), ctypes.alignment(ctypes.c_uint32))
        self.assertEqual(payload.object_instance_idx, 0)
        self.assertEqual(payload.reserved, 0)
        self.assertIn("LayerInstanceProperty", self.views.__all__)
        self.assertEqual(payload.key, self.views.LayerInstanceProperty.key)

    def test_region_registration_and_immutable_public_surface(self):
        api = self.make_api()
        calls = []
        def register(printer, config):
            calls.append((address(printer), address(config)))
            return 901
        api.host.print_register_print_region_config = register
        region = self.views.Print(api, 11).register_print_region_config(self.views.Config(api, 21))
        self.assertEqual(region.address, 901)
        self.assertEqual(calls, [(11, 21)])
        self.assertFalse(hasattr(self.views, "MutablePrintRegion"))
        self.assertFalse(hasattr(self.views.MutableObject, "print_region_mutable"))
        self.assertTrue(hasattr(self.views.MutablePrint, "config_mutable"))
        self.assertTrue(hasattr(self.views.MutableObject, "config_mutable"))
        api.host.print_register_print_region_config = lambda *args: None
        with self.assertRaises(ValueError):
            self.views.Print(api, 11).register_print_region_config(self.views.Config(api, 21))

    def test_layer_region_flows_and_region_island_iteration(self):
        api = self.make_api()
        layer_region = self.views.LayerRegion(api, 20)

        self.assertIsInstance(
            layer_region.flow(7), self.generated.CFlow
        )
        self.assertIsInstance(layer_region.bridging_flow(8), self.generated.CFlow)
        self.assertEqual(api.host.flow_calls, [(20, 7)])
        self.assertEqual(api.host.bridge_calls, [(20, 8)])

        region_island = self.views.LayerRegionIsland(api, 30)
        self.assertEqual(region_island.region_count(), 2)
        self.assertEqual(
            [region.address for region in region_island.regions()], [200, 201]
        )
        with self.assertRaises(IndexError):
            region_island.region(-1)
        with self.assertRaises(IndexError):
            region_island.region(2)

    def test_region_island_extruder_boundaries_reject_before_ctypes_narrowing(self):
        api = self.make_api()
        island = self.views.LayerIsland(api, 30)
        host = api.host

        for extruder_id in (self.generated.EXTRUDER_ID_UNKNOWN, 0, 0x7FFF):
            region_island = island.get_or_create_full_region_island(extruder_id)
            self.assertEqual(region_island.address, 701)
            self.assertEqual(host.region_island_calls[-1], (30, 0, extruder_id))

        call_count = len(host.region_island_calls)
        for invalid in (-2, 0x8000):
            with self.assertRaises(ValueError):
                island.get_or_create_full_region_island(invalid)
        with self.assertRaises(TypeError):
            island.get_or_create_full_region_island(1.5)
        self.assertEqual(len(host.region_island_calls), call_count)

    def test_auxiliary_layer_rolls_back_when_region_assignment_raises(self):
        """Verify cleanup is called with the new layer and the exact assignment exception is re-raised."""
        api = self.make_api()
        api.host.object_count_region = Mock(return_value=1)
        api.host.object_add_auxiliary_layer = Mock(return_value=40)
        obj = self.views.Object(api, 30)
        print_view = self.views.Print(api, 20)
        subject = self.views.ExPolygonCollection(api, 50)

        for cleanup_error in (None, RuntimeError("cleanup failed")):
            with self.subTest(cleanup_error=cleanup_error):
                failure = KeyboardInterrupt("assignment interrupted")
                api.host.object_add_auxiliary_layer.reset_mock()
                with patch.object(
                    self.views, "_auxiliary_assign_regions_from_masks", side_effect=failure
                ) as assign, patch.object(
                    obj, "remove_auxiliary_layer", side_effect=cleanup_error
                ) as remove:
                    with self.assertRaises(KeyboardInterrupt) as raised:
                        self.views.build_auxiliary_layer_regions_from_subject(
                            10, print_view, obj, subject, 100, 200, 150
                        )
                self.assertIs(raised.exception, failure)
                api.host.object_add_auxiliary_layer.assert_called_once()
                assign.assert_called_once()
                layer = assign.call_args.args[3]
                self.assertEqual(layer.address, 40)
                remove.assert_called_once_with(layer)

    def test_auxiliary_fill_surface_binding_moves_clears_and_reports_rejection(self):
        """Forward temporary surfaces or None to the auxiliary mutator and preserve its success result."""
        api = self.make_api()
        calls = []
        collections = {801: ["support"]}
        destination = []

        def publish(region, surfaces):
            """Model native move semantics for auxiliary region 30 and reject object region 31."""
            source = address(surfaces) if surfaces is not None else 0
            calls.append((address(region), source))
            if address(region) != 30:
                return 0
            destination[:] = collections[source] if source else []
            if source:
                collections[source].clear()
            return 1

        api.host.layer_region_island_set_fill_surfaces = publish
        api.host.storage_new_surface_collection = lambda storage: 801
        surfaces = self.views.StoredSurfaceCollection(api, 11)
        region = self.views.LayerRegionIsland(api, 30)
        self.assertTrue(region.set_fill_surfaces(surfaces))
        self.assertEqual(destination, ["support"])
        self.assertEqual(collections[801], [])
        self.assertTrue(region.set_fill_surfaces())
        self.assertEqual(destination, [])
        collections[801].append("interface")
        self.assertFalse(self.views.LayerRegionIsland(api, 31).set_fill_surfaces(surfaces))
        self.assertEqual(collections[801], ["interface"])
        self.assertEqual(calls, [(30, 801), (30, 0), (31, 801)])
        surfaces.free_from_storage()

    def test_stored_config_has_unique_ownership(self):
        api = self.make_api()
        config = self.views.StoredConfig(api, 11)

        for copier in (copy.copy, copy.deepcopy):
            with self.assertRaisesRegex(TypeError, "StoredConfig.*unique native resource"):
                copier(config)
        self.assertEqual(api.host.freed, [])
        self.assertEqual(config.address, 801)
        self.assertTrue(config.close())
        self.assertEqual(api.host.freed, [(11, 801)])

    def test_layer_owner_bottom_and_curled_line_snapshots(self):
        api = self.make_api()
        layer = self.views.Layer(api, 40)

        self.assertEqual(layer.bottom_z(), 100)
        self.assertEqual(layer.object().address, 300)
        self.assertEqual(layer.curled_line_count(), 2)
        lines = layer.curled_lines()
        self.assertEqual(
            [(line.a.x, line.b.y) for line in lines], [(10, 40), (50, 80)]
        )
        with self.assertRaises(IndexError):
            layer.curled_line(2)

    def test_object_has_model(self):
        """Forward each borrowed handle, including null, and convert the C result to bool."""
        api = self.make_api()
        api.host.object_has_model = Mock(side_effect=lambda handle: int(address(handle) == 300))
        for handle, expected in ((300, True), (301, False)):
            with self.subTest(handle=handle):
                obj = self.views.Object(api, handle)
                self.assertIs(obj.has_model(), expected)
                self.assertEqual(address(api.host.object_has_model.call_args.args[0]), handle)

        # Object construction rejects null; inject it at the host call boundary.
        with patch.object(obj, "c_handle", return_value=ctypes.c_void_p()):
            self.assertIs(obj.has_model(), False)
            self.assertEqual(address(api.host.object_has_model.call_args.args[0]), 0)

    def test_object_instance_shifts_are_scaled_value_snapshots(self):
        api = self.make_api()
        obj = self.views.Object(api, 50)

        self.assertEqual(obj.instance_count(), 2)
        shift = obj.instance_shift(1)
        self.assertEqual((shift.x, shift.y), (3000, 4000))
        with self.assertRaises(IndexError):
            obj.instance_shift(-1)
        with self.assertRaises(IndexError):
            obj.instance_shift(2)

    def test_object_hull_bounds_are_values_and_host_failure_is_visible(self):
        """Copy the host's centered bounds and reject an unsuccessful query."""
        api = self.make_api()
        calls = []

        def hull_bounds(obj, output):
            """Fill the caller's value, without sharing native storage."""
            calls.append(address(obj))
            bounds = ctypes.cast(output, ctypes.POINTER(self.generated.CBoundingBox)).contents
            bounds.min = self.generated.CPoint(-10, -20)
            bounds.max = self.generated.CPoint(30, 40)
            return 1

        api.host.object_get_convex_hull_bounding_box = hull_bounds
        obj = self.views.Object(api, 50)
        first = obj.convex_hull_bounding_box()
        first.min.x = 99
        second = obj.convex_hull_bounding_box()
        self.assertEqual((second.min.x, second.min.y, second.max.x, second.max.y), (-10, -20, 30, 40))
        self.assertEqual(calls, [50, 50])
        api.host.object_get_convex_hull_bounding_box = lambda obj, output: 0
        with self.assertRaisesRegex(RuntimeError, "printable hull bounds"):
            obj.convex_hull_bounding_box()

    def test_object_support_and_region_flows_forward_their_arguments(self):
        api = self.make_api()
        calls = []

        def support_flow(obj, role, flow_height, print_height, flags):
            calls.append(("support", address(obj), int(role), flow_height, print_height, int(flags)))
            return self.generated.CFlow(width=440)

        def region_flow(obj, region_idx, role, height, layer_id):
            calls.append(("region", address(obj), int(region_idx), int(role), height, int(layer_id)))
            return self.generated.CFlow(width=450)

        api.host.object_get_support_flow = support_flow
        api.host.object_get_region_flow = region_flow
        obj = self.views.Object(api, 50)
        flags = self.generated.OBJECT_SUPPORT_FLOW_BOTTOM_CONTACT | self.generated.OBJECT_SUPPORT_FLOW_BRIDGE
        self.assertEqual(obj.support_flow(7, 0.2, 0.15, flags).width, 440)
        self.assertEqual(obj.support_flow(7, 0.2).width, 440)
        self.assertEqual(obj.region_flow(1, 9, 0.2, 2).width, 450)
        self.assertEqual(calls, [
            ("support", 50, 7, 0.2, 0.15, flags),
            ("support", 50, 7, 0.2, 0.0, 0),
            ("region", 50, 1, 9, 0.2, 2),
        ])

        def support_flow_mm(obj, role, flow_height, print_height, flags):
            calls.append(("support_mm", address(obj), int(role), flow_height, print_height, int(flags)))
            return self.generated.CFlowMm(spacing=0.44)

        def region_flow_mm(obj, region_idx, role, height, layer_id):
            calls.append(("region_mm", address(obj), int(region_idx), int(role), height, int(layer_id)))
            return self.generated.CFlowMm(width=0.45)

        api.host.object_get_support_flow_mm = support_flow_mm
        api.host.object_get_region_flow_mm = region_flow_mm
        calls.clear()
        self.assertEqual(obj.support_flow_mm(7, 0.2, 0.15, flags).spacing, 0.44)
        self.assertEqual(obj.region_flow_mm(1, 9, 0.2, 2).width, 0.45)
        self.assertEqual(calls, [
            ("support_mm", 50, 7, 0.2, 0.15, flags),
            ("region_mm", 50, 1, 9, 0.2, 2),
        ])
        self.assertEqual(
            (self.generated.OBJECT_SUPPORT_FLOW_FIRST_LAYER, self.generated.OBJECT_SUPPORT_FLOW_BOTTOM_CONTACT,
             self.generated.OBJECT_SUPPORT_FLOW_BRIDGE),
            (1, 2, 4),
        )


if __name__ == "__main__":
    unittest.main()
