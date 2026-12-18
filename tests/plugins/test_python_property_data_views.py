"""Check the Python property references over data owned by payload fields.

A fake host keeps payloads and the data owned by their id fields as the C API
documents it: a field must lie inside its payload, storing again replaces the
field's data and clearing resets the field to 0. The functions reached by the
references are wrapped with the generated ctypes prototypes, so each call goes
through the argument conversions of the native library. Geometry handles are
plain integers; a copy gets a new collection, and host.stores records the
source handle so a test can see which collection was stored. No native Print or slicing job is created.

Representative direct calls (branches are not a timeline):

    test_data_tree_reference_stores_values_text_and_geometry()
        |-- PluginProperties.edit()
        |-- PropertyRef.set_value() / set_string() / set_expolygons()
        `-- ConstPluginProperties.view()
            `-- ConstPropertyRef.get_value() / get_string() / get_expolygons()
"""

import ctypes
import importlib
import importlib.util
from pathlib import Path
import sys
import tempfile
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


def address(handle):
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    return int(handle)


class Payload(ctypes.Structure):
    _fields_ = [
        ("value_id", ctypes.c_uint32),
        ("label_id", ctypes.c_uint32),
        ("areas_id", ctypes.c_uint32),
        ("contour_id", ctypes.c_uint32),
        ("keyed_id", ctypes.c_uint32),
        ("count", ctypes.c_uint32),
        ("flag", ctypes.c_uint8),
        ("scale", ctypes.c_float),
    ]


class ShadowedPayload(ctypes.Structure):
    """Payload whose first field has the name of a reference method."""

    _fields_ = [("clear", ctypes.c_uint32), ("label_id", ctypes.c_uint32)]


class Value(ctypes.Structure):
    _fields_ = [("ratio", ctypes.c_double), ("layers", ctypes.c_uint32)]


PROPERTY_TYPE = 900
SHADOWED_PROPERTY_TYPE = 901
PAYLOAD_CLASSES = {PROPERTY_TYPE: Payload, SHADOWED_PROPERTY_TYPE: ShadowedPayload}

DATA_FUNCTIONS = (
    "store_bytes", "clear_data", "bytes", "data_kind", "geometry_count", "geometry_key_at",
    "polygons_find", "expolygons_find", "store_polygons", "store_polygons_move",
    "store_expolygons", "store_expolygons_move", "store_polygon", "store_expolygon",
)


class PropertyDataHost:
    """Fake host keeping payloads and field-owned data for both owner kinds."""

    def __init__(self, generated):
        self.generated = generated
        self.payloads = {}
        self.values = {}
        self.next_id = 1
        self.called = []
        self.stores = []
        self.errors = []
        self.refuse = False
        self.orchestrators = []
        # Elements of each fake geometry collection, by collection handle. Stored
        # values get their own collections, numbered from next_collection.
        self.collection_items = {500: [5000, 5001], 501: [5010], 520: [5200], 530: [5300]}
        self.next_collection = 800000
        signatures = {name: (restype, argtypes) for name, restype, argtypes in generated.C_FUNCTION_SIGNATURES}
        for prefix in ("plugin_property_", "extrusion_property_"):
            for operation in DATA_FUNCTIONS:
                name = prefix + operation
                restype, argtypes = signatures[name]
                native = ctypes.CFUNCTYPE(restype, *argtypes)(self._native(name, getattr(self, "_" + operation)))
                setattr(self, name, native)

    def _native(self, name, implementation):
        def call(*args):
            self.called.append(name)
            try:
                return implementation(*args)
            except Exception as error:  # A callback cannot raise through ctypes.
                self.errors.append((name, error))
                return 0
        return call

    def _payload(self, owner, property_type, create=False, orchestrator=None):
        key = (address(owner), int(property_type))
        if key not in self.payloads and create:
            self.orchestrators.append(address(orchestrator))
            self.payloads[key] = PAYLOAD_CLASSES[int(property_type)]()
        return self.payloads.get(key)

    def plugin_property_data_size(self, me, property_type):
        payload = self._payload(me, property_type)
        return 0 if payload is None else ctypes.sizeof(payload)

    def plugin_property_data(self, me, property_type):
        payload = self._payload(me, property_type)
        return None if payload is None else ctypes.addressof(payload)

    def plugin_property_get_or_add_data_mutable(self, orchestrator, me, property_type):
        return ctypes.addressof(self._payload(me, property_type, True, orchestrator))

    def extrusion_property_data(self, entity, property_type):
        return self.plugin_property_data(entity, property_type)

    def extrusion_property_get_or_add_data_mutable(self, orchestrator, entity, property_type):
        return self.plugin_property_get_or_add_data_mutable(orchestrator, entity, property_type)

    def storage_new_polygons(self, storage):
        return 530

    def storage_free(self, storage, handle):
        return 1

    def polygons_size(self, collection):
        return len(self.collection_items.get(address(collection), ()))

    def polygons_at_const(self, collection, idx):
        return self.collection_items[address(collection)][int(idx)]

    def expolygons_size(self, collection):
        return self.polygons_size(collection)

    def expolygons_at_const(self, collection, idx):
        return self.polygons_at_const(collection, idx)

    def _field_offset(self, owner, property_type, field):
        payload = self._payload(owner, property_type)
        if payload is None or not field:
            return None
        offset = ctypes.addressof(field.contents) - ctypes.addressof(payload)
        inside = 0 <= offset <= ctypes.sizeof(payload) - ctypes.sizeof(ctypes.c_uint32)
        return offset if inside else None

    def _store(self, owner, property_type, field, kind, value):
        offset = self._field_offset(owner, property_type, field)
        if offset is None or self.refuse:
            return 0
        owner_key = (address(owner), int(property_type), offset)
        for data_id in [data_id for data_id, entry in self.values.items() if entry[:3] == owner_key]:
            del self.values[data_id]
        data_id = self.next_id
        self.next_id += 1
        self.values[data_id] = owner_key + (kind, value)
        field[0] = data_id
        return data_id

    def _entry(self, owner, data_id, kind=None):
        entry = self.values.get(int(data_id))
        if entry is None or entry[0] != address(owner) or (kind is not None and entry[3] != kind):
            return None
        return entry

    def _store_bytes(self, me, property_type, field, data, byte_size, alignment):
        self.stores.append(("bytes", int(byte_size), int(alignment)))
        value = ctypes.string_at(data, byte_size) if byte_size else b""
        return self._store(me, property_type, field, self.generated.RAW_PROPERTY_DATA_BYTES,
                           ctypes.create_string_buffer(value, len(value)))

    def _clear_data(self, me, property_type, field):
        offset = self._field_offset(me, property_type, field)
        if offset is None:
            return 0
        owner_key = (address(me), int(property_type), offset)
        for data_id in [data_id for data_id, entry in self.values.items() if entry[:3] == owner_key]:
            del self.values[data_id]
        field[0] = 0
        return 1

    def _bytes(self, me, data_id, byte_size_out):
        entry = self._entry(me, data_id, self.generated.RAW_PROPERTY_DATA_BYTES)
        size = 0 if entry is None else ctypes.sizeof(entry[4])
        if byte_size_out:
            byte_size_out[0] = size
        return ctypes.addressof(entry[4]) if size else None

    def _data_kind(self, me, data_id):
        entry = self._entry(me, data_id)
        return self.generated.RAW_PROPERTY_DATA_NONE if entry is None else entry[3]

    def _geometry_count(self, me, data_id):
        entry = self._entry(me, data_id)
        return len(entry[4]) if entry is not None and isinstance(entry[4], dict) else 0

    def _geometry_key_at(self, me, data_id, idx):
        entry = self._entry(me, data_id)
        keys = sorted(entry[4]) if entry is not None and isinstance(entry[4], dict) else []
        return keys[idx] if idx < len(keys) else 0

    def _polygons_find(self, me, data_id, key):
        entry = self._entry(me, data_id, self.generated.RAW_PROPERTY_DATA_POLYGONS)
        return None if entry is None else entry[4].get(int(key))

    def _expolygons_find(self, me, data_id, key):
        entry = self._entry(me, data_id, self.generated.RAW_PROPERTY_DATA_EXPOLYGONS)
        return None if entry is None else entry[4].get(int(key))

    def _new_collection(self, items):
        handle = self.next_collection
        self.next_collection += 1
        self.collection_items[handle] = list(items)
        return handle

    def _store_map(self, operation, kind, me, property_type, field, keys, values, count):
        sources = {}
        for idx in range(count):
            key = int(keys[idx]) if keys else idx
            if not values[idx] or key in sources:
                return 0
            sources[key] = int(values[idx])
        self.stores.append((operation, kind, dict(sources)))
        # Like the host, validate the field before moving any collection.
        if self._field_offset(me, property_type, field) is None or self.refuse:
            return 0
        collections = {key: self._new_collection(self.collection_items.get(source, ()))
                       for key, source in sources.items()}
        if operation == "move":
            for source in sources.values():
                self.collection_items[source] = []
        return self._store(me, property_type, field, kind, collections)

    def _store_polygons(self, *args):
        return self._store_map("copy", self.generated.RAW_PROPERTY_DATA_POLYGONS, *args)

    def _store_polygons_move(self, *args):
        return self._store_map("move", self.generated.RAW_PROPERTY_DATA_POLYGONS, *args)

    def _store_expolygons(self, *args):
        return self._store_map("copy", self.generated.RAW_PROPERTY_DATA_EXPOLYGONS, *args)

    def _store_expolygons_move(self, *args):
        return self._store_map("move", self.generated.RAW_PROPERTY_DATA_EXPOLYGONS, *args)

    def _store_element(self, kind, me, property_type, field, value):
        # The host copies the element into a one-element collection under key 0.
        self.stores.append(("element", kind, {0: int(value)}))
        return self._store(me, property_type, field, kind, {0: self._new_collection([int(value)])})

    def _store_polygon(self, me, property_type, field, value):
        return self._store_element(self.generated.RAW_PROPERTY_DATA_POLYGONS, me, property_type, field, value)

    def _store_expolygon(self, me, property_type, field, value):
        return self._store_element(self.generated.RAW_PROPERTY_DATA_EXPOLYGONS, me, property_type, field, value)


class PythonPropertyDataViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        generator = load_python_module(
            "property_data_test_api_generator", RUNTIME / "generate_slic3r_api.py"
        )
        cls.generated_directory = tempfile.TemporaryDirectory()
        generated_path = Path(cls.generated_directory.name) / "slic3r_api_generated.py"
        generated_path.write_text(generator.generate(), encoding="utf-8")
        sys.path.insert(0, cls.generated_directory.name)
        cls.generated = importlib.import_module("slic3r_api_generated")
        cls.keys = importlib.import_module("slic3r_property_key")
        cls.geometry = importlib.import_module("slic3r_geometry_views")
        cls.references = importlib.import_module("slic3r_property_data_views")
        cls.extrusions = importlib.import_module("slic3r_extrusion_views")
        cls.datatree = importlib.import_module("slic3r_datatree_views")

    @classmethod
    def tearDownClass(cls):
        sys.path.remove(cls.generated_directory.name)
        cls.generated_directory.cleanup()

    def setUp(self):
        self.host = PropertyDataHost(self.generated)
        self.api = type("Api", (), {"host": self.host, "orchestrator": ctypes.c_void_p(77)})()
        self.key = self.keys.PluginPropertyKey(Payload, PROPERTY_TYPE)

    def tearDown(self):
        self.assertEqual(self.host.errors, [])

    def items(self, collection):
        return [collection.view_at(idx).address for idx in range(len(collection))]

    def test_data_tree_reference_stores_values_text_and_geometry(self):
        """Verify that edit() writes values, text and geometry that view() reads back."""
        generated = self.generated
        geometry = self.geometry
        readonly = self.datatree.ConstPluginProperties(self.api, 41)
        self.assertIsNone(readonly.view(self.key))

        ref = self.datatree.PluginProperties(self.api, 41).edit(self.key)
        self.assertIsInstance(ref, self.references.PropertyRef)
        self.assertEqual(self.host.orchestrators, [77])
        ref.count = 3
        self.assertEqual(self.host.payloads[(41, PROPERTY_TYPE)].count, 3)
        self.assertIs(ref.payload(), ref.payload())

        value_id = ref.set_value("value_id", Value(0.5, 7))
        self.assertEqual(value_id, ref.value_id)
        self.assertEqual(self.host.stores[-1], ("bytes", ctypes.sizeof(Value), ctypes.alignment(Value)))
        ref.set_string("label_id", "surplomb \u00e9")
        ref.set_expolygons("areas_id", geometry.ExPolygonCollection(self.api, 500))
        self.assertEqual(self.host.stores[-1], ("copy", generated.RAW_PROPERTY_DATA_EXPOLYGONS, {0: 500}))
        ref.set_polygon("contour_id", geometry.Polygon(self.api, 610))
        self.assertEqual(self.host.stores[-1], ("element", generated.RAW_PROPERTY_DATA_POLYGONS, {0: 610}))
        ref.set_expolygons_by_key("keyed_id", {
            4: geometry.ExPolygonCollection(self.api, 501),
            2: geometry.ExPolygonCollection(self.api, 500),
        })
        self.assertEqual(self.host.stores[-1], ("copy", generated.RAW_PROPERTY_DATA_EXPOLYGONS, {4: 501, 2: 500}))
        self.assertTrue(all(name.startswith("plugin_property_") for name in self.host.called))

        stored = readonly.view(self.key)
        self.assertIsInstance(stored, self.references.ConstPropertyRef)
        self.assertEqual(stored.count, 3)
        value = stored.get_value("value_id", Value)
        self.assertEqual((value.ratio, value.layers), (0.5, 7))
        self.assertIsNone(stored.get_value("value_id", ctypes.c_uint32))
        self.assertEqual(stored.get_string("label_id"), "surplomb \u00e9")
        self.assertEqual(stored.get_bytes("label_id"), "surplomb \u00e9".encode("utf-8") + b"\0")
        self.assertEqual(stored.data_kind("areas_id"), generated.RAW_PROPERTY_DATA_EXPOLYGONS)
        areas = stored.get_expolygons("areas_id")
        self.assertNotEqual(areas.address, 500)
        self.assertEqual(self.items(areas), [5000, 5001])
        self.assertIsNone(stored.get_polygons("areas_id"))
        self.assertIsNone(stored.get_bytes("areas_id"))
        self.assertEqual(stored.get_expolygon("areas_id").address, 5000)
        self.assertEqual(stored.get_polygon("contour_id").address, 610)
        self.assertEqual(stored.geometry_keys("keyed_id"), [2, 4])
        self.assertEqual(self.items(stored.get_expolygons("keyed_id", 4)), [5010])
        self.assertIsNone(stored.get_expolygons("keyed_id"))

        # A view is a copy: attribute writes are rejected instead of being lost.
        with self.assertRaises(AttributeError):
            stored.count = 4
        with self.assertRaises(AttributeError):
            ref.unknown = 1

        ref.clear("label_id")
        self.assertEqual(ref.label_id, generated.PROPERTY_DATA_ID_INVALID)
        cleared = readonly.view(self.key)
        self.assertEqual(cleared.data_kind("label_id"), generated.RAW_PROPERTY_DATA_NONE)
        self.assertEqual(cleared.get_string("label_id"), "")
        self.assertIsNone(cleared.get_bytes("label_id"))

        # An empty buffer is stored data, distinct from no data, although the host returns NULL for both.
        ref.set_bytes("label_id", b"")
        self.assertEqual(self.host.stores[-1], ("bytes", 0, 1))
        self.assertEqual(readonly.view(self.key).get_bytes("label_id"), b"")
        self.assertEqual(readonly.view(self.key).get_string("label_id"), "")

    def test_rejected_fields_and_stores_raise_without_changing_the_field(self):
        """Verify that unknown, mistyped and refused fields raise and keep their id."""
        ref = self.datatree.PluginProperties(self.api, 42).edit(self.key)
        label_id = ref.set_string("label_id", "kept")
        calls = len(self.host.called)
        with self.assertRaises(AttributeError):
            ref.set_string("missing", "x")
        for wrong_type in ("flag", "scale"):
            with self.subTest(field=wrong_type), self.assertRaises(TypeError):
                ref.set_string(wrong_type, "x")
        with self.assertRaises(TypeError):
            ref.set_value("value_id", 3)
        self.assertEqual(len(self.host.called), calls)
        self.assertEqual(ref.scale, 0.0)

        self.host.refuse = True
        with self.assertRaises(RuntimeError):
            ref.set_string("label_id", "lost")
        self.assertEqual(ref.label_id, label_id)
        self.assertEqual(self.datatree.ConstPluginProperties(self.api, 42).view(self.key).get_string("label_id"),
                         "kept")

    def test_fields_named_like_reference_methods_go_through_the_payload(self):
        """Verify that a field hidden by a reference method is reached through payload() only."""
        key = self.keys.PluginPropertyKey(ShadowedPayload, SHADOWED_PROPERTY_TYPE)
        ref = self.datatree.PluginProperties(self.api, 44).edit(key)
        with self.assertRaises(AttributeError):
            ref.clear = 5
        ref.payload().clear = 5
        self.assertEqual(self.host.payloads[(44, SHADOWED_PROPERTY_TYPE)].clear, 5)
        ref.set_string("label_id", "label")
        self.assertTrue(callable(ref.clear))
        ref.clear("label_id")
        self.assertEqual(ref.label_id, self.generated.PROPERTY_DATA_ID_INVALID)
        # A view has no clear() method, so the attribute reads the field.
        stored = self.datatree.ConstPluginProperties(self.api, 44).view(key)
        self.assertEqual(stored.clear, 5)
        self.assertEqual(stored.payload().clear, 5)

    def test_move_routes_mutable_collections_to_the_move_functions(self):
        """Verify that move=True needs mutable collections, empties them on success and leaves them unchanged on rejection."""
        generated = self.generated
        geometry = self.geometry
        ref = self.datatree.PluginProperties(self.api, 43).edit(self.key)
        calls = len(self.host.called)
        with self.assertRaises(TypeError):
            ref.set_expolygons("areas_id", geometry.ExPolygonCollection(self.api, 500), move=True)
        self.assertEqual(len(self.host.called), calls)

        ref.set_expolygons("areas_id", geometry.MutableExPolygonCollection(self.api, 520), move=True)
        self.assertEqual(self.host.stores[-1], ("move", generated.RAW_PROPERTY_DATA_EXPOLYGONS, {0: 520}))
        self.assertEqual(self.host.called[-1], "plugin_property_store_expolygons_move")
        self.assertEqual(self.host.collection_items[520], [])

        owned = geometry.StoredPolygonCollection(self.api, 7)
        self.host.refuse = True
        with self.assertRaises(RuntimeError):
            ref.set_polygons_by_key("keyed_id", {3: owned}, move=True)
        self.host.refuse = False
        self.assertEqual(len(owned), 1)
        self.assertEqual(ref.keyed_id, generated.PROPERTY_DATA_ID_INVALID)
        ref.set_polygons_by_key("keyed_id", {3: owned}, move=True)
        self.assertEqual(self.host.stores[-1], ("move", generated.RAW_PROPERTY_DATA_POLYGONS, {3: 530}))
        self.assertEqual(len(owned), 0)
        # The moved-from collection stays valid and empty, so copying it stores an empty collection.
        ref.set_polygons("contour_id", owned)
        self.assertEqual(self.host.stores[-1], ("copy", generated.RAW_PROPERTY_DATA_POLYGONS, {0: 530}))

        stored = self.datatree.ConstPluginProperties(self.api, 43).view(self.key)
        self.assertEqual(self.items(stored.get_expolygons("areas_id")), [5200])
        self.assertEqual(self.items(stored.get_polygons("keyed_id", 3)), [5300])
        self.assertEqual(self.items(stored.get_polygons("contour_id")), [])
        self.assertIsNone(stored.get_polygon("contour_id"))

    def test_extrusion_references_use_the_extrusion_functions(self):
        """Verify that extrusion edit() and view() reach the extrusion property functions only."""
        geometry = self.geometry
        entity = self.extrusions.MutableExtrusionEntity(self.api, 2)
        self.assertIsNone(entity.view(self.key))
        self.assertNotIn((2, PROPERTY_TYPE), self.host.payloads)

        ref = entity.edit(self.key)
        self.assertEqual(self.host.orchestrators, [77])
        ref.set_string("label_id", "extrusion")
        ref.set_expolygon("areas_id", geometry.ExPolygon(self.api, 5010))
        ref.count = 2
        self.assertTrue(self.host.called)
        self.assertTrue(all(name.startswith("extrusion_property_") for name in self.host.called))

        stored = self.extrusions.ExtrusionEntity(self.api, 2).view(self.key)
        self.assertEqual(stored.count, 2)
        self.assertEqual(stored.get_string("label_id"), "extrusion")
        self.assertEqual(stored.get_expolygon("areas_id").address, 5010)
        self.assertEqual(entity.view(self.key).get_string("label_id"), "extrusion")
        self.assertEqual(self.references.__all__, ["ConstPropertyRef", "PropertyRef"])


if __name__ == "__main__":
    unittest.main()
