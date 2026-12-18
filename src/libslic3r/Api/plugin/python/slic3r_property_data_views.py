#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""
Property payloads with field-owned data.

A property payload is a small ctypes structure. Text, values of another type
and geometry do not fit in it: the payload keeps a ``property_data_id`` field,
declared as ``ctypes.c_uint32``, and the object carrying the payload keeps the
data that field owns. A property reference bundles one payload with that
object, so a plugin reads and writes the payload fields and their data in one
place. Fields owning data are named by their ctypes field name:

    class OverhangInfo(ctypes.Structure):
        _fields_ = [
            ("areas_id", ctypes.c_uint32),
            ("label_id", ctypes.c_uint32),
            ("count", ctypes.c_uint32),
        ]

    info = layer.mutable_properties().edit(OVERHANG_INFO_KEY)
    info.set_expolygons("areas_id", areas)             # copy a borrowed collection
    info.set_expolygons("areas_id", owned, move=True)  # or move a StoredExPolygonCollection
    info.set_string("label_id", "overhang")
    info.count = 3

    stored = layer.properties().view(OVERHANG_INFO_KEY)
    if stored is not None:
        found = stored.get_expolygons("areas_id")
        if found is not None:
            use(found)

Data-tree property views (``edit()`` on ``PluginProperties``, ``view()`` on
``ConstPluginProperties``) and extrusion entities (``edit()`` on mutable
entities, ``view()`` on every entity, for direct properties) return the same
references.

Stored values:
- ``set_value()`` and ``get_value()`` store and read one ctypes value, such as
  a structure, an array or ``ctypes.c_double``;
- ``set_bytes()`` and ``get_bytes()`` store and read raw bytes;
- ``set_string()`` and ``get_string()`` store and read UTF-8 text;
- geometry is a map from integer keys to Polygons or ExPolygons.
  ``set_polygons()`` and ``set_expolygons()`` store one collection under key 0,
  and ``set_polygon()`` and ``set_expolygon()`` store one element under key 0.
  The ``*_by_key()`` setters store several collections from a mapping.
  ``get_polygons()`` and ``get_expolygons()`` read the collection under a key,
  0 by default; ``get_polygon()`` and ``get_expolygon()`` read the first
  element under key 0. ``move=True`` moves mutable collections, such as Stored
  collections, instead of copying them. A successful move leaves them empty; a
  rejected one leaves them unchanged.

Storing into a field replaces the field's previous data. ``clear()`` releases
that data. Removing the property releases the data of all its fields. Setters
raise ``RuntimeError`` when the host rejects the call. Getters return ``None``
(an empty string for ``get_string()``) when the field owns no data of that kind.

A payload field named like a method of the reference, such as ``clear``, is
read and written through ``payload()``.

``edit()`` borrows the live payload: attribute writes such as ``info.count = 3``
change the host payload. Adding or removing any property on the owner may move
every payload, so it invalidates the reference; so do clearing or destroying
the owner.
``view()`` returns None when the property is absent; otherwise it copies the
payload, like ``get()``, and rejects attribute writes, so take a new view after
the payload changes. Returned geometry views are borrowed read-only handles.
They stay valid while the field keeps its data, and copies of the owner share
the same data.
"""

from __future__ import annotations

import ctypes
from typing import Mapping, NamedTuple

from slic3r_api_generated import PROPERTY_DATA_ID_INVALID, RAW_PROPERTY_DATA_BYTES
from slic3r_geometry_views import ExPolygon, ExPolygonCollection, Polygon, PolygonCollection


class _PropertyDataFunctions(NamedTuple):
    """Host functions reaching the data owned by payload fields of one owner kind."""

    store_bytes: object
    clear_data: object
    bytes: object
    data_kind: object
    geometry_count: object
    geometry_key_at: object
    polygons_find: object
    expolygons_find: object
    store_polygons: object
    store_polygons_move: object
    store_expolygons: object
    store_expolygons_move: object
    store_polygon: object
    store_expolygon: object


def _plugin_property_data_functions(host) -> _PropertyDataFunctions:
    """Return the functions of data-tree and plan-scope property containers."""
    return _PropertyDataFunctions(
        store_bytes=host.plugin_property_store_bytes,
        clear_data=host.plugin_property_clear_data,
        bytes=host.plugin_property_bytes,
        data_kind=host.plugin_property_data_kind,
        geometry_count=host.plugin_property_geometry_count,
        geometry_key_at=host.plugin_property_geometry_key_at,
        polygons_find=host.plugin_property_polygons_find,
        expolygons_find=host.plugin_property_expolygons_find,
        store_polygons=host.plugin_property_store_polygons,
        store_polygons_move=host.plugin_property_store_polygons_move,
        store_expolygons=host.plugin_property_store_expolygons,
        store_expolygons_move=host.plugin_property_store_expolygons_move,
        store_polygon=host.plugin_property_store_polygon,
        store_expolygon=host.plugin_property_store_expolygon,
    )


def _extrusion_property_data_functions(host) -> _PropertyDataFunctions:
    """Return the functions of extrusion entity properties."""
    return _PropertyDataFunctions(
        store_bytes=host.extrusion_property_store_bytes,
        clear_data=host.extrusion_property_clear_data,
        bytes=host.extrusion_property_bytes,
        data_kind=host.extrusion_property_data_kind,
        geometry_count=host.extrusion_property_geometry_count,
        geometry_key_at=host.extrusion_property_geometry_key_at,
        polygons_find=host.extrusion_property_polygons_find,
        expolygons_find=host.extrusion_property_expolygons_find,
        store_polygons=host.extrusion_property_store_polygons,
        store_polygons_move=host.extrusion_property_store_polygons_move,
        store_expolygons=host.extrusion_property_store_expolygons,
        store_expolygons_move=host.extrusion_property_store_expolygons_move,
        store_polygon=host.extrusion_property_store_polygon,
        store_expolygon=host.extrusion_property_store_expolygon,
    )


def _address(handle) -> int:
    if handle is None:
        return 0
    if isinstance(handle, ctypes.c_void_p):
        return int(handle.value or 0)
    return int(handle)


def _payload_fields(payload) -> dict[str, tuple]:
    """Return the _fields_ entry of every payload field by name, inherited fields included."""
    return {field[0]: field for cls in reversed(type(payload).__mro__) for field in cls.__dict__.get("_fields_", ())}


def _is_data_id_field(entry: tuple) -> bool:
    # property_data_id is uint32_t: ctypes.c_uint32, which is c_uint or c_ulong depending on the platform.
    field_type = entry[1]
    return (len(entry) == 2 and isinstance(field_type, type) and issubclass(field_type, ctypes._SimpleCData)
            and field_type._type_ in ("I", "L") and ctypes.sizeof(field_type) == ctypes.sizeof(ctypes.c_uint32))


def _handles(values, mutable: bool):
    """Return a C array of the collection handles, mutable ones when moving."""
    if mutable:
        for value in values:
            if not hasattr(value, "mutable_c_handle"):
                raise TypeError("move=True needs mutable collections, such as Stored collections")
        addresses = [_address(value.mutable_c_handle()) for value in values]
    else:
        addresses = [_address(value.c_handle()) for value in values]
    return (ctypes.c_void_p * len(addresses))(*addresses)


class ConstPropertyRef:
    """
    Read-only reference to a payload copy and the data owned by its fields.

    Payload fields are read as attributes of the reference, except a field named
    like a method of the reference; read that field through payload(). Attribute
    writes are rejected: the payload is a copy, so changing it would not reach
    the host.
    """

    __slots__ = ("_api", "_functions", "_owner", "_payload")

    def __init__(self, api, functions: _PropertyDataFunctions, owner, payload) -> None:
        object.__setattr__(self, "_api", api)
        object.__setattr__(self, "_functions", functions)
        object.__setattr__(self, "_owner", ctypes.c_void_p(_address(owner)))
        object.__setattr__(self, "_payload", payload)

    def __getattr__(self, name: str):
        # Reached only for names that are not attributes of the reference.
        return getattr(object.__getattribute__(self, "_payload"), name)

    def __setattr__(self, name: str, value) -> None:
        raise AttributeError("a property view is read-only; use edit() to change the payload")

    def payload(self):
        """Return the ctypes payload: a copy for ConstPropertyRef, the live host payload for PropertyRef."""
        return self._payload

    def _data_id(self, field: str) -> int:
        return int(getattr(self._payload, field))

    def data_kind(self, field: str) -> int:
        """Return the RAW_PROPERTY_DATA_* kind of the data owned by field."""
        return int(self._functions.data_kind(self._owner, self._data_id(field)))

    def get_bytes(self, field: str) -> bytes | None:
        """Return a copy of the bytes owned by field, or None when it owns no bytes."""
        byte_size = ctypes.c_uint32(0)
        data = self._functions.bytes(self._owner, self._data_id(field), ctypes.byref(byte_size))
        if data:
            return ctypes.string_at(data, byte_size.value)
        # The host also returns NULL for an empty buffer; only the kind tells an empty buffer from no data.
        return b"" if self.data_kind(field) == RAW_PROPERTY_DATA_BYTES else None

    def get_value(self, field: str, value_cls):
        """Return a copy of the value_cls value stored by set_value(), or None when the field has no bytes or their size differs from value_cls."""
        data = self.get_bytes(field)
        if data is None or len(data) != ctypes.sizeof(value_cls):
            return None
        return value_cls.from_buffer_copy(data)

    def get_string(self, field: str) -> str:
        """Return the text owned by field, or an empty string."""
        data = self.get_bytes(field)
        if not data:
            return ""
        if data[-1:] == b"\0":
            data = data[:-1]
        return data.decode("utf-8", errors="replace")

    def geometry_keys(self, field: str) -> list[int]:
        """Return the keys of the geometry map owned by field, in increasing order."""
        data_id = self._data_id(field)
        count = int(self._functions.geometry_count(self._owner, data_id))
        return [int(self._functions.geometry_key_at(self._owner, data_id, idx)) for idx in range(count)]

    def get_polygons(self, field: str, key: int = 0) -> PolygonCollection | None:
        """Return the borrowed Polygons collection under key, or None when the field has none there."""
        handle = self._functions.polygons_find(self._owner, self._data_id(field), int(key))
        return PolygonCollection(self._api, handle) if _address(handle) else None

    def get_expolygons(self, field: str, key: int = 0) -> ExPolygonCollection | None:
        """Return the borrowed ExPolygons collection under key, or None when the field has none there."""
        handle = self._functions.expolygons_find(self._owner, self._data_id(field), int(key))
        return ExPolygonCollection(self._api, handle) if _address(handle) else None

    def get_polygon(self, field: str) -> Polygon | None:
        """Return a borrowed view of the first polygon under key 0, or None when that collection is absent or empty."""
        collection = self.get_polygons(field)
        return collection.view_at(0) if collection is not None and not collection.empty() else None

    def get_expolygon(self, field: str) -> ExPolygon | None:
        """Return a borrowed view of the first ExPolygon under key 0, or None when that collection is absent or empty."""
        collection = self.get_expolygons(field)
        return collection.view_at(0) if collection is not None and not collection.empty() else None


class PropertyRef(ConstPropertyRef):
    """
    Mutable reference to a live payload and the data owned by its fields.

    Attribute writes change the payload fields. A name that is not a payload
    field is rejected. A field named like a method of the reference is rejected
    too, because reading it would return the method; write it through payload().
    Each setter writes the new data id into the field and returns that id.
    """

    __slots__ = ("_type", "_fields")

    def __init__(self, api, functions: _PropertyDataFunctions, owner, property_type: int, payload) -> None:
        super().__init__(api, functions, owner, payload)
        object.__setattr__(self, "_type", int(property_type))
        object.__setattr__(self, "_fields", _payload_fields(payload))

    def __setattr__(self, name: str, value) -> None:
        if name not in self._fields:
            raise AttributeError(f"{type(self._payload).__name__} has no field {name!r}")
        if hasattr(type(self), name):
            raise AttributeError(f"field {name!r} is hidden by a method of the reference; write it through payload()")
        setattr(self._payload, name, value)

    def _field(self, field: str):
        """Return a pointer to the property_data_id field; AttributeError if absent, TypeError if not a c_uint32."""
        entry = self._fields.get(field)
        if entry is None:
            raise AttributeError(f"{type(self._payload).__name__} has no field {field!r}")
        if not _is_data_id_field(entry):
            raise TypeError(f"field {field!r} is not a property_data_id (ctypes.c_uint32)")
        offset = getattr(type(self._payload), field).offset
        return ctypes.cast(ctypes.addressof(self._payload) + offset, ctypes.POINTER(ctypes.c_uint32))

    def _checked(self, field: str, data_id) -> int:
        """Return data_id, or raise RuntimeError when the host returned PROPERTY_DATA_ID_INVALID."""
        if int(data_id) == PROPERTY_DATA_ID_INVALID:
            raise RuntimeError(f"the property data could not be stored in field {field!r}")
        return int(data_id)

    def set_bytes(self, field: str, data: bytes, alignment: int = 1) -> int:
        """Store a copy of data as the data of field, aligned to alignment bytes."""
        data = bytes(data)
        buffer = ctypes.create_string_buffer(data, len(data))
        address = ctypes.addressof(buffer) if data else None
        return self._checked(field, self._functions.store_bytes(
            self._owner, self._type, self._field(field), address, len(data), int(alignment)))

    def set_value(self, field: str, value) -> int:
        """Store a copy of one ctypes value; read it back with get_value(field, type(value))."""
        return self._checked(field, self._functions.store_bytes(
            self._owner, self._type, self._field(field), ctypes.addressof(value),
            ctypes.sizeof(value), ctypes.alignment(value)))

    def set_string(self, field: str, text: str) -> int:
        """Store text, encoded as UTF-8, as the data of field."""
        return self.set_bytes(field, text.encode("utf-8") + b"\0")

    def set_polygon(self, field: str, polygon: Polygon) -> int:
        """Store a copy of one polygon under key 0."""
        return self._checked(field, self._functions.store_polygon(
            self._owner, self._type, self._field(field), polygon.c_handle()))

    def set_expolygon(self, field: str, expolygon: ExPolygon) -> int:
        """Store a copy of one ExPolygon under key 0."""
        return self._checked(field, self._functions.store_expolygon(
            self._owner, self._type, self._field(field), expolygon.c_handle()))

    def set_polygons(self, field: str, polygons, move: bool = False) -> int:
        """Store one Polygons collection under key 0, copied, or moved from a mutable collection when move is True (TypeError otherwise)."""
        return self.set_polygons_by_key(field, {0: polygons}, move)

    def set_expolygons(self, field: str, expolygons, move: bool = False) -> int:
        """Store one ExPolygons collection under key 0, copied, or moved from a mutable collection when move is True (TypeError otherwise)."""
        return self.set_expolygons_by_key(field, {0: expolygons}, move)

    def set_polygons_by_key(self, field: str, collections: Mapping, move: bool = False) -> int:
        """Store the Polygons collections of a mapping under their integer keys, replacing the field's previous map."""
        keys = (ctypes.c_uint32 * len(collections))(*(int(key) for key in collections))
        handles = _handles(list(collections.values()), move)
        store = self._functions.store_polygons_move if move else self._functions.store_polygons
        return self._checked(field, store(self._owner, self._type, self._field(field), keys, handles, len(collections)))

    def set_expolygons_by_key(self, field: str, collections: Mapping, move: bool = False) -> int:
        """Store the ExPolygons collections of a mapping under their integer keys, replacing the field's previous map."""
        keys = (ctypes.c_uint32 * len(collections))(*(int(key) for key in collections))
        handles = _handles(list(collections.values()), move)
        store = self._functions.store_expolygons_move if move else self._functions.store_expolygons
        return self._checked(field, store(self._owner, self._type, self._field(field), keys, handles, len(collections)))

    def clear(self, field: str) -> None:
        """Release the data owned by field, then set field to PROPERTY_DATA_ID_INVALID."""
        if not self._functions.clear_data(self._owner, self._type, self._field(field)):
            raise RuntimeError(f"field {field!r} does not belong to this property payload")


__all__ = ["ConstPropertyRef", "PropertyRef"]
