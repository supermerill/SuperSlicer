#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
#/|/
#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher
#/|/

"""Generate the low-level Python ctypes bindings from the public C headers.

The generator reads HEADER_ORDER under HEADER_ROOT, parses declarations and
constants, and writes the requested Python output. TYPE_ALIASES supplies the
C integer representations that a simple declaration parser cannot infer.
The generated module describes the binary interface; the hand-written view
modules provide the higher-level Python API used by plugins.
The host build can instead list all annotated C functions. The host is the
SuperSlicer executable or Slic3r.dll that exposes these functions to plugins.
This mode scans every public C header, prints the list on stdout, reports
errors on stderr and writes no file.

Run this file as a command-line tool, using its --help output for the available
paths. Generation reads header text only: it neither loads a plugin library
nor runs slicing. Keep its header list in the same dependency order as the C API.

Representative direct calls (branches are not a timeline):

    generate()
        |-- '\n'.join()
        |-- path.read_text()
        |-- header_paths()
        |-- path.exists()
        |-- join_continuations()
        `-- strip_comments()

    host_export_names()
        |-- blank comments and strip preprocessor lines without evaluating conditions
        |-- parse_functions() reads the annotated prototypes and rejects unreadable ones
        `-- reject empty, duplicate or unmatched annotations, then return the sorted list
"""

from __future__ import annotations

import argparse
import json
import re
from dataclasses import dataclass
from pathlib import Path


HEADER_ROOT = Path(__file__).resolve().parents[1] / "c"
DEFAULT_OUTPUT = Path(__file__).resolve().with_name("slic3r_api_generated.py")
CONTRACT_DEFINITION = re.compile(
    r'^[ \t]*#[ \t]*define[ \t]+SLIC3R_PLUGIN_CONTRACT_(\w+)\([ \t]*F[ \t]*\)[ \t]+F[ \t]*\([ \t]*"([^"]*)"[ \t]*,[ \t]*([0-9]+)[ \t]*\)[ \t]*$',
    re.MULTILINE)
HOST_API_TOKEN = r"\bSLIC3R_HOST_API\b"

HEADER_ORDER = [
    "slic3r_def.h",
    "slic3r_utils.h",
    "slic3r_geometry_types.h",
    "slic3r_geometry.h",
    "slic3r_config_option_type.h",
    "slic3r_config_types.h",
    "slic3r_config_option.h",
    "slic3r_config.h",
    "slic3r_slicing_step.h",
    "slic3r_plugin_call_context.h",
    "slic3r_extrusions.h",
    "slic3r_gcode_script.h",
    "slic3r_gcode_reader.h",
    "slic3r_gcode_thumbnail.h",
    "slic3r_extrusion_property.h",
    "slic3r_fan_policy.h",
    "slic3r_printing_layer_time.h",
    "slic3r_extrusion_polyline.h",
    "slic3r_extrusion_entity.h",
    "slic3r_data_tree.h",
    "slic3r_bridge_detector.h",
    "slic3r_clipper.h",
    "slic3r_config_def.h",
    "slic3r_orchestrator.h",
    "slic3r_volume.h",
]

# The exporter service is exposed through the C++ plugin SDK, not the Python provider API.
# Python does not expose the pipeline callback table or the native export step.
PYTHON_EXCLUDED_HEADERS = {
    "slic3r_pipeline_interface.h", "slic3r_step_gcode_export.h", "slic3r_step_bridge_detector.h",
    "slic3r_step_gcode_thumbnail.h", "slic3r_step_gcode_firmware.h",
}

PYTHON_EXCLUDED_SERVICE_CALLBACKS = {
    "gcode_thumbnail_encoder_destroy_fn", "gcode_thumbnail_encode_fn", "gcode_thumbnail_encode_image_fn",
    "gcode_firmware_destroy_fn",
}
PYTHON_EXCLUDED_SERVICE_STRUCTS = {
    "raw_gcode_thumbnail_encoder_vtable", "raw_gcode_thumbnail_encoder_instance",
    "raw_gcode_reader_interface",
    "raw_wipe_tower_wipe_interface",
}


TYPE_ALIASES = {
    "mesh_query_status": "int32_t",
    "extruder_index_t": "int16_t",
    "coord_t": "int64_t",
    "coordf_t": "double",
    "distf_t": "double",
    "distsqrf_t": "double",
    "coord_index_t": "int32_t",
    "lengthsqr_t": "uint64_t",
    "raw_surface_type": "uint16_t",
    "c_infill_connection": "int32_t",
    "c_wipe_tower_phase": "int32_t",
    "raw_layer_adhesion_kind": "uint32_t",
    "raw_layer_adhesion_flag": "uint32_t",
    "raw_extrusion_role": "int32_t",
    "raw_extrusion_ordered_leaf_position": "int32_t",
    "raw_extrusion_existing_property_placement": "int32_t",
    "raw_config_option_mode": "uint64_t",
    "RawConfigOptionFlags": "uint64_t",
    "slic3r_property_type": "uint32_t",
    "plugin_property_type": "uint32_t",
    "extrusion_property_type": "uint32_t",
    "property_data_id": "uint32_t",
    "raw_property_data_kind": "int32_t",
    "print_record_id": "uint32_t",
    "gcode_script_type": "uint32_t",
    "orchestrator_runtime_id": "uint32_t",
    "fan_request_mode": "uint32_t",
    "raw_fan_role": "int32_t",
    "raw_fan_policy_phase": "int32_t",
    "raw_printing_layer_time_origin": "int32_t",
    "infill_pattern_runtime_id": "uint32_t",
    "expolygon_status": "int32_t",
    "raw_extrusion_split_status": "int32_t",
    "raw_gcode_firmware_status": "int32_t",
    "raw_gcode_reader_status": "int32_t",
    "raw_gcode_reader_operation": "int32_t",
    "raw_gcode_thumbnail_status": "int32_t",
    "raw_gcode_thumbnail_pixel_format": "int32_t",
    "raw_gcode_thumbnail_encoded_format": "int32_t",
    "raw_gcode_thumbnail_origin": "int32_t",
    "raw_gcode_thumbnail_camera": "int32_t",
    "raw_gcode_thumbnail_projection": "int32_t",
    "raw_gcode_thumbnail_framing": "int32_t",
    "raw_gcode_thumbnail_color_mode": "int32_t",
    "raw_gcode_thumbnail_background": "int32_t",
    "raw_gcode_thumbnail_placement": "int32_t",
    "raw_gcode_script_status": "int",
    "c_extrusion_custom_gcode_kind": "int",
    "c_extrusion_axis_operation": "int",
    "c_extrusion_heater_kind": "int",
    "c_extrusion_special_command": "int",
    "clipper_end_type_t": "int",
    "clipper_detour_direction_t": "int",
    "clipper_fill_rule_t": "int",
    "clipper_join_type_t": "int",
    "clipper_operation_t": "int",
    "config_option_type": "int",
    "option_def_error_code": "int",
    "raw_config_option_type": "int",
    "raw_graph_type": "int",
    "raw_container_type": "int",
    "raw_extrusion_arc_orientation": "int",
    "raw_facet_painting_value": "int",
    "raw_gui_rule_condition": "int",
    "raw_option_def_patch_kind": "int",
    "raw_gui_type": "int",
    "raw_mesh_slicing_mode": "int",
    "raw_option_category": "int",
    "raw_option_level": "int",
    "raw_option_preset_type": "uint32_t",
    "raw_printer_technology": "int",
    "raw_plugin_package_load_error_code": "int",
    "raw_plugin_log_level": "int",
    "raw_plugin_execution_status": "int",
    "raw_volume_type": "int",
    "slicing_step_t": "uint16_t",
}

OPAQUE_TYPES = {
    "storage_handle",
    "orchestrator_handle",
    "orchestrator_plugin_handle",
    "graph_data_handle",
    "config_option_handle",
    "config_option_vector_handle",
    "config_handle",
    "print_handle",
    "print_region_handle",
    "object_handle",
    "layer_handle",
    "layer_region_handle",
    "layer_island_handle",
    "layer_region_island_handle",
    "surface_handle",
    "surface_collection_handle",
    "extrusion_entity_handle",
    "clipper_shapes_handle",
    "polygon_handle",
    "polyline_handle",
    "multipoint_handle",
    "polygon_collection_handle",
    "polyline_collection_handle",
    "expolygon_handle",
    "expolygon_collection_handle",
    "volume_handle",
    "triangle_mesh_handle",
    "bridge_detector_vtable",
    "slicing_layer_range_handle",
    "slicing_volume_region_handle",
}

CLASS_NAME_OVERRIDES = {
    "c_point": "CPoint",
    "c_vec3f": "CVec3f",
    "c_matrix4d": "CMatrix4d",
    "c_bounding_box": "CBoundingBox",
    "c_bounding_box3f": "CBoundingBox3f",
    "multipoint_view": "MultipointView",
    "multipoint_const_view": "MultipointConstView",
    "c_float_or_percent": "CFloatOrPercent",
    "const_strings_t": "ConstStrings",
    "key_value_string_pair_t": "KeyValueStringPair",
    "key_value_string_pair_array_t": "KeyValueStringPairArray",
    "option_enum_def_t": "OptionEnumDef",
    "raw_config_option_def": "RawConfigOptionDef",
    "c_layer_support_property": "CLayerSupportProperty",
    "c_layer_brim_property": "CLayerBrimProperty",
    "c_layer_adhesion_property": "CLayerAdhesionProperty",
    "c_layer_instance_property": "CLayerInstanceProperty",
    "c_surface": "CSurface",
    "c_flow": "CFlow",
    "c_medial_axis_extrusion_params": "CMedialAxisExtrusionParams",
    "c_thick_polyline_extrusion_params": "CThickPolylineExtrusionParams",
    "c_extrusion_segment": "CExtrusionSegment",
    "c_extrusion_flow": "CExtrusionFlow",
    "c_extrusion_property_attributes": "CExtrusionPropertyAttributes",
    "c_extrusion_property_speed": "CExtrusionPropertySpeed",
    "c_extrusion_property_fan": "CExtrusionPropertyFan",
    "c_fan_role_reference": "CFanRoleReference",
    "c_fan_policy_context": "CFanPolicyContext",
    "c_printing_layer_time_property": "CPrintingLayerTimeProperty",
    "c_extrusion_property_modifier": "CExtrusionPropertyModifier",
    "c_extrusion_property_custom_gcode": "CExtrusionPropertyCustomGcode",
    "c_extrusion_property_special_command": "CExtrusionPropertySpecialCommand",
    "c_extrusion_property_overhang": "CExtrusionPropertyOverhang",
    "c_extrusion_property_z_offset": "CExtrusionPropertyZOffset",
    "c_extrusion_property_perimeter": "CExtrusionPropertyPerimeter",
    "c_extrusion_property_infill": "CExtrusionPropertyInfill",
    "c_extrusion_property_extrusion_axis": "CExtrusionPropertyExtrusionAxis",
    "c_extrusion_property_heater": "CExtrusionPropertyHeater",
    "bridge_detector_instance": "BridgeDetectorInstance",
    "bridge_detector_create_input": "BridgeDetectorCreateInput",
    "plugin_instance": "PluginInstance",
    "c_layer_config_range": "CLayerConfigRange",
    "c_triangle_indices": "CTriangleIndices",
    "c_mesh_slicing_params": "CMeshSlicingParams",
    "raw_gui_rule_clause": "RawGuiRuleClause",
    "raw_gui_rule": "RawGuiRule",
    "raw_used_config_key": "RawUsedConfigKey",
}


@dataclass
class Field:
    name: str
    c_type: str
    array_size: int | None = None


@dataclass
class StructDef:
    c_name: str
    fields: list[Field]
    ctypes_base: str = "ctypes.Structure"


@dataclass
class CallbackDef:
    c_name: str
    return_type: str
    args: list[str]


@dataclass
class FunctionDef:
    c_name: str
    return_type: str
    args: list[str]


def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//.*", "", text)
    return text


def join_continuations(text: str) -> str:
    return text.replace("\\\n", " ")


def remove_preprocessor_lines(text: str) -> str:
    return "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))


def header_paths() -> list[Path]:
    ordered = [HEADER_ROOT / name for name in HEADER_ORDER if name not in PYTHON_EXCLUDED_HEADERS]
    ordered += sorted(
        p for p in (HEADER_ROOT / "steps").glob("*.h")
        if p.name not in PYTHON_EXCLUDED_HEADERS
    )
    remaining = sorted(
        p for p in HEADER_ROOT.glob("*.h")
        if p not in ordered and p.name not in PYTHON_EXCLUDED_HEADERS
    )
    return ordered + remaining


def class_name(c_name: str) -> str:
    if c_name in CLASS_NAME_OVERRIDES:
        return CLASS_NAME_OVERRIDES[c_name]
    parts = c_name.split("_")
    return "".join(part.capitalize() for part in parts)


def callback_name(c_name: str) -> str:
    name = c_name
    if name.endswith("_fn"):
        name = name[:-3]
    return name.upper()


def clean_type(c_type: str) -> str:
    c_type = " ".join(c_type.strip().split())
    c_type = c_type.replace("const ", "")
    c_type = c_type.replace(" *", "*").replace("*", " *")
    return " ".join(c_type.split())


def strip_casts(expr: str) -> str:
    # Public constants commonly cast a sentinel to their semantic typedef.
    # Keep this list derived from TYPE_ALIASES so adding another generated
    # scalar typedef does not silently make its constants disappear.
    cast_types = [r"uint\d+_t", r"int\d+_t"] + [
        re.escape(alias) for alias in TYPE_ALIASES
    ]
    return re.sub(
        r"\(\s*(?:" + "|".join(cast_types) + r")\s*\)",
        "",
        expr,
    )


def sanitize_expr(expr: str) -> str:
    expr = strip_casts(expr)
    expr = expr.replace("UINT16_MAX", "0xFFFF")
    expr = expr.replace("UINT32_MAX", "0xFFFFFFFF")
    expr = expr.replace("UINT64_MAX", "0xFFFFFFFFFFFFFFFF")
    expr = re.sub(r"(?<=\d)[uUlLfF]+", "", expr)
    return expr.strip()


def try_eval(expr: str, values: dict[str, int | float | str | tuple[str, int]]) -> int | float | str | tuple[str, int] | None:
    expr = sanitize_expr(expr)
    if not expr:
        return None
    allowed = {name: value for name, value in values.items()}
    try:
        return eval(expr, {"__builtins__": {}}, allowed)
    except Exception:
        return None


def parse_constants(text: str) -> list[tuple[str, int | float | str | tuple[str, int]]]:
    values: dict[str, int | float | str | tuple[str, int]] = {}
    ordered: list[str] = []
    # Preserve each contract's name and version literals together.
    for suffix, name, version in CONTRACT_DEFINITION.findall(text):
        constant = "SLIC3R_PLUGIN_CONTRACT_" + suffix
        if constant not in values:
            ordered.append(constant)
        values[constant] = (name, int(version))

    for match in re.finditer(r"^[ \t]*#define[ \t]+([A-Za-z_][A-Za-z0-9_]*)[ \t]+(.+?)$", text, flags=re.M):
        name, expr = match.groups()
        if "(" in name:
            continue
        value = try_eval(expr, values)
        if value is None:
            continue
        if name not in values:
            ordered.append(name)
        values[name] = value

    enum_pattern = re.compile(
        r"(?:typedef\s+)?enum\s+[A-Za-z_][A-Za-z0-9_]*(?:\s*:\s*[A-Za-z_][A-Za-z0-9_]*)?\s*"
        r"\{(?P<body>.*?)\}\s*(?:[A-Za-z_][A-Za-z0-9_]*)?\s*;",
        flags=re.S,
    )
    for match in enum_pattern.finditer(remove_preprocessor_lines(text)):
        current = -1
        for raw_item in match.group("body").split(","):
            item = raw_item.strip()
            if not item:
                continue
            if "=" in item:
                name, expr = [part.strip() for part in item.split("=", 1)]
                value = try_eval(expr, values)
                if value is None:
                    continue
                current = int(value)
            else:
                name = item
                current += 1
                value = current
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", name):
                continue
            if name not in values:
                ordered.append(name)
            values[name] = value

    constexpr_pattern = re.compile(
        r"SLIC3R_CONSTEXPR_STATIC\s+(?:int|double|coord_t|coordf_t|distf_t)\s+"
        r"([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^;]+);"
    )
    for name, expr in constexpr_pattern.findall(text):
        value = try_eval(expr, values)
        if value is None:
            continue
        if name not in values:
            ordered.append(name)
        values[name] = value

    return [(name, values[name]) for name in ordered]


def split_args(args: str) -> list[str]:
    args = args.strip()
    if not args or args == "void":
        return []
    out: list[str] = []
    cur = ""
    depth = 0
    for ch in args:
        if ch == "," and depth == 0:
            out.append(cur.strip())
            cur = ""
            continue
        cur += ch
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
    if cur.strip():
        out.append(cur.strip())
    return out


def arg_type(arg: str) -> str:
    arg = arg.strip()
    if "(*" in arg:
        match = re.match(r"(.+?)\(\s*\*\s*[A-Za-z_][A-Za-z0-9_]*\s*\)\s*\((.*)\)$", arg)
        if not match:
            raise ValueError(f"Cannot parse function pointer argument declaration: {arg}")
        return f"{match.group(1).strip()} (*)({match.group(2).strip()})"
    if re.match(r"^(?:const\s+)?[A-Za-z_][A-Za-z0-9_]*(?:\s*\*)+$", arg):
        return arg
    match = re.match(r"(.+?)([A-Za-z_][A-Za-z0-9_]*)$", arg)
    if not match:
        raise ValueError(f"Cannot parse argument declaration: {arg}")
    return match.group(1).strip()


def parse_callbacks(text: str) -> list[CallbackDef]:
    callbacks: list[CallbackDef] = []
    pattern = re.compile(
        r"typedef\s+(?P<ret>[^;{}]+?)\s*\(\s*\*\s*(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*\)"
        r"\s*\((?P<args>[^;{}]*?)\)\s*;",
        flags=re.S,
    )
    for match in pattern.finditer(remove_preprocessor_lines(text)):
        # The native loader supplies the metadata callback for Python objects.
        if match.group("name") == "plugin_get_plugin_data_fn":
            continue
        args = [arg_type(arg) for arg in split_args(match.group("args"))]
        callbacks.append(CallbackDef(match.group("name"), match.group("ret").strip(), args))
    return callbacks


def parse_field(decl: str) -> Field | None:
    decl = decl.strip()
    if not decl:
        return None
    if "(*" in decl:
        return None

    array_size: int | None = None
    array_match = re.search(r"\[([0-9]+)\]\s*$", decl)
    if array_match:
        array_size = int(array_match.group(1))
        decl = decl[: array_match.start()].strip()

    match = re.match(r"(.+?)([A-Za-z_][A-Za-z0-9_]*)$", decl)
    if not match:
        return None
    return Field(match.group(2), match.group(1).strip(), array_size)


def parse_structs(text: str) -> list[StructDef]:
    structs: list[StructDef] = []
    parsed_names: set[str] = set()
    body_text = remove_preprocessor_lines(text)

    typedef_pattern = re.compile(
        r"typedef\s+struct(?:\s+[A-Za-z_][A-Za-z0-9_]*)?\s*\{(?P<body>.*?)\}\s*"
        r"(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*;",
        flags=re.S,
    )
    for match in typedef_pattern.finditer(body_text):
        name = match.group("name")
        # Python supplies registration metadata as object attributes, not C structures.
        if (name.endswith("_vtable") and name != "raw_gcode_firmware_vtable") or name == "raw_plugin_descriptor":
            continue
        fields = [field for field in (parse_field(part) for part in match.group("body").split(";")) if field]
        structs.append(StructDef(name, fields))
        parsed_names.add(name)

    # Tagged C unions use the same dependency and field machinery as structs,
    # but ctypes must preserve their overlapping storage layout.
    typedef_union_pattern = re.compile(
        r"typedef\s+union(?:\s+[A-Za-z_][A-Za-z0-9_]*)?\s*\{(?P<body>.*?)\}\s*"
        r"(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*;",
        flags=re.S,
    )
    for match in typedef_union_pattern.finditer(body_text):
        name = match.group("name")
        fields = [field for field in (parse_field(part) for part in match.group("body").split(";")) if field]
        structs.append(StructDef(name, fields, "ctypes.Union"))
        parsed_names.add(name)

    named_pattern = re.compile(
        r"^\s*struct\s+(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*\{(?P<body>.*?)^\s*\}\s*;",
        flags=re.S | re.M,
    )
    for match in named_pattern.finditer(body_text):
        name = match.group("name")
        if name in parsed_names or (name.endswith("_vtable") and name != "raw_gcode_firmware_vtable") or name == "raw_plugin_descriptor":
            continue
        fields = [field for field in (parse_field(part) for part in match.group("body").split(";")) if field]
        structs.append(StructDef(name, fields))
        parsed_names.add(name)

    return structs


def parse_functions(text: str) -> list[FunctionDef]:
    """Parse semicolon-terminated SLIC3R_HOST_API prototypes, raising on unreadable ones."""
    functions: list[FunctionDef] = []
    body_text = remove_preprocessor_lines(text)
    pattern = re.compile(HOST_API_TOKEN + r"\s+([^;]+);", flags=re.S)
    for match in pattern.finditer(body_text):
        proto = " ".join(match.group(1).split())
        parsed = re.match(r"(.+?)\s*([*]?)\s*([A-Za-z_][A-Za-z0-9_]*)\((.*)\)$", proto)
        if not parsed:
            raise ValueError(f"Cannot parse exported function: {proto}")
        ret, star, name, args = parsed.groups()
        return_type = (ret.strip() + (" *" if star else "")).strip()
        functions.append(FunctionDef(name, return_type, [arg_type(arg) for arg in split_args(args)]))
    return functions


def host_export_names() -> list[str]:
    """Return sorted SLIC3R_HOST_API names from public headers, or raise on an invalid list."""
    names: set[str] = set()
    for path in sorted(HEADER_ROOT.rglob("*.h")):
        text = path.read_text(encoding="utf-8")
        # Replace comments with whitespace to ignore commented-out declarations
        # and keep tokens apart, preserving line breaks.
        text = re.sub(r"/\*.*?\*/|//[^\n]*", lambda match: " " + "\n" * match[0].count("\n"), text, flags=re.S)
        text = remove_preprocessor_lines(join_continuations(text))
        functions = parse_functions(text)
        # Do not silently omit an annotation the parser could not match to a declaration.
        if len(re.findall(HOST_API_TOKEN, text)) != len(functions):
            raise ValueError(f"{path}: not every SLIC3R_HOST_API declaration was parsed")
        for function in functions:
            if function.c_name in names:
                raise ValueError(f"{path}: duplicate host function {function.c_name}")
            names.add(function.c_name)
    if not names:
        raise ValueError("No SLIC3R_HOST_API declarations found")
    return sorted(names)


def c_base_type(c_type: str) -> str:
    c_type = clean_type(c_type)
    while c_type in TYPE_ALIASES:
        c_type = TYPE_ALIASES[c_type]
    return c_type


def ctype_expr(c_type: str, class_names: set[str], callback_names: dict[str, str], *, for_return: bool = False) -> str:
    c_type = clean_type(c_type)
    function_pointer = re.match(r"(.+?)\s+\(\s*\*\s*\)\s*\((.*)\)$", c_type)
    if function_pointer:
        return_expr = ctype_expr(function_pointer.group(1), class_names, callback_names, for_return=True)
        arg_exprs = [ctype_expr(arg_type(arg), class_names, callback_names) for arg in split_args(function_pointer.group(2))]
        return f"ctypes.CFUNCTYPE({', '.join([return_expr] + arg_exprs)})"

    pointer_depth = c_type.count("*")
    base = c_type.replace("*", "").strip()

    if pointer_depth >= 2:
        return "ctypes.POINTER(ctypes.c_void_p)"
    if pointer_depth == 1:
        if base == "char":
            return "ctypes.c_char_p"
        if base == "void" or base in OPAQUE_TYPES:
            return "ctypes.c_void_p"
        if base in class_names:
            return f"ctypes.POINTER({class_name(base)})"
        resolved = c_base_type(base)
        if resolved in PRIMITIVE_CTYPES:
            return f"ctypes.POINTER({PRIMITIVE_CTYPES[resolved]})"
        return "ctypes.c_void_p"

    if base in callback_names:
        return callback_names[base]
    if base in class_names:
        return class_name(base)
    resolved = c_base_type(base)
    if resolved in PRIMITIVE_CTYPES:
        return PRIMITIVE_CTYPES[resolved]
    if resolved in OPAQUE_TYPES:
        return "ctypes.c_void_p"
    raise ValueError(f"Cannot map C type to ctypes: {c_type}")


PRIMITIVE_CTYPES = {
    "bool": "ctypes.c_bool",
    "char": "ctypes.c_char",
    "void": "None",
    "int": "ctypes.c_int",
    "int32_t": "ctypes.c_int32",
    "uint8_t": "ctypes.c_uint8",
    "uint16_t": "ctypes.c_uint16",
    "uint32_t": "ctypes.c_uint32",
    "uint64_t": "ctypes.c_uint64",
    "int16_t": "ctypes.c_int16",
    "int64_t": "ctypes.c_int64",
    "double": "ctypes.c_double",
    "float": "ctypes.c_float",
    "size_t": "ctypes.c_size_t",
}


def type_dependencies(field: Field, class_names: set[str], callback_names: dict[str, str]) -> set[str]:
    c_type = clean_type(field.c_type)
    if c_type in callback_names:
        return set()
    if "*" in c_type:
        return set()
    base = c_base_type(c_type)
    return {base} if base in class_names else set()


def order_structs(structs: list[StructDef], callback_names: dict[str, str]) -> list[StructDef]:
    by_name = {struct.c_name: struct for struct in structs}
    class_names = set(by_name)
    done: set[str] = set()
    ordered: list[StructDef] = []

    while len(done) < len(structs):
        progressed = False
        for struct in structs:
            if struct.c_name in done:
                continue
            deps: set[str] = set()
            for field in struct.fields:
                deps.update(type_dependencies(field, class_names, callback_names))
            deps.discard(struct.c_name)
            if deps <= done:
                ordered.append(struct)
                done.add(struct.c_name)
                progressed = True
        if not progressed:
            pending = sorted(set(by_name) - done)
            raise ValueError(f"Cannot order generated ctypes structures, dependency cycle: {pending}")

    return ordered


def generate() -> str:
    raw_text = "\n".join(path.read_text(encoding="utf-8") for path in header_paths() if path.exists())
    text = join_continuations(strip_comments(raw_text))
    constants = parse_constants(text)
    callbacks = [callback for callback in parse_callbacks(text)
                 if callback.c_name not in PYTHON_EXCLUDED_SERVICE_CALLBACKS]
    structs = [struct for struct in parse_structs(text)
               if struct.c_name not in PYTHON_EXCLUDED_SERVICE_STRUCTS]
    functions = parse_functions(text)

    callback_names = {callback.c_name: callback_name(callback.c_name) for callback in callbacks}
    class_names = {struct.c_name for struct in structs}

    lines: list[str] = [
        "#/|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill",
        "#/|/",
        "#/|/ SuperSlicer is released under the terms of the AGPLv3 or higher",
        "#/|/",
        "",
        '"""Generated ctypes bindings for the public SuperSlicer plugin C ABI.',
        "",
        "Do not edit this file by hand. Run generate_slic3r_api.py instead.",
        '"""',
        "",
        "from __future__ import annotations",
        "",
        "import ctypes",
        "",
        "",
    ]

    emitted_constants: set[str] = set()
    for name, value in constants:
        if name in emitted_constants:
            continue
        emitted_constants.add(name)
        lines.append(f"{name} = {repr(value)}")
    lines.append("")

    for struct in structs:
        lines.append("")
        lines.append(f"class {class_name(struct.c_name)}({struct.ctypes_base}):")
        lines.append("    pass")

    for callback in callbacks:
        return_expr = ctype_expr(callback.return_type, class_names, callback_names, for_return=True)
        arg_exprs = [ctype_expr(arg, class_names, callback_names) for arg in callback.args]
        lines.append(f"{callback_name(callback.c_name)} = ctypes.CFUNCTYPE({', '.join([return_expr] + arg_exprs)})")
    lines.append("")

    for struct in order_structs(structs, callback_names):
        emit_struct_fields(lines, struct, class_names, callback_names)

    lines.extend(
        [
            "def _bind_c_function(host, name, restype, argtypes) -> bool:",
            "    try:",
            "        fn = getattr(host, name)",
            "    except AttributeError:",
            "        return False",
            "    fn.restype = restype",
            "    fn.argtypes = argtypes",
            "    return True",
            "",
            "",
            "C_FUNCTION_SIGNATURES = [",
        ]
    )

    for function in functions:
        return_expr = ctype_expr(function.return_type, class_names, callback_names, for_return=True)
        arg_exprs = [ctype_expr(arg, class_names, callback_names) for arg in function.args]
        lines.append(f'    ("{function.c_name}", {return_expr}, [{", ".join(arg_exprs)}]),')
    lines.append("]")
    lines.append("")
    lines.append("")
    lines.append("__all__ = [name for name in globals() if not name.startswith('_')]")
    lines.append("")
    return "\n".join(lines)


def emit_struct_fields(lines: list[str], struct: StructDef, class_names: set[str], callback_names: dict[str, str]) -> None:
    """Emit the C layout, retaining opaque slots for hidden callbacks and the legacy firmware loan."""
    if not struct.fields:
        return
    lines.append(f"{class_name(struct.c_name)}._fields_ = [")
    for field in struct.fields:
        opaque = (field.c_type in PYTHON_EXCLUDED_SERVICE_CALLBACKS or
                  (struct.c_name == "run_ctx_generate_gcode" and field.name == "firmware"))
        field_type = ("ctypes.c_void_p" if opaque
                      else ctype_expr(field.c_type, class_names, callback_names))
        if field.array_size is not None:
            field_type = f"{field_type} * {field.array_size}"
        lines.append(f'    ("{field.name}", {field_type}),')
    lines.append("]")
    lines.append("")



def generate_abi_manifest() -> str:
    """Conservatively cover generated declarations and their quoted dependencies."""
    pending = header_paths()
    visited = set()
    versions = {}
    while pending:
        path = pending.pop().resolve()
        if path in visited or not path.is_file() or HEADER_ROOT.resolve() not in path.parents:
            continue
        visited.add(path)
        text = path.read_text(encoding="utf-8")
        major = re.search(r"^#define SLIC3R_PLUGIN_API_\w+_MAJOR\s+(\d+)[uU]?\s*$", text, re.MULTILINE)
        minor = re.search(r"^#define SLIC3R_PLUGIN_API_\w+_MINOR\s+(\d+)[uU]?\s*$", text, re.MULTILINE)
        if major and minor:
            versions[path.relative_to(HEADER_ROOT.resolve()).as_posix()] = (int(major[1]), int(minor[1]))
        for include in re.findall(r'^\s*#include\s+"([^"]+)"', text, re.MULTILINE):
            pending.append(path.parent / include)
    if versions.get("slic3r_plugin_types.h", (0, 0))[0] == 0:
        raise ValueError("Generated Python surface lacks its vtable contract")
    return "[abi]\n" + "".join(
        f"{name} = {major}.{minor}\n" for name, (major, minor) in sorted(versions.items()))


def generate_abi_catalog() -> str:
    """Describe generated symbols and versioned requirements, including private loader tables."""
    root = HEADER_ROOT.resolve()
    paths = [path.resolve() for path in header_paths() if path.is_file()]
    binding_paths = set(paths)
    paths.extend(sorted(path.resolve() for path in (*root.glob("*.h"), *root.glob("steps/*.h"))
                        if path.name in PYTHON_EXCLUDED_HEADERS))
    path_by_name = {path.relative_to(root).as_posix(): path for path in paths}
    versions = {}
    direct_dependencies = {}
    contracts = {}

    for name, path in path_by_name.items():
        text = path.read_text(encoding="utf-8")
        major = re.search(r"^#define SLIC3R_PLUGIN_API_\w+_MAJOR\s+(\d+)[uU]?\s*$", text, re.MULTILINE)
        minor = re.search(r"^#define SLIC3R_PLUGIN_API_\w+_MINOR\s+(\d+)[uU]?\s*$", text, re.MULTILINE)
        if major and minor:
            versions[name] = [int(major[1]), int(minor[1])]
        contracts[name] = dict((n, int(v)) for _suffix, n, v in CONTRACT_DEFINITION.findall(text))
        if contracts[name] and name not in versions:
            versions[name] = [0, 0]

        dependencies = []
        for include in re.findall(r'^\s*#include\s+"([^"]+)"', text, re.MULTILINE):
            dependency = (path.parent / include).resolve()
            if dependency in paths:
                dependency_name = dependency.relative_to(root).as_posix()
                if dependency_name not in dependencies:
                    dependencies.append(dependency_name)
        direct_dependencies[name] = dependencies

    def versioned_dependencies(name: str) -> list[str]:
        pending = list(direct_dependencies.get(name, ()))
        visited = set()
        result = set()
        while pending:
            dependency = pending.pop()
            if dependency in visited:
                continue
            visited.add(dependency)
            if dependency in versions:
                result.add(dependency)
            pending.extend(direct_dependencies.get(dependency, ()))
        return sorted(result)

    symbols = {}
    functions = {}

    def add_symbol(table: dict, symbol: str, header: str) -> None:
        if header not in versions:
            return
        owners = table.setdefault(symbol, [])
        if header not in owners:
            owners.append(header)

    for name, path in path_by_name.items():
        if path not in binding_paths:
            continue
        raw_text = path.read_text(encoding="utf-8")
        text = join_continuations(strip_comments(raw_text))
        for constant, _value in parse_constants(text):
            add_symbol(symbols, constant, name)
        for struct in parse_structs(text):
            if struct.c_name not in PYTHON_EXCLUDED_SERVICE_STRUCTS:
                add_symbol(symbols, class_name(struct.c_name), name)
        for callback in parse_callbacks(text):
            if callback.c_name not in PYTHON_EXCLUDED_SERVICE_CALLBACKS:
                add_symbol(symbols, callback_name(callback.c_name), name)
        for function in parse_functions(text):
            add_symbol(functions, function.c_name, name)

    catalog = {
        "format_version": 1,
        "headers": {
            name: {
                "version": versions[name],
                "dependencies": versioned_dependencies(name),
                "contracts": contracts[name],
            }
            for name in sorted(versions)
        },
        "c_functions": {name: sorted(owners) for name, owners in sorted(functions.items())},
        "python_symbols": {name: sorted(owners) for name, owners in sorted(symbols.items())},
    }
    return json.dumps(catalog, indent=2, sort_keys=True) + "\n"

def main() -> int:
    """Print host export names or generate or check Python bindings as requested."""
    parser = argparse.ArgumentParser(description="Generate Python ctypes bindings for the SuperSlicer C plugin ABI.")
    parser.add_argument("--host-export-names", action="store_true",
                        help="print one C host export name per line; write no files and ignore "
                             "--output, --check, --abi-output and --abi-catalog-output")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT, help="generated Python output path")
    parser.add_argument("--check", action="store_true", help="fail if the output file is not up to date")
    parser.add_argument("--abi-output", type=Path, help="write the C ABI requirements used by these bindings")
    parser.add_argument("--abi-catalog-output", type=Path,
                        help="write the symbol-to-header catalogue used by Python plugin packaging")
    args = parser.parse_args()

    if args.host_export_names:
        try:
            print("\n".join(host_export_names()))
        except ValueError as error:
            parser.exit(1, f"{error}\n")
        return 0

    generated = generate()
    if args.check:
        current = args.output.read_text(encoding="utf-8") if args.output.exists() else ""
        if current != generated:
            print(f"{args.output} is not up to date. Regenerate it with generate_slic3r_api.py.")
            return 1
        if args.abi_output:
            current_abi = args.abi_output.read_text(encoding="utf-8") if args.abi_output.exists() else ""
            if current_abi != generate_abi_manifest():
                print(f"{args.abi_output} is not up to date.")
                return 1
        if args.abi_catalog_output:
            current_catalog = (args.abi_catalog_output.read_text(encoding="utf-8")
                               if args.abi_catalog_output.exists() else "")
            if current_catalog != generate_abi_catalog():
                print(f"{args.abi_catalog_output} is not up to date.")
                return 1
        return 0

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(generated, encoding="utf-8")
    if args.abi_output:
        args.abi_output.parent.mkdir(parents=True, exist_ok=True)
        args.abi_output.write_text(generate_abi_manifest(), encoding="utf-8")
    if args.abi_catalog_output:
        args.abi_catalog_output.parent.mkdir(parents=True, exist_ok=True)
        args.abi_catalog_output.write_text(generate_abi_catalog(), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
