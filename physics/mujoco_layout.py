"""Prints the struct offsets that frc.lib.physics.MuJoCo and FilmRenderer need, computed from MuJoCo's headers.

Only needed when changing MuJoCo version. Struct layouts change between releases, so the offsets in
MuJoCo.java are valid for exactly one version (MuJoCo.java refuses to run with any other).

Usage: python physics/mujoco_layout.py <mujoco>/include/mujoco
"""

import re
import sys
from pathlib import Path

MODEL_FIELDS = ["nq", "nv", "nu", "nbody", "njnt", "jnt_type", "jnt_qposadr", "jnt_dofadr", "jnt_bodyid",
                "body_pos", "body_mass", "body_subtreemass", "body_rootid", "body_weldid", "body_geomadr",
                "ngeom", "geom_bodyid",
                "geom_rgba", "geom_contype", "geom_conaffinity", "geom_friction", "dof_frictionloss",
                "actuator_trnid", "sensor_adr"]
DATA_FIELDS = [
    "ncon", "contact", "time", "qpos", "qvel", "ctrl", "qfrc_applied", "xpos", "xquat",
    "actuator_length", "actuator_velocity", "sensordata",
]
# Structs for drawing films. For these, every field is printed
FILM_STRUCTS = ["mjvCamera", "mjvGLCamera", "mjrRect", "mjrfContextConfig", "mjrfRenderTargetConfig",
                "mjrfRenderRequest", "mjrfReadRequest"]

# name -> (size, alignment). Every platform we support is 64-bit, where these agree.
TYPES = {
    "char": (1, 1), "int": (4, 4), "float": (4, 4), "mjtNum": (8, 8), "mjtSize": (8, 8), "mjtBool": (1, 1),
    "mjtByte": (1, 1), "size_t": (8, 8), "uintptr_t": (8, 8), "uint64_t": (8, 8), "mjrfCallback": (8, 8),
}
TYPE_ALIASES = {"mjrCamera": "mjvGLCamera"}


def enum_size(type_name):
    if not type_name.startswith("mjt"):
        raise KeyError(f"unknown C type {type_name}")
    return 4, 4


def strip_comments(text):
    return re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)


def constants(texts):
    values = {}
    for text in texts:
        for name, value in re.findall(r"#define\s+(mjN\w+)\s+(\d+)\b", text):
            values[name] = int(value)
        # Enum counters such as mjNWARNING are the last entry of their enum
        for body in re.findall(r"typedef enum \w+\s*\{(.*?)\}", strip_comments(text), flags=re.S):
            next_value = 0
            for entry in filter(None, (e.strip() for e in body.split(","))):
                match = re.fullmatch(r"(\w+)(?:\s*=\s*(-?\d+))?", entry)
                if not match:
                    break  # bit flags: not needed
                next_value = int(match[2]) if match[2] else next_value
                values[match[1]] = next_value
                next_value += 1
    return values


def layout(body, consts):
    """Returns (size, alignment, {field: offset}) of a C struct body."""
    offset, alignment, fields = 0, 1, {}
    position = 0
    while match := re.compile(r"\s*(struct\s*\{|[^;{}]+;)").match(body, position):
        position = match.end()
        if match[1].startswith("struct"):
            end = body.index("}", position)
            size, align, _ = layout(body[position:end], consts)
            declarators = [body[end + 1 : body.index(";", end)].strip()]
            position = body.index(";", end) + 1
        else:
            declaration = match[1][:-1].strip()
            # A "*" before any "[" is a pointer; inside "[...]" it multiplies array sizes
            pointer = re.match(r"[^\[*]*\*\s*(.*)", declaration, flags=re.S)
            type_name, rest = ("ptr", pointer[1]) if pointer else declaration.split(None, 1)
            type_name = TYPE_ALIASES.get(type_name, type_name)
            size, align = (8, 8) if type_name == "ptr" else TYPES.get(type_name) or enum_size(type_name)
            declarators = [d.strip() for d in rest.split(",")]
        for declarator in declarators:
            name = re.match(r"\w+", declarator)[0]
            count = 1
            for dimension in re.findall(r"\[([^\]]+)\]", declarator):
                for factor in dimension.split("*"):
                    count *= int(factor) if factor.strip().isdigit() else consts[factor.strip()]
            offset = (offset + align - 1) // align * align
            fields[name] = offset
            offset += size * count
            alignment = max(alignment, align)
    return (offset + alignment - 1) // alignment * alignment, alignment, fields


def main():
    include = Path(sys.argv[1])
    texts = {name: (include / name).read_text() for name in ("mjtype.h", "mjmodel.h", "mjdata.h")}
    consts = constants(texts.values())
    results = {}
    for text in texts.values():
        for body, name in re.findall(r"typedef struct \w+\s*\{(.*?)\n\}\s*(\w+);", strip_comments(text), flags=re.S):
            size, alignment, fields = layout(body, consts)
            TYPES[name] = (size, alignment)
            results[name] = fields
    for struct, wanted in (("mjModel", MODEL_FIELDS), ("mjData", DATA_FIELDS)):
        for field in wanted:
            print(f"{struct}.{field} = {results[struct][field]}")
    print(f"mjContact.geom = {results['mjContact']['geom']}, sizeof(mjContact) = {TYPES['mjContact'][0]}")

    film_text = "".join((include / name).read_text() for name in ("mjvisualize.h", "mjrender.h", "mjrfilament.h"))
    bodies = dict(
        (name, body)
        for body, name in re.findall(r"typedef struct \w+\s*\{(.*?)\n\}\s*(\w+);", strip_comments(film_text), flags=re.S)
    )
    for struct in FILM_STRUCTS:
        size, alignment, fields = layout(bodies[struct], consts)
        TYPES[struct] = (size, alignment)
        print(f"{struct}: {size} bytes, {fields}")


main()
