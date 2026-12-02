"""Binary XYZ input from preentend_scan and annotated PLY output."""

from pathlib import Path

import numpy as np

from .surface import COLORS, Surface


SURFACE_FLOATS = ("x", "y", "z", "nx", "ny", "nz", "roughness")
SURFACE_BYTES = ("red", "green", "blue", "zone", "neighbors")
SURFACE_DTYPE = np.dtype([
    *((name, "<f4") for name in SURFACE_FLOATS),
    *((name, "u1") for name in SURFACE_BYTES),
])


def surface_properties():
    return [
        *(f"property float {name}" for name in SURFACE_FLOATS),
        *(f"property uchar {name}" for name in SURFACE_BYTES),
    ]


def write_surface(path: Path, surface: Surface):
    vertices = np.empty(len(surface.points), dtype=SURFACE_DTYPE)
    for fields, values in (
        (SURFACE_FLOATS[:3], surface.points),
        (SURFACE_FLOATS[3:6], surface.normals),
        (SURFACE_BYTES[:3], COLORS[surface.zones]),
    ):
        for name, column in zip(fields, values.T):
            vertices[name] = column
    vertices["roughness"] = surface.roughness
    vertices["zone"] = surface.zones
    vertices["neighbors"] = surface.neighbors
    header = [
        "ply", "format binary_little_endian 1.0", f"element vertex {len(vertices)}",
        *surface_properties(),
        "end_header\n",
    ]
    with path.open("wb") as stream:
        stream.write("\n".join(header).encode("ascii"))
        vertices.tofile(stream)


def read_surface_vertices(path: Path):
    properties = surface_properties()
    with path.open("rb") as stream:
        magic, encoding, vertex = [stream.readline(256).strip() for _ in range(3)]
        fields = [stream.readline(256).strip() for _ in properties]
        if (magic, encoding) != (b"ply", b"format binary_little_endian 1.0"):
            raise ValueError("Expected binary little-endian surface PLY")
        if not vertex.startswith(b"element vertex ") or fields != [field.encode() for field in properties]:
            raise ValueError("Expected the prepared surface schema")
        count = int(vertex.split()[-1])
        if stream.readline(256).strip() != b"end_header":
            raise ValueError("Invalid prepared surface header")
        if count <= 0 or path.stat().st_size - stream.tell() != count * SURFACE_DTYPE.itemsize:
            raise ValueError("Prepared surface vertex payload has the wrong size")
        return np.fromfile(stream, dtype=SURFACE_DTYPE, count=count)


def read_surface_points(path: Path):
    data = read_surface_vertices(path)
    return np.column_stack([data[name] for name in "xyz"]).astype(float)
