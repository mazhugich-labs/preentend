"""PLY files in scan coordinates (world frame, metres)."""

from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np


PLY_PREFIX = b"ply\nformat binary_little_endian 1.0\n"
XYZ_PROPERTIES = b"property float x\nproperty float y\nproperty float z\n"
FACE_PROPERTY = b"property list uchar int vertex_indices\n"
FACE_DTYPE = np.dtype([("size", "u1"), ("indices", "<i4", (3,))])


def element_count(stream, name):
    fields = stream.readline(256).split()
    if len(fields) != 3 or fields[:2] != [b"element", name]:
        raise ValueError(f"Missing PLY {name.decode()} count")
    count = int(fields[2])
    if count <= 0:
        raise ValueError("PLY element count must be positive")
    return count


def read_xyz(path: Path):
    with path.open("rb") as stream:
        if stream.read(len(PLY_PREFIX)) != PLY_PREFIX:
            raise ValueError("Expected a binary little-endian PLY 1.0 from preentend_scan")
        count = element_count(stream, b"vertex")
        properties = XYZ_PROPERTIES + b"end_header\n"
        if stream.read(len(properties)) != properties:
            raise ValueError("Expected exactly three float properties x, y, z")
        check_size(stream, count * 12)
        return np.fromfile(stream, dtype="<f4", count=count * 3).reshape(-1, 3)


def check_size(stream, byte_count):
    start = stream.tell()
    available = stream.seek(0, 2) - start
    stream.seek(start)
    if available != byte_count:
        raise ValueError("PLY payload size does not match the element counts")


def write_mesh(path: Path, vertices, faces):
    header = (PLY_PREFIX + f"element vertex {len(vertices)}\n".encode() + XYZ_PROPERTIES
              + f"element face {len(faces)}\n".encode() + FACE_PROPERTY + b"end_header\n")
    records = np.empty(len(faces), dtype=FACE_DTYPE)
    records["size"] = 3
    records["indices"] = faces
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as directory:
        temporary = Path(directory) / path.name
        with temporary.open("wb") as stream:
            stream.write(header)
            vertices.astype("<f4", copy=False).tofile(stream)
            records.tofile(stream)
        temporary.replace(path)


def read_mesh(path: Path):
    with path.open("rb") as stream:
        if stream.read(len(PLY_PREFIX)) != PLY_PREFIX:
            raise ValueError("Expected a binary little-endian vehicle mesh")
        vertex_count = element_count(stream, b"vertex")
        if stream.read(len(XYZ_PROPERTIES)) != XYZ_PROPERTIES:
            raise ValueError("Unexpected mesh vertex properties")
        face_count = element_count(stream, b"face")
        properties = FACE_PROPERTY + b"end_header\n"
        if stream.read(len(properties)) != properties:
            raise ValueError("Unexpected mesh face properties")
        check_size(stream, vertex_count * 12 + face_count * FACE_DTYPE.itemsize)
        vertices = np.fromfile(stream, dtype="<f4", count=vertex_count * 3).reshape(-1, 3)
        records = np.fromfile(stream, dtype=FACE_DTYPE, count=face_count)
    faces = records["indices"]
    if np.any(records["size"] != 3) or faces.min() < 0 or faces.max() >= vertex_count:
        raise ValueError("Invalid mesh triangle indices")
    if not np.isfinite(vertices).all():
        raise ValueError("Invalid mesh coordinates")
    return vertices, faces
