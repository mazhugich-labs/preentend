"""Build a closed membrane from a vehicle point cloud."""

import numpy as np
from scipy import ndimage

from .membrane import wrap_points
from .mesh_io import read_xyz, write_mesh


DEFAULT_VOXEL_M = .025
MAX_GRID_CELLS = 4_000_000


def attached_points(points, voxel_m):
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 4:
        raise ValueError("Too few finite scan points")
    cell = np.clip(2. * voxel_m, .045, .10)
    relative = points - points.min(axis=0)
    shape = np.ceil(relative.max(axis=0) / cell) + 1
    if np.prod(shape) > MAX_GRID_CELLS:
        raise ValueError("The scan exceeds the supported workspace size")
    indices = tuple(np.rint(relative / cell).astype(np.intp).T)
    occupied = np.zeros(tuple(shape.astype(int)), dtype=bool)
    occupied[indices] = True
    nearby = ndimage.binary_dilation(occupied)
    labels, _ = ndimage.label(nearby, structure=np.ones((3, 3, 3), dtype=bool))
    occupied_per_component = np.bincount(labels[occupied])[1:]
    main = occupied_per_component.argmax() + 1
    return points[labels[indices] == main]


def reconstruct_vehicle(points, voxel_m=DEFAULT_VOXEL_M):
    if not np.isfinite(voxel_m) or voxel_m <= 0:
        raise ValueError("voxel_m must be finite and positive")
    points = attached_points(points, voxel_m)
    lower, upper = np.quantile(points, [.003, .997], axis=0)
    if np.any(upper - lower <= 2. * voxel_m):
        raise ValueError("The scan is too thin for this voxel_m")
    floor = np.quantile(points[:, 2], .0005)
    return wrap_points(points, lower, upper, floor, voxel_m)


def build_vehicle_model(scan, output, voxel_m=DEFAULT_VOXEL_M):
    if scan.resolve() == output.resolve():
        raise ValueError("The mesh output must differ from the input scan")
    vertices, faces = reconstruct_vehicle(read_xyz(scan), voxel_m)
    write_mesh(output, vertices, faces)
    return len(vertices), len(faces)
