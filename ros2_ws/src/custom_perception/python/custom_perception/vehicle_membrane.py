# Adapted from preentend_trajectory_planner (BSD-3-Clause).
"""Build a closed membrane from a vehicle point cloud."""

import numpy as np
from scipy import ndimage

from .membrane import wrap_points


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


def reconstruct_vehicle(points, voxel_m=DEFAULT_VOXEL_M, *, base_quantile=0.0005,
                        floor_height=None, contact_quantile=0.85, polish_limit_m=0.015,
                        fairing_bandwidth_m=None):
    if not np.isfinite(voxel_m) or voxel_m <= 0:
        raise ValueError("voxel_m must be finite and positive")
    for name, value in (('base_quantile', base_quantile), ('contact_quantile', contact_quantile)):
        if not np.isfinite(value) or not 0 <= value <= 1:
            raise ValueError(f'{name} must be finite and between 0 and 1')
    if not np.isfinite(polish_limit_m) or polish_limit_m < 0:
        raise ValueError('polish_limit_m must be finite and non-negative')
    if fairing_bandwidth_m is not None and (not np.isfinite(fairing_bandwidth_m) or fairing_bandwidth_m <= 0):
        raise ValueError('fairing_bandwidth_m must be finite and positive')
    if floor_height is not None and not np.isfinite(floor_height):
        raise ValueError('floor_height must be finite')
    points = attached_points(points, voxel_m)
    lower, upper = np.quantile(points, [.003, .997], axis=0)
    if np.any(upper - lower <= 2. * voxel_m):
        raise ValueError("The scan is too thin for this voxel_m")
    floor = np.quantile(points[:, 2], base_quantile) if floor_height is None else floor_height
    if floor >= (lower[2] + upper[2]) / 2:
        raise ValueError('The membrane base must be below the scan center')
    return wrap_points(points, lower, upper, floor, voxel_m, contact_quantile=contact_quantile,
                       polish_limit_m=polish_limit_m, fairing_bandwidth_m=fairing_bandwidth_m)

