"""Shared convex envelope used to reserve clearance around a scan."""

import numpy as np
from scipy.spatial import ConvexHull


CAR_BUFFER_M = .15


def envelope_halfspaces(points, padding):
    hull = ConvexHull(points)
    grid = np.indices((9, 9, 9)).reshape(3, -1).T - 4
    shell = grid[np.max(abs(grid), axis=1) == 4]
    directions = np.vstack((hull.equations[:, :3], shell / np.linalg.norm(shell, axis=1)[:, None]))
    outer = points[hull.vertices]
    support = (directions @ outer.T).max(axis=1) + padding
    return np.column_stack((directions, -support)), outer.mean(axis=0)


def reserve_side_clearance(points, center_y, planes, clearance_m):
    """Move a left pass out only where either side needs more room."""
    xz = points[:, [0, 2]]
    # Project along both signs of Y. Use the larger extent before mirroring.
    boundary = []
    for sign in (1., -1.):
        side = planes[planes[:, 1] * sign > 1e-8]
        depth = (-xz @ side[:, [0, 2]].T - side[:, 3]) / side[:, 1]
        boundary.append((sign * (depth - center_y)).min(axis=1))
    result = points.copy()
    result[:, 1] = np.maximum(points[:, 1], center_y + np.maximum(*boundary) + clearance_m)
    return result
