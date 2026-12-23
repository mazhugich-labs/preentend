"""Fit continuous passes around the scanned envelope in world coordinates."""
from dataclasses import replace
from functools import lru_cache

import numpy as np
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from preentend_trajectory_planner.rinse_plan import default_tool_mesh, tool_vertices
from .wash_cell import TCP_OFFSET


@lru_cache(maxsize=1)
def tool_hull():
    points = tool_vertices(default_tool_mesh()).astype(float)
    # Include the D435 box in flange coordinates, rounded outward.
    corners = np.indices((2, 2, 2)).reshape(3, -1).T
    camera = corners * [.026, .09, .025] + [.265, -.045, .44]
    return np.vstack((points[ConvexHull(points).vertices], camera))


def fit_wrap(stroke, planes):
    """Separate the entire tool from at least one supporting plane at each station."""
    attitude = Rotation.from_quat(stroke.quaternions)
    outward = -attitude.apply([1., 0., 0.])
    outward[:, 1] = 0.
    lengths = np.linalg.norm(outward, axis=1)
    if np.any(lengths < 1e-8):
        raise ValueError("No outward direction for wrap pass")
    outward /= lengths[:, None]
    normals = planes[:, :3]
    distance = stroke.positions @ normals.T + planes[:, 3]
    rate = outward @ normals.T
    # Shortlist nearby outward-facing planes before projecting the collision hull.
    count = min(36, len(planes))
    candidates = np.argpartition(np.where(rate > .3, distance, -np.inf), -count, axis=1)[:, -count:]
    local = normals[candidates] @ attitude.as_matrix()
    gap = np.take_along_axis(distance, candidates, axis=1) + (local @ tool_hull().T).min(axis=2)
    slope = np.take_along_axis(rate, candidates, axis=1)
    required = np.where(slope > .3, -gap / np.maximum(slope, .3), np.inf).min(axis=1)
    if not np.all(np.isfinite(required)):
        raise ValueError("No separating plane for wrap pass")
    required = np.maximum(0., required)
    smooth = gaussian_filter1d(maximum_filter1d(required, 9), 2.5)
    offset = np.maximum(required, smooth) + .004
    xyz = stroke.positions + offset[:, None] * outward
    # Subdivide bends so the wrist can follow without jumping between IK branches.
    u = np.arange(len(xyz))
    v = np.linspace(0, u[-1], 2 * len(u) - 1)
    return replace(stroke, positions=np.column_stack([np.interp(v, u, col) for col in xyz.T]),
                   times=np.interp(v, u, stroke.times), quaternions=Slerp(u, attitude)(v).as_quat())


def flank_profile(stroke, sign, yaw, pitch, *, wide=False, extra_clearance=False):
    """Aim inward from a higher position at the sill, steering near the rail end."""
    tcp = stroke.positions + Rotation.from_quat(stroke.quaternions).apply(TCP_OFFSET)
    u = np.clip((tcp[:, 0] - 1.5) / .85, 0., 1.)
    angle = yaw * u**2 * (3. - 2.*u)
    if wide:
        # Tilt farther down where the wrist approaches the rail laterally.
        pitch = pitch + 18.*np.clip((sign*tcp[:, 1] - 1.44)/.16, 0., 1.)
    rotation = (Rotation.from_euler("z", sign * (angle - 90.), degrees=True)
                * Rotation.from_euler("y", pitch, degrees=True)
                * Rotation.from_euler("x", 180., degrees=True))
    # Compensate for yaw at the nominal 40 cm spray distance.
    tcp[:, 0] -= (.55 if wide else .40) * np.tan(np.deg2rad(angle))
    if wide:
        away_from_elbow = np.clip((abs(tcp[:, 2] - .85) - .12)/.28, 0., 1.)
        narrow = np.clip((1.56 - sign*tcp[:, 1])/.14, 0., 1.)
        tcp[:, 1] += sign * (.005 + .09 * away_from_elbow * narrow)
    else:
        tcp[:, 1] += sign * .015
        if extra_clearance:
            tcp[:, 1] += sign * .035 * np.clip((abs(tcp[:, 0]) - 1.5)/.5, 0., 1.)
    tcp[:, 2] = np.maximum(tcp[:, 2], .28)
    return tcp - rotation.apply(TCP_OFFSET), rotation


def high_wrap(stroke, sign):
    """Move the innermost lane out as the wrist approaches overhead extension."""
    base = Rotation.from_quat(stroke.quaternions)
    tcp = stroke.positions + base.apply(TCP_OFFSET)
    weight = np.clip((tcp[:, 2] - 1.45) / .65, 0., 1.)
    tcp[:, 1] += sign * np.clip(.61 - sign * tcp[:, 1], 0., .13) * weight
    rotation = base * Rotation.from_euler("y", -10. - 8.*weight, degrees=True)
    return replace(stroke, positions=tcp - rotation.apply(TCP_OFFSET), quaternions=rotation.as_quat())
