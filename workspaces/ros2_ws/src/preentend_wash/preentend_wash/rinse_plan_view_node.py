"""Build RViz markers for the scan and the loaded rinse route."""
import numpy as np
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker, MarkerArray

from .rinse_visuals import frame_marker, xyz
from .wash_cell import TCP_OFFSET

FRAME = "world"
TOPIC = "/wash_rinse/plan_"
COLORS = ((.20, .72, 1.), (1., .58, .23))
ARMS = ("left", "right")


def tube(name, points, rgba, radius):
    marker = frame_marker(name, Marker.TRIANGLE_LIST, rgba, (1., 1., 1.), FRAME)
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    delta = np.diff(points, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    usable = lengths > 1e-8
    axis = delta[usable] / lengths[usable, None]
    reference = np.eye(3)[np.argmin(np.abs(axis), axis=1)]
    u = np.cross(axis, reference)
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    v = np.cross(axis, u)
    angles = np.arange(6) * (np.pi / 3)
    ring = radius * (u[:, None, :] * np.cos(angles)[None, :, None]
                     + v[:, None, :] * np.sin(angles)[None, :, None])
    start = points[:-1][usable, None, :] + ring
    end = points[1:][usable, None, :] + ring
    prev_start = np.roll(start, 1, axis=1)
    prev_end = np.roll(end, 1, axis=1)
    faces = np.stack((start, end, prev_start, prev_start, end, prev_end), axis=2)
    marker.points = [xyz(point) for point in faces.reshape(-1, 3)]
    return marker


def dots(name, points, rgba, size):
    result = frame_marker(name, Marker.POINTS, rgba, (size, size, 0.), FRAME)
    result.points = [xyz(point) for point in points]
    return result


def defects(data, failed_strokes=()):
    layers = [Marker(action=Marker.DELETEALL)]
    for name, size, color in (
        ("uncovered", .026, (.98, .26, .72, .97)),
        ("unknown", .019, (.98, .87, .29, .89)),
    ):
        if data[name + "_m"]:
            layers.append(dots(name, data[name + "_m"], color, size))
    for side, stroke in failed_strokes:
        points = stroke.positions + Rotation.from_quat(stroke.quaternions).apply(TCP_OFFSET)
        layers.append(tube(f"unreachable_{side}", points, (1., .12, .12, 1.), .022))
    return MarkerArray(markers=layers)


def traces(arms, work, tcp=False):
    lines = [Marker(action=Marker.DELETEALL)]
    for arm, color, label in zip(arms, COLORS, ARMS, strict=True):
        alpha, radius = (1., .015) if work else (.50, .007)
        for index, segment in enumerate(arm.strokes):
            if segment.spray != work:
                continue
            positions = segment.positions
            if tcp:
                positions = positions + Rotation.from_quat(segment.quaternions).apply(TCP_OFFSET)
            marker = tube(label, positions, (*color, alpha), radius)
            marker.id = index
            lines.append(marker)
    return MarkerArray(markers=lines)
