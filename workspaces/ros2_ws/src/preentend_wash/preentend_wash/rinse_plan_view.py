"""Read a saved paired rinse plan and interpolate its Cartesian poses."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

@dataclass(frozen=True)
class Stroke:
    surface: str
    spray: bool
    times: np.ndarray
    positions: np.ndarray
    quaternions: np.ndarray


def read_stroke(data):
    times = np.asarray(data["time_s"], dtype=float)
    positions = np.asarray(data["position_m"], dtype=float)
    quats = np.asarray(data["quaternion_xyzw"], dtype=float)
    if times.ndim != 1 or len(times) < 2 or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Invalid segment time: expected increasing finite timestamps")
    if positions.shape != (len(times), 3) or quats.shape != (len(times), 4):
        raise ValueError("Invalid segment pose dimensions")
    if not np.isfinite(np.c_[positions, quats]).all():
        raise ValueError("Invalid segment pose coordinates")
    return Stroke(data["surface"], data["spray"], times, positions, quats)


class ArmPlayback:
    def __init__(self, records):
        self.strokes = [read_stroke(record) for record in records]
        self.ends = np.empty(len(self.strokes))
        previous = 0.
        for index, stroke in enumerate(self.strokes):
            if not np.isclose(previous, stroke.times[0], rtol=0., atol=1e-8):
                raise ValueError("Invalid segment time: expected contiguous times from zero")
            self.ends[index] = previous = stroke.times[-1]
        self.orientation = [Slerp(stroke.times, Rotation.from_quat(stroke.quaternions))
                            for stroke in self.strokes]

    @property
    def duration(self):
        return float(self.ends[-1]) if len(self.ends) else 0.

    def sample(self, stamp):
        index = int(np.clip(np.searchsorted(self.ends, stamp, side="right"), 0, len(self.ends) - 1))
        segment = self.strokes[index]
        t = np.clip(stamp, segment.times[0], segment.times[-1])
        position = np.array([np.interp(t, segment.times, axis) for axis in segment.positions.T])
        return position, self.orientation[index](t).as_quat(), segment


def read_plan(path: Path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if (data["schema_version"], data["frame"], data["kind"]) != (1, "world", "paired_cartesian_rinse"):
        raise ValueError("Expected a paired Cartesian rinse plan schema 1 in world coordinates")
    if data["pose_of"] != "end_effector_link":
        raise ValueError("Expected end_effector_link poses")
    arms = tuple(ArmPlayback(data["arms"][name]) for name in ("left", "right"))
    return arms, data
