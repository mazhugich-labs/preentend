"""Replaceable drawings in a pattern box's local XY plane, in metres."""
from abc import ABC, abstractmethod
import numpy as np


def positive(value, name):
    if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
        raise ValueError(name+' must be finite and positive')
    return float(value)


def resample(stroke, spacing, limit):
    stroke = np.asarray(stroke, dtype=float)
    if stroke.ndim != 2 or stroke.shape[1] != 2 or len(stroke) < 2 or not np.isfinite(stroke).all():
        raise ValueError('Each drawing stroke needs at least two finite XY points')
    length = np.linalg.norm(np.diff(stroke, axis=0), axis=1)
    with np.errstate(over='ignore'):
        steps = np.ceil(length/spacing)
    if not np.isfinite(steps).all() or np.any(steps > limit):
        raise ValueError('Drawing exceeds max_waypoints; increase point_spacing')
    counts = np.maximum(1, steps).astype(np.int64)
    if sum(map(int, counts))+1 > limit:
        raise ValueError('Drawing exceeds max_waypoints; increase point_spacing')
    samples = [np.linspace(a, b, int(count)+1)[:-1]
               for a, b, count in zip(stroke[:-1], stroke[1:], counts) if np.linalg.norm(b-a) > 1e-12]
    if not samples:
        raise ValueError('Drawing stroke has zero length')
    return np.vstack((*samples, stroke[-1:]))


class Drawing(ABC):
    api_version = 1

    @abstractmethod
    def draw(self, width, height, limit):
        """Return independent strokes as arrays of XY points, within +/- half-size."""


class Raster(Drawing):
    def __init__(self, line_spacing=0.1, point_spacing=0.025, margin=0.04,
                 axis='x', serpentine=True, connect_rows=False):
        self.line_spacing = positive(line_spacing, 'line_spacing')
        self.point_spacing = positive(point_spacing, 'point_spacing')
        if not np.isfinite(margin) or margin < 0 or axis not in ('x', 'y'):
            raise ValueError('Expected nonnegative margin and axis x or y')
        if type(serpentine) is not bool or type(connect_rows) is not bool:
            raise ValueError('serpentine and connect_rows must be booleans')
        if connect_rows and not serpentine:
            raise ValueError('connect_rows requires serpentine')
        self.margin, self.axis = margin, axis
        self.serpentine, self.connect_rows = serpentine, connect_rows

    def draw(self, width, height, limit):
        along, across = (width, height) if self.axis == 'x' else (height, width)
        along, across = along/2-self.margin, across/2-self.margin
        if min(along, across) <= 0:
            raise ValueError('Drawing margin consumes the pattern box face')
        rows_float, samples_float = np.ceil(2*across/self.line_spacing), np.ceil(2*along/self.point_spacing)
        if not np.isfinite([rows_float, samples_float]).all() or max(rows_float, samples_float) > limit:
            raise ValueError('Raster exceeds max_waypoints')
        rows = int(rows_float)+1
        if rows > limit or rows*(int(samples_float)+1) > limit:
            raise ValueError('Raster exceeds max_waypoints')
        strokes = []
        for index, coordinate in enumerate(np.linspace(-across, across, rows)):
            stroke = np.array([[-along, coordinate], [along, coordinate]])
            if self.serpentine and index % 2:
                stroke = stroke[::-1]
            if self.axis == 'y':
                stroke = stroke[:, ::-1]
            strokes.append(stroke)
        if self.connect_rows:
            return [resample(np.vstack(strokes), self.point_spacing, limit)]
        return [resample(stroke, self.point_spacing, limit) for stroke in strokes]


class Polylines(Drawing):
    def __init__(self, strokes, coordinates='normalized', point_spacing=0.025):
        if coordinates not in ('normalized', 'metres') or not isinstance(strokes, list) or not strokes:
            raise ValueError('Polylines needs strokes and coordinates normalized or metres')
        self.strokes, self.coordinates = strokes, coordinates
        self.point_spacing = positive(point_spacing, 'point_spacing')

    def draw(self, width, height, limit):
        result, remaining = [], limit
        for stroke in self.strokes:
            points = np.asarray(stroke, dtype=float)
            if self.coordinates == 'normalized':
                points = points*np.array([width/2, height/2])
            sampled = resample(points, self.point_spacing, remaining)
            result.append(sampled)
            remaining -= len(sampled)
        return result
