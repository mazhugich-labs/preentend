"""Vehicle axes, local surface normals and directional evidence from measured geometry."""

from dataclasses import dataclass
from enum import IntEnum

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .settings import GeometrySettings


class Zone(IntEnum):
    UNCERTAIN = 0
    UPPER = 1
    LEFT = 2
    RIGHT = 3
    POSITIVE_END = 4
    NEGATIVE_END = 5
    LOWER = 6


# Same order as the zone codes in surface.ply.
COLORS = np.array([
    [153, 153, 153], [55, 126, 184], [228, 148, 39], [69, 167, 102],
    [212, 81, 81], [153, 102, 179], [53, 170, 183],
], dtype=np.uint8)

# Axis and outward sign in vehicle coordinates.
VIEWS = {
    "upper": (2, 1), "left": (1, 1), "right": (1, -1),
    "positive_end": (0, 1), "negative_end": (0, -1),
}


@dataclass(frozen=True)
class Surface:
    points: np.ndarray
    normals: np.ndarray
    zones: np.ndarray
    neighbors: np.ndarray
    roughness: np.ndarray
    origin: np.ndarray
    longitudinal_xy: np.ndarray
    dimensions: np.ndarray
    gaps: dict
    occupied_voxels: int


def voxel_centroids(points, step):
    keys = np.floor((points - points.min(axis=0)) / step).astype(np.int64)
    _, indices = np.unique(keys, axis=0, return_inverse=True)
    counts = np.bincount(indices)
    sums = [np.bincount(indices, weights=axis) for axis in points.T]
    return np.column_stack(sums) / counts[:, None]


def vehicle_frame(points):
    planar = points[:, :2]
    center = np.median(planar, axis=0)
    distances = np.linalg.norm(planar - center, axis=1)
    core = planar[distances <= np.quantile(distances, 0.99)]
    _, axes = np.linalg.eigh(np.cov(core, rowvar=False))
    forward = axes[:, -1]
    if forward[np.argmax(np.abs(forward))] < 0:
        forward = -forward
    basis = np.eye(3)
    basis[:2, 0] = forward
    basis[:2, 1] = [-forward[1], forward[0]]
    lo, hi = np.quantile(points @ basis, [0.01, 0.99], axis=0)
    return basis, ((lo + hi) / 2) @ basis.T, lo, hi


def neighborhood_normals(points, radius):
    tree = cKDTree(points)
    normals = np.empty_like(points)
    roughness = np.empty(len(points))
    support = np.empty(len(points), dtype=np.uint8)
    for start in range(0, len(points), 4096):
        segment = slice(start, start + 4096)
        query = points[segment]
        _, indices = tree.query(query, k=32, distance_upper_bound=radius)
        found = indices < len(points)
        neighbors = points[np.where(found, indices, 0)] - query[:, None, :]
        count = found.sum(axis=1)
        mean = (neighbors * found[:, :, None]).sum(axis=1) / count[:, None]
        centered = (neighbors - mean[:, None, :]) * found[:, :, None]
        scatter = np.swapaxes(centered, 1, 2) @ centered
        values, directions = np.linalg.eigh(scatter)
        normals[segment] = directions[:, :, 0]
        # Collinear or coincident samples do not define a tangent plane.
        roughness[segment] = np.divide(
            np.maximum(values[:, 0], 0), values.sum(axis=1),
            out=np.ones(len(query)), where=values[:, 1] > 1e-12,
        )
        support[segment] = count
    return normals, roughness, support


def classify(normals, local, usable, height_cutoff):
    dominant = np.argmax(np.abs(normals), axis=1)
    positive = np.take_along_axis(normals, dominant[:, None], axis=1)[:, 0] > 0
    mapping = np.array([
        [Zone.NEGATIVE_END, Zone.POSITIVE_END],
        [Zone.RIGHT, Zone.LEFT],
        [Zone.UNCERTAIN, Zone.UPPER],
    ], dtype=np.uint8)
    zones = mapping[dominant, positive.astype(int)]
    zones[(local[:, 2] < height_cutoff) & (zones != Zone.UNCERTAIN)] = Zone.LOWER
    zones[~usable] = Zone.UNCERTAIN
    return zones


def projection_gap(points, cell):
    """Largest enclosed empty region within the observed 2D projection."""
    if not len(points):
        return 0.0
    indices = np.floor((points - points.min(axis=0)) / cell + 1e-9).astype(int)
    shape = tuple(indices.max(axis=0) + 5)
    if np.prod(shape, dtype=float) > 4_000_000:
        raise ValueError("Projection grid is too large for gap_cell_m")
    occupied = np.zeros(shape, dtype=bool)
    occupied[tuple((indices + 2).T)] = True
    closed = ndimage.binary_closing(occupied, structure=np.ones((3, 3)))
    holes = ndimage.binary_fill_holes(closed) & ~closed
    labels, _ = ndimage.label(holes)
    return float(np.bincount(labels[holes], minlength=1).max() * cell ** 2)


def envelope_indices(local, axis, sign, cell, quantile):
    """Choose a robust exterior depth from each occupied projection cell."""
    candidates = np.flatnonzero((axis == 2) | (local[:, axis] * sign >= 0))
    if not len(candidates):
        return candidates
    projected = local[candidates][:, np.arange(3) != axis]
    keys = np.floor(projected / cell).astype(np.int64)
    order = np.lexsort((local[candidates, axis] * sign, keys[:, 1], keys[:, 0]))
    start = np.r_[0, np.flatnonzero(np.any(np.diff(keys[order], axis=0), axis=1)) + 1]
    size = np.diff(np.r_[start, len(order)])
    rank = np.rint((size - 1) * quantile).astype(int)
    return candidates[order[start + rank]]


def analyze_view(local, axis, sign, config):
    indices = envelope_indices(local, axis, sign, config.envelope_cell_m, config.envelope_quantile)
    points = local[indices]
    normals, roughness, support = neighborhood_normals(points, config.normal_radius_m)
    normals[normals[:, axis] * sign < 0] *= -1
    facing = np.abs(normals[:, axis])
    valid = (support >= config.min_neighbors) & (roughness <= config.max_roughness) & (facing >= 0.35)
    projected = points[:, np.arange(3) != axis]
    gap = projection_gap(projected, config.gap_cell_m)
    diagnostics = {
        "sample_voxels": len(indices),
        "supported_normals": int(np.count_nonzero(valid)),
        "largest_enclosed_gap_m2": gap if len(indices) else None,
        "gap_flag": gap >= config.report_gap_area_m2,
    }
    score = np.where(valid, 1 + facing - roughness, -roughness)
    return indices, normals, roughness, support, score, diagnostics


def merge_views(local, config):
    directions = np.zeros_like(local)
    roughness = np.empty(len(local))
    support = np.zeros(len(local), dtype=np.uint8)
    best = np.full(len(local), -np.inf)
    gaps = {}
    for name, (axis, sign) in VIEWS.items():
        indices, normals, values, counts, score, gaps[name] = analyze_view(local, axis, sign, config)
        replace = score > best[indices]
        selected = indices[replace]
        directions[selected] = normals[replace]
        roughness[selected] = values[replace]
        support[selected] = counts[replace]
        best[selected] = score[replace]
    return directions, roughness, support, best, gaps


def analyze_surface(points, config: GeometrySettings):
    if not len(points):
        raise ValueError("No finite scan samples within the workspace")
    points = voxel_centroids(points, config.voxel_m)
    if len(points) < config.min_neighbors:
        raise ValueError("Too few occupied voxels to estimate a surface")
    _, indices = cKDTree(points).query(points, k=[config.min_neighbors],
                                      distance_upper_bound=config.normal_radius_m)
    supported = indices[:, 0] < len(points)
    if supported.sum() < config.min_neighbors:
        raise ValueError("Too few locally supported surface samples")
    occupied = len(points)
    points = points[supported]
    basis, origin, lo, hi = vehicle_frame(points)
    if np.any(hi - lo <= config.voxel_m):
        raise ValueError("Scan does not span a three-dimensional vehicle envelope")
    local = (points - origin) @ basis
    normals, roughness, support, score, gaps = merge_views(local, config)
    selected = np.isfinite(score)
    valid = score[selected] > 1
    height_cutoff = (config.lower_height_fraction - 0.5) * (hi[2] - lo[2])
    zones = classify(normals[selected], local[selected], valid, height_cutoff)
    world_normals = normals[selected] @ basis.T
    world_normals[zones == Zone.UNCERTAIN] = 0
    return Surface(points[selected], world_normals, zones, support[selected], roughness[selected],
                   origin, basis[:2, 0], hi - lo, gaps, occupied)
