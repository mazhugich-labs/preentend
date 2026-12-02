"""Place a geometric wash stencil in scan coordinates and mirror it to the other side."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d

from .mesh_io import read_mesh


STANDOFF_M = .35
# Front to rear in normalized length and height coordinates.
WRAP_PROFILE = np.array([
    [1., .20], [1., .39], [.94, .53], [.78, .65], [.53, .77],
    [.27, .90], [.05, .98], [-.22, 1.], [-.48, .97],
    [-.73, .89], [-.93, .77], [-1., .61], [-1., .20],
])
WRAP_LANES = (.17, .47, .77)
SIDE_LEVELS = (.80, .60, .40, .20)
SIDE_ENDS = (.92, -.92)
SIDE_SAMPLES = 101


def ordered_passes(passes):
    return [points[::(-1 if index % 2 else 1)] for index, points in enumerate(passes)]


def join_passes(groups):
    return {name: np.concatenate(passes) if passes else np.empty((0, 3))
            for name, passes in groups.items()}


def wrap_line(center_x, base_z, half_length, height, standoff_m):
    # Interpolate a single profile across both ends and the roof.
    stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(WRAP_PROFILE, axis=0), axis=1))]
    spline = PchipInterpolator(stations, WRAP_PROFILE, axis=0)
    samples = np.linspace(0., stations[-1], 120)
    scale = np.array([half_length, height])
    profile = spline(samples) * scale + [center_x, base_z]
    tangent = spline(samples, 1) * scale
    outward = tangent[:, [1, 0]] * [1., -1.]
    return profile + standoff_m * outward / np.linalg.norm(outward, axis=1, keepdims=True)


def template_passes(lower, upper, standoff_m, *, wrap_lanes=WRAP_LANES, side_levels=SIDE_LEVELS):
    lower, upper = np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)
    center = (lower + upper) / 2.
    half_length, half_width, half_height = (upper - lower) / 2.
    height = 2. * half_height
    profile = wrap_line(center[0], lower[2], half_length, height, standoff_m)
    wrap = [
        np.column_stack((profile[:, 0], np.full(len(profile), center[1] + lane * half_width),
                         profile[:, 1]))
        for lane in wrap_lanes
    ]
    ends = center[0] + np.asarray(SIDE_ENDS) * half_length
    side = [
        np.column_stack((ends, np.full(2, upper[1] + standoff_m),
                         np.full(2, lower[2] + height * level)))
        for level in side_levels
    ]
    return {"front_top_rear": ordered_passes(wrap), "side": ordered_passes(side)}


def build_template(lower, upper, standoff_m=STANDOFF_M):
    """Return two ordered XYZ polylines for the positive-Y side of the car."""
    return join_passes(template_passes(lower, upper, standoff_m))


def side_silhouette(vertices, x):
    """Return the lower and upper outlines of the mesh in its side view."""
    stations = np.linspace(vertices[:, 0].min(), vertices[:, 0].max(), SIDE_SAMPLES)
    bucket = np.rint(np.interp(vertices[:, 0], stations, np.arange(SIDE_SAMPLES))).astype(int)
    base = np.full(SIDE_SAMPLES, np.inf)
    roof = np.full(SIDE_SAMPLES, -np.inf)
    np.minimum.at(base, bucket, vertices[:, 2])
    np.maximum.at(roof, bucket, vertices[:, 2])
    measured = np.isfinite(base)
    outlines = np.stack((base, roof))
    filled = [np.interp(stations, stations[measured], edge[measured]) for edge in outlines]
    smoothed = gaussian_filter1d(filled, 1.3, axis=1, mode="nearest")
    return np.array([np.interp(x, stations, edge) for edge in smoothed])


def cross_2d(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def visible_side_depths(vertices, faces, samples):
    """Find the first mesh hit along each ray from the positive-Y side."""
    triangles = vertices[faces]
    projected = triangles[:, :, [0, 2]]
    origin, b, c = projected.transpose(1, 0, 2)
    ab, ac = b - origin, c - origin
    area = cross_2d(ab, ac)
    usable = abs(area) > 1e-12
    min_x, min_z = projected.min(axis=1).T
    max_x, max_z = projected.max(axis=1).T
    y, y_b, y_c = triangles[:, :, 1].T
    depths = np.full(len(samples), -np.inf)
    tolerance = 1e-8

    for index, (x, z) in enumerate(samples):
        nearby = (usable & (min_x <= x + tolerance) & (max_x >= x - tolerance)
                  & (min_z <= z + tolerance) & (max_z >= z - tolerance))
        delta = samples[index] - origin[nearby]
        u = cross_2d(delta, ac[nearby]) / area[nearby]
        v = cross_2d(ab[nearby], delta) / area[nearby]
        inside = (u >= -tolerance) & (v >= -tolerance) & (u + v <= 1. + tolerance)
        hit_y = y[nearby] + u * (y_b[nearby] - y[nearby]) + v * (y_c[nearby] - y[nearby])
        depths[index] = hit_y[inside].max(initial=-np.inf)
    return depths


def side_on_mesh(vertices, faces, ends, standoff_m, levels=SIDE_LEVELS, *, horizontal=False):
    x = np.linspace(*ends, SIDE_SAMPLES)
    if horizontal:
        base, roof = vertices[:, 2].min(), vertices[:, 2].max()
    else:
        base, roof = side_silhouette(vertices, x)
    heights = base + np.asarray(levels)[:, None] * (roof - base)
    xs, zs = np.broadcast_arrays(x, heights)
    samples = np.stack((xs, zs), axis=-1)
    # A horizontal stencil point survives clipping only if its side ray hits the mesh.
    depths = visible_side_depths(vertices, faces, samples.reshape(-1, 2)).reshape(xs.shape)
    passes = []
    for z, y in zip(zs, depths, strict=True):
        visible = np.flatnonzero(np.isfinite(y))
        runs = np.split(visible, np.flatnonzero(np.diff(visible) > 1) + 1)
        run = max(runs, key=len)
        if len(run) >= 2:
            passes.append(np.column_stack((x[run], y[run] + standoff_m, z[run])))
    return ordered_passes(passes)


def mesh_passes(vertices, faces, standoff_m=STANDOFF_M, *, wrap_lanes=WRAP_LANES,
                side_levels=SIDE_LEVELS, horizontal_side=False):
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    paths = template_passes(lower, upper, standoff_m, wrap_lanes=wrap_lanes, side_levels=side_levels)
    ends = (upper[0], lower[0]) if horizontal_side else paths["side"][0][:, 0]
    paths["side"] = side_on_mesh(vertices, faces, ends, standoff_m, side_levels,
                                 horizontal=horizontal_side)
    return paths


def place_template(vertices, faces, standoff_m=STANDOFF_M):
    return join_passes(mesh_passes(vertices, faces, standoff_m))


def mirror_template(paths, center_y):
    """Reflect the same ordered XYZ positions across the vehicle's midplane."""
    mirrored = {}
    for name, xyz in paths.items():
        x, y, z = xyz.T
        mirrored[name] = np.column_stack((x, 2. * center_y - y, z))
    return mirrored


def main():
    parser = argparse.ArgumentParser(description="Place a two-part wash stencil on a vehicle mesh")
    parser.add_argument("mesh", type=Path)
    mesh = parser.parse_args().mesh
    vertices, faces = read_mesh(mesh)
    paths = place_template(vertices, faces)
    y = vertices[:, 1]
    center_y = (float(y.min()) + float(y.max())) / 2.
    mirrored = mirror_template(paths, center_y)
    output = mesh.with_name("vehicle_template.json")
    document = {
        "frame": "world",
        "units": "m",
        "trajectories": {name: xyz.tolist() for name, xyz in paths.items()},
        "mirrored_trajectories": {name: xyz.tolist() for name, xyz in mirrored.items()},
    }
    output.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
