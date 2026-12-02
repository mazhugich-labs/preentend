"""Estimate exterior spray coverage on the scan mesh for a Cartesian plan."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

from .surface_rays import SurfaceRays


def exterior_samples(vertices, faces):
    triangles = vertices[faces]
    area = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    incidence = np.column_stack([
        np.bincount(faces.ravel(), weights=np.repeat(component, 3), minlength=len(vertices))
        for component in area.T
    ])
    norm = np.linalg.norm(incidence, axis=1)
    usable = (norm > 0.) & (vertices[:, 2] >= vertices[:, 2].min() + .12)
    # The exterior rinse excludes the underbody, which the scan does not reliably observe.
    usable &= incidence[:, 2] >= -.30 * norm
    points = vertices[usable]
    normals = incidence[usable] / norm[usable, None]
    _, selected = np.unique(np.floor(points / .045).astype(int), axis=0, return_index=True)
    return points[selected], normals[selected]


def spray_samples(strokes, speed):
    for stroke in strokes:
        time = np.asarray(stroke["time_s"])
        sample_count = max(2, int(np.ceil((time[-1] - time[0]) * speed / .025)) + 1)
        samples = np.linspace(time[0], time[-1], sample_count)
        positions = np.column_stack([np.interp(samples, time, axis)
                                     for axis in np.asarray(stroke["position_m"]).T])
        rotations = Slerp(time, Rotation.from_quat(stroke["quaternion_xyzw"]))(samples)
        yield from zip(positions, rotations, strict=True)


def nozzle_hits(points, normals, origin, orientation, profile, caster):
    vectors = points - origin
    distance = np.linalg.norm(vectors, axis=1)
    local = vectors @ orientation.as_matrix()
    visible = (distance >= profile.distance[0]) & (distance <= profile.distance[1])
    visible &= (abs(local[:, 1:]) <= local[:, :1] * profile.half_opening).all(axis=1)
    visible &= -np.einsum("ij,ij->i", normals, vectors) >= distance * np.cos(np.deg2rad(profile.incidence_deg))
    chosen = np.flatnonzero(visible)
    if not len(chosen):
        return chosen
    rays = vectors[chosen] / distance[chosen, None]
    hits = caster.depths(np.broadcast_to(origin, rays.shape), rays, profile.distance[1] + .01)
    return chosen[np.abs(hits - distance[chosen]) <= .01]


def evaluate_coverage(vertices, faces, arms, profile):
    points, normals = exterior_samples(vertices, faces)
    covered = np.zeros(len(points), dtype=bool)
    tree = cKDTree(points)
    caster = SurfaceRays(vertices[faces])
    for arm in arms.values():
        for position, orientation in spray_samples(arm, profile.speed):
            origins = position + orientation.apply(profile.outlets)
            for origin, nearby in zip(origins, tree.query_ball_point(origins, profile.distance[1]), strict=True):
                candidates = np.asarray(nearby, dtype=int)
                candidates = candidates[~covered[candidates]]
                hits = nozzle_hits(points[candidates], normals[candidates], origin, orientation, profile, caster)
                covered[candidates[hits]] = True
    return dict(
        coverage=dict(geometrically_covered=int(covered.sum()),
                      uncovered_with_normal=int((~covered).sum())),
        uncovered_m=points[~covered].tolist(),
        unknown_m=[],
    )
