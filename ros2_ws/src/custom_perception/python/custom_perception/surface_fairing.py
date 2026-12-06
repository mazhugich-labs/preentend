# Adapted from preentend_trajectory_planner (BSD-3-Clause).
"""Smooth the wrapped membrane in local surface coordinates measured in metres."""

import numpy as np
from scipy.spatial import cKDTree


def normalize(vectors):
    return vectors / np.maximum(np.linalg.norm(vectors, axis=1, keepdims=True), 1e-12)


def surface_frames(vertices, faces):
    a, b, c = vertices[faces].transpose(1, 0, 2)
    areas = np.cross(b - a, c - a)
    normals = normalize(np.column_stack([
        np.bincount(faces.ravel(), weights=np.repeat(component, 3), minlength=len(vertices))
        for component in areas.T
    ]))
    axis = np.eye(3)[np.argmin(abs(normals), axis=1)]
    first = normalize(np.cross(normals, axis))
    return np.stack((first, np.cross(normals, first), normals), axis=-1)


def estimate_offsets(vertices, frames, tree, section, bandwidth):
    origins = vertices[section]
    distances, indices = tree.query(origins, k=min(144, len(vertices)),
                                    distance_upper_bound=2.65 * bandwidth)
    indices = np.where(indices < len(vertices), indices, 0)
    relative = vertices[indices] - origins[:, None]
    x, y, height = np.einsum("nki,nij->jnk", relative, frames[section])
    x, y = x / bandwidth, y / bandwidth
    basis = np.stack((np.ones_like(x), x, y, x * x, x * y, y * y), axis=-1)

    normals = frames[:, :, 2]
    alignment = np.einsum("nki,ni->nk", normals[indices], normals[section])
    # Nearby vertices on differently oriented panels have less influence.
    weight = np.exp(-.5 * (distances / bandwidth) ** 2)
    weight *= np.clip((alignment - .23) / .77, 0., 1.) ** 3
    weighted_basis = basis * weight[..., None]
    gram = np.swapaxes(basis, 1, 2) @ weighted_basis
    rhs = np.einsum("nki,nk->ni", weighted_basis, height)
    mass = np.maximum(gram[:, 0, 0], 1e-6)
    gram += mass[:, None, None] * np.diag([1e-7, 8e-4, 8e-4, .002, .002, .002])
    return np.linalg.solve(gram, rhs[..., None])[:, 0, 0]


def normal_offsets(vertices, faces, bandwidth):
    frames = surface_frames(vertices, faces)
    tree = cKDTree(vertices)
    offsets = np.empty(len(vertices))
    for start in range(0, len(vertices), 512):
        section = slice(start, start + 512)
        offsets[section] = estimate_offsets(vertices, frames, tree, section, bandwidth)
    return offsets, frames[:, :, 2]


def fair_surface(vertices, faces, center, floor, bandwidth, anchors):
    rays = normalize(vertices - center)
    downward = -rays[:, 2]
    room = np.maximum(vertices[:, 2] - floor, 0.)
    floor_limit = np.divide(room, downward, out=np.full(len(vertices), np.inf), where=downward > 0.)
    max_shift = .225 * bandwidth
    result = vertices
    for _ in range(2):
        shift, normals = normal_offsets(result, faces, bandwidth)
        slope = np.einsum("ni,ni->n", normals, rays)
        delta = np.einsum("ni,ni->n", result - vertices, rays) + shift / np.maximum(slope, .42)
        limit = np.where(delta < 0, max_shift * (1. - anchors), max_shift)
        displacement = np.minimum(limit * np.tanh(delta / limit), floor_limit)
        # Keep each vertex on its original ray so the shell stays closed around the center.
        result = vertices + displacement[:, None] * rays
    return result
