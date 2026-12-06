# Adapted from preentend_trajectory_planner (BSD-3-Clause).
"""Fit a tensioned, radial membrane around the outside of a scan."""

import numpy as np
from scipy.sparse import csr_matrix, diags, eye
from scipy.sparse.linalg import cg, spsolve
from scipy.spatial import ConvexHull, cKDTree

from .surface_fairing import fair_surface


POLISH_LIMIT_M = .015


def unit_vectors(vectors):
    return vectors / np.linalg.norm(vectors, axis=1, keepdims=True)


def shared_edges(faces):
    edges = faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    return np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True)


def split_faces(faces, edge_ids, vertex_count):
    a, b, c = faces.T
    ab, bc, ca = (edge_ids.reshape(-1, 3) + vertex_count).T
    return np.vstack([np.column_stack(corners) for corners in
                      ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])


def spherical_shell(level):
    golden = (1. + np.sqrt(5.)) / 2.
    corners = np.array([[0., a, b * golden] for a in (-1, 1) for b in (-1, 1)])
    vertices = unit_vectors(np.vstack([np.roll(corners, i, axis=1) for i in range(3)]))
    faces = ConvexHull(vertices).simplices
    a, b, c = vertices[faces].transpose(1, 0, 2)
    inward = np.einsum("ij,ij->i", np.cross(b - a, c - a), a) < 0
    faces[inward] = faces[inward, ::-1]
    for _ in range(level):
        edges, ids = shared_edges(faces)
        faces = split_faces(faces, ids, len(vertices))
        midpoints = unit_vectors(vertices[edges].sum(axis=1))
        vertices = np.vstack((vertices, midpoints))
    return vertices, faces


def radial_contacts(points, center, axes, directions, contact_quantile=0.85):
    relative = (points - center) / axes
    radius = np.linalg.norm(relative, axis=1)
    # Samples very close to the center cannot define the exterior of the membrane.
    exterior = radius > .12
    owners = cKDTree(directions).query(relative[exterior] / radius[exterior, None], workers=2)[1]
    depths = radius[exterior]
    order = np.lexsort((depths, owners))
    counts = np.bincount(owners, minlength=len(directions))
    observed = counts > 0
    sizes = counts[observed]
    first = np.cumsum(counts)[observed] - sizes
    # Use an outer quantile to keep the membrane against the scan and suppress single spikes.
    ranks = first + np.rint(contact_quantile * (sizes - 1)).astype(int)
    contacts = np.zeros(len(directions))
    contacts[observed] = depths[order[ranks]]
    confidence = np.minimum(counts / 5., 1.)
    return contacts, confidence, radius.max()


def neighbors(edges, count):
    a, b = edges.T
    return csr_matrix((np.ones(2 * len(a)), (np.r_[a, b], np.r_[b, a])), shape=(count, count))


def stiffness(graph, scaled_directions, edges):
    degree = np.asarray(graph.sum(axis=1)).ravel()
    laplacian = (diags(degree) - graph) / 6.
    a, b = scaled_directions[edges].transpose(1, 0, 2)
    spacing = np.median(np.linalg.norm(a - b, axis=1))
    tension = np.clip((.045 / spacing) ** 2, .3, 4.)
    bending = np.clip((.078 / spacing) ** 4, 2., 30.)
    curvature = laplacian @ laplacian
    return tension * laplacian + bending * curvature, curvature


def contract(radius, target, confidence, ray_lengths, resistance):
    prior = .0003
    nominal = np.median(target[confidence > 0])
    for step in range(3):
        gap = (target - radius) * ray_lengths
        outside = gap > 0
        # Exterior contacts resist contraction. Deep interior returns contribute little.
        tolerance = np.where(outside, .095, .030)
        weight = confidence * np.where(outside, 2., 1.) / (1. + (gap / tolerance) ** 2)
        system = resistance + diags(weight + prior)
        rhs = weight * (target - .001 / ray_lengths) + prior * nominal
        if step:
            diagonal = diags(1. / system.diagonal())
            radius, status = cg(system, rhs, x0=radius, M=diagonal, atol=0., maxiter=220)
            if not status:
                continue
        # The initial inflated shell gives a more poorly conditioned contact system.
        radius = spsolve(system.tocsc(), rhs)
    return radius


def polish_radii(radius, ray_lengths, curvature, limit_m=POLISH_LIMIT_M):
    if limit_m == 0:
        return radius.copy()
    # Screen the curvature penalty against the fitted radii to retain broad body contours.
    system = eye(len(radius), format="csr") + 26. * curvature
    polished, status = cg(system, radius, x0=radius, atol=0.)
    if status:
        polished = spsolve(system.tocsc(), radius)
    offset_m = (polished - radius) * ray_lengths
    # Use a smooth limit so large local offsets do not introduce new ridges.
    return radius + limit_m * np.tanh(offset_m / limit_m) / ray_lengths


def keep_above_scan_base(vertices, center, floor):
    # Round the transition towards the estimated underside without extending below the scan.
    transition = .035
    height = vertices[:, 2] - floor
    roundoff = np.maximum(transition - np.abs(height), 0.) ** 2 / (4. * transition)
    lift = np.maximum(-height, 0.) + roundoff
    scale = 1. - lift / np.maximum(center[2] - vertices[:, 2], transition)
    return center + scale[:, None] * (vertices - center)


def subdivide_membrane(vertices, faces, edges, ids, graph):
    # Loop subdivision, with both neighboring faces contributing to each edge.
    opposite = np.zeros((len(edges), 3))
    np.add.at(opposite, ids, vertices[faces[:, [2, 0, 1]].ravel()])
    edge_vertices = .375 * vertices[edges].sum(axis=1) + .125 * opposite
    degree = np.asarray(graph.sum(axis=1)).ravel()
    beta = (5. / 8. - (3. / 8. + .25 * np.cos(2. * np.pi / degree)) ** 2) / degree
    vertex_updates = (1. - degree * beta)[:, None] * vertices + beta[:, None] * (graph @ vertices)
    return np.vstack((vertex_updates, edge_vertices)), split_faces(faces, ids, len(vertices))


def wrap_points(points, lower, upper, floor, voxel_m, *, contact_quantile=0.85,
                polish_limit_m=POLISH_LIMIT_M, fairing_bandwidth_m=None):
    center = (lower + upper) / 2.
    axes = (upper - lower) / 2.
    level = int(np.clip(np.ceil(np.log2(.55 * axes.max() / voxel_m)), 2, 5))
    directions, faces = spherical_shell(level)
    target, confidence, outer_radius = radial_contacts(points, center, axes, directions, contact_quantile)
    edges, ids = shared_edges(faces)
    graph = neighbors(edges, len(directions))
    scaled = directions * axes
    ray_lengths = np.linalg.norm(scaled, axis=1)
    resistance, curvature = stiffness(graph, scaled, edges)
    target += .007 / ray_lengths
    initial = np.full(len(directions), outer_radius + .02)
    radius = contract(initial, target, confidence, ray_lengths, resistance)
    radius = polish_radii(radius, ray_lengths, curvature, polish_limit_m)
    vertices = keep_above_scan_base(center + scaled * radius[:, None], center, floor)
    contact_gap = np.linalg.norm(vertices - center, axis=1) - target * ray_lengths
    anchors = .75 * confidence * np.exp(-.5 * (contact_gap / .045) ** 2)
    bandwidth = min(.12, .35 * axes.min()) if fairing_bandwidth_m is None else fairing_bandwidth_m
    vertices = fair_surface(vertices, faces, center, floor, bandwidth, anchors)
    return subdivide_membrane(vertices, faces, edges, ids, graph)
