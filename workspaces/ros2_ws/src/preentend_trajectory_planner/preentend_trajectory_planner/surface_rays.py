"""First-hit ray casts against the reconstructed scan surface."""
import numpy as np
from scipy.spatial import cKDTree


class SurfaceRays:
    def __init__(self, triangles):
        centers = triangles.mean(axis=1)
        self.tree = cKDTree(centers)
        self.radius = np.linalg.norm(triangles - centers[:, None], axis=2).max(initial=0.)
        self.base = triangles[:, 0]
        self.edge1 = triangles[:, 1] - self.base
        self.edge2 = triangles[:, 2] - self.base
        self.lower, self.upper = triangles.min(axis=1), triangles.max(axis=1)

    def depths(self, origins, directions, far):
        """Return one distance in metres per unit ray, or infinity for a miss."""
        mid = origins + directions * far / 2
        center = mid.mean(axis=0)
        reach = far / 2 + np.linalg.norm(mid - center, axis=1).max() + self.radius
        near = np.asarray(self.tree.query_ball_point(center, reach), dtype=int)
        ends = origins + directions * far
        lower = np.minimum(origins, ends).min(axis=0) - 1e-8
        upper = np.maximum(origins, ends).max(axis=0) + 1e-8
        near = near[((self.upper[near] >= lower) & (self.lower[near] <= upper)).all(axis=1)]
        a, b = self.edge1[near], self.edge2[near]
        offset = origins[:, None] - self.base[near]
        cross = np.cross(directions[:, None], b)
        det = np.einsum("rti,ti->rt", cross, a)
        nonparallel = abs(det) > 1e-10
        divisor = np.where(nonparallel, det, 1.)
        u = np.einsum("rti,rti->rt", cross, offset) / divisor
        cross2 = np.cross(offset, a)
        v = np.einsum("ri,rti->rt", directions, cross2) / divisor
        depth = np.einsum("ti,rti->rt", b, cross2) / divisor
        hit = nonparallel & (u >= -1e-8) & (v >= -1e-8) & (u + v <= 1. + 1e-8)
        hit &= (depth > 0.) & (depth <= far)
        return np.min(np.where(hit, depth, np.inf), axis=1, initial=np.inf)

    def nozzle_depths(self, position, rotation, outlets, far):
        origins = position + rotation.apply(outlets)
        direction = rotation.apply([1., 0., 0.])
        return self.depths(origins, np.broadcast_to(direction, origins.shape), far)
