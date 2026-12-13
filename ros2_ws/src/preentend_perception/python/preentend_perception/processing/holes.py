"""Fill small, nearly planar boundary loops; leave large/open boundaries untouched."""
from collections import Counter, defaultdict
import numpy as np

from .api import Stage, positive, require_mesh


def _cross(a, b):
    return a[0]*b[1] - a[1]*b[0]


def _simple_loop(points):
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i+1) % n]
        if np.linalg.norm(b-a) < 1e-10:
            return False
        for j in range(i+1, n):
            if j == i+1 or (i == 0 and j == n-1):
                continue
            c, d = points[j], points[(j+1) % n]
            if np.any(np.maximum(a, b) < np.minimum(c, d)-1e-12) or np.any(np.maximum(c, d) < np.minimum(a, b)-1e-12):
                continue
            if (_cross(b-a, c-a)*_cross(b-a, d-a) <= 1e-24 and
                    _cross(d-c, a-c)*_cross(d-c, b-c) <= 1e-24):
                return False
    return True


def _triangulate(points):
    """Ear clipping of a simple projected loop, retaining the loop's winding."""
    if not _simple_loop(points):
        return []
    area = sum(_cross(a, b) for a, b in zip(points, np.roll(points, -1, axis=0)))
    if abs(area) < 1e-12:
        return []
    sign = 1 if area > 0 else -1
    remaining, triangles = list(range(len(points))), []
    while len(remaining) > 3:
        clipped = False
        for i, current in enumerate(remaining):
            previous, following = remaining[i-1], remaining[(i+1) % len(remaining)]
            a, b, c = points[[previous, current, following]]
            if sign*_cross(b-a, c-b) <= 1e-12:
                continue
            others = [p for p in remaining if p not in (previous, current, following)]
            inside = any(sign*_cross(b-a, points[p]-a) >= -1e-12 and
                         sign*_cross(c-b, points[p]-b) >= -1e-12 and
                         sign*_cross(a-c, points[p]-c) >= -1e-12 for p in others)
            if inside:
                continue
            triangles.append([previous, current, following])
            remaining.pop(i)
            clipped = True
            break
        if not clipped:
            return []  # Degenerate/self-overlapping projection: do not make a patch.
    triangles.append(remaining)
    return triangles


class PlanarHoleFill(Stage):
    requires = frozenset({'mesh'})

    def __init__(self, max_diameter=0.16, planarity_tolerance=0.015, max_boundary_vertices=128):
        self.max_diameter = positive(max_diameter, 'max_diameter')
        self.planarity_tolerance = positive(planarity_tolerance, 'planarity_tolerance')
        self.max_boundary_vertices = positive(max_boundary_vertices, 'max_boundary_vertices',
                                              maximum=1024, integer=True)
        if self.max_boundary_vertices < 3:
            raise ValueError('max_boundary_vertices must be >= 3')

    def run(self, state, context):
        import open3d as o3d
        require_mesh(state)
        mesh = state.mesh
        vertices, triangles = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
        edges = np.concatenate((triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]))
        counts = Counter(tuple(sorted(edge)) for edge in edges)
        boundary = [(int(a), int(b)) for a, b in edges if counts[tuple(sorted((a, b)))] == 1]
        adjacency, outgoing, incoming = defaultdict(set), defaultdict(list), defaultdict(list)
        for a, b in boundary:
            adjacency[a].add(b)
            adjacency[b].add(a)
            outgoing[a].append(b)
            incoming[b].append(a)
        unseen, patches = set(adjacency), []
        stats = dict(boundary_components=0, filled_holes=0, skipped_nonmanifold=0,
                     skipped_size=0, skipped_nonplanar=0, skipped_triangulation=0)
        while unseen:
            root = min(unseen)
            component, todo = set(), [root]
            while todo:
                vertex = todo.pop()
                if vertex in component:
                    continue
                component.add(vertex)
                todo.extend(adjacency[vertex] - component)
            unseen.difference_update(component)
            stats['boundary_components'] += 1
            if any(len(adjacency[v]) != 2 or len(outgoing[v]) != 1 or len(incoming[v]) != 1
                   for v in component):
                stats['skipped_nonmanifold'] += 1
                continue
            if len(component) > self.max_boundary_vertices:
                stats['skipped_size'] += 1
                continue
            loop, current = [], root
            while current not in loop:
                loop.append(current)
                current = outgoing[current][0]
            if current != root or len(loop) != len(component):
                stats['skipped_nonmanifold'] += 1
                continue
            # Patch boundary edges must oppose the existing mesh's boundary edges.
            loop.reverse()
            points = vertices[loop]
            diameter = np.linalg.norm(points[:, None] - points[None, :], axis=2).max()
            if diameter > self.max_diameter:
                stats['skipped_size'] += 1
                continue
            centred = points - points.mean(axis=0)
            _, _, axes = np.linalg.svd(centred, full_matrices=False)
            if np.abs(centred @ axes[2]).max() > self.planarity_tolerance:
                stats['skipped_nonplanar'] += 1
                continue
            local = _triangulate(centred @ axes[:2].T)
            if not local:
                stats['skipped_triangulation'] += 1
                continue
            patches.extend([[loop[i] for i in triangle] for triangle in local])
            stats['filled_holes'] += 1
        if len(triangles) + len(patches) > context.max_triangles:
            raise ValueError('Hole filling exceeds max_mesh_triangles')
        previous = (np.zeros(len(triangles), dtype=bool) if state.patch_triangles is None
                    else np.asarray(state.patch_triangles, dtype=bool))
        if patches:
            mesh.triangles = o3d.utility.Vector3iVector(np.vstack((triangles, patches)))
            mesh.compute_vertex_normals()
        state.patch_triangles = np.r_[previous, np.ones(len(patches), dtype=bool)]
        stats['added_triangles'] = len(patches)
        return stats
