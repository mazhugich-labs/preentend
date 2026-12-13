"""Deterministic area-weighted mesh sampling and optional mesh smoothing."""
import numpy as np
from .api import Stage, positive, require_mesh


class UniformSample(Stage):
    requires = frozenset({'mesh'})

    def __init__(self, spacing=0.02, seed=0):
        self.spacing = positive(spacing, 'spacing')
        if type(seed) is not int or seed < 0:
            raise ValueError('seed must be a nonnegative integer')
        self.seed = seed

    def run(self, state, context):
        import open3d as o3d
        require_mesh(state)
        mesh = state.mesh
        vertices, triangles = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
        faces = vertices[triangles]
        area = np.linalg.norm(np.cross(faces[:, 1]-faces[:, 0], faces[:, 2]-faces[:, 0]), axis=1)/2
        total = area.sum()
        if not np.isfinite(total) or total <= 0:
            raise ValueError('Mesh has no positive surface area')
        count = max(3, int(np.ceil(total / self.spacing**2)))
        if count > context.max_points:
            raise ValueError('Sampling exceeds max_output_points; increase spacing')
        rng = np.random.default_rng(self.seed)
        ids = rng.choice(len(triangles), size=count, p=area/total)
        uv = rng.random((count, 2))
        root = np.sqrt(uv[:, 0])
        weights = np.c_[1-root, root*(1-uv[:, 1]), root*uv[:, 1]]
        selected = triangles[ids]
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(
            np.einsum('ij,ijk->ik', weights, vertices[selected])))
        if not mesh.has_vertex_normals():
            mesh.compute_vertex_normals()
        normals = np.einsum('ij,ijk->ik', weights, np.asarray(mesh.vertex_normals)[selected])
        lengths = np.linalg.norm(normals, axis=1)
        # Opposed/interpolated normals can cancel; use the sampled face normal there.
        bad = lengths < 1e-10
        normals[bad] = np.cross(faces[ids[bad], 1]-faces[ids[bad], 0],
                                faces[ids[bad], 2]-faces[ids[bad], 0])
        lengths = np.linalg.norm(normals, axis=1)
        cloud.normals = o3d.utility.Vector3dVector(normals / lengths[:, None])
        if mesh.has_vertex_colors():
            cloud.colors = o3d.utility.Vector3dVector(
                np.einsum('ij,ijk->ik', weights, np.asarray(mesh.vertex_colors)[selected]))
        # Sampling a mesh preserves that mesh; geometry-transforming plugins use replace_cloud().
        state.cloud = cloud
        state.metadata['sample_patch_mask'] = (np.zeros(count, dtype=bool) if state.patch_triangles is None
                                                else state.patch_triangles[ids])
        return {'surface_area': float(total), 'sampled_points': count,
                'spacing': self.spacing, 'seed': self.seed}


class TaubinSmooth(Stage):
    requires = frozenset({'mesh'})

    def __init__(self, iterations=5):
        self.iterations = positive(iterations, 'iterations', maximum=100, integer=True)

    def run(self, state, context):
        require_mesh(state)
        state.mesh = state.mesh.filter_smooth_taubin(number_of_iterations=self.iterations)
        state.mesh.compute_vertex_normals()
        return {'iterations': self.iterations}
