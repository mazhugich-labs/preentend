"""Surface reconstruction plugins with independently configurable completion extent."""
import numpy as np

from .api import Stage, positive, require_normals


def clean_mesh(mesh):
    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    mesh.remove_duplicated_vertices()
    mesh.remove_unreferenced_vertices()
    mesh.compute_vertex_normals()
    return mesh


class BallPivoting(Stage):
    requires = frozenset({'cloud', 'normals'})

    def __init__(self, radii=(0.03, 0.05, 0.08)):
        if not isinstance(radii, (list, tuple)) or not radii:
            raise ValueError('radii must be a nonempty sequence')
        self.radii = sorted(set(float(positive(r, 'radius')) for r in radii))

    def run(self, state, context):
        import open3d as o3d
        require_normals(state)
        mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(
            state.cloud, o3d.utility.DoubleVector(self.radii))
        state.replace_mesh(clean_mesh(mesh))
        return {'radii': self.radii}


class Poisson(Stage):
    requires = frozenset({'cloud', 'normals'})

    def __init__(self, depth=9, scale=1.1, threads=4, density_quantile=0.01, max_source_distance=0.15):
        self.depth = positive(depth, 'depth', maximum=11, integer=True)
        if self.depth < 4:
            raise ValueError('depth must be >= 4')
        self.scale = positive(scale, 'scale')
        if scale <= 1:
            raise ValueError('scale must be > 1')
        self.threads = positive(threads, 'threads', maximum=32, integer=True)
        if not 0 <= density_quantile < 1:
            raise ValueError('density_quantile must be in [0, 1)')
        self.density_quantile = density_quantile
        self.max_source_distance = positive(max_source_distance, 'max_source_distance')

    def run(self, state, context):
        import open3d as o3d
        require_normals(state)
        mesh, density = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
            state.cloud, depth=self.depth, scale=self.scale, n_threads=self.threads)
        if len(mesh.triangles) > context.max_triangles:
            raise ValueError('Poisson output exceeds max_mesh_triangles; reduce depth')
        density = np.asarray(density)
        vertices = o3d.geometry.PointCloud(mesh.vertices)
        distance = np.asarray(vertices.compute_point_cloud_distance(state.measured))
        remove = (density < np.quantile(density, self.density_quantile)) | (distance > self.max_source_distance)
        mesh.remove_vertices_by_mask(remove)
        state.replace_mesh(clean_mesh(mesh))
        return {'density_quantile': self.density_quantile, 'trimmed_vertices': int(remove.sum()),
                'max_source_distance': self.max_source_distance}
