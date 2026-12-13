"""Interchangeable neighborhood estimators and explicit normal orientation."""
import numpy as np

from .api import Stage, positive, require_cloud


class _Normals(Stage):
    def __init__(self, orientation='consistent_outward', orientation_neighbors=20, viewpoint=None):
        if orientation not in ('consistent', 'consistent_outward', 'outward', 'viewpoint'):
            raise ValueError('orientation must be consistent, consistent_outward, outward or viewpoint')
        self.orientation = orientation
        self.orientation_neighbors = positive(orientation_neighbors, 'orientation_neighbors', integer=True)
        self.viewpoint = None if viewpoint is None else np.asarray(viewpoint, dtype=float)
        if orientation == 'viewpoint' and (self.viewpoint is None or self.viewpoint.shape != (3,) or
                                           not np.isfinite(self.viewpoint).all()):
            raise ValueError('viewpoint orientation requires three finite viewpoint coordinates')

    def run(self, state, context):
        import open3d as o3d
        require_cloud(state)
        cloud = state.cloud
        cloud.estimate_normals(self.search(o3d), fast_normal_computation=False)
        normals = np.asarray(cloud.normals)
        valid = np.isfinite(normals).all(axis=1) & (np.linalg.norm(normals, axis=1) > 1e-10)
        if not valid.all():
            cloud = cloud.select_by_index(np.flatnonzero(valid))
            state.replace_cloud(cloud)
            # replace_cloud invalidates normals: estimate again on the retained points.
            cloud.estimate_normals(self.search(o3d), fast_normal_computation=False)
        if len(cloud.points) < 4:
            raise ValueError('Too few valid points to orient normals')
        cloud.normalize_normals()
        if self.orientation.startswith('consistent'):
            cloud.orient_normals_consistent_tangent_plane(min(self.orientation_neighbors, len(cloud.points)-1))
        if self.orientation == 'viewpoint':
            cloud.orient_normals_towards_camera_location(self.viewpoint)
        elif self.orientation in ('outward', 'consistent_outward'):
            vectors = np.asarray(cloud.points) - cloud.get_center()
            normals = np.asarray(cloud.normals).copy()
            signs = np.einsum('ij,ij->i', normals, vectors)
            if self.orientation == 'outward':
                normals[signs < 0] *= -1
            elif np.sum(signs) < 0:
                normals *= -1
            cloud.normals = o3d.utility.Vector3dVector(normals)
        state.mesh, state.patch_triangles = None, None
        return {'orientation': self.orientation, 'invalid_normals_removed': int((~valid).sum())}


class HybridNormals(_Normals):
    def __init__(self, radius=0.10, max_neighbors=50, **orientation):
        super().__init__(**orientation)
        self.radius = positive(radius, 'radius')
        self.max_neighbors = positive(max_neighbors, 'max_neighbors', integer=True)
        if self.max_neighbors < 3:
            raise ValueError('max_neighbors must be >= 3')

    def search(self, o3d):
        return o3d.geometry.KDTreeSearchParamHybrid(radius=self.radius, max_nn=self.max_neighbors)


class KNNNormals(_Normals):
    def __init__(self, neighbors=30, **orientation):
        super().__init__(**orientation)
        self.neighbors = positive(neighbors, 'neighbors', integer=True)
        if self.neighbors < 3:
            raise ValueError('neighbors must be >= 3')

    def search(self, o3d):
        return o3d.geometry.KDTreeSearchParamKNN(knn=self.neighbors)
