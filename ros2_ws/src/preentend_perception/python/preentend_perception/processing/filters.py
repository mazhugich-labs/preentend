"""Cloud preparation plugins. All distances are metres."""
from .api import Stage, positive, require_cloud


class VoxelDownsample(Stage):
    def __init__(self, voxel_size=0.02):
        self.voxel_size = positive(voxel_size, 'voxel_size')

    def run(self, state, context):
        require_cloud(state)
        state.replace_cloud(state.cloud.voxel_down_sample(self.voxel_size))
        return {'voxel_size': self.voxel_size}


class StatisticalOutliers(Stage):
    def __init__(self, neighbors=30, std_ratio=2.0):
        self.neighbors = positive(neighbors, 'neighbors', integer=True)
        self.std_ratio = positive(std_ratio, 'std_ratio')

    def run(self, state, context):
        require_cloud(state)
        if len(state.cloud.points) <= self.neighbors:
            raise ValueError('Outlier removal needs more points than neighbors')
        cloud, _ = state.cloud.remove_statistical_outlier(self.neighbors, self.std_ratio)
        removed = len(state.cloud.points) - len(cloud.points)
        state.replace_cloud(cloud)
        return {'removed_points': removed}


class RadiusOutliers(Stage):
    def __init__(self, radius=0.06, min_neighbors=5):
        self.radius = positive(radius, 'radius')
        self.min_neighbors = positive(min_neighbors, 'min_neighbors', integer=True)

    def run(self, state, context):
        require_cloud(state)
        cloud, _ = state.cloud.remove_radius_outlier(self.min_neighbors, self.radius)
        removed = len(state.cloud.points) - len(cloud.points)
        state.replace_cloud(cloud)
        return {'removed_points': removed}


class CropBox(Stage):
    def __init__(self, origin, size, frame=None):
        import numpy as np
        self.origin, self.size = np.asarray(origin, dtype=float), np.asarray(size, dtype=float)
        if (self.origin.shape != (3,) or self.size.shape != (3,) or
                not np.isfinite(self.origin).all() or not np.isfinite(self.size).all() or
                (self.size <= 0).any()):
            raise ValueError('CropBox needs a finite three-dimensional origin and positive size')
        self.frame = frame

    def run(self, state, context):
        import open3d as o3d
        require_cloud(state)
        if self.frame is not None and self.frame != state.header.frame_id:
            raise ValueError('CropBox frame differs from the cloud frame')
        cloud = state.cloud.crop(o3d.geometry.AxisAlignedBoundingBox(
            self.origin-self.size/2, self.origin+self.size/2))
        removed = len(state.cloud.points)-len(cloud.points)
        state.replace_cloud(cloud)
        return {'removed_points': removed}
