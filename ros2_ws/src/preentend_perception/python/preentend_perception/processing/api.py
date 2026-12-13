"""Public API for processing plugins, including plugins in other Python packages."""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Callable


@dataclass
class ProcessingState:
    # Open3D objects; imports are deferred so action discovery stays lightweight.
    cloud: Any
    measured: Any
    header: Any
    mesh: Any = None
    # True only for triangles inserted by a hole-filling plugin.
    patch_triangles: Any = None
    metadata: dict = field(default_factory=dict)

    def replace_cloud(self, cloud):
        """Geometry changes invalidate old normals, meshes, and patch provenance."""
        import open3d as o3d
        cloud.normals = o3d.utility.Vector3dVector()
        self.cloud, self.mesh, self.patch_triangles = cloud, None, None
        self.metadata.pop('sample_patch_mask', None)

    def replace_mesh(self, mesh, patch_triangles=None):
        self.mesh, self.patch_triangles = mesh, patch_triangles


@dataclass
class StageContext:
    max_points: int
    max_triangles: int
    progress: Callable[[str], None] = lambda _message: None


class Stage(ABC):
    api_version = 1
    requires = frozenset({'cloud'})

    @abstractmethod
    def run(self, state: ProcessingState, context: StageContext) -> dict:
        """Mutate request-local state and return JSON-serializable stage statistics."""


def positive(value, name, maximum=None, integer=False):
    import math
    if isinstance(value, bool) or (integer and type(value) is not int):
        raise ValueError(f'{name} must be {"an integer" if integer else "a number"}')
    if not math.isfinite(float(value)) or value <= 0 or (maximum is not None and value > maximum):
        raise ValueError(f'{name} must be positive' + (f' and <= {maximum}' if maximum else ''))
    return value


def require_cloud(state):
    if state.cloud is None or len(state.cloud.points) < 3:
        raise ValueError('Stage requires at least three cloud points')


def require_normals(state):
    require_cloud(state)
    if not state.cloud.has_normals():
        raise ValueError('Stage requires estimated, oriented point normals')


def require_mesh(state):
    if state.mesh is None or len(state.mesh.triangles) == 0:
        raise ValueError('Stage requires a triangle mesh')
