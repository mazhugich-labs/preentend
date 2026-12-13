"""Rigid frames: matrices contain local axes as columns; quaternions are XYZW."""
import numpy as np
from scipy.spatial.transform import Rotation


def unit(value):
    value = np.asarray(value, dtype=float)
    length = np.linalg.norm(value)
    if not np.isfinite(length) or length < 1e-10:
        raise ValueError('Cannot normalize a zero or non-finite vector')
    return value/length


def rx(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def pose(center, rotation):
    return {'position': np.asarray(center).tolist(),
            'orientation_xyzw': Rotation.from_matrix(rotation).as_quat().tolist()}


def fit_box(vertices, method='yaw_pca', minimum_size=1e-4):
    vertices = np.asarray(vertices, dtype=float)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or len(vertices) < 3 or not np.isfinite(vertices).all():
        raise ValueError('Mesh needs at least three finite vertices')
    axes = np.eye(3)
    centered = vertices-vertices.mean(axis=0)
    if method == 'yaw_pca':
        values, vectors = np.linalg.eigh(centered[:, :2].T@centered[:, :2])
        if values[-1]-values[0] > max(values[-1]*0.01, 1e-12):
            x = np.r_[vectors[:, -1], 0.]
            dominant = 0 if abs(x[0]) > 1e-8 else 1
            if x[dominant] < 0:
                x *= -1
            axes = np.column_stack((x, np.cross([0., 0., 1.], x), [0., 0., 1.]))
    elif method == 'pca':
        values, vectors = np.linalg.eigh(centered.T@centered)
        if min(np.diff(values)) > max(values[-1]*0.01, 1e-12):
            x, y = vectors[:, -1].copy(), vectors[:, -2].copy()
            for axis in (x, y):
                if axis[np.argmax(np.abs(axis))] < 0:
                    axis *= -1
            axes = np.column_stack((x, y, np.cross(x, y)))
    elif method != 'axis_aligned':
        raise ValueError('bbox.method must be axis_aligned, yaw_pca or pca')
    local = vertices@axes
    low, high = local.min(axis=0), local.max(axis=0)
    center, size = ((low+high)/2)@axes.T, np.maximum(high-low, minimum_size)
    return center, axes, size


# Right-handed drawing frames: U cross V points outward from the selected fitted-box face.
FACES = {
    '+z': ([1, 0, 0], [0, 1, 0], [0, 0, 1], (0, 1, 2)),
    '-z': ([1, 0, 0], [0, -1, 0], [0, 0, -1], (0, 1, 2)),
    '+x': ([0, 1, 0], [0, 0, 1], [1, 0, 0], (1, 2, 0)),
    '-x': ([0, -1, 0], [0, 0, 1], [-1, 0, 0], (1, 2, 0)),
    '+y': ([-1, 0, 0], [0, 0, 1], [0, 1, 0], (0, 2, 1)),
    '-y': ([1, 0, 0], [0, 0, 1], [0, -1, 0], (0, 2, 1)),
}


def pattern_frame(center, axes, size, face, box):
    u, v, n, order = FACES[face]
    face_axes = axes@np.column_stack((u, v, n))
    face_center = center + axes@np.asarray(n)*size[order[2]]/2
    rotation = face_axes@rx(box['roll'])
    # Translation belongs to the unrolled face frame, so signed Z always means outward/inward.
    drawing_origin = face_center + face_axes@np.asarray(box['offset'])
    dimensions = np.array([box['size'][i] if box['size'][i] is not None
                           else size[order[i]] for i in range(3)])
    if box['size'][2] is None:
        dimensions[2] += abs(box['offset'][2])+0.05
    # The drawing is on the pattern box's +Z face; its volume extends inward along -Z.
    box_center = drawing_origin-rotation[:, 2]*dimensions[2]/2
    return drawing_origin, rotation, dimensions, box_center


def tool_normals(normals, drawing_axes, constraint, minimum_length):
    """Keep mesh normals intact; return unit tool directions and a usability mask."""
    directions = np.asarray(normals, dtype=float).copy()
    if constraint in ('drawing_plane', 'ray_plane'):
        # A longitudinal source line (drawing X) swept along the casting axis Z
        # occupies XZ; drawing Y is its plane normal. Drawing XY remains optional.
        plane_normal = drawing_axes[:, 2 if constraint == 'drawing_plane' else 1]
        directions -= (directions@plane_normal)[:, None]*plane_normal
    elif constraint != 'none':
        raise ValueError('Unknown tool normal constraint: '+str(constraint))
    lengths = np.linalg.norm(directions, axis=1)
    usable = np.isfinite(directions).all(axis=1) & (lengths >= minimum_length) & (lengths > 0)
    directions[usable] /= lengths[usable, None]
    directions[~usable] = 0.
    return directions, usable


def orientations(points, normals, drawing_axes, mode, roll):
    result = []
    for index, normal in enumerate(normals):
        if mode == 'pattern':
            rotation = drawing_axes@rx(np.pi)
        else:
            z = -normal
            tangent = points[min(index+1, len(points)-1)]-points[max(index-1, 0)]
            x = tangent-z*np.dot(tangent, z)
            if np.linalg.norm(x) < 1e-8:
                x = drawing_axes[:, 0]-z*np.dot(drawing_axes[:, 0], z)
            if np.linalg.norm(x) < 1e-8:
                fallback = np.eye(3)[np.argmin(np.abs(z))]
                x = fallback-z*np.dot(fallback, z)
            x = unit(x)
            rotation = np.column_stack((x, unit(np.cross(z, x)), z))
        quaternion = Rotation.from_matrix(rotation@rx(roll)).as_quat()
        if result and np.dot(result[-1], quaternion) < 0:
            quaternion = -quaternion
        result.append(quaternion)
    return np.asarray(result)
