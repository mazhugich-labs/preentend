"""PointCloud2 views and binary PCD stage recording, including row padding and RGB."""
import json
from pathlib import Path
import threading

import numpy as np
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

_TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_view(cloud):
    if cloud.row_step < cloud.width * cloud.point_step or len(cloud.data) != cloud.row_step * cloud.height:
        raise ValueError('Invalid PointCloud2 row layout')
    names, formats, offsets = [], [], []
    for field in cloud.fields:
        if field.name in names or field.datatype not in _TYPES or field.count < 1:
            raise ValueError('Invalid or duplicate PointCloud2 field')
        dtype = np.dtype(('>' if cloud.is_bigendian else '<') + _TYPES[field.datatype])
        if field.offset + dtype.itemsize * field.count > cloud.point_step:
            raise ValueError('PointCloud2 field exceeds point_step')
        names.append(field.name)
        formats.append(dtype if field.count == 1 else (dtype, (field.count,)))
        offsets.append(field.offset)
    dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                      'itemsize': cloud.point_step})
    return np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                      strides=(cloud.row_step, cloud.point_step))



def finite_point_count(cloud):
    view = cloud_view(cloud)
    valid = np.ones(view.shape, dtype=bool)
    for name in ('x', 'y', 'z'):
        if name not in view.dtype.names:
            raise ValueError('Missing XYZ field: ' + name)
        dtype = view.dtype.fields[name][0]
        if dtype.kind != 'f' or dtype.itemsize != 4:
            raise ValueError('XYZ must be scalar FLOAT32')
        valid &= np.isfinite(view[name])
    return int(valid.sum())


def transform_cloud(cloud, transform):
    """Use a frozen capture-time transform, preserving organization and extra fields."""
    if transform.child_frame_id != cloud.header.frame_id:
        raise ValueError('Capture transform source does not match cloud frame')
    view = cloud_view(cloud)
    out = view.copy()
    xyz = np.stack([view[name] for name in ('x', 'y', 'z')], axis=-1).astype(np.float64)
    valid = np.isfinite(xyz).all(axis=-1)
    q = transform.transform.rotation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(quat)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError('Invalid capture transform rotation')
    x, y, z, w = quat / norm
    rotation = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])
    t = transform.transform.translation
    translation = np.array([t.x, t.y, t.z])
    if not np.isfinite(translation).all():
        raise ValueError('Invalid capture transform translation')
    moved = np.full(xyz.shape, np.nan)
    moved[valid] = xyz[valid] @ rotation.T + translation
    for axis, name in enumerate(('x', 'y', 'z')):
        out[name] = moved[..., axis]
    data = out.tobytes()
    return PointCloud2(header=Header(frame_id=transform.header.frame_id, stamp=cloud.header.stamp),
                       height=cloud.height, width=cloud.width, fields=cloud.fields,
                       is_bigendian=cloud.is_bigendian, point_step=cloud.point_step,
                       row_step=cloud.width * cloud.point_step, data=data,
                       is_dense=bool(valid.all()))


def finite_points(cloud):
    """Compact a cloud, retaining every finite XYZ point."""
    view = cloud_view(cloud)
    valid = np.isfinite(view['x']) & np.isfinite(view['y']) & np.isfinite(view['z'])
    data = view[valid].tobytes()
    return PointCloud2(header=cloud.header, height=1, width=int(valid.sum()),
                       fields=cloud.fields, is_bigendian=cloud.is_bigendian,
                       point_step=cloud.point_step, row_step=len(data), data=data, is_dense=True)


def points_in_box(cloud, box):
    """Keep finite points within an independent axis-aligned ROI, including its faces."""
    if cloud.header.frame_id != box['frame']:
        raise ValueError('Containment box frame does not match the accumulated cloud')
    finite_point_count(cloud)  # Validate the XYZ schema before constructing the mask.
    view = cloud_view(cloud)
    valid = np.ones(view.shape, dtype=bool)
    for axis, name in enumerate(('x', 'y', 'z')):
        low = box['origin'][axis] - box['size'][axis] / 2
        high = box['origin'][axis] + box['size'][axis] / 2
        valid &= np.isfinite(view[name]) & (view[name] >= low) & (view[name] <= high)
    data = view[valid].tobytes()
    return PointCloud2(header=cloud.header, height=1, width=int(valid.sum()),
                       fields=cloud.fields, is_bigendian=cloud.is_bigendian,
                       point_step=cloud.point_step, row_step=len(data), data=data, is_dense=True)


def write_pcd(path, cloud):
    view = cloud_view(cloud)
    fields = cloud.fields
    packed = np.dtype([(field.name, '<' + _TYPES[field.datatype]) if field.count == 1
                       else (field.name, '<' + _TYPES[field.datatype], (field.count,))
                       for field in fields])
    data = np.empty(view.shape, dtype=packed)
    for field in fields:
        data[field.name] = view[field.name]
    header = '\n'.join([
        '# .PCD v0.7 - Point Cloud Data file format', 'VERSION 0.7',
        'FIELDS ' + ' '.join(field.name for field in fields),
        'SIZE ' + ' '.join(str(np.dtype(_TYPES[field.datatype]).itemsize) for field in fields),
        'TYPE ' + ' '.join('F' if field.datatype >= 7 else 'I' if field.datatype in (1, 3, 5)
                          else 'U' for field in fields),
        'COUNT ' + ' '.join(str(field.count) for field in fields),
        f'WIDTH {cloud.width}', f'HEIGHT {cloud.height}', 'VIEWPOINT 0 0 0 1 0 0 0',
        f'POINTS {cloud.width * cloud.height}', 'DATA binary', '',
    ])
    path = Path(path)
    temporary = path.with_suffix('.pcd.tmp')
    with temporary.open('wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(data.tobytes())
    temporary.replace(path)


class StageLog:
    def __init__(self, directory, config, scan_id):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.lock = threading.RLock()
        self.manifest = {'scan_id': scan_id, 'config': config, 'status': 'running',
                         'captures': [], 'stages': []}
        self.update()

    def update(self, **values):
        with self.lock:
            self.manifest.update(values)
            temporary = self.directory / 'manifest.json.tmp'
            temporary.write_text(json.dumps(self.manifest, indent=2))
            temporary.replace(self.directory / 'manifest.json')

    def record_capture(self, capture):
        with self.lock:
            self.manifest['captures'].append(capture)
            self.update()

    def save(self, cloud, kind, target, topic='', topic_index=None, **details):
        with self.lock:
            if kind == 'average' and topic_index is not None:
                name = f'stage_{target + 1}_t{topic_index + 1}.pcd'
            elif kind == 'fusion':
                name = f'stage_{target + 1}.pcd'
            else:
                raise ValueError('Only per-topic averages and cumulative fusions are logged')
            if finite_point_count(cloud) == 0:
                raise ValueError('Refusing to log an empty or all-invalid cloud: ' + name)
            if (self.directory / name).exists():
                raise FileExistsError(name)
            write_pcd(self.directory / name, cloud)
            self.manifest['stages'].append({
                'file': name, 'kind': kind, 'target_index': target, 'topic': topic,
                'frame_id': cloud.header.frame_id, 'width': cloud.width, 'height': cloud.height,
                'topic_index': topic_index + 1 if topic_index is not None else None,
                **details,
                'stamp': {'sec': cloud.header.stamp.sec, 'nanosec': cloud.header.stamp.nanosec},
            })
            self.update()
            return str(self.directory / name)
