"""Lossless PointCloud2/PCD boundaries and Open3D geometry conversion."""
from pathlib import Path
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from ..cloud_io import cloud_view, finite_point_count, write_pcd


_FIELD_TYPES = {('I', 1): 1, ('U', 1): 2, ('I', 2): 3, ('U', 2): 4,
                ('I', 4): 5, ('U', 4): 6, ('F', 4): 7, ('F', 8): 8}


def read_pcd(path, header=None, max_points=2000000):
    with Path(path).open('rb') as stream:
        spec, size = {}, 0
        while True:
            line = stream.readline()
            size += len(line)
            if not line or size > 65536:
                raise ValueError('Missing or oversized PCD header')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            spec[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        names = spec['FIELDS']
        sizes, types = list(map(int, spec['SIZE'])), spec['TYPE']
        counts = list(map(int, spec.get('COUNT', ['1']*len(names))))
        if len(set(names)) != len(names) or not len(names) == len(sizes) == len(types) == len(counts):
            raise ValueError('Invalid PCD field declaration')
        width, height = int(spec['WIDTH'][0]), int(spec.get('HEIGHT', ['1'])[0])
        if width < 0 or height < 1 or width*height > max_points:
            raise ValueError('PCD dimensions exceed max_input_points')
        fields, offset, formats = [], 0, []
        for name, count, field_type, field_size in zip(names, counts, types, sizes):
            if count < 1 or count > 64:
                raise ValueError('Unsupported PCD field count')
            datatype = _FIELD_TYPES[(field_type, field_size)]
            fields.append(PointField(name=name, offset=offset, datatype=datatype, count=count))
            fmt = ('f' if field_type == 'F' else 'i' if field_type == 'I' else 'u') + str(field_size)
            formats.append((name, '<'+fmt) if count == 1 else (name, '<'+fmt, (count,)))
            offset += count*field_size
        if offset > 1024 or width*height*offset > 512*1024*1024:
            raise ValueError('PCD record or file is too large')
        if spec['DATA'] == ['binary']:
            data = stream.read(width*height*offset + 1)
            if len(data) != width*height*offset:
                raise ValueError('PCD binary length does not match dimensions')
        elif spec['DATA'] == ['ascii']:
            values = np.loadtxt(stream, ndmin=2)
            if values.shape != (width*height, sum(counts)):
                raise ValueError('PCD ASCII length does not match dimensions')
            packed = np.empty(width*height, dtype=np.dtype(formats))
            index = 0
            for name, count in zip(names, counts):
                packed[name] = values[:, index] if count == 1 else values[:, index:index+count]
                index += count
            data = packed.tobytes()
        else:
            raise ValueError('Use uncompressed binary or ASCII PCD input')
    return PointCloud2(header=header or Header(), width=width, height=height, fields=fields,
                       point_step=offset, row_step=width*offset, data=data, is_dense=False)


def to_geometry(message):
    import open3d as o3d
    finite_point_count(message)
    view = cloud_view(message)
    points = np.stack([view[name] for name in ('x', 'y', 'z')], axis=-1).reshape(-1, 3)
    valid = np.isfinite(points).all(axis=1)
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points[valid].astype(float)))
    color_name = next((name for name in ('rgb', 'rgba') if name in view.dtype.names), None)
    if color_name:
        color = view[color_name]
        if color.dtype.itemsize != 4 or color.dtype.shape:
            raise ValueError('Expected a scalar packed 32-bit RGB/RGBA field')
        packed = color.copy().view(('>' if message.is_bigendian else '<')+'u4').reshape(-1)[valid]
        colors = np.stack([(packed >> shift) & 255 for shift in (16, 8, 0)], axis=1)/255.
        cloud.colors = o3d.utility.Vector3dVector(colors)
    return cloud


def to_message(cloud, header, source_distance=None):
    points = np.asarray(cloud.points)
    fields = ['x', 'y', 'z']
    values = [points[:, i] for i in range(3)]
    if cloud.has_normals():
        fields += ['normal_x', 'normal_y', 'normal_z']
        values += [np.asarray(cloud.normals)[:, i] for i in range(3)]
    if cloud.has_colors():
        colors = np.rint(np.clip(np.asarray(cloud.colors), 0, 1)*255).astype('uint32')
        packed = (colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]
        fields.append('rgb')
        values.append(packed.astype('<u4').view('<f4'))
    if source_distance is not None:
        fields.append('source_distance')
        values.append(source_distance)
    data = np.column_stack(values).astype('<f4').tobytes()
    step = 4*len(fields)
    return PointCloud2(header=header, width=len(points), height=1,
                       fields=[PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                               for i, name in enumerate(fields)],
                       point_step=step, row_step=step*len(points), data=data, is_dense=True)


def save_cloud(path, cloud, header, source_distance=None):
    write_pcd(path, to_message(cloud, header, source_distance))
