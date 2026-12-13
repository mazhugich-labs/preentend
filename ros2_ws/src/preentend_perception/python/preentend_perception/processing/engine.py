"""Configuration, plugin loading, validation and reproducible processing artifacts."""
from datetime import datetime, timezone
import importlib
import json
from pathlib import Path
import re
import time
import uuid

import numpy as np
import yaml
from std_msgs.msg import Header

from .api import Stage, StageContext, ProcessingState, positive, require_cloud, require_normals, require_mesh
from .io import read_pcd, save_cloud, to_geometry


def atomic_json(path, data):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False))
    temporary.replace(path)


def load_pipeline(path):
    config = yaml.safe_load(Path(path).expanduser().read_text())
    allowed = {'version', 'max_input_points', 'max_output_points', 'max_mesh_triangles',
               'save_intermediate', 'stages'}
    if not isinstance(config, dict) or set(config)-allowed or config.get('version') != 1:
        raise ValueError('Expected processing config version: 1 and supported top-level keys')
    for key, default, maximum in [('max_input_points', 2000000, 20000000),
                                  ('max_output_points', 1000000, 10000000),
                                  ('max_mesh_triangles', 2000000, 10000000)]:
        config.setdefault(key, default)
        positive(config[key], key, maximum=maximum, integer=True)
    config.setdefault('save_intermediate', False)
    if type(config['save_intermediate']) is not bool:
        raise ValueError('save_intermediate must be a boolean')
    if not isinstance(config.get('stages'), list) or not config['stages']:
        raise ValueError('stages must be a nonempty list')
    stages, names = [], set()
    for entry in config['stages']:
        if not isinstance(entry, dict) or set(entry)-{'name', 'plugin', 'parameters', 'enabled'}:
            raise ValueError('Each stage needs name, plugin, optional parameters/enabled')
        name = entry.get('name', '')
        if not re.fullmatch('[A-Za-z][A-Za-z0-9_]*', name) or name in names:
            raise ValueError('Stage names must be unique identifiers')
        names.add(name)
        if type(entry.get('enabled', True)) is not bool:
            raise ValueError(name+': enabled must be a boolean')
        if not entry.get('enabled', True):
            continue
        parameters = entry.get('parameters', {})
        if not isinstance(parameters, dict):
            raise ValueError(name+': parameters must be a mapping')
        try:
            module, symbol = entry['plugin'].split(':')
            plugin = getattr(importlib.import_module(module), symbol)
            if not isinstance(plugin, type) or not issubclass(plugin, Stage) or plugin.api_version != 1:
                raise TypeError('Plugin must implement processing.api.Stage version 1')
            if not set(plugin.requires) <= {'cloud', 'normals', 'mesh'}:
                raise TypeError('Stage requires must use cloud, normals or mesh')
            stages.append((entry, plugin(**parameters)))
        except Exception as error:
            raise ValueError(f'Cannot load stage {name}: {error}') from error
    if not stages:
        raise ValueError('At least one stage must be enabled')
    return config, stages


def input_descriptors(scan_directory=None, cloud_paths=None, frame='base_link'):
    """Use recorded averages, not already sparse cumulative scan fusions."""
    if bool(scan_directory) == bool(cloud_paths):
        raise ValueError('Specify exactly one of scan_directory or cloud files')
    if cloud_paths:
        if not frame:
            raise ValueError('A fixed input frame is required')
        return [{'path': str(Path(p).expanduser().resolve()), 'frame': frame} for p in cloud_paths], None
    scan = Path(scan_directory).expanduser().resolve()
    manifest = json.loads((scan/'manifest.json').read_text())
    config = manifest['config']
    completed = manifest.get('completed_targets', 0)
    entries = [s for s in manifest['stages'] if s['kind'] == 'average' and s['target_index'] < completed]
    if not entries:
        raise ValueError('Scan has no averages from completed targets')
    descriptors = []
    for entry in entries:
        path = (scan/entry['file']).resolve()
        if not path.is_relative_to(scan):
            raise ValueError('Scan stage file must be inside the scan directory')
        descriptors.append({'path': str(path), 'frame': entry['frame_id'], 'stamp': entry.get('stamp', {})})
    roi = config.get('containment_bbox', {'enabled': False})
    return descriptors, roi


def new_directory(parent):
    identifier = datetime.now(timezone.utc).strftime('process_%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:8]
    directory = Path(parent).expanduser().resolve()/identifier
    directory.mkdir(parents=True, exist_ok=False)
    return directory


def _validate(state, context):
    require_cloud(state)
    points = np.asarray(state.cloud.points)
    if len(points) > context.max_points or not np.isfinite(points).all():
        raise ValueError('Cloud is non-finite or exceeds max_output_points')
    if state.cloud.has_normals():
        normals = np.asarray(state.cloud.normals)
        if not np.isfinite(normals).all() or np.any(np.linalg.norm(normals, axis=1) < 1e-8):
            raise ValueError('Cloud normals are invalid')
    if state.mesh is not None:
        require_mesh(state)
        vertices, triangles = np.asarray(state.mesh.vertices), np.asarray(state.mesh.triangles)
        if (len(triangles) > context.max_triangles or len(vertices) > context.max_points or
                not np.isfinite(vertices).all() or np.any(triangles < 0) or np.any(triangles >= len(vertices))):
            raise ValueError('Mesh is invalid or exceeds geometry limits')
        if state.patch_triangles is not None and len(state.patch_triangles) != len(triangles):
            raise ValueError('Patch provenance does not match mesh triangles')


def run_pipeline(config_file, inputs, directory, roi=None, progress=lambda _event: None,
                 save_intermediate=None):
    import open3d as o3d
    config, stages = load_pipeline(config_file)
    if save_intermediate is not None:
        if type(save_intermediate) is not bool:
            raise ValueError('save_intermediate override must be a boolean')
        config['save_intermediate'] = save_intermediate
    directory = Path(directory)
    manifest = {'processing_id': directory.name, 'status': 'running', 'config': config,
                'inputs': inputs, 'containment_bbox': roi, 'stages': []}
    manifest_path = directory/'manifest.json'
    atomic_json(manifest_path, manifest)
    try:
        frames = {item['frame'] for item in inputs}
        if len(frames) != 1 or not next(iter(frames)):
            raise ValueError('All processing inputs must use the same nonempty fixed frame')
        header = Header(frame_id=next(iter(frames)))
        measured = o3d.geometry.PointCloud()
        input_points = 0
        color_mode = None
        for item in inputs:
            current_header = Header(frame_id=item['frame'])
            current_header.stamp.sec = item.get('stamp', {}).get('sec', 0)
            current_header.stamp.nanosec = item.get('stamp', {}).get('nanosec', 0)
            message = read_pcd(item['path'], current_header, config['max_input_points'])
            input_points += message.width*message.height
            if input_points > config['max_input_points']:
                raise ValueError('Combined inputs exceed max_input_points')
            cloud = to_geometry(message)
            if color_mode is not None and len(cloud.points) and cloud.has_colors() != color_mode:
                raise ValueError('All input clouds must agree on whether RGB is present')
            if len(cloud.points):
                color_mode = cloud.has_colors()
            if roi and roi.get('enabled', False):
                if roi['frame'] != header.frame_id:
                    raise ValueError('Recorded containment box frame does not match cloud frame')
                low, high = np.array(roi['origin'])-np.array(roi['size'])/2, np.array(roi['origin'])+np.array(roi['size'])/2
                cloud = cloud.crop(o3d.geometry.AxisAlignedBoundingBox(low, high))
            measured += cloud
            if (current_header.stamp.sec, current_header.stamp.nanosec) > (header.stamp.sec, header.stamp.nanosec):
                header.stamp = current_header.stamp
        if len(measured.points) < 4:
            raise ValueError('Input contains fewer than four valid points inside the scan ROI')
        manifest.update(frame_id=header.frame_id,
                        stamp={'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
                        input_points=input_points, measured_points=len(measured.points))
        save_cloud(directory/'measured.pcd', measured, header)
        state = ProcessingState(o3d.geometry.PointCloud(measured), measured, header)
        context = StageContext(config['max_output_points'], config['max_mesh_triangles'])
        for index, (entry, plugin) in enumerate(stages):
            event = {'stage_index': index, 'total_stages': len(stages), 'stage': entry['name']}
            progress({**event, 'event': 'stage_start'})
            context.progress = lambda message, event=event: progress({**event, 'event': 'message', 'message': message})
            started = time.monotonic()
            try:
                for required in plugin.requires:
                    {'cloud': require_cloud, 'normals': require_normals, 'mesh': require_mesh}[required](state)
                details = plugin.run(state, context) or {}
                if not isinstance(details, dict):
                    raise TypeError('Stage must return a statistics dictionary')
                _validate(state, context)
            except Exception as error:
                raise RuntimeError(f"Stage {entry['name']} ({entry['plugin']}) failed: {error}") from error
            record = {**event, 'plugin': entry['plugin'], 'elapsed_seconds': time.monotonic()-started,
                      'points': len(state.cloud.points),
                      'vertices': len(state.mesh.vertices) if state.mesh is not None else 0,
                      'triangles': len(state.mesh.triangles) if state.mesh is not None else 0,
                      'details': details}
            manifest['stages'].append(record)
            if config['save_intermediate']:
                prefix = f"{index+1:02d}_{entry['name']}"
                save_cloud(directory/(prefix+'.pcd'), state.cloud, header)
                record['cloud_file'] = prefix+'.pcd'
                if state.mesh is not None:
                    if not o3d.io.write_triangle_mesh(str(directory/(prefix+'.ply')), state.mesh):
                        raise IOError('Could not write intermediate mesh')
                    record['mesh_file'] = prefix+'.ply'
            atomic_json(manifest_path, manifest)
            progress({**event, 'event': 'stage_complete', 'message': str(details)})
        distance = np.asarray(state.cloud.compute_point_cloud_distance(measured))
        cloud_path = directory/'processed.pcd'
        save_cloud(cloud_path, state.cloud, header, distance)
        mesh_path = ''
        if state.mesh is not None:
            mesh_path = str(directory/'surface.ply')
            if not o3d.io.write_triangle_mesh(mesh_path, state.mesh):
                raise IOError('Could not write surface mesh')
            vertex_distance = np.asarray(o3d.geometry.PointCloud(state.mesh.vertices).compute_point_cloud_distance(measured))
            np.savez_compressed(directory/'surface_attributes.npz',
                vertices=np.asarray(state.mesh.vertices), triangles=np.asarray(state.mesh.triangles),
                source_distance=vertex_distance,
                is_hole_patch=(np.zeros(len(state.mesh.triangles), dtype=bool) if state.patch_triangles is None else state.patch_triangles))
        if 'sample_patch_mask' in state.metadata:
            np.save(directory/'sample_is_hole_patch.npy', state.metadata['sample_patch_mask'])
        manifest.update(status='succeeded', cloud_path=str(cloud_path), mesh_path=mesh_path,
                        output_points=len(state.cloud.points),
                        source_distance_max=float(distance.max()), source_distance_p95=float(np.quantile(distance, 0.95)))
        atomic_json(manifest_path, manifest)
        return manifest
    except BaseException as error:
        manifest.update(status='failed', message=str(error))
        atomic_json(manifest_path, manifest)
        raise
