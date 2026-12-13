"""Mesh -> fitted box -> positioned pattern boxes -> projected, offset Cartesian paths."""
from datetime import datetime, timezone
import copy
import json
from pathlib import Path
import time
import uuid
import numpy as np
from .config import load_config
from .geometry import fit_box, orientations, pose, tool_normals
from .families import PathFamily, from_entries
from .projection import MeshProjector, split_hits
from .postprocessing import load_postprocessor
from .endpoints import align_shared_endpoints


def atomic_json(path, data):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False))
    temporary.replace(path)


def new_directory(parent):
    identifier = datetime.now(timezone.utc).strftime('plan_%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:8]
    directory = Path(parent).expanduser().resolve()/identifier
    directory.mkdir(parents=True, exist_ok=False)
    return directory


def resolve_input(mesh_path='', scan_directory='', frame_id=''):
    if bool(mesh_path) == bool(scan_directory):
        raise ValueError('Specify exactly one mesh_path or scan_directory')
    if scan_directory:
        scan = Path(scan_directory).expanduser().resolve()
        manifest = json.loads((scan/'manifest.json').read_text())
        processing = manifest.get('post_processing', {})
        if manifest.get('status') != 'succeeded' or processing.get('status') != 'succeeded':
            raise ValueError('Scan must have succeeded with completed surface processing')
        mesh_path = processing.get('mesh_path', '')
        if not mesh_path:
            raise ValueError('Scan processing produced no surface mesh')
        if not Path(mesh_path).is_absolute():
            mesh_path = str(scan/mesh_path)
    mesh = Path(mesh_path).expanduser().resolve()
    if not mesh.is_file():
        raise ValueError('Mesh file does not exist: '+str(mesh))
    metadata = mesh.parent/'manifest.json'
    stored_frame, stamp = '', {'sec': 0, 'nanosec': 0}
    if metadata.is_file():
        data = json.loads(metadata.read_text())
        stored_frame, stamp = data.get('frame_id', ''), data.get('stamp', stamp)
    if stored_frame and frame_id and stored_frame != frame_id:
        raise ValueError('frame_id differs from mesh processing metadata; no implicit transform is applied')
    frame = stored_frame or frame_id
    if not isinstance(frame, str) or not frame:
        raise ValueError('Mesh needs frame_id or a processing manifest containing frame_id')
    return {'mesh_path': str(mesh), 'frame_id': frame, 'stamp': stamp}


def save_lines(path, lines, color):
    import open3d as o3d
    vertices, edges = [], []
    for line in lines:
        offset = len(vertices)
        vertices.extend(np.asarray(line).tolist())
        edges.extend([[offset+i, offset+i+1] for i in range(len(line)-1)])
    if not vertices:
        return
    drawing = o3d.geometry.LineSet(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector2iVector(edges))
    drawing.paint_uniform_color(color)
    if not o3d.io.write_line_set(str(path), drawing):
        raise IOError('Could not write preview '+str(path))


def box_lines(center, axes, size):
    signs = np.array([[-1,-1,-1], [1,-1,-1], [1,1,-1], [-1,1,-1],
                      [-1,-1,1], [1,-1,1], [1,1,1], [-1,1,1]])
    corners = center+(signs*size/2)@axes.T
    return [corners[[a,b]] for a,b in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),
                                      (6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]]


def run_plan(source, config_file, directory, progress=lambda _event: None, check=lambda: None, program=''):
    import open3d as o3d
    directory = Path(directory)
    manifest = {'status': 'running', 'input': source, 'patterns': []}
    started = time.monotonic()
    try:
        config, definition = load_config(config_file, program)
        postprocessor = load_postprocessor(config.get('postprocessing'))
        total_patterns = definition.pattern_count if isinstance(definition, PathFamily) else len(definition)
        manifest.update(config=config, config_file=str(Path(config_file).resolve()))
        atomic_json(directory/'manifest.json', manifest)
        def emit(stage, pattern='', completed=0, message=''):
            check()
            progress(dict(stage=stage, pattern=pattern, completed_patterns=completed,
                          total_patterns=total_patterns, message=message))
        emit('loading_mesh')
        mesh = o3d.io.read_triangle_mesh(source['mesh_path'])
        vertices, triangles = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
        if (len(triangles) < 1 or len(triangles) > config['max_mesh_triangles'] or
                not np.isfinite(vertices).all() or len(vertices) > 3*config['max_mesh_triangles']):
            raise ValueError('Mesh is empty, non-finite or exceeds max_mesh_triangles/vertex limit')
        mesh.remove_degenerate_triangles()
        mesh.remove_duplicated_vertices()
        mesh.remove_duplicated_triangles()
        mesh.remove_unreferenced_vertices()
        if not len(mesh.triangles):
            raise ValueError('Mesh contains no nondegenerate triangles')
        emit('fitting_box')
        center, axes, size = fit_box(np.asarray(mesh.vertices), **config['bbox'])
        fitted = {**pose(center, axes), 'size': size.tolist(), 'method': config['bbox']['method']}
        patterns = (definition.build(center, axes, size, config['projection'], config['tool'])
                    if isinstance(definition, PathFamily) else from_entries(definition, center, axes, size))
        if len(patterns) != total_patterns:
            raise ValueError('Path family produced a different number of patterns than declared')
        projector = MeshProjector(mesh)
        trajectories, drawings, casting_lines, boxes, hits_preview = [], [], [], box_lines(center, axes, size), []
        raw_trajectories = []
        remaining, waypoint_count = config['max_waypoints'], 0
        for pattern_index, spec in enumerate(patterns):
            name, settings, tool = spec.name, spec.projection, spec.tool
            emit('drawing', name, pattern_index)
            origin, rotation, dimensions, box_center = spec.origin, spec.rotation, spec.dimensions, spec.box_center
            record = {'name': name, **spec.metadata,
                      'box': {**pose(box_center, rotation), 'size': dimensions.tolist()},
                      'box_relative_to_fitted': {**pose((box_center-center)@axes, axes.T@rotation),
                                                 'size': dimensions.tolist()},
                      'drawing_frame': pose(origin, rotation), 'segments': 0, 'waypoints': 0,
                      'casting_frame': pose(origin+rotation[:, 2]*spec.projection_shift, rotation),
                      'drawing_points': 0, 'valid_hits': 0, 'rejections': {}, 'splits': {}}
            boxes.extend(box_lines(box_center, rotation, dimensions))
            strokes = spec.drawing.draw(dimensions[0], dimensions[1], remaining)
            if not isinstance(strokes, (list, tuple)) or not strokes:
                raise ValueError(name+': drawing plugin produced no strokes')
            for stroke_index, stroke in enumerate(strokes):
                check()
                stroke = np.asarray(stroke, dtype=float)
                if (stroke.ndim != 2 or stroke.shape[1] != 2 or len(stroke) < 2 or
                        not np.isfinite(stroke).all() or np.any(np.abs(stroke) > dimensions[:2]/2+1e-8)):
                    raise ValueError(name+': drawing needs finite XY strokes inside the pattern box')
                remaining -= len(stroke)
                if remaining < 0:
                    raise ValueError('Drawings exceed max_waypoints')
                world = origin+stroke@rotation[:, :2].T
                drawings.append(world)
                casting_lines.append(world+rotation[:, 2]*spec.projection_shift)
                emit('projecting', name, pattern_index, 'Stroke %d/%d' % (stroke_index+1, len(strokes)))
                points, normals, valid, components, rejected = projector.project(
                    world, rotation, dimensions[2], settings, check, origin_shift=spec.projection_shift)
                # Only normal-driven tool behavior needs the constraint. Fixed pattern poses
                # with pattern-Z standoff remain usable even on exactly parallel surfaces.
                needs_normals = tool['orientation'] == 'surface_normal' or tool['offset_direction'] == 'surface_normal'
                directions, usable = tool_normals(normals, rotation,
                    tool['normal_constraint'] if needs_normals else 'none', tool['min_projected_normal'])
                rejected['degenerate_projected_normal'] = int(np.count_nonzero(valid & ~usable))
                valid &= usable
                offset_axis = directions if tool['offset_direction'] == 'surface_normal' else rotation[:, 2]
                offset_points = points+tool['offset_z']*offset_axis
                segments, splits = split_hits(points, normals, valid, components, settings, offset_points, directions)
                record['drawing_points'] += len(stroke)
                record['valid_hits'] += int(valid.sum())
                for category, values in [('rejections', rejected), ('splits', splits)]:
                    for reason, count in values.items():
                        record[category][reason] = record[category].get(reason, 0)+count
                stroke_paths = []
                for segment_index, indices in enumerate(segments):
                    quaternions = orientations(points[indices], directions[indices], rotation,
                                                tool['orientation'], tool['roll'])
                    path = {'pattern': name, 'stroke_index': stroke_index, 'segment_index': segment_index,
                            'positions': offset_points[indices].tolist(),
                            'orientations_xyzw': quaternions.tolist(),
                            'surface_points': points[indices].tolist(), 'surface_normals': normals[indices].tolist(),
                            'tool_normals': directions[indices].tolist(),
                            'mesh_component': int(components[indices[0]])}
                    stroke_paths.append(path)
                    hits_preview.append(points[indices])
                if postprocessor is not None:
                    raw_trajectories.extend(stroke_paths)
                    emit('postprocessing', name, pattern_index, 'Rounding projected path discontinuities')
                    stroke_paths, diagnostics = postprocessor.process(copy.deepcopy(stroke_paths), rotation, tool,
                        settings, config['max_waypoints']-waypoint_count-record['waypoints'], check)
                    record.setdefault('postprocessing', []).append(dict(stroke_index=stroke_index, **diagnostics))
                for segment_index, path in enumerate(stroke_paths):
                    check()
                    count = len(path['positions'])
                    if count < settings['min_segment_points']:
                        raise ValueError('Postprocessor returned a path shorter than min_segment_points')
                    if waypoint_count+record['waypoints']+count > config['max_waypoints']:
                        raise ValueError('Postprocessing exceeds max_waypoints')
                    for field in ('positions', 'surface_points', 'surface_normals', 'tool_normals'):
                        values = np.asarray(path[field])
                        if values.shape != (count, 3) or not np.isfinite(values).all():
                            raise ValueError('Postprocessor returned invalid '+field)
                    if not np.allclose(np.linalg.norm(path['tool_normals'], axis=1), 1., atol=1e-6):
                        raise ValueError('Postprocessor must return unit tool_normals')
                    record['waypoints'] += count
                    if postprocessor is not None:
                        if np.any(np.linalg.norm(np.diff(path['positions'], axis=0), axis=1) > settings['max_jump']+1e-8):
                            raise ValueError('Postprocessed path exceeds max_jump; reduce postprocessing point_spacing')
                        directions_out = np.asarray(path['tool_normals'])
                        if np.any(np.einsum('ij,ij->i', directions_out[1:], directions_out[:-1]) <
                                  np.cos(settings['max_normal_angle'])-1e-8):
                            raise ValueError('Postprocessed normals exceed max_normal_angle; increase smoothing_distance')
                        path['orientations_xyzw'] = orientations(np.asarray(path['positions']),
                            np.asarray(path['tool_normals']), rotation, tool['orientation'], tool['roll']).tolist()
                    path.update(pattern=name, stroke_index=stroke_index, segment_index=segment_index)
                    trajectories.append(path)
                    record['segments'] += 1
            if config['require_all_patterns'] and record['segments'] == 0:
                manifest['patterns'].append(record)
                raise ValueError(name+': no usable projected segment; check face, roll, box depth, mesh winding '
                                 'and degenerate_projected_normal diagnostics')
            waypoint_count += record['waypoints']
            manifest['patterns'].append(record)
            atomic_json(directory/'manifest.json', manifest)
            emit('pattern_complete', name, pattern_index+1,
                 '%d segments, %d waypoints' % (record['segments'], record['waypoints']))
        if not trajectories:
            raise ValueError('No surface trajectories could be generated')
        shared_endpoints = None
        if config.get('shared_endpoints') is not None:
            emit('aligning_endpoints', completed=len(patterns), message='Joining paths at shared entry/exit positions')
            trajectories, shared_endpoints = align_shared_endpoints(trajectories, patterns,
                config['shared_endpoints'], projector, config['max_waypoints'], check)
            waypoint_count = sum(len(p['positions']) for p in trajectories)
            for record in manifest['patterns']:
                record['waypoints'] = sum(len(p['positions']) for p in trajectories if p['pattern']==record['name'])
            manifest['shared_endpoints'] = shared_endpoints
        emit('exporting', completed=len(patterns))
        output = {'frame_id': source['frame_id'], 'stamp': source['stamp'], 'fitted_box': fitted,
                  'program': config.get('program', ''),
                  'pattern_boxes': manifest['patterns'], 'trajectories': trajectories}
        if shared_endpoints is not None:
            output['shared_endpoints'] = shared_endpoints
        if postprocessor is not None:
            output['raw_trajectories'] = raw_trajectories
        atomic_json(directory/'trajectories.json', output)
        save_lines(directory/'pattern_boxes.ply', boxes, [0.2, 0.6, 1.])
        save_lines(directory/'drawings.ply', drawings, [1., 0.6, 0.1])
        save_lines(directory/'casting_lines.ply', casting_lines, [0.2, 0.8, 0.9])
        save_lines(directory/'source_paths.ply', [p['source_line'] for p in manifest['patterns'] if 'source_line' in p],
                   [0.7, 0.2, 1.])
        save_lines(directory/'surface_paths.ply', hits_preview, [0.2, 1., 0.2])
        save_lines(directory/'tool_paths.ply', [p['positions'] for p in trajectories], [1., 0.2, 0.2])
        if postprocessor is not None:
            save_lines(directory/'raw_tool_paths.ply', [p['positions'] for p in raw_trajectories], [0.6, 0.4, 0.4])
        endpoint_guides = [section['surface_points'] for p in trajectories
                           for section in p.get('endpoint_sections',{}).values()]
        if endpoint_guides:
            save_lines(directory/'endpoint_surface_paths.ply',endpoint_guides,[0.2,0.7,0.8])
        check()
        manifest.update(status='succeeded', fitted_box=fitted, program=config.get('program', ''),
                        source_path_count=total_patterns, segment_count=len(trajectories),
                        waypoint_count=waypoint_count, trajectories_path=str(directory/'trajectories.json'),
                        elapsed_seconds=time.monotonic()-started)
        atomic_json(directory/'manifest.json', manifest)
        return manifest
    except BaseException as error:
        manifest.update(status='canceled' if isinstance(error, InterruptedError) else 'failed', message=str(error))
        atomic_json(directory/'manifest.json', manifest)
        raise
