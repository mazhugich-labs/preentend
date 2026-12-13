"""Validate the plain YAML scan route before accepting motion requests."""
import math
from pathlib import Path

import yaml


def load_config(path):
    config = yaml.safe_load(Path(path).expanduser().read_text())
    if not isinstance(config, dict):
        raise ValueError('Scan config must be a mapping')
    defaults = {'settle_timeout': 30.0, 'settle_velocity_tolerance': 0.01,
                'joint_state_max_age': 0.5, 'max_snapshot_age': 1.0,
                'joint_state_topic': '/joint_states'}
    for key, value in defaults.items():
        config.setdefault(key, value)
    if not isinstance(config['joint_state_topic'], str) or not config['joint_state_topic']:
        raise ValueError('joint_state_topic must be a nonempty topic name')
    for name in ('snapshots_per_topic',):
        if type(config.get(name)) is not int or config[name] < 1:
            raise ValueError(name + ' must be a positive integer')
    if type(config.get('replannings')) is not int or config['replannings'] < 0:
        raise ValueError('replannings must be a nonnegative integer')
    topics = config.get('point_cloud_topics', [])
    joints = config.get('joint_names', [])
    for name, entries in [('point_cloud_topics', topics), ('joint_names', joints)]:
        if not entries or any(not isinstance(item, str) or not item for item in entries):
            raise ValueError(name + ' must contain nonempty names')
        if len(set(entries)) != len(entries):
            raise ValueError(name + ' contains duplicate names')
    if not config.get('move_group') or not config.get('targets'):
        raise ValueError('move_group and consecutive targets are required')
    for target in config['targets']:
        positions = target.get('positions', [])
        if len(positions) != len(joints) or not all(math.isfinite(float(x)) for x in positions):
            raise ValueError('Each target must specify one finite position per joint')
    for name in ('voxel_size', 'snapshot_timeout', 'motion_timeout', 'service_timeout',
                 'dependency_timeout', 'planning_time', 'joint_tolerance', 'settle_timeout',
                 'settle_velocity_tolerance', 'joint_state_max_age', 'max_snapshot_age'):
        if not math.isfinite(float(config.get(name, 0))) or config[name] <= 0:
            raise ValueError(name + ' must be finite and positive')
    for name in ('velocity_scaling', 'acceleration_scaling'):
        if not 0 < float(config.get(name, 0)) <= 1:
            raise ValueError(name + ' must be in (0, 1]')
    if not math.isfinite(float(config.get('settle_time', 0))) or config.get('settle_time', 0) < 0:
        raise ValueError('settle_time must be finite and nonnegative')
    bbox = config.get('collision_bbox', {})
    for name in ('origin', 'size'):
        values = bbox.get(name, [])
        if len(values) != 3 or not all(math.isfinite(float(x)) for x in values):
            raise ValueError('collision_bbox.' + name + ' requires three finite numbers')
    if min(bbox['size']) <= 0 or not bbox.get('frame'):
        raise ValueError('Collision box needs a frame and positive dimensions')
    if not math.isfinite(float(bbox.get('padding', -1))) or bbox['padding'] < 0:
        raise ValueError('collision_bbox.padding must be finite and nonnegative')
    bbox.setdefault('minimum_size', 0.01)
    if not math.isfinite(float(bbox['minimum_size'])) or bbox['minimum_size'] <= 0:
        raise ValueError('collision_bbox.minimum_size must be finite and positive')
    voxels = config.setdefault('collision_voxels', {})
    if not isinstance(voxels, dict) or set(voxels) - {'resolution', 'max_voxels'}:
        raise ValueError('collision_voxels accepts resolution and max_voxels')
    voxels.setdefault('resolution', 0.05)
    voxels.setdefault('max_voxels', 200000)
    if (isinstance(voxels['resolution'], bool) or
            not math.isfinite(float(voxels['resolution'])) or voxels['resolution'] <= 0):
        raise ValueError('collision_voxels.resolution must be finite and positive')
    if type(voxels['max_voxels']) is not int or not 1 <= voxels['max_voxels'] <= 1000000:
        raise ValueError('collision_voxels.max_voxels must be an integer in [1,1000000]')
    containment = config.setdefault('containment_bbox', {'enabled': False})
    if not isinstance(containment, dict) or type(containment.get('enabled')) is not bool:
        raise ValueError('containment_bbox.enabled must be a boolean')
    if containment['enabled']:
        for name in ('origin', 'size'):
            values = containment.get(name, [])
            if len(values) != 3 or not all(math.isfinite(float(x)) for x in values):
                raise ValueError('containment_bbox.' + name + ' requires three finite numbers')
        if min(containment['size']) <= 0:
            raise ValueError('containment_bbox.size must be positive')
        if containment.get('frame') != bbox['frame']:
            raise ValueError('containment_bbox.frame must match collision_bbox.frame (the accumulation frame)')
    filters = config.get('self_filters', [])
    if not isinstance(filters, list) or any(not isinstance(item, dict) for item in filters):
        raise ValueError('self_filters must be a list of camera mappings')
    outputs = []
    for item in config.get('self_filters', []):
        for key in ('input_topic', 'output_topic', 'sensor_frame'):
            if not isinstance(item.get(key), str) or not item[key]:
                raise ValueError('Each self_filters entry needs a nonempty ' + key)
        if item['input_topic'] == item['output_topic']:
            raise ValueError('Self-filter input and output topics must differ')
        outputs.append(item['output_topic'])
    if outputs and (len(set(outputs)) != len(outputs) or set(outputs) != set(topics)):
        raise ValueError('self_filters output topics must match point_cloud_topics without duplicates')
    if any(item['input_topic'] in outputs for item in config.get('self_filters', [])):
        raise ValueError('Self-filter inputs must not be another filter output')
    if not isinstance(config.get('output_directory'), str) or not config['output_directory']:
        raise ValueError('output_directory is required')
    return config
