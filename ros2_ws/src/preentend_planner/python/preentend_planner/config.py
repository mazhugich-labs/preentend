"""Strict YAML configuration and drawing plugin loading."""
import copy
import importlib
from pathlib import Path
import re
import numpy as np
import yaml
from .geometry import FACES
from .patterns import Drawing, positive
from .families import PathFamily
from .endpoints import endpoint_settings


def keys(value, allowed, label):
    if not isinstance(value, dict) or set(value)-set(allowed):
        raise ValueError(label+': expected mapping with keys '+', '.join(allowed))


def vector(value, count, label):
    if not isinstance(value, list) or len(value) != count or not np.isfinite(value).all():
        raise ValueError(label+f' needs {count} finite numbers')


def validate_settings(projection, tool, name):
    positive(projection['max_jump'], 'max_jump')
    for angle in ('max_incidence_angle', 'max_normal_angle'):
        positive(projection[angle], angle)
        maximum = np.pi/2 if angle == 'max_incidence_angle' else np.pi
        if projection[angle] >= maximum:
            raise ValueError(angle+' exceeds its angular range')
    if (type(projection['allow_backfaces']) is not bool or
            projection['normal_method'] not in ('interpolated', 'triangle') or
            type(projection['min_segment_points']) is not int or projection['min_segment_points'] < 2):
        raise ValueError(name+': invalid projection settings')
    if (not np.isfinite([tool['offset_z'], tool['roll']]).all() or
            tool['orientation'] not in ('surface_normal', 'pattern') or
            tool['offset_direction'] not in ('surface_normal', 'pattern_z') or
            tool['normal_constraint'] not in ('none', 'drawing_plane', 'ray_plane')):
        raise ValueError(name+': invalid tool offset/orientation')
    positive(tool['min_projected_normal'], 'tool.min_projected_normal')
    if tool['min_projected_normal'] > 1:
        raise ValueError('tool.min_projected_normal must be at most 1')


def load_config(path, program=''):
    config = yaml.safe_load(Path(path).expanduser().read_text())
    keys(config, ['version', 'bbox', 'max_waypoints', 'max_mesh_triangles', 'require_all_patterns',
                  'projection', 'tool', 'patterns', 'path_family', 'programs', 'program', 'postprocessing',
                  'shared_endpoints'], 'config')
    if config.get('shared_endpoints') is not None:
        config['shared_endpoints'] = endpoint_settings(config['shared_endpoints'])
    if config.get('version') != 1:
        raise ValueError('Expected config version: 1')
    for key, default, cap in [('max_waypoints', 100000, 1000000), ('max_mesh_triangles', 2000000, 5000000)]:
        config.setdefault(key, default)
        if type(config[key]) is not int or not 1 <= config[key] <= cap:
            raise ValueError(f'{key} must be an integer in [1,{cap}]')
    config.setdefault('require_all_patterns', True)
    if type(config['require_all_patterns']) is not bool:
        raise ValueError('require_all_patterns must be boolean')
    bbox = config.setdefault('bbox', {})
    keys(bbox, ['method', 'minimum_size'], 'bbox')
    bbox.setdefault('method', 'yaw_pca')
    bbox.setdefault('minimum_size', 1e-4)
    if bbox['method'] not in ('yaw_pca', 'pca', 'axis_aligned'):
        raise ValueError('Unsupported bbox method')
    positive(bbox['minimum_size'], 'bbox.minimum_size')
    defaults = {'projection': {'max_jump': 0.15, 'max_normal_angle': 1.0471975512,
                                'max_incidence_angle': 1.308996939, 'allow_backfaces': False,
                                'normal_method': 'interpolated', 'min_segment_points': 2},
                'tool': {'offset_z': 0.1, 'roll': 0.0, 'orientation': 'surface_normal',
                         'offset_direction': 'surface_normal', 'normal_constraint': 'none',
                         'min_projected_normal': 1e-6}}
    for name in defaults:
        current = config.setdefault(name, {})
        keys(current, defaults[name], name)
        config[name] = {**defaults[name], **current}
    validate_settings(config['projection'], config['tool'], 'config')
    if 'path_family' in config:
        if 'patterns' in config:
            raise ValueError('Specify path_family or explicit patterns, not both')
        programs = config.get('programs')
        if not isinstance(programs, dict) or not programs or len(programs) > 100:
            raise ValueError('programs must be a nonempty mapping of at most 100 named programs')
        for name, options in programs.items():
            if not isinstance(name, str) or not re.fullmatch('[A-Za-z][A-Za-z0-9_]*', name) or not isinstance(options, dict):
                raise ValueError('Each program needs an identifier and an options mapping')
        selected = program or config.get('program') or next(iter(programs))
        if selected not in programs:
            raise ValueError('Unknown program: '+str(selected))
        config['program'] = selected
        family = config['path_family']
        keys(family, ['plugin', 'parameters'], 'path_family')
        try:
            module, symbol = family['plugin'].split(':')
            plugin = getattr(importlib.import_module(module), symbol)
            if not issubclass(plugin, PathFamily) or plugin.api_version != 1:
                raise TypeError('Expected families.PathFamily API version 1')
            loaded = plugin(program_name=selected, program_options=programs[selected], **family.get('parameters', {}))
            return config, loaded
        except Exception as error:
            raise ValueError('Cannot load path family: '+str(error)) from error
    if program or any(name in config for name in ('program', 'programs')):
        raise ValueError('Program selection requires a path_family configuration')
    patterns = config.get('patterns')
    if not isinstance(patterns, list) or not patterns or len(patterns) > 100:
        raise ValueError('patterns must contain 1..100 pattern boxes')
    names, loaded = set(), []
    for item in patterns:
        keys(item, ['name', 'enabled', 'face', 'box', 'drawing', 'projection', 'tool'], 'pattern')
        name = item.get('name', '')
        if not re.fullmatch('[A-Za-z][A-Za-z0-9_]*', name) or name in names:
            raise ValueError('Pattern names must be unique identifiers')
        names.add(name)
        if type(item.get('enabled', True)) is not bool:
            raise ValueError(name+': enabled must be boolean')
        if not item.get('enabled', True):
            continue
        if item.get('face') not in FACES:
            raise ValueError(name+': face must be +/-x, +/-y or +/-z')
        box = item.setdefault('box', {})
        keys(box, ['size', 'offset', 'roll'], name+'.box')
        box.setdefault('size', [None, None, None])
        box.setdefault('offset', [0., 0., 0.1])
        box.setdefault('roll', 0.)
        vector(box['offset'], 3, name+'.box.offset')
        if not np.isfinite(box['roll']):
            raise ValueError(name+': box.roll must be finite radians')
        if not isinstance(box['size'], list) or len(box['size']) != 3:
            raise ValueError(name+': box.size needs three full dimensions or nulls')
        for size in box['size']:
            if size is not None:
                positive(size, name+'.box.size')
        for section in defaults:
            keys(item.get(section, {}), defaults[section], name+'.'+section)
            item[section] = {**config[section], **item.get(section, {})}
        validate_settings(item['projection'], item['tool'], name)
        drawing = item.get('drawing', {})
        keys(drawing, ['plugin', 'parameters'], name+'.drawing')
        try:
            module, symbol = drawing['plugin'].split(':')
            plugin = getattr(importlib.import_module(module), symbol)
            if not issubclass(plugin, Drawing) or plugin.api_version != 1:
                raise TypeError('Expected patterns.Drawing API version 1')
            loaded.append((copy.deepcopy(item), plugin(**drawing.get('parameters', {}))))
        except Exception as error:
            raise ValueError(f'Cannot load drawing {name}: {error}') from error
    if not loaded:
        raise ValueError('At least one pattern must be enabled')
    return config, loaded
