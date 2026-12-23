"""Compose MoveIt planner chains from installed per-planner YAML presets."""

from copy import deepcopy
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml

_CHOMP = 'chomp_interface/CHOMPPlanner'
_STOMP = 'stomp_moveit/StompPlanner'
_COMMON = {'planning_plugins', 'request_adapters', 'response_adapters', 'totg', 'progress_topic'}
_RESERVED = {'planning_pipelines', 'default_planning_pipeline', 'robot_description',
             'robot_description_semantic', 'robot_description_kinematics',
             'robot_description_planning', 'trajectory_execution', 'planning_scene_monitor', 'sensors'}
_NAME = re.compile(r'[A-Za-z][A-Za-z0-9_]*')


def _merge(destination, source):
    for key, value in source.items():
        if isinstance(value, dict) and isinstance(destination.get(key), dict):
            _merge(destination[key], value)
        else:
            destination[key] = deepcopy(value)


def compose_planning_pipelines(specification, config_directory, default_pipeline=''):
    """Return MoveIt parameters for CSV entries ``[alias=]stage[+stage]``.

    STOMP is the installed downstream planner that consumes MoveIt's seed
    trajectory. CHOMP settings must additionally live at the fixed ``chomp``
    namespace because MoveIt 2.12's CHOMP interface ignores its pipeline namespace.
    """
    if not specification.strip():
        raise ValueError('planning_pipelines must contain at least one pipeline')
    directory = Path(config_directory).expanduser()
    result = {'planning_pipelines': []}
    chomp_settings = None
    for entry in specification.split(','):
        entry = entry.strip()
        if not entry or entry.count('=') > 1:
            raise ValueError(f'Invalid planning pipeline entry: {entry!r}')
        alias, separator, stages = entry.partition('=')
        stages = stages if separator else alias
        names = [name.strip() for name in stages.split('+')]
        pipeline_id = alias.strip() if separator else '_'.join(names)
        if not _NAME.fullmatch(pipeline_id) or pipeline_id in _RESERVED:
            raise ValueError(f'Invalid or reserved pipeline ID: {pipeline_id!r}')
        if pipeline_id in result['planning_pipelines']:
            raise ValueError(f'Duplicate pipeline ID: {pipeline_id}')
        presets, plugins = [], []
        for name in names:
            if not _NAME.fullmatch(name):
                raise ValueError(f'Invalid planner preset name: {name!r}')
            path = directory / f'{name}_planning.yaml'
            if not path.is_file():
                hint = (' TrajOpt requires a compatible ROS 2 plugin and an adapted preset '
                        'in planning_config_dir.' if name == 'trajopt' else '')
                raise ValueError(f'Planner preset not found: {path}.{hint}')
            with path.open() as stream:
                preset = yaml.safe_load(stream)
            if not isinstance(preset, dict):
                raise ValueError(f'Planner preset must be a YAML mapping: {path}')
            declared = preset.get('planning_plugins')
            if (not isinstance(declared, list) or len(declared) != 1 or
                    not isinstance(declared[0], str) or not declared[0].strip()):
                raise ValueError(f'Preset must declare exactly one planning_plugins entry: {path}')
            plugin = declared[0]
            if plugin in plugins:
                raise ValueError(f'Planner plugin occurs twice in pipeline {pipeline_id}: {plugin}')
            if plugins and plugin != _STOMP:
                raise ValueError(f'{plugin} cannot refine a seed trajectory in this MoveIt version. '
                                 'Use chomp+stomp or ompl+stomp; only STOMP is supported downstream.')
            for field in ('request_adapters', 'response_adapters'):
                values = preset.get(field)
                if not isinstance(values, list) or not values or not all(isinstance(v, str) and v for v in values):
                    raise ValueError(f'{field} must be a nonempty string list: {path}')
            if plugin == _CHOMP:
                settings = {key: deepcopy(value) for key, value in preset.items() if key not in _COMMON}
                if chomp_settings is not None and settings != chomp_settings:
                    raise ValueError('CHOMP uses a fixed global namespace; all loaded CHOMP presets '
                                     'must have identical optimizer settings')
                chomp_settings = settings
            presets.append(preset)
            plugins.append(plugin)
        if pipeline_id == 'chomp' and plugins[0] != _CHOMP:
            raise ValueError('The chomp pipeline ID is reserved for a CHOMP-first pipeline')
        combined = {}
        for preset in presets:
            _merge(combined, preset)
        combined['planning_plugins'] = plugins
        # Preprocess once before the first planner; retime/validate/display once at the end.
        combined['request_adapters'] = deepcopy(presets[0]['request_adapters'])
        combined['response_adapters'] = deepcopy(presets[-1]['response_adapters'])
        result[pipeline_id] = combined
        result['planning_pipelines'].append(pipeline_id)
    default_pipeline = default_pipeline.strip()
    if not default_pipeline:
        default_pipeline = 'ompl' if 'ompl' in result['planning_pipelines'] else result['planning_pipelines'][0]
    if default_pipeline not in result['planning_pipelines']:
        raise ValueError(f'default_planning_pipeline {default_pipeline!r} is not a loaded pipeline ID: '
                         f'{result["planning_pipelines"]}')
    result['default_planning_pipeline'] = default_pipeline
    if chomp_settings is not None:
        result.setdefault('chomp', {}).update(chomp_settings)
    return result


def validate_planner_plugins(parameters):
    """Reject unavailable plugin exports before starting Gazebo or controllers."""
    from ament_index_python.resources import get_resource, get_resources

    resource_type = 'moveit_core__pluginlib__plugin'
    available = set()
    for package in get_resources(resource_type):
        content, prefix = get_resource(resource_type, package)
        for relative_path in content.splitlines():
            if not relative_path.strip():
                continue
            text = (Path(prefix) / relative_path.strip()).read_text()
            # The same resource type also lists kinematics exports. Some bundled
            # IK descriptions have unescaped C++ template types; do not parse
            # unrelated manifests with a stricter XML reader than pluginlib's.
            if 'planning_interface::PlannerManager' not in text:
                continue
            root = ET.fromstring(text)
            for element in root.iter('class'):
                if element.get('base_class_type') == 'planning_interface::PlannerManager':
                    available.add(element.get('name') or element.get('type'))
    required = {plugin for pipeline in parameters['planning_pipelines']
                for plugin in parameters[pipeline]['planning_plugins']}
    missing = required - available
    if missing:
        raise ValueError(f'Unavailable MoveIt planner plugins: {sorted(missing)}. '
                         f'Installed planner exports: {sorted(available)}')
