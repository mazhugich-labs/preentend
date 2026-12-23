"""Evaluate launch actions without spawning Gazebo, controllers, or robots."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import perform_substitutions
import pytest


def load_launch(package, filename):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    spec = importlib.util.spec_from_file_location(f'{package}_test_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_for(description, **overrides):
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = perform_substitutions(context, action.default_value)
    context.launch_configurations.update(overrides)
    return context


@pytest.mark.parametrize('spec,default,expected', [
    ('ompl', '', 'ompl'), ('chomp+stomp', '', 'chomp_stomp'),
    ('ompl,refine=chomp+stomp', 'refine', 'refine')])
def test_movegroup_rviz_orchestrator_share_selected_pipeline(monkeypatch, spec, default, expected):
    module = load_launch('preentend_bringup', 'preentend.launch.py')
    description = module.generate_launch_description()
    assert any(isinstance(action, OpaqueFunction) for action in description.entities)
    context = context_for(description, planning_pipelines=spec, default_planning_pipeline=default)
    nodes, includes = [], []
    node_factory, include_factory = module.Node, module.IncludeLaunchDescription

    def node(**kwargs):
        nodes.append(kwargs)
        return node_factory(**kwargs)

    def include(*args, **kwargs):
        includes.append(dict(kwargs.get('launch_arguments', [])))
        return include_factory(*args, **kwargs)

    monkeypatch.setattr(module, 'Node', node)
    monkeypatch.setattr(module, 'IncludeLaunchDescription', include)
    actions = module._launch_setup(context)
    assert actions
    move_group = next(n for n in nodes if n['executable'] == 'move_group')['parameters'][0]
    rviz = next(n for n in nodes if n['executable'] == 'rviz2')['parameters'][3]
    assert move_group['default_planning_pipeline'] == rviz['default_planning_pipeline'] == expected
    assert move_group['planning_pipelines'] == rviz['planning_pipelines']
    for pipeline in rviz['planning_pipelines']:
        assert move_group[pipeline] == rviz[pipeline]
    if 'chomp' in spec:
        assert move_group['chomp']['ridge_factor'] == .01
    orchestrator = next(item for item in includes if 'planning_pipeline' in item)
    assert orchestrator['planning_pipeline'] == expected
    preparation = next(item for item in includes if 'planning_preparation_config' in item)
    assert preparation['planning_preparation_config'].perform(context) == context.launch_configurations[
        'planning_preparation_config']
    planner = next(item for item in includes if 'plane_slice_plan_wash_config' in item)
    assert planner['plane_slice_plan_wash_config'].perform(context) == context.launch_configurations[
        'plane_slice_plan_wash_config']


def test_invalid_chain_fails_before_creating_processes(monkeypatch):
    module = load_launch('preentend_bringup', 'preentend.launch.py')
    context = context_for(module.generate_launch_description(), planning_pipelines='stomp+chomp')
    def unexpected(**kwargs):
        pytest.fail('A node was created before planner validation')
    monkeypatch.setattr(module, 'Node', unexpected)
    with pytest.raises(ValueError, match='cannot refine'):
        module._launch_setup(context)


@pytest.mark.parametrize('pipeline', ['', 'chomp_stomp'])
def test_standalone_orchestrator_preserves_config_unless_overridden(monkeypatch, pipeline):
    module = load_launch('preentend_orchestrator', 'orchestrator.launch.py')
    context = context_for(module.generate_launch_description(), planning_pipeline=pipeline)
    captured = []
    monkeypatch.setattr(module, 'Node', lambda **kwargs: captured.append(kwargs) or kwargs)
    module._orchestrator(context)
    overrides = captured[0]['parameters'][-1]
    assert overrides['use_sim_time'] is False
    if pipeline:
        assert overrides['planning_pipeline'] == pipeline
    else:
        assert 'planning_pipeline' not in overrides
