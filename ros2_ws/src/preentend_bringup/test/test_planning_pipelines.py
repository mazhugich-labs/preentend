"""Validate composition and the installed planners' namespace/seed constraints."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

from preentend_bringup.planning_pipelines import compose_planning_pipelines, validate_planner_plugins


@pytest.fixture
def presets():
    return Path(get_package_share_directory('preentend_moveit_config')) / 'config'


def test_single_default(presets):
    params = compose_planning_pipelines('ompl', presets)
    assert params['planning_pipelines'] == ['ompl']
    assert params['default_planning_pipeline'] == 'ompl'
    assert params['ompl']['planning_plugins'] == ['ompl_interface/OMPLPlanner']
    validate_planner_plugins(params)


def test_multiple_pipelines_and_chomp_stomp_chain(presets):
    params = compose_planning_pipelines('ompl, chomp, refine = chomp + stomp', presets, 'refine')
    assert params['planning_pipelines'] == ['ompl', 'chomp', 'refine']
    assert params['default_planning_pipeline'] == 'refine'
    chain = params['refine']
    assert chain['planning_plugins'] == ['chomp_interface/CHOMPPlanner', 'stomp_moveit/StompPlanner']
    assert chain['stomp_moveit']['num_iterations'] == 100
    assert params['chomp']['ridge_factor'] == chain['ridge_factor'] == .01
    assert len(chain['request_adapters']) == 4
    assert len(chain['response_adapters']) == 3
    validate_planner_plugins(params)


def test_auto_chain_id_default_and_fixed_chomp_namespace(presets):
    params = compose_planning_pipelines('chomp+stomp', presets)
    assert params['planning_pipelines'] == ['chomp_stomp']
    assert params['default_planning_pipeline'] == 'chomp_stomp'
    assert params['chomp']['max_iterations'] == 200
    assert 'planning_plugins' not in params['chomp']


def test_ompl_stomp_preserves_ompl_planner_configs(presets):
    params = compose_planning_pipelines('ompl+stomp,stomp', presets)
    assert params['default_planning_pipeline'] == 'ompl_stomp'
    assert 'robot_1' in params['ompl_stomp']
    assert 'RRTConnectkConfigDefault' in params['ompl_stomp']['planner_configs']
    assert params['ompl_stomp']['stomp_moveit'] == params['stomp']['stomp_moveit']


def test_loaded_ompl_is_default_even_if_not_first(presets):
    params = compose_planning_pipelines('stomp,ompl', presets)
    assert params['default_planning_pipeline'] == 'ompl'


@pytest.mark.parametrize('spec,default', [
    ('', ''), (' ', ''), (',ompl', ''), ('ompl,', ''), ('ompl,,stomp', ''),
    ('ompl,ompl', ''), ('chomp+stomp,chomp_stomp=stomp', ''),
    ('bad=name=ompl', ''), ('=ompl', ''), ('alias=', ''), ('ompl+', ''),
    ('../ompl', ''), ('alias=../chomp', ''), ('1bad=ompl', ''),
    ('robot_description=ompl', ''), ('planning_pipelines=stomp', ''),
    ('ompl', 'stomp'), ('chomp+chomp', ''), ('stomp+stomp', ''),
    ('ompl+chomp', ''), ('stomp+chomp', ''), ('chomp+ompl', ''), ('chomp=stomp', ''),
])
def test_invalid_combinations(presets, spec, default):
    with pytest.raises(ValueError):
        compose_planning_pipelines(spec, presets, default)


def test_optional_trajopt_is_not_silently_discovered(presets):
    assert (presets / 'optional/trajopt_planning.yaml').is_file()
    with pytest.raises(ValueError, match='TrajOpt'):
        compose_planning_pipelines('trajopt', presets)


def test_custom_presets_deep_merge_and_adapter_boundaries(tmp_path):
    first = {'planning_plugins': ['ompl_interface/OMPLPlanner'],
             'request_adapters': ['first/request'], 'response_adapters': ['first/response'],
             'nested': {'keep': 1, 'replace': 1}, 'totg': {'path_tolerance': .001}}
    second = {'planning_plugins': ['stomp_moveit/StompPlanner'],
              'request_adapters': ['second/request'], 'response_adapters': ['second/response'],
              'nested': {'replace': 2, 'added': 3}, 'totg': {'resample_dt': .02}}
    for name, value in [('initial', first), ('refine', second)]:
        (tmp_path / f'{name}_planning.yaml').write_text(yaml.safe_dump(value))
    chain = compose_planning_pipelines('initial+refine', tmp_path)['initial_refine']
    assert chain['nested'] == {'keep': 1, 'replace': 2, 'added': 3}
    assert chain['totg'] == {'path_tolerance': .001, 'resample_dt': .02}
    assert chain['request_adapters'] == ['first/request']
    assert chain['response_adapters'] == ['second/response']


@pytest.mark.parametrize('contents', [None, [], {'planning_plugins': 'bad'},
    {'planning_plugins': []}, {'planning_plugins': ['one', 'two']},
    {'planning_plugins': ['one'], 'request_adapters': 'bad', 'response_adapters': ['response']}])
def test_malformed_preset(tmp_path, contents):
    (tmp_path / 'bad_planning.yaml').write_text(yaml.safe_dump(contents))
    with pytest.raises(ValueError):
        compose_planning_pipelines('bad', tmp_path)


def test_conflicting_chomp_presets_rejected(presets, tmp_path):
    original = yaml.safe_load((presets / 'chomp_planning.yaml').read_text())
    modified = {**original, 'ridge_factor': .03}
    for name, data in [('one', original), ('two', modified)]:
        (tmp_path / f'{name}_planning.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='fixed global namespace'):
        compose_planning_pipelines('one,two+stomp', tmp_path)


def test_unavailable_plugin_rejected():
    with pytest.raises(ValueError, match='Unavailable MoveIt planner plugins'):
        validate_planner_plugins({'planning_pipelines': ['missing'], 'missing': {
            'planning_plugins': ['preentend_test/DoesNotExist']}})


def test_kinematics_manifest_does_not_break_planner_discovery(monkeypatch, tmp_path):
    import ament_index_python.resources as resources
    (tmp_path / 'ik.xml').write_text('<library><class type="IK<Template>" '
                                   'base_class_type="kinematics::KinematicsBase"/></library>')
    (tmp_path / 'planner.xml').write_text('<library><class name="test/Planner" '
                                        'base_class_type="planning_interface::PlannerManager"/></library>')
    monkeypatch.setattr(resources, 'get_resources', lambda _: {'test_package': str(tmp_path)})
    monkeypatch.setattr(resources, 'get_resource', lambda *args: ('ik.xml\nplanner.xml', str(tmp_path)))
    validate_planner_plugins({'planning_pipelines': ['test'], 'test': {
        'planning_plugins': ['test/Planner']}})
