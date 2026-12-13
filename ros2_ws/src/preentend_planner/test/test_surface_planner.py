"""Surface geometry, box transforms, method swaps and discontinuity behavior."""
import copy
import json
from pathlib import Path
import numpy as np
import open3d as o3d
import pytest
from scipy.spatial.transform import Rotation
import yaml
from preentend_planner.config import load_config
from preentend_planner.engine import resolve_input, run_plan
from preentend_planner.geometry import FACES, fit_box, pattern_frame, rx, tool_normals
from preentend_planner.patterns import Polylines, Raster
from preentend_planner.projection import split_hits


def cube():
    return o3d.geometry.TriangleMesh.create_box(4., 2., 1.).translate([-2., -1., -0.5])


def patch(low=-1., high=1., y=0.4, z=0.):
    return o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector([[low,-y,z],[high,-y,z],[high,y,z],[low,y,z]]),
        o3d.utility.Vector3iVector([[0,1,2],[0,2,3]]))


def profile(face='+z', **tool):
    return {'version': 1, 'bbox': {'method': 'axis_aligned'},
            'projection': {'normal_method': 'triangle', 'max_jump': 0.3},
            'tool': tool,
            'patterns': [{'name': 'test', 'face': face, 'drawing': {
                'plugin': 'preentend_planner.patterns:Raster',
                'parameters': {'line_spacing': 0.3, 'point_spacing': 0.1, 'margin': 0.1}}}]}


def run(tmp_path, mesh=None, config=None, **tool):
    tmp_path.mkdir(parents=True, exist_ok=True)
    mesh_path, config_path = tmp_path/'surface.ply', tmp_path/'config.yaml'
    o3d.io.write_triangle_mesh(str(mesh_path), cube() if mesh is None else mesh)
    config_path.write_text(yaml.safe_dump(config or profile(**tool)))
    output = tmp_path/'plan'
    output.mkdir()
    manifest = run_plan({'mesh_path': str(mesh_path), 'frame_id': 'world',
                         'stamp': {'sec': 123, 'nanosec': 456}}, config_path, output)
    return manifest, json.loads((output/'trajectories.json').read_text())


@pytest.mark.parametrize('face', list(FACES))
def test_six_face_projection_and_inward_tool_z(tmp_path, face):
    manifest, plan = run(tmp_path, config=profile(face))
    normal = np.asarray(FACES[face][2])
    axis = np.argmax(abs(normal))
    coordinate = [2., 1., 0.5][axis]*normal[axis]
    assert manifest['status'] == 'succeeded'
    assert len(plan['trajectories']) > 1
    for path in plan['trajectories']:
        points, positions = np.asarray(path['surface_points']), np.asarray(path['positions'])
        normals = np.asarray(path['surface_normals'])
        assert np.allclose(points[:, axis], coordinate, atol=1e-5)
        assert np.allclose(normals, normal)
        assert np.allclose(positions, points+0.1*normal)
        rotations = Rotation.from_quat(path['orientations_xyzw']).as_matrix()
        assert np.allclose(rotations[:, :, 2], -normals)
        assert np.allclose(np.linalg.det(rotations), 1.)
    assert (tmp_path/'plan/tool_paths.ply').is_file()
    assert (tmp_path/'plan/pattern_boxes.ply').is_file()


def test_yaw_fitted_box_contains_rotated_mesh_and_preserves_up():
    rotation = Rotation.from_euler('z', 0.4).as_matrix()
    vertices = np.asarray(cube().vertices)@rotation.T+[1., 2., 3.]
    center, axes, size = fit_box(vertices)
    assert np.allclose(center, [1., 2., 3.])
    assert np.allclose(axes, rotation)
    assert np.allclose(size, [4., 2., 1.])
    assert np.all(np.abs((vertices-center)@axes) <= size/2+1e-8)


@pytest.mark.parametrize('method', ['axis_aligned', 'yaw_pca', 'pca'])
def test_box_methods_produce_right_handed_finite_fits(method):
    vertices = np.asarray(cube().vertices)@Rotation.from_euler('xyz', [.1,.2,.3]).as_matrix().T
    center, axes, size = fit_box(vertices, method)
    assert np.isclose(np.linalg.det(axes), 1.)
    assert np.all(np.abs((vertices-center)@axes) <= size/2+1e-8)


@pytest.mark.parametrize('roll', [-0.3, 0.3])
def test_pattern_box_translation_roll_and_drawing_face(roll):
    center, axes, size = fit_box(np.asarray(cube().vertices), 'axis_aligned')
    origin, rotation, dimensions, box_center = pattern_frame(center, axes, size, '+y',
        {'size': [2., .8, 1.2], 'offset': [.2, .3, .4], 'roll': roll})
    baseline = np.column_stack(([-1,0,0], [0,0,1], [0,1,0]))
    assert np.allclose(origin, [-.2, 1.4, .3])
    assert np.allclose(rotation, baseline@rx(roll))
    assert np.allclose(box_center+rotation[:,2]*dimensions[2]/2, origin)


@pytest.mark.parametrize('offset', [-0.1, 0.1])
def test_signed_surface_offsets(tmp_path, offset):
    _, plan = run(tmp_path, offset_z=offset)
    for path in plan['trajectories']:
        assert np.allclose(np.asarray(path['positions'])[:,2], .5+offset)


@pytest.mark.parametrize('roll', [-0.3, 0.3])
def test_rolled_pattern_projects_along_its_own_z_axis(tmp_path, roll):
    config = profile(offset_direction='pattern_z', offset_z=.1)
    config['patterns'][0]['box'] = {'size':[2.,.8,2.], 'offset':[0.,0.,.5], 'roll':roll}
    _, plan = run(tmp_path, config=config)
    rotation = rx(roll)
    for path in plan['trajectories']:
        points, positions = np.asarray(path['surface_points']), np.asarray(path['positions'])
        assert np.allclose(points[:,2],.5,atol=1e-5)
        assert np.allclose(positions-points,.1*rotation[:,2])
    points = np.vstack([p['surface_points'] for p in plan['trajectories']])
    assert np.isclose(points[:,1].mean(), .5*np.tan(roll), atol=1e-5)


@pytest.mark.parametrize('roll', [-0.3, 0.3])
def test_signed_tool_roll_and_fixed_orientation(tmp_path, roll):
    _, base = run(tmp_path/'base', config=profile(orientation='pattern', roll=0.))
    _, tilted = run(tmp_path/'tilted', config=profile(orientation='pattern', roll=roll))
    for first, second in zip(base['trajectories'], tilted['trajectories']):
        a = Rotation.from_quat(first['orientations_xyzw']).as_matrix()
        b = Rotation.from_quat(second['orientations_xyzw']).as_matrix()
        assert np.allclose(b, a@rx(roll))


def test_missing_surface_splits_stroke_instead_of_bridging_hole(tmp_path):
    mesh = patch(-1., -.2)+patch(.2, 1.)
    config = profile(offset_z=.05)
    config['patterns'][0]['drawing'] = {'plugin': 'preentend_planner.patterns:Polylines',
        'parameters': {'coordinates': 'metres', 'point_spacing': .025, 'strokes': [[[-.9,0],[.9,0]]]}}
    manifest, plan = run(tmp_path, mesh, config)
    assert manifest['segment_count'] == 2
    assert manifest['patterns'][0]['rejections']['no_hit'] > 0
    for path in plan['trajectories']:
        x = np.asarray(path['surface_points'])[:,0]
        assert np.all(x < -.19) or np.all(x > .19)


def test_backfaces_rejected_unless_explicitly_enabled(tmp_path):
    mesh = patch()
    mesh.triangles = o3d.utility.Vector3iVector(np.asarray(mesh.triangles)[:, ::-1])
    with pytest.raises(ValueError, match='no usable projected'):
        run(tmp_path/'reject', mesh)
    config = profile()
    config['projection']['allow_backfaces'] = True
    _, plan = run(tmp_path/'accept', mesh, config)
    assert np.allclose(plan['trajectories'][0]['surface_normals'], [0.,0.,1.])


def test_depth_bounds_prevent_accepting_a_distant_surface(tmp_path):
    config = profile()
    config['patterns'][0]['box'] = {'size': [None, None, .05]}
    with pytest.raises(ValueError, match='no usable projected'):
        run(tmp_path, patch(), config)
    manifest = json.loads((tmp_path/'plan/manifest.json').read_text())
    assert manifest['status'] == 'failed'
    assert manifest['patterns'][0]['rejections']['outside_depth'] > 0


def test_interpolated_normals_on_sphere_and_normal_offset(tmp_path):
    mesh = o3d.geometry.TriangleMesh.create_sphere(1., resolution=30)
    config = profile(offset_z=.1)
    config['projection']['normal_method'] = 'interpolated'
    config['patterns'][0]['box'] = {'size': [1.0, 1.0, 2.]}
    _, plan = run(tmp_path, mesh, config)
    for path in plan['trajectories']:
        points, normals = np.asarray(path['surface_points']), np.asarray(path['surface_normals'])
        assert np.allclose(np.linalg.norm(normals, axis=1), 1.)
        assert np.min(np.einsum('ij,ij->i', points, normals)) > .99
        assert np.allclose(np.linalg.norm(path['positions'], axis=1), 1.1, atol=.003)


@pytest.mark.parametrize('roll', [-.45, 0., .45, np.pi/2])
def test_normal_constraint_uses_each_rotated_drawing_plane(roll):
    axes = Rotation.from_euler('z', .6).as_matrix()@rx(roll)
    local = np.array([[.3, .4, np.sqrt(.75)], [-.3, -.4, np.sqrt(.75)], [0., 0., 1.]])
    original = local@axes.T
    before = original.copy()
    directions, usable = tool_normals(original, axes, 'drawing_plane', .001)
    assert np.array_equal(usable, [True, True, False])
    assert np.allclose(directions@axes[:, 2], 0.)
    assert np.allclose(directions[:2], np.array([[.6,.8,0.],[-.6,-.8,0.]])@axes.T)
    assert np.array_equal(directions[2], [0.,0.,0.])
    assert np.array_equal(original, before)


@pytest.mark.parametrize('roll', [-.35, .35])
def test_drawing_plane_normals_drive_tool_offset_and_orientation(tmp_path, roll):
    mesh = patch(y=1.)
    vertices = np.asarray(mesh.vertices)
    vertices[:, 2] = .2*vertices[:, 0]+.3*vertices[:, 1]
    config = profile(normal_constraint='drawing_plane', min_projected_normal=.001)
    config['patterns'][0]['box'] = {'size':[1.,.4,3.], 'offset':[0.,0.,.5], 'roll':roll}
    _, plan = run(tmp_path, mesh, config)
    normal = np.array([-.2,-.3,1.])/np.linalg.norm([-.2,-.3,1.])
    outward = rx(roll)[:, 2]
    expected = normal-outward*np.dot(normal, outward)
    expected /= np.linalg.norm(expected)
    for path in plan['trajectories']:
        points = np.asarray(path['surface_points'])
        directions = np.asarray(path['tool_normals'])
        assert np.allclose(points[:,2], .2*points[:,0]+.3*points[:,1], atol=1e-5)
        assert np.allclose(path['surface_normals'], normal)
        assert np.allclose(directions, expected)
        assert np.allclose(directions@outward, 0.)
        assert np.allclose(np.asarray(path['positions'])-points, .1*expected)
        rotations = Rotation.from_quat(path['orientations_xyzw']).as_matrix()
        assert np.allclose(rotations[:,:,2], -directions)
        assert np.allclose(np.linalg.det(rotations), 1.)


def test_zero_normal_projection_splits_path_without_fallback(tmp_path):
    vertices = [[x,y,z] for y in (-.3,.3) for x,z in [(-1.,.4),(-.2,0.),(.2,0.),(1.,.4)]]
    triangles = [[i,i+1,i+5] for i in range(3)]+[[i,i+5,i+4] for i in range(3)]
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                   o3d.utility.Vector3iVector(triangles))
    config = profile(normal_constraint='drawing_plane')
    config['patterns'][0]['drawing'] = {'plugin':'preentend_planner.patterns:Polylines',
        'parameters': {'coordinates':'metres','point_spacing':.05,'strokes':[[[-.9,0],[.9,0]]]}}
    manifest, plan = run(tmp_path, mesh, config)
    assert manifest['segment_count'] == 2
    assert manifest['patterns'][0]['rejections']['degenerate_projected_normal'] > 0
    assert manifest['patterns'][0]['splits']['invalid'] > 0
    for path in plan['trajectories']:
        x = np.asarray(path['surface_points'])[:,0]
        assert np.all(x < -.19) or np.all(x > .19)
        assert np.isfinite(path['orientations_xyzw']).all()


def test_fully_degenerate_drawing_plane_normals_fail_with_diagnostics(tmp_path):
    with pytest.raises(ValueError, match='degenerate_projected_normal'):
        run(tmp_path, config=profile(normal_constraint='drawing_plane'))
    manifest = json.loads((tmp_path/'plan/manifest.json').read_text())
    assert manifest['patterns'][0]['rejections']['degenerate_projected_normal'] > 0


def test_projected_normal_flip_splits_even_when_mesh_normals_are_close():
    normals = np.array([[.05,0.,np.sqrt(1-.05**2)]]*2+[[-.05,0.,np.sqrt(1-.05**2)]]*2)
    directions, valid = tool_normals(normals, np.eye(3), 'drawing_plane', .001)
    points = np.column_stack((np.arange(4)*.01, np.zeros((4,2))))
    segments, reasons = split_hits(points, normals, valid, np.zeros(4),
        {'max_normal_angle':.3, 'max_jump':.3, 'min_segment_points':2},
        points+.1*directions, directions)
    assert [segment.tolist() for segment in segments] == [[0,1],[2,3]]
    assert reasons['normal_angle'] == 1


def test_fixed_pattern_tool_does_not_require_projected_normals(tmp_path):
    _, plan = run(tmp_path, config=profile(normal_constraint='drawing_plane',
        orientation='pattern', offset_direction='pattern_z'))
    assert plan['trajectories']


@pytest.mark.parametrize('settings', [{'normal_constraint':'unknown_plane'}, {'min_projected_normal':0.},
                                    {'min_projected_normal':1.01}, {'min_projected_normal':float('nan')}])
def test_invalid_normal_constraint_settings_are_rejected(tmp_path, settings):
    path = tmp_path/'config.yaml'
    path.write_text(yaml.safe_dump(profile(**settings)))
    with pytest.raises(ValueError):
        load_config(path)


def test_tiny_spacing_is_rejected_before_unbounded_allocation():
    with pytest.raises(ValueError, match='max_waypoints'):
        Raster(line_spacing=1e-200).draw(4., 2., 1000)
    with pytest.raises(ValueError, match='max_waypoints'):
        Polylines([[[-1,0],[1,0]]], point_spacing=1e-200).draw(4.,2.,1000)


def test_normalized_polylines_and_connected_raster_are_resampled():
    stroke = Polylines([[[-1,-1],[1,1]]], point_spacing=.1).draw(2.,1.,1000)[0]
    assert np.allclose(stroke[0], [-1.,-.5])
    assert np.allclose(stroke[-1], [1.,.5])
    assert np.max(np.linalg.norm(np.diff(stroke, axis=0), axis=1)) <= .1+1e-10
    connected = Raster(line_spacing=.3, point_spacing=.1, connect_rows=True).draw(2.,1.,1000)
    assert len(connected) == 1
    assert np.max(np.linalg.norm(np.diff(connected[0], axis=0), axis=1)) <= .1+1e-10


def test_external_drawing_plugin_and_frame_metadata(tmp_path, monkeypatch):
    (tmp_path/'custom_drawing.py').write_text(
        'import numpy as np\nfrom preentend_planner.patterns import Drawing\n'
        'class Line(Drawing):\n def draw(self,width,height,limit):\n'
        '  return [np.array([[-.1,0.],[.1,0.]])]\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    config = profile()
    config['patterns'][0]['drawing'] = {'plugin': 'custom_drawing:Line'}
    _, plan = run(tmp_path/'run', config=config)
    assert len(plan['trajectories'][0]['positions']) == 2
    path = tmp_path/'run/surface.ply'
    with pytest.raises(ValueError, match='frame_id'):
        resolve_input(str(path))
    (path.parent/'manifest.json').write_text(json.dumps({'frame_id':'world', 'stamp':{'sec':9,'nanosec':0}}))
    assert resolve_input(str(path))['frame_id'] == 'world'
    with pytest.raises(ValueError, match='differs'):
        resolve_input(str(path), frame_id='camera')


def test_invalid_config_and_drawing_limits_fail_clearly(tmp_path):
    for config in [dict(profile(), unknown=True), dict(profile(), max_waypoints=0)]:
        path = tmp_path/'config.yaml'
        path.write_text(yaml.safe_dump(config))
        with pytest.raises(ValueError):
            load_config(path)
    config = profile()
    config['patterns'][0]['drawing']['parameters']['not_a_setting'] = 1
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='Cannot load drawing'):
        load_config(path)


def test_disconnected_step_surface_splits_segments(tmp_path):
    mesh = patch(-1., 0.)+patch(0., 1., z=.5)
    config = profile()
    config['patterns'][0]['drawing'] = {'plugin':'preentend_planner.patterns:Polylines',
        'parameters': {'coordinates':'metres','point_spacing':.05,'strokes':[[[-.9,0],[.9,0]]]}}
    manifest, plan = run(tmp_path, mesh, config)
    assert manifest['segment_count'] == 2
    assert all(np.max(np.linalg.norm(np.diff(path['positions'],axis=0),axis=1)) < .1
               for path in plan['trajectories'])


def test_large_normal_change_splits_a_connected_surface(tmp_path):
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector([
        [-1,-.3,0],[0,-.3,0],[1,-.3,.8],[-1,.3,0],[0,.3,0],[1,.3,.8]]),
        o3d.utility.Vector3iVector([[0,1,4],[0,4,3],[1,2,5],[1,5,4]]))
    config = profile()
    config['projection']['max_normal_angle'] = .2
    config['patterns'][0]['drawing'] = {'plugin':'preentend_planner.patterns:Polylines',
        'parameters': {'coordinates':'metres','point_spacing':.05,'strokes':[[[-.9,0],[.9,0]]]}}
    manifest, plan = run(tmp_path, mesh, config)
    assert manifest['segment_count'] == 2
    assert manifest['patterns'][0]['splits']['normal_angle'] == 1


def test_scan_input_resolves_recorded_final_mesh_and_requires_success(tmp_path):
    mesh = tmp_path/'surface.ply'
    o3d.io.write_triangle_mesh(str(mesh), cube())
    manifest = {'status':'succeeded','frame_id':'world',
                'post_processing': {'status':'succeeded','mesh_path':str(mesh)}}
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    assert resolve_input(scan_directory=str(tmp_path))['mesh_path'] == str(mesh)
    manifest['status'] = 'aborted'
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match='succeeded'):
        resolve_input(scan_directory=str(tmp_path))
