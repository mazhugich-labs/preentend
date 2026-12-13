"""Shared endpoint invariance, mirrored rolled boxes and selectable rinse programs."""
import copy
import json
import numpy as np
import open3d as o3d
import pytest
from scipy.spatial.transform import Rotation
import yaml
from preentend_planner.config import load_config
from preentend_planner.engine import run_plan
from preentend_planner.families import MirroredLongitudinal


ENDPOINTS = {'mid_plane_offset': .6, 'ground_plane_offset': .7}


def family(count=1, **parameters):
    return MirroredLongitudinal('test', {'hidden_paths':count}, ENDPOINTS,
        ground_plane_z=-.5, **parameters)


def config():
    return {'version':1, 'bbox':{'method':'axis_aligned'},
            'projection':{'normal_method':'triangle','max_jump':.2},
            'path_family':{'plugin':'preentend_planner.families:MirroredLongitudinal',
                'parameters':{'endpoints':ENDPOINTS,'ground_plane_z':-.5,'point_spacing':.05}},
            'program':'quick_rinse', 'programs':{'quick_rinse':{'hidden_paths':1},
                                               'more_paths':{'hidden_paths':3}}}


def execute(tmp_path, profile=None, program='', mesh=None):
    tmp_path.mkdir(parents=True,exist_ok=True)
    mesh = (o3d.geometry.TriangleMesh.create_box(4.,2.,1.).translate([-2.,-1.,-.5])
            if mesh is None else mesh)
    mesh_path = tmp_path/'surface.ply'
    o3d.io.write_triangle_mesh(str(mesh_path),mesh)
    cfg = tmp_path/'programs.yaml'
    cfg.write_text(yaml.safe_dump(profile or config()))
    output = tmp_path/'plan'
    output.mkdir()
    events = []
    manifest = run_plan({'mesh_path':str(mesh_path),'frame_id':'world','stamp':{'sec':1,'nanosec':0}},
                         cfg,output,events.append,program=program)
    return manifest,json.loads((output/'trajectories.json').read_text()),events


@pytest.mark.parametrize('count,angles', [(0,[0,90]),(1,[0,45,90]),(2,[0,30,60,90]),(3,[0,22.5,45,67.5,90])])
def test_hidden_path_count_uses_equal_intervals_and_preserves_end_angles(count,angles):
    generated = family(count).build(np.zeros(3),np.eye(3),np.array([4.,2.,1.]),{}, {})
    assert len(generated) == 2*len(angles)
    assert np.allclose([p.metadata['angle_from_ground'] for p in generated[:len(angles)]],np.radians(angles))
    assert [p.metadata['role'] for p in generated[:len(angles)]] == ['start']+['hidden']*count+['end']


def test_source_endpoints_are_exact_bbox_length_with_mid_and_ground_offsets():
    center, size = np.array([3.,4.,5.]), np.array([6.,2.,1.])
    axes = Rotation.from_euler('z',.35).as_matrix()
    generated = family().build(center,axes,size,{}, {})
    for spec in generated:
        source = np.asarray(spec.metadata['source_line'])
        local = (source-center)@axes
        offsets = spec.metadata['offsets']
        sign = 1 if spec.metadata['side']=='left' else -1
        assert np.allclose(local[:,0],[-3.,3.])
        assert np.allclose(local[:,1],sign*offsets['mid_plane_offset'])
        assert np.allclose(source[:,2],-.5+offsets['ground_plane_offset'])
        assert np.allclose(spec.metadata['source_line_ground'],
                           [[-3.,sign*offsets['mid_plane_offset'],offsets['ground_plane_offset']],
                            [3.,sign*offsets['mid_plane_offset'],offsets['ground_plane_offset']]])


def test_mirrors_sources_casting_axes_and_boxes_without_improper_rotations():
    generated = family().build(np.zeros(3),np.eye(3),np.array([4.,2.,1.]),{}, {})
    reflection = np.diag([1.,-1.,1.])
    for left,right in zip(generated[:3],generated[3:]):
        assert np.allclose(right.metadata['source_line'],np.asarray(left.metadata['source_line'])@reflection)
        assert np.allclose(right.origin,reflection@left.origin)
        assert np.allclose(right.box_center,reflection@left.box_center)
        assert np.allclose(right.rotation[:,2],reflection@left.rotation[:,2])
        assert np.isclose(np.linalg.det(left.rotation),1.)
        assert np.isclose(np.linalg.det(right.rotation),1.)
        assert right.metadata['fitted_box_roll'] == -left.metadata['fitted_box_roll']


def test_source_drawing_is_unchanged_while_casting_origins_move_outside():
    generated = family().build(np.zeros(3),np.eye(3),np.array([4.,2.,1.]),{}, {})
    for spec in generated:
        normal = spec.rotation[:,2]
        source = np.asarray(spec.metadata['source_line'])
        drawn = spec.origin+spec.drawing.draw(*spec.dimensions[:2],1000)[0]@spec.rotation[:,:2].T
        assert np.allclose(drawn[[0,-1]], source)
        casting = drawn+normal*spec.projection_shift
        shift = casting[[0,-1]]-source
        assert np.allclose(np.cross(shift,normal),0.)
        assert np.allclose(shift@normal,spec.metadata['projection_shift'])
        assert spec.metadata['projection_shift'] >= 0


def test_shared_first_and_last_source_paths_and_boxes_do_not_change_between_programs():
    first = family(1).build(np.zeros(3),np.eye(3),np.array([4.,2.,1.]),{}, {})
    other = family(5).build(np.zeros(3),np.eye(3),np.array([4.,2.,1.]),{}, {})
    for name in ('left_start','left_end','right_start','right_end'):
        a = next(p for p in first if p.name==name)
        b = next(p for p in other if p.name==name)
        assert np.array_equal(a.origin,b.origin)
        assert np.array_equal(a.rotation,b.rotation)
        assert np.array_equal(a.dimensions,b.dimensions)
        assert a.metadata['source_line'] == b.metadata['source_line']


@pytest.mark.parametrize('count', [0,1,3,7])
def test_every_roll_has_identical_global_source_and_drawing_endpoints(count):
    center = np.array([3.,-4.,2.])
    axes = Rotation.from_euler('z',.6).as_matrix()
    generated = family(count).build(center,axes,np.array([4.,2.,1.]),{}, {})
    for side in ('left','right'):
        group = [p for p in generated if p.metadata['side']==side]
        reference = np.asarray(group[0].metadata['source_line'])
        for spec in group:
            assert np.array_equal(spec.metadata['source_line'],reference)
            drawing = spec.origin+spec.drawing.draw(*spec.dimensions[:2],1000)[0]@spec.rotation[:,:2].T
            assert np.array_equal(drawing[[0,-1]],reference)
            assert spec.metadata['offsets']==ENDPOINTS


def test_quick_rinse_projects_six_sources_and_follows_normals(tmp_path):
    manifest,plan,events = execute(tmp_path)
    assert manifest['program']=='quick_rinse'
    assert manifest['source_path_count']==6
    assert len(plan['pattern_boxes'])==6
    assert manifest['segment_count']==6
    assert plan['program']=='quick_rinse'
    assert all(e['total_patterns']==6 for e in events)
    for path in plan['trajectories']:
        normal = np.asarray(path['surface_normals'])
        rotations = Rotation.from_quat(path['orientations_xyzw']).as_matrix()
        assert np.allclose(rotations[:,:,2],-normal)
        assert np.allclose(np.asarray(path['positions'])-np.asarray(path['surface_points']),.1*normal)
    assert (tmp_path/'plan/source_paths.ply').is_file()


@pytest.mark.parametrize('align', [False,True])
def test_projected_shared_paths_are_invariant_when_only_the_program_changes(tmp_path,align):
    profile = config()
    if align:
        profile['tool'] = {'normal_constraint':'ray_plane'}
        profile['postprocessing'] = {'plugin':'preentend_planner.postprocessing:PlanarEnvelope'}
        profile['shared_endpoints'] = {}
    _,first,_ = execute(tmp_path/'first',profile)
    manifest,other,_ = execute(tmp_path/'other',profile,program='more_paths')
    assert manifest['source_path_count']==10
    assert manifest['config']['program']=='more_paths'
    for name in ('left_start','left_end','right_start','right_end'):
        a = [p for p in first['trajectories'] if p['pattern']==name]
        b = [p for p in other['trajectories'] if p['pattern']==name]
        assert len(a)==len(b)
        for pa,pb in zip(a,b):
            assert np.allclose(pa['positions'],pb['positions'])
            assert np.allclose(pa['orientations_xyzw'],pb['orientations_xyzw'])


@pytest.mark.parametrize('value', [-1,1.5,True,129])
def test_invalid_hidden_count_is_rejected(value):
    with pytest.raises(ValueError,match='hidden_paths'):
        family(value)


def test_program_cannot_override_the_shared_endpoint_definitions(tmp_path):
    profile = config()
    profile['programs']['quick_rinse']['endpoints'] = ENDPOINTS
    path = tmp_path/'config.yaml'
    path.write_text(yaml.safe_dump(profile))
    with pytest.raises(ValueError,match='only hidden_paths'):
        load_config(path)


def test_ray_plane_constraint_preserves_path_planes_and_horizontal_end_paths(tmp_path):
    profile = config()
    profile['tool'] = {'normal_constraint':'ray_plane', 'offset_z':.1}
    manifest, plan, _ = execute(tmp_path, profile)
    frames = {p['name']:p for p in plan['pattern_boxes']}
    assert all(p['rejections']['degenerate_projected_normal'] == 0 for p in manifest['patterns'])
    assert {p['pattern'] for p in plan['trajectories']} == set(frames)
    for path in plan['trajectories']:
        spec = frames[path['pattern']]
        origin = np.asarray(spec['drawing_frame']['position'])
        axes = Rotation.from_quat(spec['drawing_frame']['orientation_xyzw']).as_matrix()
        positions, points = np.asarray(path['positions']), np.asarray(path['surface_points'])
        directions = np.asarray(path['tool_normals'])
        assert np.allclose((points-origin)@axes[:,1], 0., atol=1e-6)
        assert np.allclose((positions-origin)@axes[:,1], 0., atol=1e-6)
        assert np.allclose(directions@axes[:,1], 0.)
        assert np.allclose(positions-points, .1*directions)
        assert np.allclose(Rotation.from_quat(path['orientations_xyzw']).as_matrix()[:,:,2], -directions)
        if spec['role'] == 'end':
            assert np.allclose(positions[:,2], -.5+ENDPOINTS['ground_plane_offset'])


@pytest.mark.parametrize('yaw,hidden', [(0.,1),(.4,3)])
def test_final_tool_endpoints_are_shared_per_side_and_remain_planar(tmp_path,yaw,hidden):
    profile = config()
    profile['bbox']['method'] = 'yaw_pca'
    profile['programs']['quick_rinse']['hidden_paths'] = hidden
    profile['tool'] = {'normal_constraint':'ray_plane'}
    profile['postprocessing'] = {'plugin':'preentend_planner.postprocessing:PlanarEnvelope'}
    profile['shared_endpoints'] = {'extension':.6,'clearance':.1}
    mesh = o3d.geometry.TriangleMesh.create_box(4.,2.,1.).translate([-2.,-1.,-.5])
    mesh.rotate(Rotation.from_euler('z',yaw).as_matrix(),center=[0.,0.,0.]).translate([3.,4.,0.])
    manifest, plan, _ = execute(tmp_path,profile,mesh=mesh)
    specs = {p['name']:p for p in plan['pattern_boxes']}
    assert manifest['segment_count'] == 2*(hidden+2)
    assert manifest['waypoint_count'] == sum(len(p['positions']) for p in plan['trajectories'])
    for path in plan['trajectories']:
        box = specs[path['pattern']]
        shared = plan['shared_endpoints']['sides'][box['side']]
        assert path['positions'][0] == shared['start']
        assert path['positions'][-1] == shared['end']
        origin = np.asarray(box['drawing_frame']['position'])
        axes = Rotation.from_quat(box['drawing_frame']['orientation_xyzw']).as_matrix()
        positions = np.asarray(path['positions'])
        assert np.allclose((positions-origin)@axes[:,1],0.,atol=1e-6)
        assert np.max(np.linalg.norm(np.diff(positions,axis=0),axis=1)) <= .15
        assert len(path['inferred']) == len(positions) == len(path['surface_points'])
        assert np.allclose(np.linalg.norm(path['orientations_xyzw'],axis=1),1.)
        assert np.allclose(np.linalg.norm(path['tool_normals'],axis=1),1.)
        if box['role'] == 'end':
            assert np.allclose(positions[:,2],.2)
    assert plan['shared_endpoints']['sides']['left'] != plan['shared_endpoints']['sides']['right']
    fitted = plan['fitted_box']
    axes = Rotation.from_quat(fitted['orientation_xyzw']).as_matrix()
    for endpoints in plan['shared_endpoints']['sides'].values():
        local = (np.array([endpoints['start'],endpoints['end']])-fitted['position'])@axes
        assert np.allclose(local[:,0],[-2.6,2.6])
    assert all(p['minimum_checked_mesh_clearance'] >= .1 for p in manifest['shared_endpoints']['paths'])


def test_unknown_program_mixed_modes_and_tilted_ground_frame_are_rejected(tmp_path):
    path = tmp_path/'config.yaml'
    path.write_text(yaml.safe_dump(config()))
    with pytest.raises(ValueError,match='Unknown program'):
        load_config(path,'missing')
    profile = config()
    profile['patterns'] = []
    path.write_text(yaml.safe_dump(profile))
    with pytest.raises(ValueError,match='not both'):
        load_config(path)
    with pytest.raises(ValueError,match='upright'):
        family().build(np.zeros(3),Rotation.from_euler('x',.1).as_matrix(),np.array([4.,2.,1.]),{}, {})
