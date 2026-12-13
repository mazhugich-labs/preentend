"""Outward mirror transitions, planar geometry, provenance and bounded gap repair."""
import copy
import json
import numpy as np
import open3d as o3d
import pytest
from scipy.spatial.transform import Rotation
import yaml
from preentend_planner.engine import run_plan
from preentend_planner.postprocessing import PlanarEnvelope, load_postprocessor


TOOL = {'normal_constraint':'ray_plane', 'offset_z':.1}
SETTINGS = {'max_jump':.15}


def segment(x, z, index=0, component=0):
    points = np.column_stack((x, np.zeros(len(x)), np.broadcast_to(z, len(x))))
    normals = np.tile([0.,0.,1.], (len(x),1))
    return dict(pattern='test', stroke_index=0, segment_index=index, mesh_component=component,
                positions=(points+.1*normals).tolist(), tool_normals=normals.tolist(),
                surface_points=points.tolist(), surface_normals=normals.tolist())


def mirror_paths():
    return [segment(np.linspace(-1.,-.25,20),0.), segment(np.linspace(-.2,.2,12),.4,index=1),
            segment(np.linspace(.25,1.,20),0.,index=2)]


@pytest.mark.parametrize('reverse', [False, True])
def test_mirror_transition_is_continuous_outward_and_smooth(reverse):
    paths = mirror_paths()
    if reverse:
        paths.reverse()
        for path in paths:
            for key in ('positions','tool_normals','surface_points','surface_normals'):
                path[key].reverse()
    original = copy.deepcopy(paths)
    output, stats = PlanarEnvelope().process(paths,np.eye(3),TOOL,SETTINGS,1000)
    assert paths == original
    assert len(output) == 1 and stats['bridged_gaps'] == 2
    points, normals = np.array(output[0]['positions']), np.array(output[0]['tool_normals'])
    assert np.allclose(points[:,1],0.) and np.allclose(normals[:,1],0.)
    assert np.allclose(np.linalg.norm(normals,axis=1),1.)
    assert np.max(np.linalg.norm(np.diff(points,axis=0),axis=1)) < .03
    assert np.min(np.einsum('ij,ij->i',normals[1:],normals[:-1])) > np.cos(.2)
    assert np.max(abs(np.diff(points[:,2])/np.diff(points[:,0]))) <= 1.+1e-8
    assert np.all(np.diff(points[:,0]) < 0) if reverse else np.all(np.diff(points[:,0]) > 0)
    ordered = points[::-1] if reverse else points
    support = np.concatenate([p['surface_points'] for p in paths])
    height = np.interp(support[:,0],ordered[:,0],ordered[:,2])
    assert np.all(height >= support[:,2]+.1*np.sqrt(2)-1e-8)
    # Clearance to the captured profile, including the protrusion's side samples.
    distance = np.linalg.norm(points[:,None,:]-support[None,:,:],axis=2)
    assert distance.min() >= .1-1e-8
    for i, support_point in enumerate(output[0]['surface_points']):
        source = next(p for p in paths if p['segment_index']==output[0]['source_segment_indices'][i])
        assert support_point == source['surface_points'][output[0]['source_waypoint_indices'][i]]


@pytest.mark.parametrize('reason', ['gap','component','depth'])
def test_large_unknown_gaps_and_other_components_are_not_joined(reason):
    paths = [segment(np.linspace(-1.,-.2,10),0.),segment(np.linspace(.2,1.,10),0.,index=1)]
    if reason == 'component':
        paths[1] = segment(np.linspace(-.15,1.,20),0.,index=1,component=1)
    if reason == 'depth':
        paths[1] = segment(np.linspace(-.15,1.,20),1.,index=1)
    output, stats = PlanarEnvelope().process(paths,np.eye(3),TOOL,SETTINGS,1000)
    assert len(output) == 2 and stats['bridged_gaps'] == 0


def test_rotated_plane_and_small_jump_limit_are_preserved():
    axes = Rotation.from_euler('xyz',[.6,.2,.3]).as_matrix()
    translation = np.array([3.,4.,5.])
    paths = mirror_paths()
    for path in paths:
        for key in ('positions','surface_points'):
            path[key] = (np.array(path[key])@axes.T+translation).tolist()
        for key in ('surface_normals','tool_normals'):
            path[key] = (np.array(path[key])@axes.T).tolist()
    output, _ = PlanarEnvelope(point_spacing=.1).process(paths,axes,TOOL,{'max_jump':.01},2000)
    points = np.array(output[0]['positions'])
    assert np.allclose((points-translation)@axes[:,1],0.)
    assert np.max(np.linalg.norm(np.diff(points,axis=0),axis=1)) <= .01


def test_postprocessing_limits_and_cancellation():
    with pytest.raises(ValueError,match='max_waypoints'):
        PlanarEnvelope(point_spacing=1e-200).process(mirror_paths(),np.eye(3),TOOL,SETTINGS,100)
    def cancel():
        raise InterruptedError('cancel')
    with pytest.raises(InterruptedError):
        PlanarEnvelope().process(mirror_paths(),np.eye(3),TOOL,SETTINGS,1000,cancel)
    for tool in [dict(TOOL,normal_constraint='none'),dict(TOOL,offset_z=-.1)]:
        with pytest.raises(ValueError,match='requires'):
            PlanarEnvelope().process(mirror_paths(),np.eye(3),tool,SETTINGS,1000)


@pytest.mark.parametrize('config', [{'plugin':'builtins:dict'}, {'plugin':'missing:Class'},
                                   {'plugin':'x:y','extra':1}, {'plugin':'preentend_planner.postprocessing:PlanarEnvelope',
                                    'parameters':{'smoothing_distance':0.}}])
def test_invalid_postprocessors_are_rejected(config):
    with pytest.raises(ValueError):
        load_postprocessor(config)


@pytest.mark.parametrize('stroke_count', [1,2])
def test_connected_protrusion_projection_is_repaired_and_raw_paths_logged(tmp_path,stroke_count):
    # A body, vertical mirror walls and elevated mirror face share mesh edges.
    profile = [(-1.,0.),(-.2,0.),(-.2,.4),(.2,.4),(.2,0.),(1.,0.)]
    vertices = [[x,y,z] for y in (-.3,.3) for x,z in profile]
    triangles = [[i,i+1,i+7] for i in range(5)]+[[i,i+7,i+6] for i in range(5)]
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),o3d.utility.Vector3iVector(triangles))
    mesh_path = tmp_path/'mesh.ply'
    o3d.io.write_triangle_mesh(str(mesh_path),mesh)
    config = {'version':1, 'bbox':{'method':'axis_aligned'}, 'tool':TOOL,
        'projection':{'normal_method':'triangle'},
        'postprocessing':{'plugin':'preentend_planner.postprocessing:PlanarEnvelope'},
        'patterns':[{'name':'mirror','face':'+z','drawing':{'plugin':'preentend_planner.patterns:Polylines',
            'parameters':{'coordinates':'metres','point_spacing':.025,
                'strokes':[[[-.9,y],[.9,y]] for y in (0.,.15)[:stroke_count]]}}}]}
    cfg = tmp_path/'config.yaml'
    cfg.write_text(yaml.safe_dump(config))
    output = tmp_path/'plan'
    output.mkdir()
    manifest = run_plan({'mesh_path':str(mesh_path),'frame_id':'world','stamp':{'sec':0,'nanosec':0}},cfg,output)
    plan = json.loads((output/'trajectories.json').read_text())
    assert manifest['segment_count'] == stroke_count
    assert len(plan['raw_trajectories']) == 3*stroke_count
    assert {p['stroke_index'] for p in plan['trajectories']} == set(range(stroke_count))
    assert plan['trajectories'][0]['postprocessed']
    assert (output/'raw_tool_paths.ply').is_file()
    path = plan['trajectories'][0]
    rotations = Rotation.from_quat(path['orientations_xyzw']).as_matrix()
    assert np.allclose(rotations[:,:,2],-np.array(path['tool_normals']))
    assert np.allclose(np.linalg.det(rotations),1.)
    assert manifest['patterns'][0]['postprocessing'][0]['bridged_gaps'] == 2
    assert np.allclose(np.array(path['positions'])[:,1],0.)


def test_external_postprocessor_can_be_selected(tmp_path,monkeypatch):
    (tmp_path/'custom_processor.py').write_text(
        'from preentend_planner.postprocessing import PathPostprocessor\n'
        'class Identity(PathPostprocessor):\n'
        ' def process(self,paths,axes,tool,settings,limit,check=lambda:None):\n'
        '  return paths, {"identity":True}\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    plugin = load_postprocessor({'plugin':'custom_processor:Identity'})
    paths = mirror_paths()
    output, stats = plugin.process(paths,np.eye(3),TOOL,SETTINGS,1000)
    assert output is paths and stats['identity']
