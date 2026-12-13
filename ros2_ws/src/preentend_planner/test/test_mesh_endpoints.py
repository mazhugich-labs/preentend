"""Actual bumper contours, shared positions, measured mesh guides and broken topology."""
import json
import numpy as np
import open3d as o3d
import pytest
from scipy.spatial.transform import Rotation
import yaml
from preentend_planner.engine import run_plan
from preentend_planner.endpoints import endpoint_settings
from preentend_planner.families import MirroredLongitudinal
from preentend_planner.geometry import fit_box
from preentend_planner.mesh_endpoints import MeshSection, surface_anchors
from preentend_planner.projection import MeshProjector


def box():
    return o3d.geometry.TriangleMesh.create_box(4.,2.,1.).translate([-2.,-1.,-.5])


def config():
    return {'version':1,'bbox':{'method':'yaw_pca'},'tool':{'normal_constraint':'ray_plane'},
        'postprocessing':{'plugin':'preentend_planner.postprocessing:PlanarEnvelope'},
        'shared_endpoints':{'method':'mesh_section','extension':.6,'clearance':.1},
        'path_family':{'plugin':'preentend_planner.families:MirroredLongitudinal',
            'parameters':{'ground_plane_z':-.5,'endpoints':{'mid_plane_offset':.6,'ground_plane_offset':.7}}},
        'program':'test','programs':{'test':{'hidden_paths':1}}}


def execute(tmp_path,mesh,profile=None):
    tmp_path.mkdir(parents=True,exist_ok=True)
    path=tmp_path/'mesh.ply'
    o3d.io.write_triangle_mesh(str(path),mesh)
    cfg=tmp_path/'config.yaml'
    cfg.write_text(yaml.safe_dump(profile or config()))
    output=tmp_path/'plan'
    output.mkdir()
    manifest=run_plan({'mesh_path':str(path),'frame_id':'world','stamp':{'sec':0,'nanosec':0}},cfg,output)
    return manifest,json.loads((output/'trajectories.json').read_text())


@pytest.mark.parametrize('yaw',[0.,.4])
def test_mesh_sections_follow_bumper_faces_and_share_tool_endpoints(tmp_path,yaw):
    mesh=box().rotate(Rotation.from_euler('z',yaw).as_matrix(),center=[0.,0.,0.]).translate([3.,4.,0.])
    manifest,plan=execute(tmp_path,mesh)
    projector=MeshProjector(mesh)
    frames={b['name']:b for b in plan['pattern_boxes']}
    assert manifest['segment_count']==6
    assert (tmp_path/'plan/endpoint_surface_paths.ply').is_file()
    for path in plan['trajectories']:
        box_spec=frames[path['pattern']]
        shared=plan['shared_endpoints']['sides'][box_spec['side']]
        assert path['positions'][0]==shared['start']
        assert path['positions'][-1]==shared['end']
        axes=Rotation.from_quat(box_spec['drawing_frame']['orientation_xyzw']).as_matrix()
        origin=np.asarray(box_spec['drawing_frame']['position'])
        assert np.allclose((np.asarray(path['positions'])-origin)@axes[:,1],0.,atol=1e-6)
        for section in path['endpoint_sections'].values():
            guides=np.asarray(section['surface_points'])
            assert projector.distances(guides).max()<2e-5
            assert projector.distances(section['positions']).min()>=.1-1e-6
            assert np.allclose((guides-origin)@axes[:,1],0.,atol=1e-6)
            # The section climbs the vertical bumper face, which a Z(x) cap cannot follow.
            local=(guides-origin)@axes
            cap_x=local[0,0] if np.std(local[:3,0])<1e-6 else local[-1,0]
            cap=local[np.abs(local[:,0]-cap_x)<1e-5]
            assert np.ptp(cap[:,2])>.15
        quaternions=np.asarray(path['orientations_xyzw'])
        assert np.allclose(np.linalg.norm(quaternions,axis=1),1.)
        assert (np.einsum('ij,ij->i',quaternions[1:],quaternions[:-1])>=0.).all()
    assert all(p['maximum_extra_standoff']<=.3 for p in plan['shared_endpoints']['paths'])
    # Shared positions are now near the real bumper, rather than a fixed .6 m extension.
    fitted=plan['fitted_box']
    axes=Rotation.from_quat(fitted['orientation_xyzw']).as_matrix()
    for anchors in plan['shared_endpoints']['sides'].values():
        local=(np.array([anchors['start'],anchors['end']])-fitted['position'])@axes
        assert np.allclose(local[:,0],[-2.105,2.105],atol=1e-5)


def specs_for(mesh):
    center,axes,size=fit_box(np.asarray(mesh.vertices),'axis_aligned')
    return MirroredLongitudinal('test',{'hidden_paths':1},
        {'mid_plane_offset':.25,'ground_plane_offset':.4}).build(center,axes,size,
        {'max_jump':.15,'max_normal_angle':1.047,'allow_backfaces':False},
        {'normal_constraint':'ray_plane','offset_z':.1,'orientation':'surface_normal','roll':0.})


def test_missing_end_cap_is_rejected_instead_of_accepting_opposite_wall():
    mesh=box()
    vertices,triangles=np.asarray(mesh.vertices),np.asarray(mesh.triangles)
    remove=np.all(np.isclose(vertices[triangles][:,:,0],-2.),axis=1)
    mesh.triangles=o3d.utility.Vector3iVector(triangles[~remove])
    projector=MeshProjector(mesh)
    spec=specs_for(mesh)[0]
    with pytest.raises(ValueError,match='front/rear'):
        surface_anchors(spec,projector,endpoint_settings({'method':'mesh_section'}),lambda:None)


def test_curved_mesh_contours_and_existing_middle_profile_are_preserved(tmp_path):
    mesh=o3d.geometry.TriangleMesh.create_sphere(1.,resolution=24)
    vertices=np.asarray(mesh.vertices)
    vertices[:]*=np.array([2.,1.,.5])
    profile=config()
    _,plan=execute(tmp_path/'with_endpoints',mesh,profile)
    profile['shared_endpoints']=None
    _,original=execute(tmp_path/'without_endpoints',mesh,profile)
    projector=MeshProjector(mesh)
    prior={p['pattern']:p for p in original['trajectories']}
    for path in plan['trajectories']:
        for section in path['endpoint_sections'].values():
            assert projector.distances(section['surface_points']).max()<2e-5
            assert projector.distances(section['positions']).min()>=.1-1e-6
        original_middle=[p for p in prior[path['pattern']]['positions'] if abs(p[0])<.3]
        middle=[p for p in path['positions'] if abs(p[0])<.3]
        assert middle==original_middle


def test_disconnected_mesh_contour_has_no_synthetic_fallback():
    mesh=o3d.geometry.TriangleMesh.create_sphere(1.,resolution=16).translate([-2.,0.,.5])
    mesh+=o3d.geometry.TriangleMesh.create_sphere(1.,resolution=16).translate([2.,0.,.5])
    projector=MeshProjector(mesh)
    spec=specs_for(mesh)[0]
    options=endpoint_settings({'method':'mesh_section'})
    anchors=surface_anchors(spec,projector,options,lambda:None)
    section=MeshSection(projector,spec,options['section_tolerance'],lambda:None)
    with pytest.raises(ValueError,match='No connected mesh contour'):
        section.trace(np.asarray(anchors['start_surface']),2.,lambda:None)


def test_mesh_section_cancellation():
    mesh=box()
    projector=MeshProjector(mesh)
    spec=specs_for(mesh)[0]
    def cancel():
        raise InterruptedError('cancel')
    with pytest.raises(InterruptedError):
        MeshSection(projector,spec,1e-6,cancel)


def test_short_waypoint_budget_fails_before_large_connector_output(tmp_path):
    profile=config()
    profile['max_waypoints']=600
    profile['shared_endpoints']['point_spacing']=1e-6
    with pytest.raises(ValueError,match='max_waypoints'):
        execute(tmp_path,box(),profile)
