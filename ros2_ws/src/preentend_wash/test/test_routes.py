import copy
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from preentend_wash.routes import merge_routes,apply_axial_rotations,pass_ranges
from preentend_wash.trajectory import combine,seconds,duration
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


def plan():
    result=dict(frame_id='base_link',stamp={'sec':1,'nanosec':0},program='test',pattern_boxes=[],trajectories=[])
    for side,sign in [('left',1),('right',-1)]:
        for role,angle in [('start',0.),('hidden',np.pi/4),('end',np.pi/2)]:
            name=side+'_'+role
            result['pattern_boxes'].append(dict(name=name,family='mirrored_longitudinal',side=side,angle_from_ground=angle))
            result['trajectories'].append(dict(pattern=name,stroke_index=0,segment_index=0,
                positions=[[-1.,sign*.5,.4],[0.,sign*(.5+.2*np.sin(angle)),.4+.3*np.cos(angle)],[1.,sign*.5,.4]],
                orientations_xyzw=np.tile(Rotation.from_euler('x',sign*angle).as_quat(),(3,1)).tolist()))
    return result


def test_order_front_start_serpentine_and_synchronization():
    source=plan(); before=copy.deepcopy(source)
    output=merge_routes(source)
    assert source==before
    assert len(output['trajectories'])==2
    assert len(output['trajectories'][0]['positions'])==len(output['trajectories'][1]['positions'])
    for route,side in zip(output['trajectories'],['left','right']):
        wash=[p for p in route['phases'] if p['kind']=='wash']
        assert [p['pattern'] for p in wash]==[side+'_end',side+'_hidden',side+'_start']
        assert [route['positions'][p['start']][0] for p in wash]==[-1.,1.,-1.]
        assert [route['positions'][p['end']][0] for p in wash]==[1.,-1.,1.]
        for phase in route['phases']:
            if phase['kind']=='turn':
                points=np.array(route['positions'][phase['start']:phase['end']+1])
                assert np.all(points==points[0])
        positions=np.array(route['positions']); q=np.array(route['orientations_xyzw'])
        assert np.linalg.norm(np.diff(positions,axis=0),axis=1).max()<=.02+1e-8
        assert (Rotation.from_quat(q[:-1]).inv()*Rotation.from_quat(q[1:])).magnitude().max()<=.05+1e-8
        assert np.allclose(np.linalg.norm(q,axis=1),1.)
        assert (np.einsum('ij,ij->i',q[1:],q[:-1])>=0.).all()


def test_front_can_be_other_endpoint_and_sides_can_be_swapped():
    result=merge_routes(plan(),robot_sides=('right','left'),front='end')
    assert result['trajectories'][0]['positions'][0]==[1.,-.5,.4]
    assert result['trajectories'][1]['positions'][0]==[1.,.5,.4]


def test_tcp_mount_correction_aligns_actual_spray_axis_with_planned_normal():
    original=merge_routes(plan())
    corrected=merge_routes(plan(),tcp_rotation=(0.,-np.pi/2,0.))
    for a,b in zip(original['trajectories'],corrected['trajectories']):
        assert a['positions']==b['positions']
        planned=Rotation.from_quat(a['orientations_xyzw']).as_matrix()
        actual=Rotation.from_quat(b['orientations_xyzw']).as_matrix()
        assert np.allclose(actual[:,:,0],planned[:,:,2])


@pytest.mark.parametrize('kind',['split','gap','missing_side','phase_mismatch','invalid_quaternion'])
def test_unmergeable_plans_are_rejected(kind):
    source=plan()
    if kind=='split': source['trajectories'].append(copy.deepcopy(source['trajectories'][0]))
    if kind=='gap': source['trajectories'][1]['positions'][-1][0]+=.1
    if kind=='missing_side': source['trajectories']=[p for p in source['trajectories'] if p['pattern'].startswith('left')]
    if kind=='phase_mismatch': source['pattern_boxes'][3]['angle_from_ground']=.1
    if kind=='invalid_quaternion': source['trajectories'][0]['orientations_xyzw'][0]=[0.,0.,0.,0.]
    with pytest.raises(ValueError): merge_routes(source)


def test_sampling_budget_and_cancellation():
    with pytest.raises(ValueError,match='max_waypoints'): merge_routes(plan(),limit=10)
    def cancel(): raise InterruptedError('stop')
    with pytest.raises(InterruptedError): merge_routes(plan(),check=cancel)


def trajectory(names,values,times):
    result=RobotTrajectory(); result.joint_trajectory.joint_names=names
    result.joint_trajectory.points=[JointTrajectoryPoint(positions=list(map(float,p)),velocities=[0.]*len(p),
        accelerations=[0.]*len(p),time_from_start=duration(float(t))) for p,t in zip(values,times)]
    return result


def test_approach_and_wash_join_with_reordered_joints_and_hold():
    approach=trajectory(['b','a'],[[0,0],[1,2]],[0,1])
    wash=trajectory(['a','b'],[[2,1],[3,2]],[0,2])
    result=combine(approach,wash)
    assert result.joint_trajectory.joint_names==['b','a']
    assert [p.positions.tolist() if hasattr(p.positions,'tolist') else list(p.positions) for p in result.joint_trajectory.points]==[[0,0],[1,2],[1,2],[2,3]]
    assert [seconds(p.time_from_start) for p in result.joint_trajectory.points]==[0,1,1.25,3.25]
    for point in result.joint_trajectory.points[1:3]:
        assert list(point.velocities)==[0.,0.] and list(point.accelerations)==[0.,0.]


@pytest.mark.parametrize('kind',['joints','position','time'])
def test_invalid_approach_wash_join_is_rejected(kind):
    approach=trajectory(['a','b'],[[0,0],[1,2]],[0,1])
    wash=trajectory(['a','b'],[[1,2],[2,3]],[0,1])
    if kind=='joints': wash.joint_trajectory.joint_names=['c','d']
    if kind=='position': wash.joint_trajectory.points[0].positions=[2.,2.]
    if kind=='time': wash.joint_trajectory.points[1].time_from_start=duration(0.)
    with pytest.raises(ValueError): combine(approach,wash)


@pytest.mark.parametrize('mount',[(0.,0.,0.),(0.,-np.pi/2,0.),(.3,-.4,.2)])
def test_ik_axial_freedom_preserves_positions_and_surface_normal(mount):
    routes=merge_routes(plan(),tcp_rotation=mount)
    before=copy.deepcopy(routes)
    n=routes['waypoint_count']
    angles=[np.linspace(-2.,2.,n),np.linspace(3.,-3.,n)]
    result=apply_axial_rotations(routes,angles,mount)
    axis=Rotation.from_euler('xyz',mount).inv().apply([0.,0.,1.])
    assert routes==before
    for a,b,rolls in zip(routes['trajectories'],result['trajectories'],angles):
        assert a['positions']==b['positions']
        original=Rotation.from_quat(a['orientations_xyzw'])
        actual=Rotation.from_quat(b['orientations_xyzw'])
        assert np.allclose(original.apply(axis),actual.apply(axis))
        relative=original.inv()*actual
        expected=Rotation.from_rotvec(rolls[:,None]*axis)
        assert np.max((relative.inv()*expected).magnitude())<1e-10
        q=np.array(b['orientations_xyzw'])
        assert np.allclose(np.linalg.norm(q,axis=1),1.)
        assert np.all(np.einsum('ij,ij->i',q[1:],q[:-1])>=0.)


@pytest.mark.parametrize('bad',['missing_arm','length','nonfinite'])
def test_invalid_native_axial_rotations_are_rejected(bad):
    routes=merge_routes(plan())
    rotations=[np.zeros(routes['waypoint_count']),np.zeros(routes['waypoint_count'])]
    if bad=='missing_arm': rotations.pop()
    if bad=='length': rotations[0]=rotations[0][:-1]
    if bad=='nonfinite': rotations[1][0]=np.nan
    with pytest.raises(ValueError): apply_axial_rotations(routes,rotations,(0.,0.,0.))


def test_pass_ranges_exclude_cartesian_orientation_transfers():
    routes=merge_routes(plan())
    ranges=pass_ranges(routes)
    assert len(ranges)==3
    assert ranges==[(p['start'],p['end']) for p in routes['trajectories'][0]['phases'] if p['kind']=='wash']
    assert pass_ranges(routes,False)==[(0,routes['waypoint_count']-1)]
    assert all(a[1]<b[0] for a,b in zip(ranges,ranges[1:]))


@pytest.mark.parametrize('front',['start','end'])
@pytest.mark.parametrize('mount',[(0.,0.,0.),(0.,-np.pi/2,0.),(.3,-.4,.2)])
def test_signed_tcp_y_follows_each_pass_after_reversal(front,mount):
    from preentend_wash.routes import path_tangents
    source=plan(); before=copy.deepcopy(source)
    result=merge_routes(source,front=front,tcp_rotation=mount,tcp_y_tangent=True)
    assert source==before and result['tcp_y_tangent']
    spray=Rotation.from_euler('xyz',mount).inv().apply([0.,0.,1.])
    for route in result['trajectories']:
        for phase in route['phases']:
            if phase['kind']!='wash': continue
            indices=slice(phase['start'],phase['end']+1)
            p=np.array(route['positions'])[indices]
            r=Rotation.from_quat(np.array(route['orientations_xyzw'])[indices])
            tangent=path_tangents(p)
            assert np.allclose(r.apply([0.,1.,0.]),tangent,atol=1e-10)
            assert np.allclose(np.linalg.det(r.as_matrix()),1.)
            # Original mounted spray direction, projected to the tangent-normal plane.
            reference=Rotation.from_quat(next(t['orientations_xyzw'][0] for t in source['trajectories']
                if t['pattern']==phase['pattern'])).apply([0.,0.,1.])
            expected=reference-(tangent@reference)[:,None]*tangent
            expected/=np.linalg.norm(expected,axis=1)[:,None]
            actual=r.apply(spray)
            cosine=spray[1]
            assert np.allclose(actual,cosine*tangent+np.sqrt(1.-cosine*cosine)*expected)


def test_tangent_duplicates_and_ambiguous_frames():
    from preentend_wash.routes import path_tangents,align_tcp_y
    p=[[0.,0.,0.],[0.,0.,0.],[.1,0.,0.],[.4,0.,0.],[.4,0.,0.]]
    assert np.allclose(path_tangents(p),[1.,0.,0.])
    q=np.tile([0.,0.,0.,1.],(len(p),1))
    r=Rotation.from_quat(align_tcp_y(p,q,[0.,0.,0.]))
    assert np.allclose(r.apply([0.,1.,0.]),[1.,0.,0.])
    with pytest.raises(ValueError,match='translational'): path_tangents(np.zeros((3,3)))
    with pytest.raises(ValueError,match='parallel to TCP Y'):
        align_tcp_y(p,q,[np.pi/2,0.,0.])
    with pytest.raises(ValueError,match='parallel to travel'):
        align_tcp_y(p,np.tile(Rotation.from_euler('y',np.pi/2).as_quat(),(len(p),1)),[0.,0.,0.])


def test_axial_freedom_cannot_override_tangent_constraint():
    result=merge_routes(plan(),tcp_y_tangent=True)
    n=result['waypoint_count']
    with pytest.raises(ValueError,match='locked TCP'):
        apply_axial_rotations(result,[np.full(n,.1),np.zeros(n)],(0.,0.,0.))
