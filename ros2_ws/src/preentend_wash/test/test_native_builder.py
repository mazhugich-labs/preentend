import time
import numpy as np
from scipy.spatial.transform import Rotation
import pytest
from action_msgs.msg import GoalStatus
from preentend_wash.action import BuildWashTrajectory
from native_fixture import NativeHarness,wait,fk


@pytest.fixture
def native(tmp_path):
    harness=NativeHarness(tmp_path)
    yield harness
    harness.close()


def test_real_model_paired_ik_collision_checks_and_timing(native):
    paths=native.tiny_paths()
    handle=wait(native.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
    assert handle.accepted
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_SUCCEEDED,response.result.message
    assert response.result.success
    for angles in (response.result.robot_1_axial_rotations,response.result.robot_2_axial_rotations):
        assert len(angles)==len(paths[0].poses) and np.isfinite(angles).all()
    initial=response.result.first_state.joint_state
    transforms=fk(native.process_parameters['robot_description'],dict(zip(initial.name,initial.position)))
    for i,path in enumerate(paths):
        actual=transforms['robot_%d_eef_tcp'%(i+1)]
        expected=path.poses[0].pose
        q=expected.orientation
        rotation=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
        assert np.linalg.norm(actual[:3,3]-[expected.position.x,expected.position.y,expected.position.z])<.002
        # Default sprayer axis is TCP X; axial freedom cannot change its direction.
        assert np.linalg.norm(actual[:3,0]-rotation[:,0])<.02
    joint=response.result.trajectory.joint_trajectory
    assert len(joint.joint_names)==14 and len(joint.points)>=2
    times=[p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in joint.points]
    assert times[-1]>0 and all(b>a for a,b in zip(times,times[1:]))


def test_unreachable_pose_never_returns_partial_trajectory(native):
    paths=native.tiny_paths()
    paths[0].poses[1].pose.position.x=100.
    handle=wait(native.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_ABORTED
    assert not response.result.success and not response.result.trajectory.joint_trajectory.points


def test_native_planning_cancels_and_rejects_duplicate(native):
    paths=native.tiny_paths(count=5000)
    goal=BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])
    handle=wait(native.client.send_goal_async(goal))
    assert handle.accepted
    duplicate=wait(native.client.send_goal_async(goal))
    assert not duplicate.accepted
    wait(handle.cancel_goal_async())
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_CANCELED


def test_vehicle_collision_map_is_required_when_configured(tmp_path):
    harness=NativeHarness(tmp_path,extra={'require_vehicle_octomap':True})
    try:
        paths=harness.tiny_paths()
        handle=wait(harness.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
        response=wait(handle.get_result_async())
        assert response.status==GoalStatus.STATUS_ABORTED
        assert 'octomap is absent' in response.result.message
        assert not response.result.trajectory.joint_trajectory.points
    finally: harness.close()


def test_exact_orientation_mode_returns_zero_axial_adjustments(tmp_path):
    harness=NativeHarness(tmp_path,extra={'allow_axial_rotation':False})
    try:
        paths=harness.tiny_paths()
        handle=wait(harness.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
        response=wait(handle.get_result_async())
        assert response.result.success,response.result.message
        assert np.allclose(response.result.robot_1_axial_rotations,0.)
        assert np.allclose(response.result.robot_2_axial_rotations,0.)
    finally: harness.close()


@pytest.mark.parametrize('fixture',['car_front_corner.json','car_upper_pass.json'])
def test_vehicle_paths_follow_a_continuous_collision_free_branch(tmp_path,fixture):
    import json
    from pathlib import Path
    from nav_msgs.msg import Path as RosPath
    from geometry_msgs.msg import PoseStamped
    source=json.loads((Path(__file__).parent/'data'/fixture).read_text())
    harness=NativeHarness(tmp_path,extra={'track_seed_follow_tcp':True})
    try:
        paths=[]
        for rows in source['paths']:
            path=RosPath(); path.header.frame_id=source['frame_id']
            for row in rows:
                pose=PoseStamped(); pose.header=path.header
                pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=row[:3]
                pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=row[3:]
                path.poses.append(pose)
            paths.append(path)
        handle=wait(harness.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
        response=wait(handle.get_result_async())
        assert response.status==GoalStatus.STATUS_SUCCEEDED,response.result.message
        assert response.result.success and len(response.result.trajectory.joint_trajectory.points)>100
        assert len(response.result.robot_1_axial_rotations)==len(paths[0].poses)
        assert len(response.result.robot_2_axial_rotations)==len(paths[1].poses)
    finally: harness.close()


def test_independent_candidates_still_obey_the_original_inter_robot_acm(native):
    matrix=native.scene.allowed_collision_matrix
    a=matrix.entry_names.index('robot_1_eef_link'); b=matrix.entry_names.index('robot_2_eef_link')
    assert not matrix.entry_values[a].enabled[b], 'SRDF must check collisions between the robots'
    assert not matrix.entry_values[b].enabled[a]
    paths=native.tiny_paths()
    for path in paths:
        for i,stamped in enumerate(path.poses):
            pose=stamped.pose
            pose.position.x=i*.001; pose.position.y=0.; pose.position.z=1.2
            pose.orientation.x=0.; pose.orientation.y=0.; pose.orientation.z=0.; pose.orientation.w=1.
    handle=wait(native.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1])))
    result=wait(handle.get_result_async()).result
    assert not result.success and not result.trajectory.joint_trajectory.points
    assert 'could not be paired without robot-robot collisions' in result.message


def test_goal_orientation_lock_overrides_axial_freedom(native):
    paths=native.tiny_paths(count=6)
    for i,path in enumerate(paths):
        matrix=native.transforms['robot_%d_eef_tcp'%(i+1)]
        for pose,step in zip(path.poses,np.linspace(0.,.003,len(path.poses))):
            position=matrix[:3,3]+step*matrix[:3,1]
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,position)
    goal=BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1],lock_orientation=True)
    response=wait(wait(native.client.send_goal_async(goal)).get_result_async())
    assert response.result.success,response.result.message
    assert np.allclose(response.result.robot_1_axial_rotations,0.)
    assert np.allclose(response.result.robot_2_axial_rotations,0.)
    joint=response.result.trajectory.joint_trajectory
    for point in joint.points:
        transforms=fk(native.process_parameters['robot_description'],dict(zip(joint.joint_names,point.positions)))
        for i in range(2):
            actual=transforms['robot_%d_eef_tcp'%(i+1)]
            expected=native.transforms['robot_%d_eef_tcp'%(i+1)]
            assert np.linalg.norm(actual[:3,1]-expected[:3,1])<.02
