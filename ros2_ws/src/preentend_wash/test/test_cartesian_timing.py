"""Independent checks of absolute TCP timing and controller spline derivatives."""
import json
from pathlib import Path
import numpy as np
import pytest
from scipy.interpolate import CubicHermiteSpline
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from preentend_wash.srv import RetimeTrajectory
from preentend_wash.trajectory import duration,seconds
from native_fixture import NativeHarness,wait


@pytest.fixture
def timing(tmp_path):
    harness=NativeHarness(tmp_path)
    client=harness.node.create_client(RetimeTrajectory,'retime_wash_trajectory')
    assert client.wait_for_service(timeout_sec=10)
    yield harness,client
    harness.close()


def line(harness):
    result=RobotTrajectory(); result.joint_trajectory.joint_names=list(harness.joints)
    for i,x in enumerate(np.linspace(-.5,.5,101)):
        positions=harness.joints.copy()
        positions['robot_1_ea_track_link_joint']=float(x)
        positions['robot_2_ea_track_link_joint']=-float(x)
        result.joint_trajectory.points.append(JointTrajectoryPoint(positions=list(positions.values()),time_from_start=duration(i*.1)))
    return result


def retime(client,trajectory,speed):
    return wait(client.call_async(RetimeTrajectory.Request(trajectory=trajectory,cartesian_speed=speed,
        angular_speed=.3,velocity_scaling=1.,acceleration_scaling=1.)))


def test_speed_is_in_metres_per_second_and_joint_acceleration_is_bounded(timing):
    harness,client=timing
    original=line(harness)
    slow=retime(client,original,.1); fast=retime(client,original,.2)
    assert slow.success,slow.message
    assert fast.success,fast.message
    assert .08<slow.max_cartesian_speed<=.10001
    assert .16<fast.max_cartesian_speed<=.20001
    assert fast.duration<slow.duration*.8
    for response in (slow,fast):
        trajectory=response.trajectory.joint_trajectory
        points=trajectory.points
        times=np.array([seconds(p.time_from_start) for p in points])
        assert np.all(np.diff(times)>0)
        assert all(not p.accelerations for p in points)  # JTC cubic interpolation
        q=np.array([p.positions for p in points]); v=np.array([p.velocities for p in points])
        spline=CubicHermiteSpline(times,q,v)
        samples=np.concatenate([times[:-1]+np.diff(times)*fraction for fraction in (1e-8,.25,.5,.75,1.-1e-8)])
        for name in ('robot_1_ea_track_link_joint','robot_2_ea_track_link_joint'):
            index=trajectory.joint_names.index(name)
            assert np.max(np.abs(spline(samples,1)[:,index]))<=1.00001
            assert np.max(np.abs(spline(samples,2)[:,index]))<=.50001
        assert np.allclose(v[[0,-1]],0.)


def test_invalid_speed_and_colliding_controller_path_return_no_trajectory(timing):
    harness,client=timing
    original=line(harness)
    response=retime(client,original,0.)
    assert not response.success and not response.trajectory.joint_trajectory.points
    index=original.joint_trajectory.joint_names.index('robot_1_link_5_joint')
    for point in original.joint_trajectory.points: point.positions[index]=2.17
    response=retime(client,original,.2)
    assert not response.success and not response.trajectory.joint_trajectory.points


if __name__=='__main__':
    import argparse,time
    from rclpy.serialization import deserialize_message,serialize_message
    parser=argparse.ArgumentParser(); parser.add_argument('--trajectory',required=True)
    parser.add_argument('--octomap'); parser.add_argument('--directory',default='/tmp/wash-speed-benchmark')
    parser.add_argument('--speeds',nargs='+',type=float,default=[.1,.2])
    parser.add_argument('--angular-speed',type=float,default=1.)
    parser.add_argument('--acceleration-scaling',type=float,default=1.)
    args=parser.parse_args(); harness=NativeHarness(args.directory,args.octomap)
    try:
        source=deserialize_message(Path(args.trajectory).read_bytes(),RobotTrajectory)
        client=harness.node.create_client(RetimeTrajectory,'retime_wash_trajectory'); assert client.wait_for_service(timeout_sec=10)
        reports=[]
        for speed in args.speeds:
            start=time.monotonic()
            response=wait(client.call_async(RetimeTrajectory.Request(trajectory=source,cartesian_speed=speed,
                angular_speed=args.angular_speed,velocity_scaling=1.,acceleration_scaling=args.acceleration_scaling)))
            record=dict(speed=speed,success=response.success,message=response.message,duration=response.duration,
                max_linear=response.max_cartesian_speed,max_angular=response.max_angular_speed,wall_seconds=time.monotonic()-start)
            print(json.dumps(record),flush=True);reports.append(record)
            if response.success:
                (harness.directory/('retimed_%g.cdr'%speed)).write_bytes(serialize_message(response.trajectory))
        (harness.directory/'report.json').write_text(json.dumps(reports,indent=2))
    finally: harness.close()
