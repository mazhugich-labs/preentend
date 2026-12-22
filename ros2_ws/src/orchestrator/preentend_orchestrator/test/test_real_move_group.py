"""Verify pause/replanning through real MoveIt and an isolated mock controller."""
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState

from ros2_ws.src.orchestrator.preentend_orchestrator.test.test_orchestrator import harness, wait  # noqa: F401


def test_real_moveit_cancellation_and_resume_replan_from_current_joint_state(harness, tmp_path):
    prefix = f'/real_move_group_{os.getpid()}'
    driver = rclpy.create_node('driver', namespace=prefix)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(driver)
    thread = threading.Thread(target=executor.spin, daemon=True)
    position = [0.]
    trajectories = []
    canceled = threading.Event()
    group = ReentrantCallbackGroup()
    publisher = driver.create_publisher(JointState, 'joint_states', 10)

    def publish():
        state = JointState()
        state.header.stamp = driver.get_clock().now().to_msg()
        state.name, state.position, state.velocity = ['axis'], [position[0]], [0.]
        publisher.publish(state)

    timer = driver.create_timer(.02, publish, callback_group=group)

    def execute(handle):
        trajectories.append(handle.request.trajectory)
        start, end = position[0], handle.request.trajectory.points[-1].positions[0]
        first = len(trajectories) == 1
        begin = time.monotonic()
        while first or time.monotonic()-begin < .15:
            if handle.is_cancel_requested:
                handle.canceled()
                canceled.set()
                return FollowJointTrajectory.Result(error_code=0)
            fraction = min(.9, (time.monotonic()-begin)/2.) if first else min(1., (time.monotonic()-begin)/.15)
            position[0] = start+(end-start)*fraction
            time.sleep(.005)
        position[0] = end
        publish()
        handle.succeed()
        return FollowJointTrajectory.Result(error_code=0)

    action = ActionServer(driver, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory', execute,
        callback_group=group, cancel_callback=lambda _: CancelResponse.ACCEPT)
    thread.start()
    states = dict(viewpoint1=.3, viewpoint2=.6, viewpoint3=-.3, viewpoint4=-.6, home=0.)
    semantic = '<robot name="test"><group name="preentend"><joint name="axis"/></group>'+''.join(
        f'<group_state name="{name}" group="preentend"><joint name="axis" value="{value}"/></group_state>'
        for name, value in states.items())+'</robot>'
    srdf = tmp_path/'test.srdf'
    srdf.write_text(semantic)
    urdf = ('<robot name="test"><link name="world"/><link name="tool">'
        '<collision><geometry><box size=".05 .05 .05"/></geometry></collision></link>'
        '<joint name="axis" type="prismatic"><parent link="world"/><child link="tool"/>'
        '<axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint></robot>')
    parameters = {'robot_description': urdf, 'robot_description_semantic': semantic,
        'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
        'ompl': {'planning_plugins': ['ompl_interface/OMPLPlanner'],
                 'response_adapters': ['default_planning_response_adapters/AddTimeOptimalParameterization']},
        'robot_description_planning': {'joint_limits': {'axis': {
            'has_velocity_limits': True, 'max_velocity': 1.,
            'has_acceleration_limits': True, 'max_acceleration': 1.}}},
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {'controller_names': ['arm_controller'], 'arm_controller': {
            'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
            'default': True, 'joints': ['axis']}},
        'trajectory_execution': {'allowed_start_tolerance': .02, 'allowed_goal_duration_margin': 2.}}
    config = tmp_path/'move_group.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    binary = Path(get_package_prefix('moveit_ros_move_group'))/'lib/moveit_ros_move_group/move_group'
    log = (tmp_path/'real_move_group.log').open('w+')
    process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config), '-r', '__ns:='+prefix],
                               stdout=log, stderr=subprocess.STDOUT)
    client = ActionClient(driver, MoveGroup, 'move_action')
    h = None
    try:
        assert client.wait_for_server(timeout_sec=15)
        h = harness(srdf_file=str(srdf), **{'endpoints.move_action': prefix+'/move_action'})
        h.call('start')
        wait(lambda: bool(trajectories) and position[0] > .025)
        assert h.call('stop').success
        h.state('paused')
        assert canceled.is_set()
        paused_position = position[0]
        assert .02 < paused_position < .3
        assert 'capture_1_start' not in h.events
        assert h.call('resume').success
        h.state('completed')
        assert len(trajectories) == 6  # interrupted viewpoint1, retry, then remaining states/home
        assert abs(trajectories[1].points[0].positions[0]-paused_position) < .01
        assert h.events.count('capture_1_start') == 1
        assert abs(position[0]) < .001
        assert h.call('reset').success
        h.state('idle')
    finally:
        if h and h.status and h.status.state in ('running', 'pausing'):
            h.call('stop')
            wait(lambda: h.status.state in ('paused', 'failed'))
        # Jazzy's disposable MoveGroup can crash in shutdown teardown. Stop this
        # isolated process directly; no running simulation nodes are involved.
        process.kill()
        process.wait(timeout=5)
        executor.shutdown(timeout_sec=5)
        thread.join(5)
        action.destroy()
        driver.destroy_node()
        log.close()
