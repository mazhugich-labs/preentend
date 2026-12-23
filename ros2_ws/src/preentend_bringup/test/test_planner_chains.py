"""Plan with real MoveIt plugins and verify the actual seed passed to STOMP."""

from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import Constraints, JointConstraint, PipelineState
from moveit_msgs.srv import GetMotionPlan
import pytest
import rclpy
from sensor_msgs.msg import JointState
import yaml

from preentend_bringup.planning_pipelines import compose_planning_pipelines


@pytest.mark.parametrize('first,stage', [('chomp', 'CHOMP'), ('ompl', 'OMPL')])
def test_real_chain_passes_first_solution_to_stomp(first, stage, tmp_path):
    share = Path(get_package_share_directory('preentend_moveit_config'))
    config = (MoveItConfigsBuilder('preentend', package_name='preentend_moveit_config')
        .robot_description(file_path='config/preentend.urdf.xacro', mappings={
            'initial_positions_file': str(share / 'config/initial_positions.yaml'),
            'controllers_file': str(share / 'config/ros2_controllers.yaml')})
        .robot_description_semantic(file_path='config/preentend.srdf')
        .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    config.planning_pipelines = compose_planning_pipelines(f'refine={first}+stomp', share / 'config')
    config.planning_pipelines['refine']['progress_topic'] = '/chain_progress'
    parameters = config.to_dict()
    parameters.update({'allow_trajectory_execution': False, 'use_sim_time': False})
    home = ET.fromstring(config.robot_description_semantic['robot_description_semantic']).find(
        "group_state[@name='home'][@group='preentend']")
    assert home is not None
    positions = {joint.attrib['name']: float(joint.attrib['value']) for joint in home}
    parameter_file = tmp_path / 'params.yaml'
    parameter_file.write_text(yaml.safe_dump({'move_group': {'ros__parameters': parameters}}))
    binary = Path(get_package_prefix('moveit_ros_move_group')) / 'lib/moveit_ros_move_group/move_group'
    rclpy.init()
    node = rclpy.create_node('chain_plan_validation')
    publisher = node.create_publisher(JointState, '/joint_states', 10)

    def publish():
        state = JointState()
        state.header.stamp = node.get_clock().now().to_msg()
        state.name, state.position = list(positions), list(positions.values())
        state.velocity = [0.] * len(positions)
        publisher.publish(state)

    timer = node.create_timer(.02, publish)
    states = []
    subscription = node.create_subscription(PipelineState, '/chain_progress', states.append, 100)
    log_path = tmp_path / 'move_group.log'
    with log_path.open('w') as log:
        process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(parameter_file)],
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            client = node.create_client(GetMotionPlan, '/plan_kinematic_path')
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and process.poll() is None and not client.service_is_ready():
                rclpy.spin_once(node, timeout_sec=.05)
            assert client.service_is_ready(), log_path.read_text()[-8000:]
            request = GetMotionPlan.Request()
            req = request.motion_plan_request
            req.group_name, req.pipeline_id = 'robot_1', 'refine'
            req.allowed_planning_time = 20.
            req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = .2
            req.start_state.joint_state.name = list(positions)
            req.start_state.joint_state.position = list(positions.values())
            target = Constraints(name='small_rail_move')
            for name, value in positions.items():
                if name.startswith('robot_1_'):
                    if 'ea_track' in name:
                        value += .05
                    target.joint_constraints.append(JointConstraint(joint_name=name, position=value,
                        tolerance_above=.001, tolerance_below=.001, weight=1.))
            req.goal_constraints = [target]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=60)
            assert future.done(), log_path.read_text()[-8000:]
            response = future.result().motion_plan_response
            assert response.error_code.val == 1, log_path.read_text()[-10000:]
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
            stages = [state.pipeline_stage for state in states]
            assert stages.index(stage) < stages.index('STOMP') < stages.index('AddTimeOptimalParameterization')
            for adapter in ('ResolveConstraintFrames', 'ValidateWorkspaceBounds', 'CheckStartStateBounds',
                            'CheckStartStateCollision', 'AddTimeOptimalParameterization',
                            'ValidateSolution', 'DisplayMotionPath'):
                assert stages.count(adapter) == 1
            intermediate = next(s for s in states if s.pipeline_stage == stage).response.trajectory.joint_trajectory
            seed = next(s for s in states if s.pipeline_stage == 'STOMP').request.trajectory_constraints.constraints
            assert len(seed) == len(intermediate.points) >= 2
            for constraints, point in zip(seed, intermediate.points):
                assert [j.joint_name for j in constraints.joint_constraints] == list(intermediate.joint_names)
                assert [j.position for j in constraints.joint_constraints] == pytest.approx(point.positions, abs=1.e-10)
            trajectory = response.trajectory.joint_trajectory
            assert len(trajectory.points) > 2
            goal = {c.joint_name: c.position for c in target.joint_constraints}
            assert trajectory.points[-1].positions == pytest.approx(
                [goal[j] for j in trajectory.joint_names], abs=.001)
            times = [p.time_from_start.sec + p.time_from_start.nanosec*1.e-9 for p in trajectory.points]
            assert all(a < b for a, b in zip(times, times[1:]))
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
            node.destroy_timer(timer)
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
