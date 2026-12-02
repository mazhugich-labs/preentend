"""MoveIt service calls and inverse kinematics for saved poses."""
from copy import deepcopy

from moveit_msgs.msg import JointConstraint
from moveit_msgs.srv import GetPositionIK

from .rinse_playback import wait


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"Unavailable service {client.srv_name}")
    future = client.call_async(request)
    if hasattr(node, "await_reply"):
        node.await_reply(future, client.srv_name)
    else:
        wait(node, future.done, 5., client.srv_name)
    return future.result()


def solve(node, ik, state, side, position, quaternion, rng, windows, rail_step=0.):
    req = GetPositionIK.Request()
    goal = req.ik_request
    goal.group_name = side + "_arm_tcp"
    goal.ik_link_name = side + "_end_effector_link"
    goal.pose_stamped.header.frame_id = "world"
    pose = goal.pose_stamped.pose
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion
    seed = deepcopy(state)
    rail = seed.joint_state.name.index(side + "_linear_axis_joint")
    seed.joint_state.position[rail] += rail_step
    goal.robot_state = seed
    goal.avoid_collisions = True
    goal.timeout.sec = 1
    for name, center in zip(state.joint_state.name, state.joint_state.position):
        if name.startswith(side + "_") and windows:
            width = windows[name]
            goal.constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=center, tolerance_above=width,
                tolerance_below=width, weight=1.))
    result = call(node, ik, req)
    if result.error_code.val != 1:
        for _ in range(24):
            seed = deepcopy(state)
            joint = seed.joint_state.name.index(side + "_linear_axis_joint")
            seed.joint_state.position[joint] += rng.uniform(-1., 1.)
            for name in ("J1", "J2", "J3", "J4", "J5", "J6"):
                index = seed.joint_state.name.index(side + "_" + name)
                seed.joint_state.position[index] += rng.uniform(-2.4, 2.4)
            goal.robot_state = seed
            result = call(node, ik, req)
            if result.error_code.val == 1:
                break
    return req, result
