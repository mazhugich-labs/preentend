import gc
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from preentend_wash.rinse_kinematics import StrokeKinematics
from preentend_wash.rinse_motion import Planner, retime_snake, retime_working_snake


class RinseKinematicsTest(unittest.TestCase):
    def test_retiming_keeps_the_faster_valid_schedule(self):
        times = np.array([0., .4, 1.])
        retained = np.array([0., .5, 1.2])
        slower = np.array([0., .45, 1.3])
        with patch("preentend_wash.rinse_motion.retime_snake", side_effect=[retained, slower]) as retime:
            result = retime_working_snake(None, times, None, None, .5)

        np.testing.assert_array_equal(result, retained)
        np.testing.assert_allclose(retime.call_args.args[1], [0., .2, .5])

    def test_paired_wet_pass_retimes_slow_ik_output_from_the_requested_speed(self):
        joint = "left_linear_axis_joint"
        planner = Planner.__new__(Planner)
        planner.names = [joint]
        planner.state = SimpleNamespace(joint_state=SimpleNamespace(position=[0.]))
        planner.speed_factor = 16.
        planner.limits = {joint: {"max_velocity": .5, "max_acceleration": 1.}}
        planner.check_combined = Mock()
        planner.phases = []
        positions = np.array([[0.], [.02], [.04]])
        slow_path = ([joint], np.array([0., 5., 10.]), positions)

        planner.combine([slow_path], "snake_side", True, minimum=.25)

        phase, = planner.phases
        planner.check_combined.assert_called_once()
        np.testing.assert_array_equal(phase["positions"], positions)
        self.assertLess(phase["time_s"][-1], 1.)
        velocity = np.diff(positions[:, 0]) / np.diff(phase["time_s"])
        self.assertTrue(np.all(velocity <= .45))

    def test_tracker_preserves_tool_pose_and_stays_inside_rail_limits(self):
        chain = """<robot name="test">
          <joint name="left_linear_axis_joint" type="prismatic">
            <parent link="world"/><child link="slide"/>
            <origin xyz="0.4 0 0"/>
            <axis xyz="1 0 0"/><limit lower="-2" upper="2"/>
          </joint>
          <joint name="tool_mount" type="fixed">
            <parent link="slide"/><child link="tool"/>
            <origin xyz="0 0 1"/>
          </joint>
        </robot>"""
        tracker = StrokeKinematics(chain, "tool")
        gc.collect()
        points = np.column_stack((np.linspace(.4, 1.4, 21), np.zeros(21), np.ones(21)))
        attitudes = np.tile([0., 0., 0., 1.], (len(points), 1))

        path = tracker.track(points, attitudes, np.zeros(1), np.full(len(points), 1.9), lambda: None)

        np.testing.assert_allclose(path[:, 0], points[:, 0] - .4, atol=.00015)
        np.testing.assert_allclose(tracker.lower, [-1.97])
        np.testing.assert_allclose(tracker.upper, [1.97])
        self.assertTrue(np.all(path >= tracker.lower))
        self.assertTrue(np.all(path <= tracker.upper))
        unreachable = tracker.track([[3., 0., 1.]], [[0., 0., 0., 1.]], path[-1], [1.9], lambda: None)
        self.assertEqual(len(unreachable), 0)

    def test_retiming_slows_turns_and_enforces_joint_limits(self):
        positions = np.array([[0.], [.05], [.1], [.11], [0.]])
        times = np.arange(len(positions), dtype=float) * .05
        velocities, accelerations = np.array([.5]), np.array([1.])
        result = retime_snake(positions, times, velocities, accelerations)

        intervals = np.diff(result)
        speeds = (np.diff(positions, axis=0) / intervals[:, None])[:, 0]
        acceleration = np.diff(np.r_[0., speeds, 0.]) / (.5 * (np.r_[0., intervals] + np.r_[intervals, 0.]))
        self.assertTrue(np.all(abs(speeds) <= velocities[0] + 1e-10))
        self.assertTrue(np.all(abs(acceleration) <= accelerations[0] + 1e-10))
        self.assertGreater(np.ptp(intervals), .05)
