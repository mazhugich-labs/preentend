from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectoryPoint

from preentend_wash.rinse_errors import RinseError
from preentend_wash.rinse_playback import Motion, Playback
from preentend_wash.rinse_speed import ControllerSpeed, speed_percent


class RinseSpeedTest(unittest.TestCase):
    def test_operator_speed_is_a_percentage(self):
        self.assertEqual(speed_percent("50"), 50)
        self.assertEqual(speed_percent(10), 10)
        self.assertEqual(speed_percent(100), 100)
        for value in (9, 101, 50.5, True, "быстро"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                speed_percent(value)

    def test_both_controllers_receive_the_same_override_and_restore_normal_speed(self):
        node = Mock()
        left, right = Mock(), Mock()
        node.create_publisher.side_effect = [left, right]
        desired = Mock(return_value=50)
        controller = ControllerSpeed(node, desired)
        controller.update(0.)
        desired.return_value = 100
        controller.update(.1)
        controller.update(.11)
        controller.update(1.)
        controller.close()
        values = [call.args[0].factor for call in left.publish.call_args_list]
        self.assertAlmostEqual(values[0], .5)
        self.assertAlmostEqual(values[1], .504)
        self.assertAlmostEqual(values[2], .512)
        self.assertEqual(values[3], 1.)
        self.assertEqual(values, [call.args[0].factor for call in right.publish.call_args_list])

    def test_water_and_progress_follow_both_controllers(self):
        playback = Playback.__new__(Playback)
        playback.motion = Motion((), np.array([0., 1., 3., 4.]), np.empty((4, 0)),
                                 np.array([1., 3., 4.]), np.array([False, True, False]))
        playback.speed = Mock()
        playback.contact = None
        playback.set_spray = Mock()
        playback.progress = Mock()
        playback.node = Mock()
        playback.node.get_clock().now.return_value = Time(seconds=30.)
        playback.feedback = {}
        playback.started_waiting = 0.
        playback.peak_error = {}

        def servo(side, milliseconds):
            point = JointTrajectoryPoint()
            point.time_from_start.sec, ms = divmod(milliseconds, 1000)
            point.time_from_start.nanosec = ms * 1_000_000
            playback.on_feedback(side, SimpleNamespace(feedback=SimpleNamespace(
                desired=point, error=point, header=SimpleNamespace(stamp=Time(seconds=30.).to_msg()))))

        results = [Mock(done=lambda: False), Mock(done=lambda: False)]
        servo("left", 1020)
        servo("right", 980)
        self.assertFalse(playback.monitor(results))
        playback.set_spray.assert_called_with(False)
        servo("right", 1010)
        playback.monitor(results)
        playback.set_spray.assert_called_with(True)
        playback.progress.assert_called_with(1.01, playback.motion, True)
        servo("left", 3020)
        servo("right", 2980)
        playback.monitor(results)
        playback.set_spray.assert_called_with(False)
        servo("right", 2300)
        with self.assertRaisesRegex(RinseError, "progress diverged"):
            playback.monitor(results)

    def test_motion_stops_when_one_controller_stops_reporting(self):
        playback = Playback.__new__(Playback)
        playback.feedback = {"left": (2., 10., 20.), "right": (2., 10., 25.)}
        playback.started_waiting = 0.
        with patch("preentend_wash.rinse_playback.monotonic", return_value=26.):
            with self.assertRaisesRegex(RinseError, "No execution feedback from left"):
                playback.check_feedback([Mock(done=lambda: False), Mock(done=lambda: False)])
