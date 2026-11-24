"""Check that scan capture requires fresh, settled joint feedback."""
import importlib.util
import importlib.machinery
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import rclpy
from rclpy.time import Time
from rclpy.clock import ClockType
from sensor_msgs.msg import JointState

loader = importlib.machinery.SourceFileLoader(
    'scan_action_module', str(Path(__file__).parents[1] / 'scripts' / 'scan_action'))
spec = importlib.util.spec_from_loader(loader.name, loader)
module = importlib.util.module_from_spec(spec)
loader.exec_module(module)


class SettlingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = SimpleNamespace(
            condition=threading.Condition(), joint_state=None, joint_sequence=0,
            settle_timeout=0.25, settle_time=0.05, feedback_max_gap=0.1,
            position_tolerance=0.02, velocity_tolerance=0.05,
            get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=1, clock_type=ClockType.ROS_TIME)))
        self.goal = SimpleNamespace(is_cancel_requested=False)

    def feed(self, position, velocity, stamp=2):
        until = time.monotonic() + 0.3
        while time.monotonic() < until:
            msg = JointState()
            msg.header.stamp = Time(seconds=stamp).to_msg()
            msg.name = ['joint']
            msg.position = [position]
            msg.velocity = [velocity]
            with self.node.condition:
                self.node.joint_state = msg
                self.node.joint_sequence += 1
                self.node.condition.notify_all()
            time.sleep(0.01)

    def check_feedback(self, position, velocity, stamp=2, succeeds=False):
        thread = threading.Thread(target=self.feed, args=(position, velocity, stamp))
        thread.start()
        try:
            if succeeds:
                module.ScanAction.wait_until_settled(self.node, {'joint': 1.0}, self.goal)
            else:
                with self.assertRaisesRegex(RuntimeError, 'did not settle'):
                    module.ScanAction.wait_until_settled(self.node, {'joint': 1.0}, self.goal)
        finally:
            thread.join()

    def test_still_at_target(self):
        self.check_feedback(1.005, 0.001, succeeds=True)

    def test_rejects_wrong_position(self):
        self.check_feedback(0.5, 0.0)

    def test_rejects_motion(self):
        self.check_feedback(1.0, 0.2)

    def test_rejects_stale_feedback(self):
        self.check_feedback(1.0, 0.0, stamp=1)


if __name__ == '__main__':
    unittest.main()
