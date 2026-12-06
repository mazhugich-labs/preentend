import importlib
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch


def load_module():
    names = ('moveit_msgs', 'moveit_msgs.action', 'moveit_msgs.msg', 'rclpy', 'rclpy.action')
    modules = {name: types.ModuleType(name) for name in names}
    modules['moveit_msgs.action'].MoveGroup = object
    for name in ('Constraints', 'JointConstraint', 'MoveItErrorCodes'):
        setattr(modules['moveit_msgs.msg'], name, object)
    modules['rclpy.action'].ActionClient = object
    with patch.dict(sys.modules, modules):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
        try:
            return importlib.import_module('custom_perception.motion')
        finally:
            sys.path.pop(0)


motion = load_module()


class MotionRetryTests(unittest.TestCase):
    def test_failed_motion_is_retried(self):
        calls = []
        def move():
            calls.append(1)
            if len(calls) < 3:
                raise RuntimeError('failed')
        motion.retry_motion(move, 2, lambda: False, lambda *_: None)
        self.assertEqual(len(calls), 3)

    def test_unconfirmed_stop_is_not_retried(self):
        calls = []
        def move():
            calls.append(1)
            raise motion.MotionStopUnconfirmed('unknown')
        with self.assertRaises(motion.MotionStopUnconfirmed):
            motion.retry_motion(move, 3, lambda: False, lambda *_: None)
        self.assertEqual(len(calls), 1)

    def test_cancellation_prevents_retry(self):
        calls = []
        def move():
            calls.append(1)
            raise RuntimeError('failed')
        with self.assertRaises(motion.MotionCancelled):
            motion.retry_motion(move, 2, lambda: bool(calls), lambda *_: None)
        self.assertEqual(len(calls), 1)


if __name__ == '__main__':
    unittest.main()
