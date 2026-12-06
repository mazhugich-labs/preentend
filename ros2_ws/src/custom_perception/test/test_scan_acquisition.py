import importlib
from pathlib import Path
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch


def load_module():
    modules = {}
    for name in ('rclpy', 'rclpy.duration', 'rclpy.qos', 'rclpy.time', 'sensor_msgs',
                 'sensor_msgs.msg', 'tf2_ros', 'geometry_msgs', 'geometry_msgs.msg'):
        modules[name] = types.ModuleType(name)
    modules['rclpy.duration'].Duration = lambda **kwargs: kwargs
    modules['rclpy.qos'].qos_profile_sensor_data = object()
    modules['rclpy.time'].Time = type('Time', (), {'from_msg': staticmethod(lambda msg: msg)})
    modules['sensor_msgs.msg'].PointCloud2 = object
    modules['tf2_ros'].TransformException = type('TransformException', (Exception,), {})
    modules['geometry_msgs.msg'].TransformStamped = lambda: types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id='', stamp=None), child_frame_id='',
        transform=types.SimpleNamespace(rotation=types.SimpleNamespace(w=0.0)))
    with patch.dict(sys.modules, modules):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
        try:
            return importlib.import_module('custom_perception.scan_acquisition')
        finally:
            sys.path.pop(0)


acquisition = load_module()


class FakeNode:
    def create_subscription(self, *args, **kwargs):
        self.callback = args[2]
        return object()

    def destroy_subscription(self, subscription):
        pass


def cloud(seconds, frame='camera'):
    stamp = types.SimpleNamespace(sec=seconds, nanosec=0)
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp, frame_id=frame))


class CaptureTests(unittest.TestCase):
    def test_ignores_old_message_and_returns_fresh_message(self):
        node = FakeNode()
        capture = acquisition.CameraCapture(node, '/camera', None)
        fresh = cloud(12)

        def publish():
            time.sleep(0.01)
            node.callback(cloud(10))
            time.sleep(0.01)
            node.callback(fresh)

        publisher = threading.Thread(target=publish)
        publisher.start()
        self.assertIs(capture.capture(10_000_000_000, 0.2, 0, lambda: False), fresh)
        publisher.join()

    def test_capture_retries_after_timeout(self):
        node = FakeNode()
        capture = acquisition.CameraCapture(node, '/camera', None)
        publisher = threading.Thread(target=lambda: (time.sleep(0.08), node.callback(cloud(11))))
        publisher.start()
        self.assertEqual(capture.capture(10_000_000_000, 0.06, 1, lambda: False).header.stamp.sec, 11)
        publisher.join()

    def test_cancel_stops_capture(self):
        capture = acquisition.CameraCapture(FakeNode(), '/camera', None)
        with self.assertRaises(acquisition.CaptureCancelled):
            capture.capture(0, 0.2, 1, lambda: True)

    def test_transform_retries_and_uses_capture_timestamp(self):
        message = cloud(42)
        class Buffer:
            calls = 0
            def lookup_transform(self, target, source, stamp, timeout):
                self.calls += 1
                self.args = (target, source, stamp)
                if self.calls == 1:
                    raise acquisition.TransformException('not ready')
                return 'transform'
        buffer = Buffer()
        result = acquisition.capture_transform(message, 'map', buffer, 1.0, 1, lambda: False)
        self.assertEqual(result, 'transform')
        self.assertEqual(buffer.calls, 2)
        self.assertIs(buffer.args[2], message.header.stamp)


if __name__ == '__main__':
    unittest.main()
