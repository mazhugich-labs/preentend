import importlib
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import yaml

from test_scan_acquisition import acquisition, cloud


def load_module():
    serialization = types.ModuleType('rclpy.serialization')
    serialization.serialize_message = lambda message: b'cloud data'
    motion = types.ModuleType('custom_perception.motion')
    motion.MotionCancelled = type('MotionCancelled', (Exception,), {})
    with patch.dict(sys.modules, {'rclpy.serialization': serialization,
                                  'custom_perception.motion': motion,
                                  'custom_perception.scan_acquisition': acquisition}):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
        try:
            return importlib.import_module('custom_perception.scan_sequence')
        finally:
            sys.path.pop(0)


sequence = load_module()


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.storage = tempfile.TemporaryDirectory(dir=Path(__file__).parent)
        self.addCleanup(self.storage.cleanup)
        self.events = []
        self.node = types.SimpleNamespace(get_clock=lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=10_000_000_000)))
        class Camera:
            def __init__(inner, name, events):
                inner.name, inner.events = name, events
            def capture(inner, after, timeout, retries, cancelled):
                inner.events.append(('capture', inner.name, after))
                return cloud(11, 'map')
        self.cameras = {name: Camera(name, self.events) for name in ('one', 'two')}
        self.steps = [{'joint': 0.1}]

    def run_scan(self, motion, process):
        return sequence.run_sequence(
            node=self.node, plan_name='plan', steps=self.steps, output_root=self.storage.name,
            target_frame='map', motion=motion, cameras=self.cameras, tf_buffer=None,
            capture_timeout=1.0, capture_retries=1, motion_settle_time=0.0, transform_timeout=1.0,
            transform_retries=1, process=process, feedback=lambda *args: None,
            cancelled=lambda: False)

    def test_motion_then_sequential_capture_and_processing(self):
        def move(joints, cancelled):
            self.events.append(('motion', joints))
        self.steps.append({'joint': 0.2})
        def process(clouds, transforms, directory, cancelled):
            self.events.append(('process', len(clouds)))
            self.assertEqual(len(transforms), 4)
            self.assertTrue(all(item.header.frame_id == 'map' for item in transforms))
        directory = self.run_scan(move, process)
        self.assertEqual([event[0] for event in self.events],
                         ['motion', 'capture', 'capture', 'motion', 'capture', 'capture', 'process'])
        self.assertEqual([event[1] for event in self.events if event[0] == 'capture'],
                         ['one', 'two', 'one', 'two'])
        manifest = yaml.safe_load((directory / 'manifest.yaml').read_text())
        self.assertEqual(manifest['status'], 'succeeded')
        self.assertEqual(len(manifest['captures']), 4)
        self.assertEqual((directory / manifest['captures'][0]['file']).read_bytes(), b'cloud data')
        self.assertTrue(all((directory / item['transform_file']).exists()
                            for item in manifest['captures']))

    def test_delay_finishes_before_capture_and_updates_timestamp_cutoff(self):
        elapsed = [0.0]
        self.node = types.SimpleNamespace(get_clock=lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=int((10.0 + elapsed[0]) * 1e9))))
        def sleep(seconds):
            elapsed[0] += seconds
        with patch.object(sequence.time, 'monotonic', side_effect=lambda: elapsed[0]), \
                patch.object(sequence.time, 'sleep', side_effect=sleep):
            directory = sequence.run_sequence(
                node=self.node, plan_name='plan', steps=self.steps, output_root=self.storage.name,
                target_frame='map', motion=lambda *_: self.events.append(('motion',)),
                cameras=self.cameras, tf_buffer=None, capture_timeout=1.0, capture_retries=1,
                motion_settle_time=1.0, transform_timeout=1.0, transform_retries=1,
                process=lambda *args: None, feedback=lambda *args: None, cancelled=lambda: False)
        self.assertAlmostEqual(elapsed[0], 1.0)
        self.assertTrue(all(event[2] == 11_000_000_000 for event in self.events
                            if event[0] == 'capture'))
        manifest = yaml.safe_load((directory / 'manifest.yaml').read_text())
        self.assertEqual(manifest['motion_settle_time'], 1.0)

    def test_delay_checks_cancellation(self):
        cancelled = [False]
        def sleep(_):
            cancelled[0] = True
        with patch.object(sequence.time, 'monotonic', return_value=0.0), \
                patch.object(sequence.time, 'sleep', side_effect=sleep):
            with self.assertRaises(acquisition.CaptureCancelled):
                sequence.wait_after_motion(5.0, lambda: cancelled[0])

    def test_failed_motion_is_recorded_and_retains_run_directory(self):
        def move(joints, cancelled):
            raise RuntimeError('motion failed')
        with self.assertRaises(sequence.ScanRunError) as raised:
            self.run_scan(move, lambda *args: None)
        manifest = yaml.safe_load((raised.exception.directory / 'manifest.yaml').read_text())
        self.assertEqual(manifest['status'], 'failed')
        self.assertEqual(manifest['error'], 'motion failed')
        self.assertEqual(manifest['captures'], [])

    def test_preflight_failure_is_recorded_before_motion(self):
        def prepare():
            raise ValueError('invalid pipeline')
        with self.assertRaises(sequence.ScanRunError) as raised:
            sequence.run_sequence(
                node=self.node, plan_name='plan', steps=self.steps, output_root=self.storage.name,
                target_frame='map', motion=lambda *args: self.events.append('motion'),
                cameras=self.cameras, tf_buffer=None, capture_timeout=1.0, capture_retries=1,
                motion_settle_time=0.0,
                transform_timeout=1.0, transform_retries=1, process=lambda *args: None,
                feedback=lambda *args: None, cancelled=lambda: False, prepare=prepare)
        manifest = yaml.safe_load((raised.exception.directory / 'manifest.yaml').read_text())
        self.assertEqual(manifest['status'], 'failed')
        self.assertEqual(manifest['error'], 'invalid pipeline')
        self.assertEqual(self.events, [])

    def test_processing_failure_keeps_originals(self):
        def process(*args):
            raise RuntimeError('mesh failed')
        with self.assertRaises(sequence.ScanRunError) as raised:
            self.run_scan(lambda *args: None, process)
        directory = raised.exception.directory
        manifest = yaml.safe_load((directory / 'manifest.yaml').read_text())
        self.assertEqual(manifest['status'], 'failed')
        self.assertEqual(len(manifest['captures']), 2)
        self.assertTrue(all((directory / item['file']).exists() for item in manifest['captures']))


if __name__ == '__main__':
    unittest.main()
