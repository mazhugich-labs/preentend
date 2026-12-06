"""Run scan steps using injected motion, camera, and processing operations."""

import os
from pathlib import Path
import tempfile
import time

from rclpy.serialization import serialize_message
import yaml

from .scan_acquisition import CaptureCancelled, capture_transform
from .motion import MotionCancelled


class ScanRunError(Exception):
    def __init__(self, directory, cause):
        super().__init__(str(cause))
        self.directory = directory
        self.cause = cause
        self.cancelled = isinstance(cause, (CaptureCancelled, MotionCancelled))


def _save_manifest(directory, manifest):
    temporary = directory / 'manifest.yaml.tmp'
    with temporary.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(manifest, stream, sort_keys=False)
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(directory / 'manifest.yaml')


def wait_after_motion(seconds, cancelled):
    """Wait using elapsed wall time while remaining responsive to cancellation."""
    deadline = time.monotonic() + seconds
    while True:
        if cancelled():
            raise CaptureCancelled('Scan cancelled during the post-motion delay')
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return
        time.sleep(min(0.1, remaining))


def run_sequence(*, node, plan_name, steps, output_root, target_frame, motion,
                 cameras, tf_buffer, capture_timeout, capture_retries, motion_settle_time,
                 transform_timeout, transform_retries, process, feedback, cancelled,
                 prepare=lambda: None, pipeline=None):
    """Capture clouds in step order, then invoke process(clouds, transforms, directory).

    Motion policy and processing selection are supplied by the caller. Camera
    objects are keyed by source name and must exist before the first motion.
    """
    root = Path(output_root)
    root.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix='scan_', dir=root))
    manifest = {'plan': plan_name, 'steps': steps, 'target_frame': target_frame,
                'pipeline': pipeline, 'motion_settle_time': motion_settle_time,
                'status': 'running', 'captures': []}
    _save_manifest(directory, manifest)
    clouds = []
    transforms = []
    try:
        prepare()
        for step_index, step in enumerate(steps):
            if cancelled():
                raise CaptureCancelled('Scan cancelled')
            feedback('motion', step_index, '')
            motion(step, cancelled)
            feedback('settling', step_index, '')
            wait_after_motion(motion_settle_time, cancelled)
            capture_after_ns = node.get_clock().now().nanoseconds
            for source in cameras:
                if cancelled():
                    raise CaptureCancelled('Scan cancelled')
                feedback('capture', step_index, source)
                original = cameras[source].capture(
                    capture_after_ns, capture_timeout, capture_retries, cancelled)
                artifact = f"capture_{len(manifest['captures']) + 1:04d}.cdr"
                (directory / artifact).write_bytes(serialize_message(original))
                capture_info = {
                    'step': step_index, 'source': source, 'file': artifact,
                    'frame': original.header.frame_id,
                    'stamp_sec': original.header.stamp.sec,
                    'stamp_nanosec': original.header.stamp.nanosec,
                }
                manifest['captures'].append(capture_info)
                _save_manifest(directory, manifest)
                feedback('record_transform', step_index, source)
                transform = capture_transform(
                    original, target_frame, tf_buffer, transform_timeout,
                    transform_retries, cancelled)
                transform_artifact = f"transform_{len(manifest['captures']):04d}.cdr"
                (directory / transform_artifact).write_bytes(serialize_message(transform))
                capture_info['transform_file'] = transform_artifact
                _save_manifest(directory, manifest)
                clouds.append(original)
                transforms.append(transform)
        if cancelled():
            raise CaptureCancelled('Scan cancelled')
        feedback('processing', len(steps), '')
        process(clouds, transforms, directory, cancelled)
        if cancelled():
            raise CaptureCancelled('Scan cancelled')
        manifest['status'] = 'succeeded'
        _save_manifest(directory, manifest)
        return directory
    except Exception as error:
        manifest['status'] = 'cancelled' if isinstance(error, (CaptureCancelled, MotionCancelled)) else 'failed'
        manifest['error'] = str(error)
        _save_manifest(directory, manifest)
        raise ScanRunError(directory, error) from error
