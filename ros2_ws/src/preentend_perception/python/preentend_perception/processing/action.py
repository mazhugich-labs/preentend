"""Cancellable ROS wrapper. Native reconstruction runs in a separate worker process."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from shape_msgs.msg import Mesh, MeshTriangle
from std_msgs.msg import Header

from preentend_perception.action import ProcessScan
from ..cloud_io import write_pcd
from .cli import default_config
from .engine import atomic_json, input_descriptors, new_directory
from .io import read_pcd


class ProcessingNode(Node):
    def __init__(self):
        super().__init__('action_process_scan')
        self.pipeline_config = self.declare_parameter('pipeline_config', default_config()).value
        self.output_directory = self.declare_parameter('output_directory', '/home/ros2_ws/processing_results').value
        self.timeout = float(self.declare_parameter('max_processing_seconds', 600.0).value)
        self.threads = self.declare_parameter('worker_threads', 4).value
        if not np.isfinite(self.timeout) or self.timeout <= 0 or not 1 <= self.threads <= 32:
            raise ValueError('Expected positive processing timeout and worker_threads in [1,32]')
        self.lock = threading.RLock()
        self.busy = False
        self.stop = threading.Event()
        self.closing = threading.Event()
        self.server = ActionServer(self, ProcessScan, 'action_process_scan', self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info('Scan processing action ready')

    def accept(self, request):
        with self.lock:
            if self.closing.is_set() or self.busy or bool(request.scan_directory) == bool(request.clouds):
                return GoalResponse.REJECT
            self.busy = True
            self.stop.clear()
            return GoalResponse.ACCEPT

    def cancel(self, _goal):
        self.stop.set()
        return CancelResponse.ACCEPT

    def execute(self, goal):
        result = ProcessScan.Result()
        process, directory, log = None, None, None
        try:
            request = goal.request
            parent = request.output_directory or (str(Path(request.scan_directory).expanduser()/'processing')
                                                  if request.scan_directory else self.output_directory)
            directory = new_directory(parent)
            result.processing_id, result.output_directory = directory.name, str(directory)
            if request.scan_directory:
                inputs, roi = input_descriptors(scan_directory=request.scan_directory)
            else:
                inputs, roi = [], None
                for index, cloud in enumerate(request.clouds):
                    if self.stop.is_set():
                        raise InterruptedError('Processing canceled')
                    path = directory/f'input_{index+1}.pcd'
                    write_pcd(path, cloud)
                    inputs.append({'path': str(path), 'frame': cloud.header.frame_id,
                                   'stamp': {'sec': cloud.header.stamp.sec, 'nanosec': cloud.header.stamp.nanosec}})
            job = {'directory': str(directory), 'inputs': inputs, 'roi': roi,
                   'save_intermediate': True if request.save_intermediate else None,
                   'config_file': str(Path(request.pipeline_config or self.pipeline_config).expanduser().resolve())}
            atomic_json(directory/'request.json', job)
            environment = dict(os.environ, OMP_NUM_THREADS=str(self.threads), OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
            log = (directory/'worker.log').open('w')
            process = subprocess.Popen([sys.executable, '-m', 'preentend_perception.processing.cli',
                                        '--job', str(directory/'request.json')],
                                       env=environment, stdout=log, stderr=log)
            started, position = time.monotonic(), 0
            while True:
                if self.stop.is_set() or goal.is_cancel_requested:
                    raise InterruptedError('Processing canceled')
                if time.monotonic()-started > self.timeout:
                    raise TimeoutError('Processing exceeded max_processing_seconds')
                events = directory/'events.jsonl'
                if events.exists():
                    with events.open() as stream:
                        stream.seek(position)
                        while True:
                            before = stream.tell()
                            line = stream.readline()
                            if not line or not line.endswith('\n'):
                                position = before
                                break
                            event = json.loads(line)
                            goal.publish_feedback(ProcessScan.Feedback(
                                stage_index=event['stage_index'], total_stages=event['total_stages'],
                                stage=event['stage'], message=event.get('message', event['event'])))
                if process.poll() is not None:
                    break
                self.stop.wait(0.05)
            manifest = json.loads((directory/'manifest.json').read_text())
            if process.returncode != 0 or manifest['status'] != 'succeeded':
                raise RuntimeError(manifest.get('message', 'Worker failed; see worker.log'))
            result.cloud_path, result.mesh_path = manifest['cloud_path'], manifest['mesh_path']
            if request.return_geometry:
                header = Header(frame_id=manifest['frame_id'])
                header.stamp.sec = manifest['stamp']['sec']
                header.stamp.nanosec = manifest['stamp']['nanosec']
                result.processed_cloud = read_pcd(result.cloud_path, header, manifest['config']['max_output_points'])
                if result.mesh_path:
                    with np.load(directory/'surface_attributes.npz', allow_pickle=False) as attributes:
                        result.mesh = Mesh(
                            vertices=[Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in attributes['vertices']],
                            triangles=[MeshTriangle(vertex_indices=list(map(int, t))) for t in attributes['triangles']])
            if self.stop.is_set() or goal.is_cancel_requested:
                raise InterruptedError('Processing canceled')
            result.success, result.message = True, 'Processing complete'
            goal.succeed()
        except Exception as error:
            # Stop native code before releasing ownership or reporting cancellation.
            if process is not None and process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            result.success, result.message = False, str(error)
            result.processed_cloud, result.mesh = PointCloud2(), Mesh()
            result.cloud_path, result.mesh_path = '', ''
            canceled = isinstance(error, InterruptedError)
            if directory is not None:
                try:
                    manifest_path = directory/'manifest.json'
                    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
                    manifest.update(status='canceled' if canceled else 'failed', message=result.message,
                                    processing_id=directory.name)
                    atomic_json(manifest_path, manifest)
                except Exception as log_error:
                    self.get_logger().error('Could not finalize processing manifest: '+str(log_error))
            if canceled and goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        finally:
            if log is not None:
                log.close()
            with self.lock:
                self.busy = False
        return result


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ProcessingNode()
    shutdown = threading.Event()
    def stop(_signal, _frame):
        shutdown.set()
        node.closing.set()
        node.stop.set()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if shutdown.is_set() and not node.busy:
                break
    finally:
        node.stop.set()
        executor.shutdown()
        node.server.destroy()
        node.destroy_node()
        rclpy.shutdown()
