"""Cancellable surface planning action; native geometry runs in an isolated worker."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Vector3
from visualization_msgs.msg import MarkerArray
from preentend_planner.action import PlanSurface
from preentend_planner.msg import SurfaceTrajectories
from .cli import default_config
from .engine import atomic_json, new_directory
from .ros_io import header_for, markers_for, paths_for, ros_pose


class SurfacePlanner(Node):
    def __init__(self):
        super().__init__('action_plan_surface')
        self.config_file = self.declare_parameter('config_file', default_config()).value
        self.timeout = float(self.declare_parameter('max_planning_seconds', 120.0).value)
        if not 0 < self.timeout < float('inf'):
            raise ValueError('max_planning_seconds must be finite and positive')
        self.lock, self.stop, self.closing = threading.RLock(), threading.Event(), threading.Event()
        self.busy = False
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.markers = self.create_publisher(MarkerArray, 'surface_plan/markers', retained)
        self.trajectories = self.create_publisher(SurfaceTrajectories, 'surface_plan/trajectories', retained)
        self.server = ActionServer(self, PlanSurface, 'action_plan_surface', self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info('Surface trajectory planner ready')

    def accept(self, request):
        with self.lock:
            if self.busy or self.closing.is_set() or bool(request.mesh_path) == bool(request.scan_directory):
                return GoalResponse.REJECT
            self.busy = True
            self.stop.clear()
            return GoalResponse.ACCEPT

    def cancel(self, _goal):
        self.stop.set()
        return CancelResponse.ACCEPT

    def execute(self, goal):
        result, process, directory, log = PlanSurface.Result(), None, None, None
        started = time.monotonic()
        def check():
            if self.stop.is_set() or goal.is_cancel_requested:
                raise InterruptedError('Surface planning canceled')
            if time.monotonic()-started > self.timeout:
                raise TimeoutError('Surface planning exceeded max_planning_seconds')
        try:
            request = goal.request
            parent = request.output_directory
            if not parent:
                parent = (str(Path(request.mesh_path).expanduser().resolve().parent/'trajectories')
                          if request.mesh_path else str(Path(request.scan_directory).expanduser().resolve()/'trajectories'))
            directory = new_directory(parent)
            result.output_directory = str(directory)
            job = {'directory': str(directory), 'mesh_path': request.mesh_path,
                   'scan_directory': request.scan_directory, 'frame_id': request.frame_id,
                   'program': request.program,
                   'config_file': str(Path(request.config_file or self.config_file).expanduser().resolve())}
            atomic_json(directory/'request.json', job)
            check()
            environment = dict(os.environ, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
            log = (directory/'worker.log').open('w')
            process = subprocess.Popen([sys.executable, '-m', 'preentend_planner.cli', '--job', str(directory/'request.json')],
                                        env=environment, stdout=log, stderr=log)
            position = 0
            while True:
                check()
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
                            goal.publish_feedback(PlanSurface.Feedback(**json.loads(line)))
                if process.poll() is not None:
                    break
                self.stop.wait(0.05)
            manifest = json.loads((directory/'manifest.json').read_text())
            if process.returncode != 0 or manifest['status'] != 'succeeded':
                raise RuntimeError(manifest.get('message', 'Worker failed; see worker.log'))
            plan = json.loads((directory/'trajectories.json').read_text())
            result.fitted_box_pose = ros_pose(plan['fitted_box'])
            result.fitted_box_size = Vector3(**dict(zip(('x','y','z'), plan['fitted_box']['size'])))
            result.segment_count, result.waypoint_count = manifest['segment_count'], manifest['waypoint_count']
            result.trajectories_path = str(directory/'trajectories.json')
            paths = paths_for(plan, check)
            if request.return_paths:
                result.trajectories = paths
            publication = SurfaceTrajectories(header=header_for(plan), program=plan.get('program', ''),
                mesh_path=manifest['input']['mesh_path'], trajectories_path=result.trajectories_path,
                trajectories=paths)
            preview = markers_for(plan, check)
            check()
            self.trajectories.publish(publication)
            self.markers.publish(preview)
            result.success, result.message = True, 'Surface trajectories generated'
            goal.succeed()
        except Exception as error:
            if process is not None and process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            result.success, result.message = False, str(error)
            result.trajectories, result.trajectories_path = [], ''
            result.segment_count, result.waypoint_count = 0, 0
            canceled = isinstance(error, InterruptedError)
            if directory is not None:
                path = directory/'manifest.json'
                manifest = json.loads(path.read_text()) if path.exists() else {}
                manifest.update(status='canceled' if canceled else 'failed', message=str(error))
                atomic_json(path, manifest)
            goal.canceled() if canceled and goal.is_cancel_requested else goal.abort()
        finally:
            if log is not None:
                log.close()
            with self.lock:
                self.busy = False
        return result


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node, shutdown = SurfacePlanner(), threading.Event()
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
