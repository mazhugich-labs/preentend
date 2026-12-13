"""Exercise the installed ROS action, isolated worker, feedback, previews and cancellation."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
import open3d as o3d
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray
import yaml
from preentend_planner.action import PlanSurface
from preentend_planner.msg import SurfaceTrajectories


def wait(future, timeout=20):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    if not future.done() and not ready.wait(timeout):
        raise TimeoutError('ROS planner test future timed out')
    return future.result()


class SurfaceActionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        cls.mesh = cls.root/'surface.ply'
        o3d.io.write_triangle_mesh(str(cls.mesh),
            o3d.geometry.TriangleMesh.create_box(4.,2.,1.).translate([-2.,-1.,-.5]))
        (cls.root/'manifest.json').write_text(json.dumps({'frame_id':'world','stamp':{'sec':42,'nanosec':7}}))
        cls.config = cls.root/'patterns.yaml'
        cls.config.write_text(yaml.safe_dump({'version':1, 'bbox':{'method':'axis_aligned'},
            'patterns':[{'name':'roof','face':'+z','drawing':{
                'plugin':'preentend_planner.patterns:Raster',
                'parameters':{'line_spacing':.5,'point_spacing':.05,'margin':.1}}}]}))
        cls.family_config = cls.root/'programs.yaml'
        cls.family_config.write_text(yaml.safe_dump({'version':1,'bbox':{'method':'axis_aligned'},
            'path_family':{'plugin':'preentend_planner.families:MirroredLongitudinal',
                'parameters':{'ground_plane_z':-.5,
                    'endpoints':{'mid_plane_offset':.6,'ground_plane_offset':.7}}},
            'program':'quick_rinse','programs':{'quick_rinse':{'hidden_paths':1},
                                              'more_passes':{'hidden_paths':3}}}))
        cls.pid_file = cls.root/'native.pid'
        (cls.root/'native_drawing.py').write_text(
            'import ctypes, os, numpy as np\nfrom pathlib import Path\n'
            'from preentend_planner.patterns import Drawing\n'
            'class Block(Drawing):\n'
            ' def __init__(self, pid_file): self.pid_file = pid_file\n'
            ' def draw(self,width,height,limit):\n'
            '  Path(self.pid_file).write_text(str(os.getpid()))\n'
            '  ctypes.CDLL(None).sleep(60)\n'
            '  return [np.array([[-.1,0],[.1,0]])]\n')
        cls.block_config = cls.root/'block.yaml'
        cls.block_config.write_text(yaml.safe_dump({'version':1,'patterns':[{
            'name':'native','face':'+z','drawing':{'plugin':'native_drawing:Block',
            'parameters':{'pid_file':str(cls.pid_file)}}}]}))
        rclpy.init()
        cls.node = rclpy.create_node('surface_planner_test_client')
        cls.client = ActionClient(cls.node, PlanSurface, '/planner_test/action_plan_surface')
        cls.previews = []
        cls.published = []
        cls.path_subscription = cls.node.create_subscription(SurfaceTrajectories,'/planner_test/surface_plan/trajectories',
            cls.published.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                           reliability=ReliabilityPolicy.RELIABLE))
        cls.subscription = cls.node.create_subscription(MarkerArray, '/planner_test/surface_plan/markers',
            cls.previews.append, QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                           reliability=ReliabilityPolicy.RELIABLE))
        cls.executor = MultiThreadedExecutor(num_threads=3)
        cls.executor.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.executor.spin,daemon=True)
        cls.spin.start()
        executable = Path(get_package_prefix('preentend_planner'))/'lib/preentend_planner/action_plan_surface'
        cls.log = (cls.root/'server.log').open('w+')
        cls.process = subprocess.Popen([str(executable),'--ros-args','-r','__ns:=/planner_test',
            '-p','config_file:='+str(cls.config),'-p','max_planning_seconds:=5.0'],
            stdout=cls.log,stderr=cls.log,
            env=dict(os.environ,PYTHONPATH=str(cls.root)+os.pathsep+os.environ.get('PYTHONPATH','')))
        if not cls.client.wait_for_server(timeout_sec=15):
            cls.log.seek(0)
            raise RuntimeError(cls.log.read())

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            cls.process.send_signal(signal.SIGINT)
            cls.process.wait(timeout=8)
        cls.executor.shutdown()
        cls.spin.join(timeout=3)
        cls.client.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.log.close()
        cls.temp.cleanup()

    def setUp(self):
        self.feedback = []
        self.pid_file.unlink(missing_ok=True)

    def send(self, **kwargs):
        request = PlanSurface.Goal(mesh_path=str(self.mesh),output_directory=str(self.root/'outputs'),**kwargs)
        goal = wait(self.client.send_goal_async(request,feedback_callback=lambda msg:self.feedback.append(msg.feedback)))
        self.assertTrue(goal.accepted)
        return goal

    def native_pid(self):
        deadline = time.monotonic()+8
        while time.monotonic()<deadline:
            if self.pid_file.exists():
                return int(self.pid_file.read_text())
            time.sleep(.02)
        self.fail('Native drawing did not start')

    def test_success_returns_paths_and_publishes_preview_without_changing_mesh(self):
        digest = hashlib.sha256(self.mesh.read_bytes()).hexdigest()
        response = wait(self.send(return_paths=True).get_result_async())
        result = response.result
        self.assertEqual(response.status,GoalStatus.STATUS_SUCCEEDED,result.message)
        self.assertTrue(result.success)
        self.assertGreater(result.segment_count,1)
        self.assertEqual(result.segment_count,len(result.trajectories))
        self.assertEqual(sum(len(p.path.poses) for p in result.trajectories),result.waypoint_count)
        self.assertEqual(result.trajectories[0].path.header.frame_id,'world')
        self.assertEqual(result.trajectories[0].path.header.stamp.sec,42)
        self.assertEqual(result.fitted_box_size.x,4.)
        self.assertTrue(Path(result.trajectories_path).is_file())
        self.assertTrue((Path(result.output_directory)/'tool_paths.ply').is_file())
        self.assertTrue(any(f.stage=='projecting' for f in self.feedback))
        deadline = time.monotonic()+2
        while not self.previews and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertTrue(self.previews)
        publication=self.publication(result.trajectories_path)
        self.assertEqual(len(publication.trajectories),result.segment_count)
        self.assertEqual(sum(len(p.path.poses) for p in publication.trajectories),result.waypoint_count)
        self.assertEqual(publication.header.frame_id,'world')
        self.assertEqual(publication.mesh_path,str(self.mesh))
        self.assertEqual(digest,hashlib.sha256(self.mesh.read_bytes()).hexdigest())

    def publication(self, path):
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            matches=[p for p in self.published if p.trajectories_path==path]
            if matches:
                return matches[-1]
            time.sleep(.02)
        self.fail('Successful plan was not published')

    def test_frame_mismatch_aborts_without_returning_paths(self):
        response = wait(self.send(frame_id='camera').get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_ABORTED)
        self.assertIn('differs',response.result.message)
        self.assertFalse(response.result.trajectories)

    def test_family_program_selection_returns_generated_paths_and_metadata(self):
        response = wait(self.send(config_file=str(self.family_config),program='more_passes',
                                   return_paths=True).get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_SUCCEEDED,response.result.message)
        directory = Path(response.result.output_directory)
        manifest = json.loads((directory/'manifest.json').read_text())
        self.assertEqual(manifest['program'],'more_passes')
        self.assertEqual(manifest['source_path_count'],10)
        self.assertEqual(len(manifest['patterns']),10)
        self.assertTrue((directory/'source_paths.ply').is_file())
        self.assertTrue(any(f.total_patterns==10 for f in self.feedback))
        names = {path.pattern for path in response.result.trajectories}
        self.assertTrue({'left_start','left_end','right_start','right_end'} <= names)

    def test_unknown_family_program_reports_selection_error(self):
        response = wait(self.send(config_file=str(self.family_config),program='missing').get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_ABORTED)
        self.assertIn('Unknown program',response.result.message)

    def test_file_only_result_and_completed_scan_input(self):
        scan = self.root/'scan'
        scan.mkdir()
        (scan/'manifest.json').write_text(json.dumps({'status':'succeeded','post_processing':{
            'status':'succeeded','mesh_path':str(self.mesh)}}))
        goal = wait(self.client.send_goal_async(PlanSurface.Goal(scan_directory=str(scan))))
        self.assertTrue(goal.accepted)
        response = wait(goal.get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_SUCCEEDED,response.result.message)
        self.assertFalse(response.result.trajectories)
        self.assertTrue(self.publication(response.result.trajectories_path).trajectories)
        self.assertEqual(Path(response.result.output_directory).parent,scan/'trajectories')

    def test_retained_paths_and_markers_reach_subscribers_after_success(self):
        response=wait(self.send().get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_SUCCEEDED,response.result.message)
        messages,previews=[],[]
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        subscriptions=[self.node.create_subscription(SurfaceTrajectories,'/planner_test/surface_plan/trajectories',messages.append,qos),
                       self.node.create_subscription(MarkerArray,'/planner_test/surface_plan/markers',previews.append,qos)]
        try:
            deadline=time.monotonic()+3
            while (not messages or not previews) and time.monotonic()<deadline:
                time.sleep(.02)
            self.assertTrue(messages)
            self.assertTrue(previews)
            self.assertEqual(messages[-1].trajectories_path,response.result.trajectories_path)
            strips=[m for m in previews[-1].markers if m.type==m.LINE_STRIP]
            self.assertEqual(len(strips),len(messages[-1].trajectories))
            self.assertEqual([len(m.points) for m in strips],
                             [len(p.path.poses) for p in messages[-1].trajectories])
        finally:
            for subscription in subscriptions:
                self.node.destroy_subscription(subscription)

    def test_cancel_native_drawing_reject_overlap_and_release_worker(self):
        goal = self.send(config_file=str(self.block_config))
        pid = self.native_pid()
        other = wait(self.client.send_goal_async(PlanSurface.Goal(mesh_path=str(self.mesh))))
        self.assertFalse(other.accepted)
        wait(goal.cancel_goal_async())
        response = wait(goal.get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_CANCELED,response.result.message)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid,0)
        manifest = json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        self.assertEqual(manifest['status'],'canceled')

    def test_timeout_terminates_native_worker(self):
        goal = self.send(config_file=str(self.block_config))
        pid = self.native_pid()
        response = wait(goal.get_result_async())
        self.assertEqual(response.status,GoalStatus.STATUS_ABORTED)
        self.assertIn('max_planning_seconds',response.result.message)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid,0)

    def test_z_shutdown_stops_native_worker(self):
        goal = self.send(config_file=str(self.block_config))
        pid = self.native_pid()
        self.process.send_signal(signal.SIGINT)
        self.assertEqual(self.process.wait(timeout=8),0)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid,0)


if __name__ == '__main__':
    unittest.main()
