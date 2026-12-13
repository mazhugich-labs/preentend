"""Exercise the panel's ROS action client against a real, controllable action server."""
import queue
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from preentend_perception.action import Scan
from preentend_planner.action import PlanSurface
from preentend_wash.action import Wash
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node

from preentend_bringup.programs import ProgramClient


class ScanServer(Node):
    def __init__(self):
        super().__init__('panel_test_scan_server')
        self.mode = 'hold'
        self.requests = 0
        self.cancellations = 0
        self.finish = threading.Event()
        self.server = ActionServer(self, Scan, '/panel_test/scan', self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())

    def accept(self, _request):
        self.requests += 1
        if self.mode == 'reject':
            return GoalResponse.REJECT
        if self.mode == 'slow_accept':
            time.sleep(0.25)
        return GoalResponse.ACCEPT

    def cancel(self, _goal):
        if self.mode == 'reject_cancel':
            return CancelResponse.REJECT
        self.cancellations += 1
        return CancelResponse.ACCEPT

    def execute(self, goal):
        goal.publish_feedback(Scan.Feedback(stage='capturing', target_index=1,
                                           completed_targets=1))
        result = Scan.Result()
        if self.mode == 'failure':
            result.message = 'Camera snapshots timed out'
            goal.abort()
            return result
        deadline = time.monotonic() + 5
        while self.mode != 'success' and not self.finish.is_set() and time.monotonic() < deadline:
            if goal.is_cancel_requested:
                goal.canceled()
                return result
            time.sleep(0.01)
        result.success = True
        result.final_cloud_path = '/tmp/panel_test_scan/stage_14.pcd'
        if self.mode == 'processed':
            result.processed_cloud_path = '/tmp/panel_test_scan/processing/run/processed.pcd'
        goal.succeed()
        return result


class PlanningServer(Node):
    def __init__(self):
        super().__init__('panel_test_planning_server')
        self.mode, self.requests, self.cancellations = 'hold', [], 0
        self.finish = threading.Event()
        self.server = ActionServer(self,PlanSurface,'/panel_test/plan',self.execute,
            goal_callback=self.accept,cancel_callback=self.cancel,callback_group=ReentrantCallbackGroup())

    def accept(self, request):
        self.requests.append(request)
        if self.mode == 'slow_accept':
            time.sleep(.25)
        return GoalResponse.ACCEPT

    def cancel(self, _goal):
        self.cancellations += 1
        return CancelResponse.ACCEPT

    def execute(self, goal):
        goal.publish_feedback(PlanSurface.Feedback(stage='projecting',pattern='left_hidden_1',
                                                   completed_patterns=1,total_patterns=6))
        result = PlanSurface.Result()
        if self.mode == 'failure':
            result.message = 'No usable mesh projection'
            goal.abort()
            return result
        deadline = time.monotonic()+5
        while self.mode != 'success' and not self.finish.is_set() and time.monotonic()<deadline:
            if goal.is_cancel_requested:
                goal.canceled()
                return result
            time.sleep(.01)
        result.success, result.segment_count, result.waypoint_count = True, 6, 480
        result.trajectories_path = '/tmp/panel_test_scan/trajectories/run/trajectories.json'
        goal.succeed()
        return result


class WashServer(Node):
    def __init__(self):
        super().__init__('panel_test_wash_server')
        self.mode='hold'; self.requests=[]; self.cancellations=0; self.finish=threading.Event()
        self.server=ActionServer(self,Wash,'/panel_test/wash',self.execute,
            cancel_callback=self.cancel,callback_group=ReentrantCallbackGroup())
    def cancel(self,_goal):
        self.cancellations+=1
        return CancelResponse.ACCEPT
    def execute(self,goal):
        self.requests.append(goal.request)
        goal.publish_feedback(Wash.Feedback(stage='executing',completed_waypoints=5,total_waypoints=20))
        result=Wash.Result()
        if self.mode=='failure':
            result.message='Paired IK unreachable'; goal.abort(); return result
        while self.mode!='success' and not self.finish.is_set():
            if goal.is_cancel_requested:
                goal.canceled(); return result
            time.sleep(.01)
        result.success=True; result.waypoint_count=20; result.duration=12.
        result.output_directory='/tmp/wash_test'; goal.succeed(); return result


class ProgramClientTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.events = queue.Queue()
        cls.temp = tempfile.TemporaryDirectory()
        cls.scan_root = Path(cls.temp.name)
        scan = cls.scan_root/'scan_good'
        scan.mkdir()
        (scan/'surface.ply').write_text('test mesh')
        (scan/'manifest.json').write_text(json.dumps({'status':'succeeded','post_processing':{
            'status':'succeeded','mesh_path':str(scan/'surface.ply')}}))
        cls.server = ScanServer()
        cls.planner = PlanningServer()
        cls.washer = WashServer()
        cls.programs = ProgramClient(cls.events, '/panel_test/scan','/panel_test/plan',str(cls.scan_root),'/panel_test/wash')
        cls.server_executor = MultiThreadedExecutor(num_threads=4)
        cls.server_executor.add_node(cls.server)
        cls.server_executor.add_node(cls.planner)
        cls.server_executor.add_node(cls.washer)
        cls.client_executor = SingleThreadedExecutor()
        cls.client_executor.add_node(cls.programs)
        cls.threads = [threading.Thread(target=executor.spin, daemon=True)
                       for executor in (cls.server_executor, cls.client_executor)]
        for thread in cls.threads:
            thread.start()
        deadline = time.monotonic() + 10
        while not cls.programs.client.server_is_ready() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert cls.programs.client.server_is_ready()
        assert cls.programs.action_clients['Planning'].wait_for_server(timeout_sec=10)
        assert cls.programs.action_clients['Wash'].wait_for_server(timeout_sec=10)

    @classmethod
    def tearDownClass(cls):
        cls.server.finish.set()
        cls.planner.finish.set()
        cls.washer.finish.set()
        cls.programs.stop()
        deadline = time.monotonic() + 5
        while cls.programs.active and time.monotonic() < deadline:
            time.sleep(0.01)
        cls.server_executor.shutdown(timeout_sec=5)
        cls.client_executor.shutdown(timeout_sec=5)
        for thread in cls.threads:
            thread.join(timeout=5)
        cls.programs.destroy_clients()
        cls.planner.server.destroy()
        cls.planner.destroy_node()
        cls.washer.server.destroy()
        cls.washer.destroy_node()
        cls.server.server.destroy()
        cls.programs.destroy_node()
        cls.server.destroy_node()
        rclpy.shutdown()
        cls.temp.cleanup()

    def setUp(self):
        self.server.mode = 'hold'
        self.server.requests = 0
        self.server.cancellations = 0
        self.server.finish.clear()
        self.planner.mode, self.planner.cancellations = 'hold', 0
        self.planner.requests.clear()
        self.planner.finish.clear()
        self.washer.mode='hold'; self.washer.requests.clear(); self.washer.cancellations=0; self.washer.finish.clear()
        self.programs.scan_root, self.programs.last_scan = str(self.scan_root), ''
        self.programs.planning_program = ''
        self.programs.forced_plan = ''
        self.programs.select('Perception')
        while not self.events.empty():
            self.events.get_nowait()

    def event(self, state, message='', timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                kind, value = self.events.get(timeout=0.1)
            except queue.Empty:
                continue
            if kind == 'program' and value['state'] == state and message in value['message']:
                return value
        self.fail('Missing program event: %s %s' % (state, message))

    def test_start_feedback_stop_and_duplicate_start(self):
        self.programs.start()
        self.programs.start()
        self.event('running')
        self.event('running', 'target 2')
        self.programs.stop()
        self.event('idle', 'stopped')
        self.assertEqual(self.server.requests, 1)
        self.assertEqual(self.server.cancellations, 1)
        self.assertFalse(self.programs.active)

    def test_stop_before_goal_acceptance(self):
        self.server.mode = 'slow_accept'
        self.programs.start()
        self.programs.stop()
        self.event('stopping')
        self.event('idle', 'stopped')
        self.assertEqual(self.server.cancellations, 1)

    def test_success_reports_saved_cloud(self):
        self.server.mode = 'success'
        self.programs.start()
        update = self.event('idle', 'complete')
        self.assertIn('stage_14.pcd', update['message'])

    def test_success_reports_post_processed_cloud(self):
        self.server.mode = 'processed'
        self.server.finish.set()
        self.programs.start()
        update = self.event('idle', 'complete')
        self.assertIn('/processing/run/processed.pcd', update['message'])

    def test_rejected_goal_returns_to_idle(self):
        self.server.mode = 'reject'
        self.programs.start()
        self.event('idle', 'rejected')
        self.assertFalse(self.programs.active)

    def test_failed_scan_reports_reason(self):
        self.server.mode = 'failure'
        self.programs.start()
        self.event('idle', 'Camera snapshots timed out')

    def test_rejected_cancellation_keeps_program_active(self):
        self.server.mode = 'reject_cancel'
        self.programs.start()
        self.event('running')
        self.programs.stop()
        self.event('running', 'Stop request rejected')
        self.assertTrue(self.programs.active)
        self.server.finish.set()
        self.event('idle', 'complete')

    def test_unavailable_action_does_not_send_goal(self):
        events = queue.Queue()
        unavailable = ProgramClient(events, '/panel_test/missing')
        try:
            unavailable.start()
            self.assertFalse(unavailable.active)
            messages = []
            while not events.empty():
                messages.append(events.get_nowait()[1]['message'])
            self.assertIn('Perception pipeline unavailable', messages)
        finally:
            unavailable.destroy_clients()
            unavailable.destroy_node()

    def test_planning_selects_completed_scan_and_reports_saved_trajectories(self):
        self.planner.mode = 'success'
        self.programs.planning_program = 'quick_rinse'
        self.assertTrue(self.programs.select('Planning'))
        self.assertTrue(self.programs.ready)
        self.programs.start()
        update = self.event('idle','Planning complete')
        self.assertIn('6 segments, 480 poses',update['message'])
        self.assertIn('trajectories.json',update['message'])
        self.assertEqual(len(self.planner.requests),1)
        self.assertEqual(self.planner.requests[0].scan_directory,str(self.scan_root/'scan_good'))
        self.assertEqual(self.planner.requests[0].program,'quick_rinse')

    def test_wash_feedback_stop_and_selection_lock(self):
        self.assertTrue(self.programs.select('Wash'))
        self.programs.start()
        self.event('running','Wash: executing')
        self.assertFalse(self.programs.select('Perception'))
        self.programs.stop()
        self.event('idle','Wash stopped')
        self.assertEqual(self.washer.cancellations,1)

    def test_wash_reuses_latest_successful_surface_plan(self):
        directory=self.scan_root/'scan_good/trajectories/plan_wash'
        directory.mkdir(parents=True,exist_ok=True)
        path=directory/'trajectories.json'; path.write_text('{}')
        (directory/'manifest.json').write_text(json.dumps({'status':'succeeded'}))
        self.washer.mode='success'
        self.programs.select('Wash'); self.programs.start()
        self.event('idle','Wash complete: 20 waypoints')
        self.assertEqual(self.washer.requests[-1].trajectories_path,str(path))
        self.assertEqual(self.washer.requests[-1].scan_directory,'')

    def test_wash_reports_kinematic_failure(self):
        self.washer.mode='failure'
        self.programs.select('Wash'); self.programs.start()
        self.event('idle','Paired IK unreachable')

    def test_planning_feedback_stop_and_selection_lock(self):
        self.programs.select('Planning')
        self.programs.start()
        self.event('running','left_hidden_1')
        self.assertFalse(self.programs.select('Perception'))
        self.assertEqual(self.programs.selected,'Planning')
        self.programs.stop()
        self.event('idle','Planning stopped')
        self.assertEqual(self.planner.cancellations,1)

    def test_planning_stop_before_acceptance(self):
        self.planner.mode = 'slow_accept'
        self.programs.select('Planning')
        self.programs.start()
        self.programs.stop()
        self.event('idle','Planning stopped')
        self.assertEqual(self.planner.cancellations,1)

    def test_planning_failure_is_reported(self):
        self.planner.mode = 'failure'
        self.programs.select('Planning')
        self.programs.start()
        self.event('idle','Planning failed: No usable mesh projection')

    def test_planning_without_scan_does_not_send_goal(self):
        self.programs.scan_root = str(self.scan_root/'missing')
        self.programs.select('Planning')
        self.assertFalse(self.programs.ready)
        self.programs.start()
        self.event('idle','needs a successful perception scan')
        self.assertFalse(self.planner.requests)


if __name__ == '__main__':
    unittest.main()
