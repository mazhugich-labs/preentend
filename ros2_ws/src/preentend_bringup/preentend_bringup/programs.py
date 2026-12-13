"""Nonblocking ROS action control for programs offered by the control panel."""
import threading
import time
from pathlib import Path
import yaml

from action_msgs.msg import GoalStatus
from preentend_perception.action import Scan
from preentend_planner.action import PlanSurface
from preentend_wash.action import Wash
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from .scan_sources import completed_mesh_scan, latest_completed_scan, completed_surface_plan, latest_completed_plan


class ProgramClient(Node):
    names = ('Perception', 'Planning', 'Wash')

    def __init__(self, events, action_name='/action_scan', planning_action_name='/action_plan_surface',
                 scan_output_directory=None, wash_action_name='/action_wash'):
        super().__init__('preentend_control_programs')
        self.events = events
        self.lock = threading.RLock()
        self.state = 'idle'
        self.selected = 'Perception'
        self.message = 'Waiting for perception pipeline…'
        self.ready = False
        self.goal = None
        self.ticket = 0
        config_file = self.declare_parameter('scan_config_file', '').value
        default_directory = '/home/ros2_ws/scan_results'
        if config_file:
            config = yaml.safe_load(Path(config_file).expanduser().read_text())
            default_directory = config['output_directory']
        self.scan_root = self.declare_parameter('scan_output_directory', scan_output_directory or default_directory).value
        self.forced_scan = self.declare_parameter('planning_scan_directory', '').value
        self.planning_program = self.declare_parameter('planning_program', '').value
        self.forced_plan = self.declare_parameter('wash_trajectories_path','').value
        self.scan_source, self.last_scan, self.next_scan_check = '', '', 0.0
        self._availability_state = None
        self.action_clients = {'Perception': ActionClient(self, Scan, action_name),
                        'Planning': ActionClient(self, PlanSurface, planning_action_name),
                        'Wash': ActionClient(self, Wash, wash_action_name)}
        self.timer = self.create_timer(0.25, self._readiness,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._emit()

    @property
    def client(self):
        return self.action_clients[self.selected]

    def destroy_clients(self):
        for client in self.action_clients.values():
            client.destroy()

    def _scan_input(self, force=False):
        now = time.monotonic()
        if force or now >= self.next_scan_check:
            self.next_scan_check = now+1.0
            self.scan_source = ((str(Path(self.forced_scan).expanduser().resolve())
                                 if completed_mesh_scan(self.forced_scan) else '') if self.forced_scan
                                else latest_completed_scan(self.scan_root, self.last_scan))
        return self.scan_source

    def _availability(self, force=False):
        if not self.client.server_is_ready():
            return False, self.selected+' pipeline unavailable'
        if self.selected == 'Wash' and self.forced_plan:
            if not completed_surface_plan(self.forced_plan):
                return False,'Wash needs a successful surface plan'
            return True,'Wash ready — '+Path(self.forced_plan).parent.name
        if self.selected in ('Planning','Wash'):
            scan = self._scan_input(force)
            if not scan:
                return False, self.selected+' needs a successful perception scan with a surface mesh'
            return True, self.selected+' ready — '+Path(scan).name
        return True, 'Perception ready'

    def select(self, name):
        with self.lock:
            if self.state != 'idle':
                return False
            if name not in self.names:
                raise ValueError('Unknown program: '+name)
            self.selected = name
            self.ready, self.message = self._availability(force=True)
            self._availability_state = (self.ready, self.message)
            self._emit()
            return True

    @property
    def active(self):
        with self.lock:
            return self.state != 'idle'

    def _emit(self):
        self.events.put(('program', {'state': self.state, 'message': self.message,
                                     'ready': self.ready, 'program': self.selected,
                                     'scan_directory': self.scan_source if self.selected in ('Planning','Wash') else ''}))

    def _readiness(self):
        with self.lock:
            if self.state != 'idle':
                return
            availability = self._availability()
            if availability != self._availability_state:
                self.ready, self.message = availability
                self._availability_state = availability
                self._emit()

    def start(self):
        with self.lock:
            if self.state != 'idle':
                return
            self.ready, reason = self._availability(force=True)
            if not self.ready:
                self.message = reason
                self._emit()
                return
            self.ticket += 1
            ticket = self.ticket
            self.state, self.message = 'starting', 'Starting '+self.selected+'…'
            self._emit()
            try:
                request = (Scan.Goal() if self.selected == 'Perception' else
                           PlanSurface.Goal(scan_directory=self.scan_source, program=self.planning_program))
                if self.selected=='Wash':
                    plan=self.forced_plan or latest_completed_plan(self.scan_source,self.planning_program)
                    request=Wash.Goal(trajectories_path=plan,scan_directory='' if plan else self.scan_source,
                                      program=self.planning_program)
                future = self.client.send_goal_async(
                    request, feedback_callback=lambda msg: self._feedback(ticket, msg))
                future.add_done_callback(lambda future: self._accepted(ticket, future))
            except Exception as error:
                self._idle('Could not start '+self.selected+': ' + str(error))

    def stop(self):
        with self.lock:
            if self.state in ('idle', 'stopping'):
                return
            self.state, self.message = 'stopping', 'Stopping '+self.selected+'…'
            self._emit()
            # Stop can be clicked before goal acceptance. Cancel as soon as it arrives.
            if self.goal is not None:
                self._cancel(self.ticket, self.goal)

    def _idle(self, message):
        self.state, self.message, self.goal = 'idle', message, None
        self.ready, reason = self._availability()
        self._availability_state = (self.ready, reason)
        self._emit()

    def _accepted(self, ticket, future):
        with self.lock:
            if ticket != self.ticket:
                return
            try:
                handle = future.result()
                if handle is None or not handle.accepted:
                    self._idle(self.selected+' request rejected; another request may be running')
                    return
                self.goal = handle
                handle.get_result_async().add_done_callback(lambda result: self._finished(ticket, result))
                if self.state == 'stopping':
                    self._cancel(ticket, handle)
                else:
                    self.state, self.message = 'running', self.selected+' running'
                    self._emit()
            except Exception as error:
                self._idle('Could not start '+self.selected+': ' + str(error))

    def _feedback(self, ticket, message):
        with self.lock:
            if ticket != self.ticket or self.state not in ('starting', 'running'):
                return
            feedback = message.feedback
            if self.selected == 'Perception':
                self.message = 'Perception: %s — target %d, processed %d' % (
                    feedback.stage.replace('_', ' '), feedback.target_index + 1, feedback.completed_targets)
            elif self.selected=='Planning':
                self.message = 'Planning: %s — %d/%d' % (
                    feedback.stage.replace('_', ' '), feedback.completed_patterns, feedback.total_patterns)
                if feedback.pattern:
                    self.message += ' — '+feedback.pattern
            else:
                self.message='Wash: %s — %d/%d' % (feedback.stage.replace('_',' '),
                    feedback.completed_waypoints,feedback.total_waypoints)
            if feedback.message:
                self.message += ' — ' + feedback.message
            self._emit()

    def _cancel(self, ticket, handle):
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(lambda future: self._canceled(ticket, handle, future))
        except Exception as error:
            self.state = 'running'
            self.message = 'Could not stop '+self.selected+': ' + str(error)
            self._emit()

    def _canceled(self, ticket, handle, future):
        with self.lock:
            if ticket != self.ticket or self.goal is not handle or self.state == 'idle':
                return
            try:
                response = future.result()
                if response is None or not response.goals_canceling:
                    self.state = 'running'
                    self.message = 'Stop request rejected; '+self.selected+' is still running'
                    self._emit()
            except Exception as error:
                self.state = 'running'
                self.message = 'Could not stop '+self.selected+': ' + str(error)
                self._emit()

    def _finished(self, ticket, future):
        with self.lock:
            if ticket != self.ticket or self.state == 'idle':
                return
            try:
                response = future.result()
                if response.status == GoalStatus.STATUS_CANCELED:
                    self._idle(self.selected+' stopped')
                elif response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success:
                    if self.selected == 'Perception':
                        self.last_scan = response.result.output_directory
                        self.next_scan_check = 0.0
                        path = (response.result.processed_cloud_path or response.result.final_cloud_path or
                                response.result.output_directory)
                        self._idle('Perception complete' + (': ' + path if path else ''))
                    elif self.selected=='Planning':
                        self._idle('Planning complete: %d segments, %d poses — %s' % (
                            response.result.segment_count, response.result.waypoint_count,
                            response.result.trajectories_path or response.result.output_directory))
                    else:
                        self._idle('Wash complete: %d waypoints, %.1f s — %s' % (
                            response.result.waypoint_count,response.result.duration,response.result.output_directory))
                else:
                    self._idle(self.selected+' failed: ' + response.result.message)
            except Exception as error:
                self._idle(self.selected+' failed: ' + str(error))
