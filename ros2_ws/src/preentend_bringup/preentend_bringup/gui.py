"""Tk interface for managing a Gazebo car and starting scan actions."""

from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import ttk

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
import rclpy
import yaml

from custom_perception.action import RunScan
from .cars import GazeboCars


def load_plans(params_file, perception_share):
    with Path(params_file).open(encoding='utf-8') as stream:
        params = yaml.safe_load(stream) or {}
    values = params.get('scan_coordinator', {}).get('ros__parameters', {})
    relative = Path(values.get('plans_file', 'config/scan_plans.yaml'))
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('plans_file must be relative to custom_perception')
    with (Path(perception_share) / relative).open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream) or {}
    plans = document.get('plans', {})
    if not isinstance(plans, dict) or not plans:
        raise ValueError('No named scan plans are configured')
    result = {}
    for name, plan in plans.items():
        if not isinstance(plan, dict) or not isinstance(plan.get('steps'), list) or not plan['steps']:
            raise ValueError(f'Plan {name} has no steps')
        result[name] = len(plan['steps'])
    return result


class ScanClient(Node):
    def __init__(self, events):
        super().__init__('preentend_control')
        self.events = events
        self.declare_parameter('scan_params_file', '')
        self.client = ActionClient(self, RunScan, '/run_scan')
        self.goal = None

    def start(self, plan_name):
        if not self.client.server_is_ready():
            raise RuntimeError('The /run_scan action server is not available yet')
        goal = RunScan.Goal()
        goal.plan_name = plan_name
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        future.add_done_callback(self._accepted)

    def _feedback(self, message):
        feedback = message.feedback
        self.events.put(('feedback', (feedback.phase, feedback.step_index, feedback.source)))

    def _accepted(self, future):
        try:
            goal = future.result()
            if goal is None or not goal.accepted:
                self.events.put(('scan_error', 'Scan goal was rejected'))
                return
            self.goal = goal
            self.events.put(('scan_accepted', None))
            goal.get_result_async().add_done_callback(self._finished)
        except Exception as error:
            self.events.put(('scan_error', str(error)))

    def _finished(self, future):
        try:
            response = future.result()
            if response is None:
                raise RuntimeError('The scan action returned no result')
            self.events.put(('scan_result', (response.status, response.result)))
        except Exception as error:
            self.events.put(('scan_error', str(error)))
        finally:
            self.goal = None

    def cancel(self):
        if self.goal is not None:
            future = self.goal.cancel_goal_async()
            future.add_done_callback(self._cancel_response)

    def _cancel_response(self, future):
        try:
            response = future.result()
            if response is None or not response.goals_canceling:
                self.events.put(('cancel_message', 'Scan cancellation was not accepted'))
        except Exception as error:
            self.events.put(('cancel_message', f'Could not cancel scan: {error}'))


class ControlWindow:
    def __init__(self, root, node, events, cars, plans):
        self.root, self.node, self.events = root, node, events
        self.cars, self.plans = cars, plans
        self.car_busy = False
        self.scan_active = False
        self.total_steps = 0
        self.root.title('Preentend control')
        self.root.resizable(False, False)
        self.model = tk.StringVar(value=cars.models[0] if cars.models else '')
        self.scene_car = tk.StringVar()
        self.car_status = tk.StringVar(value='Checking Gazebo scene…')
        self.plan = tk.StringVar(value=next(iter(plans), ''))
        self.scan_status = tk.StringVar(value='Ready')
        self.result = tk.StringVar()
        self.progress = tk.DoubleVar(value=0.0)

        frame = ttk.Frame(root, padding=16)
        frame.grid(sticky='nsew')
        ttk.Label(frame, text='Car model').grid(row=0, column=0, sticky='w')
        self.models_widget = ttk.Combobox(frame, textvariable=self.model, values=cars.models,
                                          state='readonly', width=30)
        self.models_widget.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(4, 8))
        self.spawn_button = ttk.Button(frame, text='Spawn car', command=self.spawn)
        self.spawn_button.grid(row=2, column=0, sticky='ew', padx=(0, 4))
        self.remove_button = ttk.Button(frame, text='Remove car', command=self.remove)
        self.remove_button.grid(row=2, column=1, sticky='ew', padx=(4, 0))
        self.scene_widget = ttk.Combobox(frame, textvariable=self.scene_car, state='readonly', width=30)
        self.scene_widget.grid(row=3, column=0, columnspan=2, sticky='ew', pady=(8, 2))
        ttk.Label(frame, textvariable=self.car_status, wraplength=380).grid(
            row=4, column=0, columnspan=2, sticky='w', pady=(2, 12))
        ttk.Separator(frame).grid(row=5, column=0, columnspan=2, sticky='ew', pady=(0, 12))
        ttk.Label(frame, text='Scan plan').grid(row=6, column=0, sticky='w')
        self.plans_widget = ttk.Combobox(frame, textvariable=self.plan, values=list(plans),
                                         state='readonly', width=30)
        self.plans_widget.grid(row=7, column=0, columnspan=2, sticky='ew', pady=(4, 8))
        self.scan_button = ttk.Button(frame, text='Run scan', command=self.start_scan)
        self.scan_button.grid(row=8, column=0, sticky='ew', padx=(0, 4))
        self.cancel_button = ttk.Button(frame, text='Cancel scan', command=self.cancel_scan)
        self.cancel_button.grid(row=8, column=1, sticky='ew', padx=(4, 0))
        self.progress_widget = ttk.Progressbar(frame, variable=self.progress, mode='determinate')
        self.progress_widget.grid(row=9, column=0, columnspan=2, sticky='ew', pady=(10, 4))
        ttk.Label(frame, textvariable=self.scan_status, wraplength=380).grid(
            row=10, column=0, columnspan=2, sticky='w')
        ttk.Label(frame, textvariable=self.result, wraplength=380).grid(
            row=11, column=0, columnspan=2, sticky='w', pady=(4, 0))
        self.update_buttons()
        root.after(100, self.drain_events)
        root.after(100, self.refresh)

    def update_buttons(self):
        editable = not self.car_busy and not self.scan_active
        self.spawn_button.configure(state='normal' if editable and self.cars.models else 'disabled')
        self.remove_button.configure(state='normal' if editable and self.scene_car.get() else 'disabled')
        self.scan_button.configure(state='normal' if not self.scan_active and not self.car_busy and self.plans else 'disabled')
        self.cancel_button.configure(state='normal' if self.scan_active and self.node.goal else 'disabled')

    def car_task(self, operation):
        if self.car_busy or self.scan_active:
            return
        self.car_busy = True
        self.update_buttons()
        def worker():
            try:
                value = operation()
                self.events.put(('car_done', value))
            except Exception as error:
                self.events.put(('car_error', str(error)))
        threading.Thread(target=worker, daemon=True).start()

    def spawn(self):
        selected = self.model.get()
        self.car_status.set(f'Spawning {selected}…')
        self.car_task(lambda: ('spawned', self.cars.spawn(selected)))

    def remove(self):
        selected = self.scene_car.get()
        if not selected:
            return
        self.car_status.set(f'Removing {selected}…')
        self.car_task(lambda: ('removed', self.cars.remove(selected)))

    def refresh(self):
        if not self.car_busy and not self.scan_active:
            self.car_task(lambda: ('scene', self.cars.scene_cars()))
        self.root.after(3000, self.refresh)

    def start_scan(self):
        selected = self.plan.get()
        if selected not in self.plans:
            self.scan_status.set('Select a configured scan plan')
            return
        self.total_steps = self.plans[selected]
        self.progress.set(0)
        self.progress_widget.configure(maximum=self.total_steps + 1)
        self.scan_status.set('Sending scan goal…')
        self.result.set('')
        self.scan_active = True
        self.update_buttons()
        try:
            self.node.start(selected)
        except Exception as error:
            self.scan_active = False
            self.scan_status.set(str(error))
            self.update_buttons()

    def cancel_scan(self):
        self.node.cancel()
        self.scan_status.set('Cancelling scan…')

    def drain_events(self):
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == 'car_done':
                    self.car_busy = False
                    operation, payload = value
                    if operation == 'scene':
                        self.scene_widget.configure(values=payload)
                        if self.scene_car.get() not in payload:
                            self.scene_car.set(payload[0] if payload else '')
                        self.car_status.set('Car in scene' if payload else 'No car in scene')
                    else:
                        self.car_status.set(f'Car {operation}: {payload}')
                        if operation == 'spawned':
                            self.scene_widget.configure(values=[payload])
                            self.scene_car.set(payload)
                        else:
                            self.scene_widget.configure(values=[])
                            self.scene_car.set('')
                        self.root.after(100, self.refresh_once)
                elif kind == 'car_error':
                    self.car_busy = False
                    self.car_status.set(value)
                elif kind == 'scan_accepted':
                    self.scan_status.set('Scan accepted; waiting for feedback')
                elif kind == 'feedback':
                    phase, step, source = value
                    completed = min(step, self.total_steps)
                    self.progress.set(completed)
                    step_text = f'{step + 1}/{self.total_steps}' if step < self.total_steps else 'processing'
                    self.scan_status.set(f'{phase} · step {step_text}' + (f' · {source}' if source else ''))
                elif kind == 'scan_result':
                    status, result = value
                    self.scan_active = False
                    if status == GoalStatus.STATUS_SUCCEEDED and result.status:
                        self.progress.set(self.total_steps + 1)
                        self.scan_status.set('Scan completed')
                    elif status == GoalStatus.STATUS_CANCELED:
                        self.scan_status.set('Scan cancelled')
                    else:
                        self.scan_status.set('Scan failed')
                    self.result.set(result.message + (f'\n{result.output_directory}' if result.output_directory else ''))
                elif kind == 'scan_error':
                    self.scan_active = False
                    self.scan_status.set('Scan failed')
                    self.result.set(value)
                elif kind == 'cancel_message':
                    self.scan_status.set(value)
                self.update_buttons()
        except queue.Empty:
            pass
        self.root.after(100, self.drain_events)

    def refresh_once(self):
        if not self.car_busy and not self.scan_active:
            self.car_task(lambda: ('scene', self.cars.scene_cars()))


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        events = queue.Queue()
        node = ScanClient(events)
        params_file = node.get_parameter('scan_params_file').value
        perception_share = get_package_share_directory('custom_perception')
        if not params_file:
            params_file = str(Path(perception_share) / 'config' / 'scan_coordinator.yaml')
        plans = load_plans(params_file, perception_share)
        car_share = get_package_share_directory('car_descriptions')
        cars = GazeboCars(Path(car_share) / 'models')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        def spin():
            try:
                executor.spin()
            except ExternalShutdownException:
                pass
        spin_thread = threading.Thread(target=spin, daemon=True)
        spin_thread.start()
        root = tk.Tk()
        ControlWindow(root, node, events, cars, plans)
        try:
            root.mainloop()
        except KeyboardInterrupt:
            pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
