"""Tk control panel; ROS callbacks communicate with widgets through an event queue."""
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from .cars import GazeboCars
from .programs import ProgramClient


class ControlPanel:
    def __init__(self, root, programs, events, cars=None):
        self.root, self.programs, self.events = root, programs, events
        self.cars = cars if cars is not None else GazeboCars(
            get_package_share_directory('car_descriptions') + '/models')
        self.busy = False
        self.mutating_car = False
        self.present = None
        self.program_state, self.program_ready = 'idle', False
        self.closed = False
        self.poll_id, self.refresh_id = None, None
        root.title('Preentend control panel')
        frame = ttk.Frame(root, padding=12)
        frame.grid(sticky='nsew')
        self.selection = tk.StringVar(value=self.cars.models[0] if self.cars.models else '')
        self.dropdown = ttk.Combobox(frame, textvariable=self.selection, values=self.cars.models,
                                     state='readonly', width=25)
        self.dropdown.grid(row=0, column=0, columnspan=2, sticky='ew', pady=(0, 8))
        self.spawn_button = ttk.Button(frame, text='Spawn car', command=self.spawn)
        self.spawn_button.grid(row=1, column=0, padx=(0, 4))
        self.remove_button = ttk.Button(frame, text='Remove car', command=self.remove)
        self.remove_button.grid(row=1, column=1, padx=(4, 0))
        self.status = tk.StringVar(value='Connecting to Gazebo…')
        ttk.Label(frame, textvariable=self.status, wraplength=420).grid(
            row=2, column=0, columnspan=2, sticky='w', pady=(8, 0))
        ttk.Label(frame, text='Programs').grid(row=3, column=0, columnspan=2,
                                              sticky='w', pady=(16, 4))
        self.program_selection = tk.StringVar(value='Perception')
        self.program_dropdown = ttk.Combobox(frame, textvariable=self.program_selection,
                                             values=programs.names, state='readonly', width=25)
        self.program_dropdown.bind('<<ComboboxSelected>>', self.select_program)
        self.program_dropdown.grid(row=4, column=0, sticky='ew', padx=(0, 8))
        self.program_button = ttk.Button(frame, text='Start', command=self.toggle_program)
        self.program_button.grid(row=4, column=1)
        self.program_status = tk.StringVar(value='Waiting for perception pipeline…')
        ttk.Label(frame, textvariable=self.program_status, wraplength=420).grid(
            row=5, column=0, columnspan=2, sticky='w', pady=(8, 0))
        self.update_buttons()
        self.refresh()
        self.poll_id = self.root.after(100, self.process_events)
        root.protocol('WM_DELETE_WINDOW', self.close)

    def update_buttons(self):
        program_active = self.program_state != 'idle'
        car_enabled = not self.busy and not program_active
        self.spawn_button.config(state='normal' if car_enabled and self.present == [] and self.cars.models else 'disabled')
        self.remove_button.config(state='normal' if car_enabled and self.present else 'disabled')
        self.dropdown.config(state='readonly' if car_enabled and self.cars.models else 'disabled')
        self.program_dropdown.config(state='disabled' if program_active else 'readonly')
        if self.program_state == 'stopping':
            self.program_button.config(text='Stopping…', state='disabled')
        elif program_active:
            self.program_button.config(text='Stop', state='normal')
        else:
            self.program_button.config(text='Start', state='normal' if self.program_ready and not self.mutating_car else 'disabled')

    def run(self, action, mutating=False):
        if self.busy or (mutating and self.programs.active):
            return
        self.busy, self.mutating_car = True, mutating
        self.update_buttons()

        def work():
            try:
                action()
                self.events.put(('scene', self.cars.scene_cars()))
            except Exception as error:
                self.events.put(('error', str(error)))
        threading.Thread(target=work, daemon=True).start()

    def refresh(self):
        if not self.closed:
            self.run(lambda: None)

    def spawn(self):
        model = self.selection.get()

        def action():
            if self.cars.scene_cars():
                raise RuntimeError('A car is already present in Gazebo')
            result = subprocess.run(['ros2', 'launch', 'car_descriptions', 'spawn_car.launch.py',
                                     'car:=' + model], capture_output=True, text=True, timeout=30)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or result.stdout.strip() or 'Car spawn failed')
        self.run(action, mutating=True)

    def remove(self):
        def action():
            for name in self.cars.scene_cars():
                self.cars.remove(name)
        self.run(action, mutating=True)

    def toggle_program(self):
        if self.programs.active:
            self.programs.stop()
        elif not self.mutating_car:
            self.programs.start()
        # Apply queued state immediately to prevent repeated clicks before the next timer tick.
        self.process_events(reschedule=False)

    def select_program(self, _event=None):
        self.programs.select(self.program_selection.get())
        self.process_events(reschedule=False)

    def process_events(self, reschedule=True):
        if self.closed:
            return
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'program':
                if 'program' in value:
                    self.program_selection.set(value['program'])
                self.program_state, self.program_ready = value['state'], value['ready']
                self.program_status.set(value['message'])
            else:
                self.busy, self.mutating_car = False, False
                if kind == 'scene':
                    self.present = value
                    self.status.set('Car: ' + ', '.join(value) if value else 'No car in Gazebo')
                else:
                    self.present = None
                    self.status.set(value)
                if self.refresh_id is not None:
                    self.root.after_cancel(self.refresh_id)
                self.refresh_id = self.root.after(2000, self.refresh)
        self.update_buttons()
        if reschedule:
            self.poll_id = self.root.after(100, self.process_events)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.programs.stop()
        for callback in (self.poll_id, self.refresh_id):
            if callback is not None:
                self.root.after_cancel(callback)
        self.root.destroy()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    events = queue.Queue()
    programs = ProgramClient(events)
    executor = SingleThreadedExecutor()
    executor.add_node(programs)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()
    root = tk.Tk()
    panel = ControlPanel(root, programs, events)
    signal.signal(signal.SIGINT, lambda _signal, _frame: panel.close())
    try:
        root.mainloop()
    finally:
        programs.stop()
        # Keep action transport alive briefly so a closing panel can receive cancellation results.
        deadline = time.monotonic() + 5.0
        while programs.active and time.monotonic() < deadline:
            time.sleep(0.05)
        executor.shutdown(timeout_sec=2.0)
        ros_thread.join(timeout=2.0)
        programs.destroy_clients()
        programs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
