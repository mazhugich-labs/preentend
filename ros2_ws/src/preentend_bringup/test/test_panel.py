"""Verify program controls and Gazebo controls share the UI without mixing state."""
import queue
import time
import tkinter as tk
import unittest
from unittest.mock import Mock

from preentend_bringup.panel import ControlPanel


class FakePrograms:
    names = ('Perception', 'Planning', 'Wash')

    def __init__(self, events):
        self.events = events
        self.active = False
        self.started, self.stopped = 0, 0
        self.selected = 'Perception'

    def update(self, state, message, ready=True):
        self.active = state != 'idle'
        self.events.put(('program', {'state': state, 'message': message, 'ready': ready, 'program': self.selected}))

    def select(self, name):
        if self.active:
            return False
        self.selected = name
        self.update('idle',name+' ready')
        return True

    def start(self):
        self.started += 1
        self.update('running', self.selected+' running')

    def stop(self):
        self.stopped += 1
        self.update('idle', self.selected+' stopped')


class PanelTest(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest('Tk display unavailable: ' + str(error))
        self.root.withdraw()
        self.events = queue.Queue()
        self.programs = FakePrograms(self.events)
        cars = Mock(models=['car_golf', 'car_polo'])
        cars.scene_cars.return_value = []
        self.panel = ControlPanel(self.root, self.programs, self.events, cars=cars)
        deadline = time.monotonic() + 2
        while self.panel.busy and time.monotonic() < deadline:
            self.panel.process_events(reschedule=False)
            time.sleep(0.01)
        self.programs.update('idle', 'Perception ready')
        self.panel.process_events(reschedule=False)

    def tearDown(self):
        if hasattr(self, 'panel'):
            self.panel.close()

    def test_program_dropdown_start_stop_and_car_controls(self):
        self.assertEqual(tuple(self.panel.program_dropdown['values']), ('Perception', 'Planning', 'Wash'))
        self.assertEqual(self.panel.program_selection.get(), 'Perception')
        self.assertEqual(str(self.panel.program_button['text']), 'Start')
        self.panel.program_button.invoke()
        self.assertEqual(self.programs.started, 1)
        self.assertEqual(str(self.panel.program_button['text']), 'Stop')
        self.assertEqual(str(self.panel.program_dropdown['state']), 'disabled')
        self.assertEqual(str(self.panel.spawn_button['state']), 'disabled')
        self.panel.program_button.invoke()
        self.assertEqual(self.programs.stopped, 1)
        self.assertEqual(str(self.panel.program_button['text']), 'Start')
        self.assertEqual(str(self.panel.spawn_button['state']), 'normal')
        self.assertEqual(self.panel.program_status.get(), 'Perception stopped')

    def test_select_planning_start_stop_and_disable_car_changes(self):
        self.panel.program_selection.set('Planning')
        self.panel.select_program()
        self.assertEqual(self.programs.selected,'Planning')
        self.assertEqual(self.panel.program_status.get(),'Planning ready')
        self.panel.program_button.invoke()
        self.assertEqual(self.panel.program_status.get(),'Planning running')
        self.assertEqual(str(self.panel.program_dropdown['state']),'disabled')
        self.assertEqual(str(self.panel.spawn_button['state']),'disabled')
        self.panel.program_button.invoke()
        self.assertEqual(self.panel.program_status.get(),'Planning stopped')
        self.assertEqual(str(self.panel.program_dropdown['state']),'readonly')

    def test_select_wash_start_stop(self):
        self.panel.program_selection.set('Wash')
        self.panel.select_program()
        self.assertEqual(self.panel.program_status.get(),'Wash ready')
        self.panel.program_button.invoke()
        self.assertEqual(self.panel.program_status.get(),'Wash running')
        self.assertEqual(str(self.panel.program_dropdown['state']),'disabled')
        self.panel.program_button.invoke()
        self.assertEqual(self.panel.program_status.get(),'Wash stopped')

    def test_feedback_does_not_clear_car_operation_state(self):
        self.panel.busy, self.panel.mutating_car = True, True
        self.programs.update('idle', 'Perception ready')
        self.panel.process_events(reschedule=False)
        self.assertTrue(self.panel.busy)
        self.assertTrue(self.panel.mutating_car)
        self.assertEqual(str(self.panel.program_button['state']), 'disabled')

    def test_stopping_disables_button_until_result(self):
        self.programs.update('stopping', 'Stopping Perception…')
        self.panel.process_events(reschedule=False)
        self.assertEqual(str(self.panel.program_button['state']), 'disabled')
        self.assertEqual(str(self.panel.program_button['text']), 'Stopping…')
        self.events.put(('scene', ['gazebo_car']))
        self.panel.process_events(reschedule=False)
        self.assertEqual(str(self.panel.program_button['state']), 'disabled')
        self.assertEqual(str(self.panel.remove_button['state']), 'disabled')

    def test_close_requests_program_stop(self):
        self.programs.update('running', 'Perception running')
        self.panel.process_events(reschedule=False)
        self.panel.close()
        self.assertEqual(self.programs.stopped, 1)
        self.assertTrue(self.panel.closed)


if __name__ == '__main__':
    unittest.main()
