import unittest
from unittest.mock import Mock, patch


class RinseExitTest(unittest.TestCase):
    def test_exit_button_closes_panel_on_a_saved_scan(self):
        from PyQt5.QtCore import QTimer
        from PyQt5.QtWidgets import QApplication, QComboBox, QPushButton, QSpinBox
        from preentend_wash.rinse_session import show_panel

        session = Mock(state=("ready", 0, "Готово"), drive_speed=100, joint_route=False, side_mode="egor_v1")
        session.route_file.name = "rinse_snake.json"
        app_exec = QApplication.exec
        seen = []

        def click():
            panel, = QApplication.topLevelWidgets()
            panel.findChild(QSpinBox).setValue(75)
            option = panel.findChild(QComboBox)
            option.setCurrentIndex(option.findData("egor_v2"))
            buttons = {button.text(): button for button in panel.findChildren(QPushButton)}
            seen.append("Выход" in buttons)
            if seen[0]:
                buttons["Выход"].click()
            else:
                panel.close()

        def schedule(app):
            QTimer.singleShot(0, click)
            return app_exec()

        with patch.dict("os.environ", {"QT_QPA_PLATFORM": "offscreen"}):
            with patch.object(QApplication, "exec", schedule):
                self.assertEqual(show_panel(session), 0)
        self.assertEqual(seen, [True])
        self.assertEqual(session.side_mode, "egor_v2")
        session.launch_cycle.assert_not_called()
        self.assertEqual(session.create_publisher.return_value.publish.call_args.args[0].data, 75)

    def test_duplicate_start_cannot_repeat_an_automatic_cycle(self):
        from threading import Lock
        from preentend_wash.rinse_session import RinseSession

        session = Mock(lock=Lock(), worker=None, state=("ready", 0, "OK"), session_id="run")
        session.launch_cycle.side_effect = lambda: RinseSession.launch_cycle(session)
        with patch("preentend_wash.rinse_session.Thread") as thread:
            for alive in (True, True, False):
                thread.return_value.is_alive.return_value = alive
                self.assertTrue(RinseSession.on_start(session, None, Mock()).success)
            thread.return_value.start.assert_called_once()
            session.stopped.clear.assert_called_once()
