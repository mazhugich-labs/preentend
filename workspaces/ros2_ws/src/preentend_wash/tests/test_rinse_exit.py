import unittest
from unittest.mock import Mock, patch


class RinseExitTest(unittest.TestCase):
    def test_exit_button_closes_panel_on_a_saved_scan(self):
        from PyQt5.QtCore import QTimer
        from PyQt5.QtWidgets import QApplication, QPushButton, QSpinBox
        from preentend_wash.rinse_session import show_panel

        session = Mock(state=("ready", 0, "Готово"), drive_speed=100)
        app_exec = QApplication.exec
        seen = []

        def click():
            panel, = QApplication.topLevelWidgets()
            panel.findChild(QSpinBox).setValue(75)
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
        session.launch_cycle.assert_not_called()
        self.assertEqual(session.create_publisher.return_value.publish.call_args.args[0].data, 75)
