"""Developer-facing rinse workflow with one application node."""
import json
import os
from pathlib import Path
from signal import SIGINT, SIGTERM, signal
from threading import Event, Lock, Thread
from time import monotonic, sleep

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Point
from preentend_trajectory_planner.mesh_io import read_mesh
from preentend_trajectory_planner.vehicle_preview import vehicle_marker, vehicle_preview_publisher
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .rinse_errors import explain
from .rinse_footprint import load_nozzles
from .rinse_motion import PassPlanningError, Planner, SNAKE_SURFACES
from .rinse_raycast import SurfaceRays
from .rinse_plan_view import read_plan
from .rinse_plan_view_node import COLORS, TOPIC, defects, traces
from .rinse_reach import call
from .reference_data import write_json
from .rinse_playback import Playback, motion_from_document
from .rinse_speed import FULL_SPEED, SPEED_QOS, SPEED_TOPIC, speed_control, speed_percent
from .rinse_speed import DEFAULT_SIDE_MODE, SIDE_MODES, side_mode_control
from .rinse_visuals import (GazeboSpray, SprayPreview, SprayProjection, frame_marker,
                            orientation_marks, program_targets, xyz)
from .scan_collision import install
from .scan_geometry import vehicle_mesh_path
from .settings import load_settings


STAGES = {"wrap": "Передняя часть, верх и задняя часть", "side": "Боковины", "snake": "Непрерывный смыв",
          "snake_wrap": "Верх и торцы", "snake_side": "Боковины",
          "approach": "Подвод", "transfer": "Переход", "exit": "Возврат",
          "settle": "Стабилизация в исходной позе"}


class CycleStopped(Exception):
    pass


class RinseSession(Node):
    def __init__(self):
        super().__init__("rinse")
        prepared = self.declare_parameter("prepared_dir", "").value
        self.prepared = Path(prepared)
        plan_file = self.declare_parameter("plan_file", "").value
        motion_file = self.declare_parameter("motion_file", "").value
        if plan_file and motion_file:
            raise ValueError("Укажите один файл маршрута через plan_file или motion_file")
        self.route_file = Path(plan_file or motion_file or self.prepared / "rinse_plan.json")
        self.joint_route = bool(motion_file)
        self.transfer_group = self.declare_parameter("transfer_group", "rinse_arms").value
        self.side_mode = self.declare_parameter("side_mode", DEFAULT_SIDE_MODE).value
        if not self.route_file.is_file():
            raise ValueError(f"Не найден файл маршрута {self.route_file}")
        self.drive_speed = speed_percent(self.declare_parameter("speed_percent", FULL_SPEED).value)
        self.create_subscription(Int32, SPEED_TOPIC, self.on_speed, SPEED_QOS)
        self.motion_output = self.declare_parameter("motion_output", "").value
        self.gui = self.declare_parameter("gui", True).value
        self.panel = self.declare_parameter("panel", self.gui).value
        mesh_file = self.declare_parameter("mesh_file", "").value
        if not prepared or not self.prepared.is_dir():
            raise ValueError(f"Не найден каталог скана {self.prepared}")
        self.lock = Lock()
        self.stopped = Event()
        self.worker = None
        self.session_id = os.environ.get("PREENTEND_RINSE_ID", "")
        self.state = ("ready", 0, "Готово к запуску")
        self.last_feedback = 0.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "~/status", qos)
        self.layers = {name: self.create_publisher(MarkerArray, TOPIC + name, qos)
                       for name in ("work", "attitudes", "diagnostics", "executed", "transfers", "spray")}
        mesh_path = vehicle_mesh_path(self.prepared, mesh_file)
        if not mesh_path.is_file():
            raise ValueError(f"Не найден меш {mesh_path}. Постройте его нодой trajectory_planner "
                             "или укажите путь через mesh_file.")
        vertices, faces = read_mesh(mesh_path)
        config = Path(get_package_share_directory("preentend_wash")) / "config"
        rinse = load_settings(config / "simulation.yaml").operations["rinse"]
        nozzles = load_nozzles(config / "rinse_nozzles.yaml", rinse["footprint"]["opening_deg"])
        outlets = [nozzle for nozzle in nozzles if nozzle.name.startswith("round_")]
        projection = SprayProjection(SurfaceRays(vertices[faces]), outlets, rinse["distance_m"][1])
        self.gazebo_spray = GazeboSpray() if self.gui else None
        self.spray_preview = SprayPreview(self.layers["spray"], projection, self.gazebo_spray)
        self.model_preview = vehicle_preview_publisher(self)
        self.model_preview.publish(vehicle_marker(vertices))
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.executed = {}
        self.create_service(Trigger, "~/start", self.on_start)
        self.create_service(Trigger, "~/stop", self.on_stop)
        self.update(*self.state)

    def update(self, state, percent, detail):
        self.state = (state, percent, detail)
        self.status_pub.publish(String(data=json.dumps(dict(
            session_id=self.session_id, state=state, percent=percent, detail=detail), ensure_ascii=False)))

    def on_speed(self, message):
        try:
            self.drive_speed = speed_percent(message.data)
        except ValueError as error:
            self.get_logger().warning(str(error))

    def launch_cycle(self):
        with self.lock:
            # One cycle per automatic session, even after a late duplicate RPC.
            if self.session_id and self.worker is not None:
                return False
            if self.worker is not None and self.worker.is_alive():
                return False
            self.stopped.clear()
            self.update("planning", 0, "Загрузка готового маршрута")
            self.worker = Thread(target=self.cycle, name="rinse-cycle")
            self.worker.start()
            return True

    def stop_cycle(self):
        with self.lock:
            if self.worker is None or not self.worker.is_alive():
                return False
            self.stopped.set()
            return True

    def on_start(self, _, response):
        response.success = self.launch_cycle() or bool(self.session_id and self.worker is not None)
        response.message = self.state[2]
        return response

    def on_stop(self, _, response):
        response.success = self.stop_cycle()
        response.message = "Остановка запрошена" if response.success else "Маршрут не запущен"
        return response

    def checkpoint(self):
        if self.stopped.is_set():
            raise CycleStopped()

    def wait_cycle(self, interruptible):
        if interruptible:
            if self.stopped.wait(.006):
                raise CycleStopped()
        else:
            sleep(.006)

    def await_reply(self, future, service):
        ready = Event()
        future.add_done_callback(lambda _: ready.set())
        timeout = 35. if service == "/compute_cartesian_path" else 5.
        deadline = monotonic() + timeout
        while not ready.wait(.025):
            self.checkpoint()
            if monotonic() >= deadline:
                raise RuntimeError(f"Нет ответа от {service}")
        self.checkpoint()

    def load_route(self):
        if self.joint_route:
            return json.loads(self.route_file.read_text(encoding="utf-8"))

        arms, data = read_plan(self.route_file)
        self.checkpoint()
        self.publish_tcp_plan(arms)
        self.layers["diagnostics"].publish(defects(data))
        self.update("planning", 0, "MoveIt проверяет рабочие полосы и переходы")
        planes = install(self, self.prepared, call)
        # Fix the nominal profile independently of the operator's execution override.
        snake = any(stroke.surface in SNAKE_SURFACES for stroke in arms[0].strokes)
        planner = Planner(self, speed_factor=16. if snake else 4., transfer_group=self.transfer_group,
                          side_mode=self.side_mode, planes=planes)
        self.get_logger().info(f"Режим боковин — {SIDE_MODES[self.side_mode]}")
        try:
            planner.run(arms, self.plan_progress)
        except PassPlanningError as error:
            self.layers["diagnostics"].publish(defects(data, error.strokes))
            raise
        return dict(joint_names=planner.names, phases=planner.phases, executable=False)

    def cycle(self):
        playback = None
        try:
            document = self.load_route()
            self.checkpoint()
            motion = motion_from_document(document)
            phases = document["phases"]
            self.publish_transfers(phases)
            self.executed.clear()
            self.layers["executed"].publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
            self.last_feedback = 0.
            if self.motion_output and not self.joint_route:
                write_json(Path(self.motion_output), document)
            playback = Playback(self, motion, self.route_progress(phases), requested_speed=lambda: self.drive_speed)
            self.update("running", 0, "Ожидание двух контроллеров")
            playback.run()
            self.update("done", 100, "Обе руки завершили цикл")
        except CycleStopped:
            self.finish_interrupted(playback, "stopped", "Цикл остановлен")
        except Exception as error:
            self.get_logger().error(f"{type(error).__name__}: {error}")
            self.finish_interrupted(playback, "error", explain(error, self.state[0]))
        finally:
            if playback and rclpy.ok():
                playback.close()
                self.spray_preview.draw(((None, None), (None, None)), False)

    def publish_tcp_plan(self, arms):
        path = traces(arms, True, tcp=True)
        path.markers.extend(program_targets(arm, side, color)
                            for arm, side, color in zip(arms, ("left", "right"), COLORS, strict=True))
        self.layers["work"].publish(path)
        self.layers["attitudes"].publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)] + [
            orientation_marks(arm, side) for arm, side in zip(arms, ("left", "right"))
        ]))

    def publish_transfers(self, phases):
        markers = [Marker(action=Marker.DELETEALL)]
        for i, phase in enumerate(phases):
            for side, points in zip(("left", "right"), phase.get("tcp_m", ())):
                marker = frame_marker(side, Marker.LINE_STRIP, (.74, .76, .81, .8), (.006, 0., 0.), "world")
                marker.id, marker.points = i, [xyz(p) for p in points]
                markers.append(marker)
        self.layers["transfers"].publish(MarkerArray(markers=markers))

    def finish_interrupted(self, playback, state, detail):
        try:
            if playback:
                playback.cancel()
        except RuntimeError as error:
            state, detail = "error", f"{detail}. Подтверждение остановки: {error}"
        self.update(state, self.state[1], detail)

    def plan_progress(self, index, count, chart):
        self.update("planning", round(index / count * 100),
                    f"Проверка {index}/{count}. {STAGES.get(chart, chart)}")

    def route_progress(self, phases):
        started = None

        def report(seconds, motion, spray):
            nonlocal started
            now = monotonic()
            if started is None and seconds >= 0.:
                started = now
            if now - self.last_feedback < .1:
                return
            self.last_feedback = now
            index = min(int(np.searchsorted(motion.phase_ends, seconds, side="right")), len(phases) - 1)
            phase = phases[index]
            surface = phase.get("surface", "Смыв" if phase["spray"] else "transfer")
            label = STAGES.get(surface, surface)
            progress = int(np.clip(seconds / motion.times[-1] * 100, 0, 99))
            water = "включена" if spray else "выключена"
            elapsed = int(now - started) if started is not None else 0
            self.update("running", progress, f"{label} · вода {water} · прошло {elapsed} с")
            if seconds >= 0.:
                self.record_execution(index if spray else None)
        return report

    def record_execution(self, phase_index):
        spray = phase_index is not None
        poses = [(None, None), (None, None)]
        for i, side in enumerate(("left", "right")):
            try:
                transform = self.tf.lookup_transform("world", f"{side}_tcp", Time())
            except TransformException:
                continue
            attachment = None
            if spray and self.gazebo_spray:
                try:
                    attachment = self.tf.lookup_transform(side + "_J6_link", side + "_tcp", Time()).transform
                except TransformException:
                    pass
            poses[i] = (transform.transform, attachment)
            if spray:
                offset = transform.transform.translation
                self.executed.setdefault((side, phase_index), []).append(Point(x=offset.x, y=offset.y, z=offset.z))
        if spray:
            markers = []
            for (side, index), points in self.executed.items():
                marker = frame_marker(side, Marker.LINE_STRIP, (.75, .82, .84, .74), (.004, 0., 0.), "world")
                marker.id, marker.points = index, points
                markers.append(marker)
            self.layers["executed"].publish(MarkerArray(markers=markers))
        self.spray_preview.draw(poses, spray)


def show_panel(session, exit_requested=None):
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import QApplication, QLabel, QProgressBar, QPushButton, QVBoxLayout, QWidget

    from PyQt5 import sip

    app = QApplication.instance() or QApplication([])
    widget = QWidget()
    widget.setWindowTitle("Роботизированный смыв")
    widget.setMinimumWidth(440)
    layout = QVBoxLayout(widget)
    status = QLabel()
    status.setWordWrap(True)
    bar = QProgressBar()
    start = QPushButton("Запустить")
    stop = QPushButton("Остановить")
    exit_button = QPushButton("Выход")
    speed, speed_publisher = speed_control(session, session.drive_speed)
    mode = side_mode_control(session.side_mode)
    mode.setVisible(not session.joint_route and session.route_file.name == "rinse_snake.json")
    mode.currentIndexChanged.connect(lambda _: setattr(session, "side_mode", mode.currentData()))
    for item in (status, bar, speed, mode, start, stop, exit_button):
        layout.addWidget(item)

    def begin():
        mode.setEnabled(False)
        session.launch_cycle()

    start.clicked.connect(begin)
    stop.clicked.connect(session.stop_cycle)
    exit_button.clicked.connect(widget.close)

    def refresh():
        if exit_requested and exit_requested():
            app.quit()
            return
        state, value, detail = session.state
        active = state in ("planning", "running")
        status.setText(("Остановка запрошена. " if active and session.stopped.is_set() else "") + detail)
        bar.setValue(value)
        bar.setFormat(("Планирование" if state == "planning" else "Маршрут") + " · %p%")
        start.setEnabled(not active)
        mode.setEnabled(not active)
        stop.setEnabled(active and not session.stopped.is_set())

    timer = QTimer(widget)
    timer.timeout.connect(refresh)
    timer.start(100)
    refresh()
    widget.show()
    try:
        return app.exec()
    finally:
        sip.delete(widget)
        session.destroy_publisher(speed_publisher)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    session = RinseSession()
    stopping = False

    def request_exit(signum, frame):
        nonlocal stopping
        stopping = True

    signal(SIGINT, request_exit)
    signal(SIGTERM, request_exit)
    executor = SingleThreadedExecutor()
    executor.add_node(session)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        if session.panel:
            show_panel(session, lambda: stopping)
        else:
            while not stopping and worker.is_alive():
                sleep(.1)
    finally:
        session.stop_cycle()
        if session.worker:
            session.worker.join()
        executor.shutdown()
        worker.join()
        if session.gazebo_spray:
            session.gazebo_spray.close()
        session.destroy_node()
        rclpy.try_shutdown()
