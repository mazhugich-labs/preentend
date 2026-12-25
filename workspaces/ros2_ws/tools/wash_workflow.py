"""One-scene scan and wash orchestration for the desktop and headless launcher."""
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import signal
import subprocess
from tempfile import TemporaryDirectory
from threading import Event, Thread

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger

from preentend_trajectory_planner.scan_envelope import CAR_BUFFER_M
from preentend_wash.rinse_speed import side_mode_control, speed_control
from preentend_wash.vehicle_placement import (
    VehiclePlacement, collision_box, default_placement, fits_scan,
)
from preentend_wash.rinse_world import (
    car_catalog, read_car, split_car, write_model, write_safety_model, write_wall_models,
)


class Cancelled(RuntimeError):
    pass


def assets():
    scan = Path(get_package_share_directory("preentend_scan")) / "worlds" / "scan_world.sdf"
    models = Path(get_package_share_directory("gazebo_cars")) / "models"
    return scan, models


def scan_collision(guard):
    size, center, quaternion = collision_box(guard)
    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[v + 2 * (CAR_BUFFER_M + .05) for v in size])
    pose = Pose(position=Point(**dict(zip(("x", "y", "z"), center, strict=True))))
    for axis, value in zip(("x", "y", "z", "w"), quaternion, strict=True):
        setattr(pose.orientation, axis, value)
    obj = CollisionObject(id="car", operation=CollisionObject.ADD, primitives=[box], primitive_poses=[pose])
    obj.header.frame_id = "world"
    obj.pose.orientation.w = 1.
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = True
    request.scene.robot_state.is_diff = True
    request.scene.world.collision_objects = [obj]
    return request


def idle_cameras():
    """Keep previews available without rendering at scan rate during washing."""
    for side in ("left", "right"):
        for stream in ("depth/image_rect_raw", "color/image_raw"):
            service = f"/{side}_camera/{stream}/set_rate"
            command = ["gz", "service", "-s", service, "--reqtype", "gz.msgs.Double",
                       "--reptype", "gz.msgs.Empty", "--timeout", "1000", "--req", "data: 1"]
            try:
                subprocess.run(command, capture_output=True, timeout=2.)
            except subprocess.TimeoutExpired:
                continue


@contextmanager
def managed_command(command):
    with subprocess.Popen(command, start_new_session=True) as process:
        try:
            yield process
        finally:
            try:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=6.)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                pass
            finally:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


def rinse_session(folder, plan, args):
    return managed_command(["ros2", "run", "preentend_wash", "rinse_session", "--ros-args",
                            "-p", f"prepared_dir:={folder}", "-p", f"plan_file:={plan}",
                            "-p", "transfer_group:=dual_arm_camera",
                            "-p", f"side_mode:={args.side_mode}",
                            "-p", "use_sim_time:=true", "-p", f"gui:={args.gui}", "-p", "panel:=false",
                            "-p", f"speed_percent:={args.speed_percent}"])


class Workflow:
    def __init__(self, node, scene, args, wait, messages, prepare, rinse):
        self.node = node
        self.scene = scene
        self.args = args
        self.wait = wait
        self.messages = messages
        self.prepare = prepare
        self.rinse = rinse
        self.cancel = Event()

    def checkpoint(self):
        if self.cancel.is_set():
            raise Cancelled("Цикл остановлен")
        if self.scene.poll() is not None:
            raise RuntimeError(f"Симуляция завершилась с кодом {self.scene.returncode}")

    def until(self, condition, timeout):
        def checked():
            self.checkpoint()
            return condition()
        self.wait(self.node, self.scene, checked, timeout)

    def call(self, service_type, name, request):
        client = self.node.create_client(service_type, name)
        try:
            self.until(client.service_is_ready, 90.)
            future = client.call_async(request)
            self.until(future.done, 10.)
            response = future.result()
            if response is None or not response.success:
                raise RuntimeError(getattr(response, "message", "") or f"Ошибка сервиса {name}")
        finally:
            self.node.destroy_client(client)

    def gazebo(self, operation, request_type, request):
        command = ["gz", "service", "-s", f"/world/empty/{operation}", "--reqtype", f"gz.msgs.{request_type}",
                   "--reptype", "gz.msgs.Boolean", "--timeout", "1000", "--req", request]

        def sent():
            try:
                reply = subprocess.run(command, capture_output=True, text=True, timeout=3.)
            except subprocess.TimeoutExpired:
                return False
            if reply.returncode == 0 and "data: true" in reply.stdout:
                return True
            if "data: false" in reply.stdout:
                raise RuntimeError(f"Gazebo отклонил запрос {operation}")
            return False

        self.until(sent, 45.)

    def spawn(self, path):
        self.gazebo("create", "EntityFactory", f"sdf_filename: {json.dumps(str(path))}")

    def wait_for_robots(self):
        seen = Event()

        def joint_state(message):
            stamp = message.header.stamp
            if (stamp.sec or stamp.nanosec) and {"left_J6", "right_J6"}.issubset(message.name):
                seen.set()

        subscription = self.node.create_subscription(JointState, "/joint_states", joint_state,
                                                     qos_profile_sensor_data)
        try:
            self.until(seen.is_set, 150.)
        finally:
            self.node.destroy_subscription(subscription)

    def scan(self, report):
        with self.messages(self.node, "/scan/result") as result, self.messages(self.node, "/scan/status") as status:
            def finished():
                if status:
                    report(status["detail"])
                return "status" in result

            try:
                self.call(Trigger, "/scan/start", Trigger.Request())
                self.until(finished, 900.)
            except Cancelled:
                self.stop_scan(result)
                raise
            if result["status"] != "complete":
                raise RuntimeError(result["detail"])
            return Path(result["directory"])

    def stop_scan(self, result):
        client = self.node.create_client(Trigger, "/scan/stop")
        try:
            if client.service_is_ready():
                client.call_async(Trigger.Request())
                self.wait(self.node, self.scene, lambda: "status" in result, 3.)
        except (RuntimeError, TimeoutError):
            pass  # The scene still shuts down if the scanner does not respond.
        finally:
            self.node.destroy_client(client)

    def run_planner(self, command, *, check):
        self.checkpoint()
        with managed_command(command) as process:
            self.until(lambda: process.poll() is not None, float("inf"))
            if check and process.returncode:
                raise subprocess.CalledProcessError(process.returncode, command)

    def run(self, vehicle, report, placement=None):
        source, models = assets()
        car = read_car(source, models, vehicle, placement)
        if placement is None:
            placement = default_placement(car)
        if not fits_scan(car):
            raise ValueError("Автомобиль выходит за границы области сканирования")
        with TemporaryDirectory(prefix="wash_vehicle_") as temporary:
            directory = Path(temporary)
            car, guard = split_car(car)
            report(f"Добавление автомобиля {vehicle}…")
            self.spawn(write_model(car, directory / "car.sdf"))
            self.spawn(write_model(guard, directory / "scan_guard.sdf"))
            self.call(ApplyPlanningScene, "/apply_planning_scene", scan_collision(guard))
            report("Ожидание синхронизации роботов…")
            self.wait_for_robots()
            report("Сканирование автомобиля…")
            folder = self.scan(report)
            self.checkpoint()
            idle_cameras()
            manifest = folder / "manifest.json"
            data = json.loads(manifest.read_text())
            manifest.write_text(json.dumps({**data, "vehicle": vehicle, "placement": placement.as_dict()}, ensure_ascii=False, indent=2))
            print(f"Скан: {folder}", flush=True)
            report("Построение маршрута по 3D-модели…")
            plan = self.prepare(folder, self.args.regenerate, snake=self.args.snake, run_command=self.run_planner)
            self.spawn(write_safety_model(folder, directory))
            for wall in write_wall_models(directory):
                self.spawn(wall)
            self.gazebo("remove", "Entity", 'name: "scan_guard" type: MODEL')
            with rinse_session(folder, plan, self.args) as session:
                return self.rinse(self.node, session, report=report, checkpoint=self.checkpoint)


def show_panel(workflow, cars, initial):
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import (QApplication, QComboBox, QLabel, QMessageBox, QPushButton,
                                 QVBoxLayout, QWidget)
    from preentend_wash.placement import Placement, import_car
    from preentend_wash.vehicle_placement import CARS
    from PyQt5.QtWidgets import QFileDialog, QInputDialog

    from PyQt5 import sip

    app = QApplication.instance() or QApplication([])
    panel = QWidget()
    panel.setWindowTitle("Роботизированная мойка")
    panel.setMinimumWidth(420)
    layout = QVBoxLayout(panel)
    select = QComboBox()
    for model, label in cars.items():
        select.addItem(label, model)
    select.setCurrentIndex(select.findData(initial))
    placement = Placement()
    upload = QPushButton("Импорт STL / OBJ…")
    start = QPushButton("Старт")
    exit_button = QPushButton("Выход")
    status = QLabel("Выберите автомобиль")
    status.setWordWrap(True)
    speed, speed_publisher = speed_control(workflow.node, workflow.args.speed_percent)
    mode = side_mode_control(workflow.args.side_mode)
    mode.setVisible(bool(workflow.args.snake))
    for widget in (QLabel("Автомобиль"), select, upload, placement, speed, mode, start, status, exit_button):
        layout.addWidget(widget)
    updates = Queue()
    worker = None
    outcome = 0

    def selected_car():
        return read_car(*assets(), select.currentData())

    def update_placement():
        car = selected_car()
        size, _, _ = collision_box(car)
        pose = default_placement(car)
        placement.select_size(size, (pose.x, pose.y, pose.yaw))

    def import_model():
        path, _ = QFileDialog.getOpenFileName(panel, "Импорт автомобиля (Z вверх)", str(CARS.parent),
                                               "Vehicle meshes (*.stl *.STL *.obj *.OBJ)")
        if not path:
            return
        units, ok = QInputDialog.getItem(panel, "Единицы модели", "Исходные единицы",
                                         ["метры", "сантиметры", "миллиметры"], 0, False)
        if not ok:
            return
        try:
            name = import_car(Path(path), {"метры": 1., "сантиметры": .01, "миллиметры": .001}[units])
            if select.findData(name) < 0:
                select.addItem(name, name)
            select.setCurrentIndex(select.findData(name))
            update_placement()
        except (OSError, ValueError, ImportError) as error:
            QMessageBox.warning(panel, "Ошибка импорта", str(error))

    def cycle(model, pose):
        nonlocal outcome
        try:
            outcome = workflow.run(model, updates.put, pose)
        except Cancelled:
            pass
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
            outcome = 1
            updates.put(str(error))

    def begin():
        nonlocal worker
        x, y, angle = placement.pose()
        pose = VehiclePlacement(x, y, math.radians(angle), placement.factor.value())
        if not fits_scan(read_car(*assets(), select.currentData(), pose)):
            QMessageBox.warning(panel, "Размещение", "Автомобиль выходит за границы области сканирования.")
            return
        select.setEnabled(False)
        upload.setEnabled(False)
        placement.setEnabled(False)
        workflow.args.side_mode = mode.currentData()
        mode.setEnabled(False)
        start.setEnabled(False)
        worker = Thread(target=cycle, args=(select.currentData(), pose))
        worker.start()

    def refresh():
        try:
            while True:
                status.setText(updates.get_nowait())
        except Empty:
            pass
        if workflow.scene.poll() is not None:
            start.setEnabled(False)
            status.setText("Симуляция завершилась")

    select.currentIndexChanged.connect(update_placement)
    upload.clicked.connect(import_model)
    update_placement()
    start.clicked.connect(begin)
    exit_button.clicked.connect(panel.close)
    timer = QTimer(panel)
    timer.timeout.connect(refresh)
    timer.start(100)
    panel.show()
    try:
        app.exec()
    finally:
        sip.delete(panel)
        workflow.cancel.set()
        if worker:
            worker.join()
        workflow.node.destroy_publisher(speed_publisher)
    return outcome
