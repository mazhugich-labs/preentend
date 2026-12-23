"""Run the scanner and rinse simulation in sequence, or use a saved scan."""

import argparse
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic, sleep
from uuid import uuid4

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from preentend_wash.rinse_speed import DEFAULT_SIDE_MODE, FULL_SPEED, SIDE_MODES, speed_percent

ROOT = Path(__file__).resolve().parents[1]


def saved_scan(selection):
    if selection == "fresh":
        return None
    if selection != "latest":
        folder = Path(selection).resolve()
        if not (folder / "merged.ply").is_file():
            raise ValueError(f"В каталоге {folder} нужен merged.ply")
        return folder
    for folder in sorted((ROOT / "scans").glob("scan_*"), reverse=True):
        if (folder / "merged.ply").is_file() and scan_complete(folder):
            return folder
    return None


def scan_complete(folder):
    manifest = folder / "manifest.json"
    if not manifest.is_file():
        return True
    try:
        return json.loads(manifest.read_text())["status"] == "complete"
    except (OSError, ValueError, KeyError, TypeError):
        return False


@contextmanager
def reserve_domain(domain):
    logs = ROOT / "log"
    logs.mkdir(exist_ok=True)
    with (logs / f"wash-{domain}.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError(f"Мойка уже запущена в ROS-домене {domain}") from error
        yield


def scene_children(session, processes):
    marker = f"PREENTEND_WASH_SCENE={session}".encode()
    for process in processes.glob("[0-9]*"):
        try:
            if marker in (process / "environ").read_bytes().split(b"\0"):
                yield int(process.name)
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue


def stop_scene_children(session, processes=Path("/proc"), *, grace=2.):
    # Gazebo can reparent its server and GUI outside the launch process group.
    for sig in (signal.SIGTERM, signal.SIGKILL):
        children = list(scene_children(session, processes))
        if not children:
            return
        for pid in children:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = monotonic() + grace
        while monotonic() < deadline and next(scene_children(session, processes), None) is not None:
            sleep(.05)


@contextmanager
def launch(package, filename, *options, shared=False):
    session = uuid4().hex
    env = dict(os.environ, PREENTEND_WASH_SCENE=session)
    if not shared:
        env["GZ_PARTITION"] += f"-{package}"
    process = subprocess.Popen(["ros2", "launch", package, filename, *options],
                               env=env, start_new_session=True)
    try:
        yield process
    finally:
        try:
            if process.poll() is None:
                stop_scene(process, env)
        finally:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            stop_scene_children(session)
            process.wait(timeout=2.)


def stop_scene(process, env, processes=Path("/proc")):
    # ROS launch may own a shell wrapper. Signal the actual simulator first,
    # letting on_exit_shutdown stop the rest after Gazebo has left its run loop.
    sent = False
    for pid in scene_children(env["PREENTEND_WASH_SCENE"], processes):
        try:
            command = (processes / str(pid) / "cmdline").read_bytes().replace(b"\0", b" ")
            if command.startswith((b"gz sim ", b"gz sim-")):
                os.kill(pid, signal.SIGINT)
                sent = True
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    if sent:
        try:
            process.wait(timeout=12.)
            return
        except subprocess.TimeoutExpired:
            pass
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=12.)
    except subprocess.TimeoutExpired:
        # launch() will terminate the process group and any detached children.
        pass


def wait_for(node, process, condition, timeout):
    deadline = monotonic() + timeout
    while not condition():
        if process.poll() is not None:
            raise RuntimeError(f"ROS launch завершился с кодом {process.returncode}")
        if monotonic() >= deadline:
            raise TimeoutError("Истекло время ожидания ответа от симуляции")
        rclpy.spin_once(node, timeout_sec=.25)


@contextmanager
def messages(node, topic):
    received = {}
    subscription = node.create_subscription(
        String, topic, lambda msg: received.update(json.loads(msg.data)),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        yield received
    finally:
        node.destroy_subscription(subscription)


def current_snake_plan(path):
    from ament_index_python.packages import get_package_share_directory
    from preentend_trajectory_planner.rinse_plan import ROUTE_REVISION, default_tool_mesh

    try:
        revision = json.loads(path.read_text())["settings"]["route_revision"]
        config = Path(get_package_share_directory("preentend_wash")) / "config"
        inputs = (default_tool_mesh(), config / "rinse_nozzles.yaml", config / "simulation.yaml")
        created = path.stat().st_mtime_ns
        return revision == ROUTE_REVISION and all(asset.stat().st_mtime_ns <= created for asset in inputs)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def prepare_plan(folder, regenerate, *, snake=False, run_command=None):
    run_command = run_command or subprocess.run
    cloud = folder / "merged.ply"
    mesh = folder / "vehicle_mesh.ply"
    stale_mesh = not mesh.is_file() or mesh.stat().st_mtime_ns < cloud.stat().st_mtime_ns
    if stale_mesh:
        run_command(["ros2", "run", "preentend_trajectory_planner", "trajectory_planner",
                     "--ros-args", "-p", f"scan_file:={cloud}"], check=True)
    plan = folder / ("rinse_snake.json" if snake else "rinse_plan.json")
    stale_plan = not plan.is_file() or mesh.stat().st_mtime_ns > plan.stat().st_mtime_ns
    if regenerate or stale_plan or (snake and not current_snake_plan(plan)):
        command = ["ros2", "run", "preentend_trajectory_planner", "plan_rinse", str(mesh)]
        if snake:
            command.append("--snake")
        run_command(command, check=True)
    return plan


def start_rinse(client, status, wait_until, session_id):
    """Retry only within a single-use automatic session, never across launches."""
    def acknowledged():
        return status.get("session_id") == session_id and status.get("state") in {
            "planning", "running", "done", "stopped", "error"}

    for attempt in range(3):
        if acknowledged():
            return
        future = client.call_async(Trigger.Request())
        try:
            wait_until(lambda: acknowledged() or future.done(), 10.)
        except TimeoutError:
            if acknowledged():
                return
            if attempt == 2:
                raise TimeoutError("Нет подтверждения /rinse/start и статуса цикла после трёх запросов")
            print("Нет подтверждения /rinse/start, повтор запроса в текущей сессии", flush=True)
            continue
        finally:
            if not future.done():
                client.remove_pending_request(future)
        if acknowledged():
            return
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        return


def auto_rinse(node, process, *, report=None, checkpoint=lambda: None):
    with messages(node, "/rinse/status") as status:
        client = node.create_client(Trigger, "/rinse/start")
        controllers = [ActionClient(node, FollowJointTrajectory, f"/{side}_arm_controller/follow_joint_trajectory")
                       for side in ("left", "right")]
        def wait_until(condition, timeout):
            def checked():
                checkpoint()
                return condition()
            wait_for(node, process, checked, timeout)

        session_id = os.environ["PREENTEND_RINSE_ID"]

        def current():
            return status.get("session_id") == session_id

        def finished():
            if not current():
                return False
            if report and status:
                report(status["detail"])
            return status.get("state") in {"done", "stopped", "error"}

        try:
            wait_until(lambda: current() and client.service_is_ready()
                       and all(controller.server_is_ready() for controller in controllers), 90.)
            start_rinse(client, status, wait_until, session_id)
            wait_until(lambda: (current() and status.get("state") == "running") or finished(), 1800.)
            wait_until(finished, float("inf"))
            print(status["detail"], flush=True)
            return int(status["state"] != "done")
        finally:
            for controller in controllers:
                controller.destroy()
            node.destroy_client(client)


def fresh_rinse(node, args):
    from wash_workflow import Workflow, assets, car_catalog, show_panel

    cars = car_catalog(assets()[1])
    if args.car not in cars:
        raise ValueError(f"Модель автомобиля {args.car!r} не найдена")
    with launch("preentend_wash", "wash_scan.launch.py", f"gui:={args.gui}",
                f"real_time_factor:={args.rate}", shared=True) as scene:
        workflow = Workflow(node, scene, args, wait_for, messages, prepare_plan, auto_rinse)
        if args.gui == "true" and not args.auto:
            return show_panel(workflow, cars, args.car)

        last = None

        def report(detail):
            nonlocal last
            if detail != last:
                print(detail, flush=True)
                last = detail

        return workflow.run(args.car, report)


def run(node, args):
    folder = saved_scan(args.scan)
    # "latest" also falls back to a fresh scan on an empty workspace.
    if folder is None or args.auto:
        os.environ["PREENTEND_RINSE_ID"] = uuid4().hex
    else:
        os.environ.pop("PREENTEND_RINSE_ID", None)
    if folder is None:
        return fresh_rinse(node, args)
    print(f"Скан: {folder}", flush=True)
    plan = prepare_plan(folder, args.regenerate, snake=args.snake)
    with launch("preentend_wash", "rinse.launch.py", f"prepared_dir:={folder}",
                f"gui:={args.gui}", f"real_time_factor:={args.rate}", f"plan_file:={plan}",
                f"speed_percent:={args.speed_percent}", f"side_mode:={args.side_mode}") as process:
        if args.auto:
            return auto_rinse(node, process)
        if args.gui == "true":
            print("В окне мойки доступны «Запустить» и «Выход».", flush=True)
        else:
            print(f"ROS_DOMAIN_ID={args.domain} ros2 service call /rinse/start std_srvs/srv/Trigger '{{}}'",
                  flush=True)
        return process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", default="fresh", help="fresh, latest, or a scan folder")
    parser.add_argument("--car", default="prius", help="Initial vehicle model for a fresh scan")
    parser.add_argument("--gui", choices=("true", "false"), default="true")
    parser.add_argument("--domain", type=int, default=42)
    parser.add_argument("--rate", type=float, default=1.)
    parser.add_argument("--speed-percent", type=speed_percent, default=FULL_SPEED,
                        help="Initial drive speed percentage")
    parser.add_argument("--auto", action="store_true")
    parser.add_argument("--side-mode", choices=SIDE_MODES, default=DEFAULT_SIDE_MODE)
    parser.add_argument("--regenerate", action="store_true")
    parser.add_argument("--snake", action="store_true", help="Use the experimental continuous rinse route")
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f"preentend-wash-{args.domain}",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", OPENBLAS_NUM_THREADS="1")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("wash_demo")
    try:
        with reserve_domain(args.domain):
            return run(node, args)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(error, flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
