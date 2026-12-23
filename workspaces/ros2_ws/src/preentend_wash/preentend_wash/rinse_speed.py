"""Operator speed override for the two position trajectory controllers."""
from control_msgs.msg import SpeedScalingFactor
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int32


SIDES = ("left", "right")
MIN_SPEED = 10
FULL_SPEED = 100
SPEED_TOPIC = "/rinse/speed_percent"
SPEED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def speed_percent(value):
    if isinstance(value, bool) or not isinstance(value, (str, int)):
        raise ValueError("Скорость должна быть целым процентом")
    percent = int(value)
    if not MIN_SPEED <= percent <= FULL_SPEED:
        raise ValueError(f"Допустимая скорость от {MIN_SPEED} до {FULL_SPEED}%")
    return percent


class ControllerSpeed:
    def __init__(self, node, requested):
        self.node = node
        self.requested = requested
        self.publishers = [
            node.create_publisher(SpeedScalingFactor, f"/{side}_arm_controller/speed_scaling_input", SPEED_QOS)
            for side in SIDES
        ]
        self.factor = None
        self.last_update = None

    def ready(self):
        return all(publisher.get_subscription_count() for publisher in self.publishers)

    def send(self, factor):
        message = SpeedScalingFactor(factor=factor)
        for publisher in self.publishers:
            publisher.publish(message)
        self.factor = factor

    def update(self, seconds):
        target = self.requested() / FULL_SPEED
        if self.factor is None:
            self.send(target)
        else:
            elapsed = seconds - self.last_update
            if elapsed < .1:
                return
            # Limit changes of the override while the drives are moving.
            step = .04 * min(elapsed, .2)
            factor = min(self.factor + step, max(self.factor - step, target))
            if factor != self.factor:
                self.send(factor)
        self.last_update = seconds

    def close(self):
        if self.factor is not None and self.factor != 1.:
            self.send(1.)
            for publisher in self.publishers:
                publisher.wait_for_all_acked(Duration(seconds=.5))
        for publisher in self.publishers:
            self.node.destroy_publisher(publisher)


SIDE_MODES = {
    "david_v1": "Непрерывное движение v1 — Давид",
    "egor_v1": "Прерывное движение v1 — Егор",
    "egor_v2": "Непрерывное движение v2 — Егор",
}
DEFAULT_SIDE_MODE = "egor_v1"


def side_mode_control(initial):
    from PyQt5.QtWidgets import QComboBox

    control = QComboBox()
    control.setObjectName("side_mode")
    for mode, label in SIDE_MODES.items():
        control.addItem(label, mode)
    control.setCurrentIndex(control.findData(initial))
    control.setToolTip("Давид v1 — только цельный проход. Егор v1 — разрешены переходы без воды. "
                       "Егор v2 — адаптивный поворот форсунок до 38°, затем запасной режим Егор v1.")
    return control


def speed_control(node, initial):
    from PyQt5.QtWidgets import QSpinBox

    publisher = node.create_publisher(Int32, SPEED_TOPIC, SPEED_QOS)
    control = QSpinBox()
    control.setRange(MIN_SPEED, FULL_SPEED)
    control.setPrefix("Скорость приводов  ")
    control.setSuffix(" %")
    control.setValue(initial)
    control.valueChanged.connect(lambda value: publisher.publish(Int32(data=value)))
    return control, publisher
