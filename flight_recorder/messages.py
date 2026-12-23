"""Plain arrays to ROS messages and back. JointState carries all three topics."""
import numpy as np  # type: ignore
from builtin_interfaces.msg import Time  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore

from .settings import JOINTS, to_nanoseconds, to_step


def _message(step: int) -> JointState:
    msg = JointState(name=JOINTS)
    sec, nanosec = divmod(to_nanoseconds(step), 1_000_000_000)
    msg.header.stamp = Time(sec=sec, nanosec=nanosec)
    return msg


def state_message(step: int, state) -> JointState:
    msg = _message(step)
    msg.position, msg.velocity = [float(x) for x in state[:2]], [float(x) for x in state[2:]]
    return msg


def torque_message(step: int, torque) -> JointState:
    msg = _message(step)
    msg.effort = [float(x) for x in torque]
    return msg


def step_of(msg: JointState) -> int:
    return to_step(msg.header.stamp.sec, msg.header.stamp.nanosec)


def state_of(msg: JointState) -> np.ndarray:
    return np.array([*msg.position, *msg.velocity])
