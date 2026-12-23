"""Shared numbers and names. The rod itself (mass, length, damping) comes from repo 1."""
from inverted_pendulum.params import DAMPED, TIME_STEP  # type: ignore

ROD = DAMPED  # rod parameters, viscous damping 0.04 N*m*s/rad on each hinge
CONTROL_PERIOD = 0.005  # s, one sensor reading and one torque command (200 Hz)
PHYSICS_STEPS = round(CONTROL_PERIOD / TIME_STEP)  # 1, MuJoCo steps per control period
RATE_NOISE_RATIO = 10.0  # 1/s, rate noise (rad/s) = ratio * angle noise (rad)

JOINTS = ["jx", "jy"]
TRUE_TOPIC = "/joint_states"  # what the rod really does
RECEIVED_TOPIC = "/joint_states_faulty"  # what the controller receives
TORQUE_TOPIC = "/torque_cmd"  # what the controller sends


def to_nanoseconds(step: int) -> int:
    """Stamp of control step `step`, in ns."""
    return step * round(CONTROL_PERIOD * 1e9)


def to_step(sec: int, nanosec: int) -> int:
    """Control step number of a message stamp."""
    return (sec * 1_000_000_000 + nanosec) // round(CONTROL_PERIOD * 1e9)
