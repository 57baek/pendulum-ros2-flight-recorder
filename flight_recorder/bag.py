"""Read a rosbag. Only the topics asked for are opened."""
import numpy as np  # type: ignore
import rosbag2_py  # type: ignore
from rclpy.serialization import deserialize_message  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore

from .messages import state_of, step_of
from .settings import RECEIVED_TOPIC, TORQUE_TOPIC, TRUE_TOPIC


def _read(path: str, topics: dict) -> dict:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path)), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    rows: dict = {topic: {} for topic in topics}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, JointState)
        rows[topic][step_of(msg)] = topics[topic](msg)  # a repeated step just overwrites itself

    n_steps = len(rows[next(iter(topics))])
    for topic, found in rows.items():
        if not n_steps or sorted(found) != list(range(n_steps)):
            raise ValueError(f"{path}: {topic} has missing steps, record the run again")
    return {topic: np.array([rows[topic][k] for k in range(n_steps)]) for topic in topics}


def read_controller_side(path: str) -> tuple:
    """(received, torque): all the diagnosis is allowed to see."""
    data = _read(path, {RECEIVED_TOPIC: state_of, TORQUE_TOPIC: lambda msg: np.array(msg.effort)})
    return data[RECEIVED_TOPIC], data[TORQUE_TOPIC]


def read_true_motion(path: str) -> np.ndarray:
    """True states, for the figures and for scoring only."""
    return _read(path, {TRUE_TOPIC: state_of})[TRUE_TOPIC]
