"""The same loop as the ROS nodes, in one plain Python function.

Used to test the nodes (both must give the same motion) and to choose the
detection thresholds without starting ROS hundreds of times.
"""
import numpy as np  # type: ignore

from .controllers import make_controller
from .faults import FaultyLine
from .plant import Rod, tilt
from .settings import CONTROL_PERIOD

FALLEN = np.pi / 2  # rad, the rod is below horizontal: stop the run


def fly(controller: str, start_angles, seconds: float, params=None, **fault) -> dict:
    """Row k: true state, received state and torque at control step k."""
    rod = Rod(start_angles) if params is None else Rod(start_angles, params)
    line, control = FaultyLine(**fault), make_controller(controller)
    log = {"true": [], "received": [], "torque": []}
    for step in range(round(seconds / CONTROL_PERIOD)):
        state = rod.state
        received = line.send(state)
        torque = control(received[:2], received[2:], 0.0)
        for key, value in zip(log, (state, received, torque)):
            log[key].append(value)
        if tilt(state) > FALLEN:
            break
        rod.advance(torque)
    return {key: np.array(value) for key, value in log.items()}
