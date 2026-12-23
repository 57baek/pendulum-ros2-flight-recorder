"""The MuJoCo rod from repo 1, advanced one control period at a time."""
import mujoco  # type: ignore
import numpy as np  # type: ignore
from inverted_pendulum.mujoco_model import MujocoPendulum  # type: ignore

from .settings import PHYSICS_STEPS, ROD


class Rod:
    """state = (q1, q2, q1_dot, q2_dot) in rad and rad/s, released from rest."""

    def __init__(self, start_angles, params=ROD):
        rod = MujocoPendulum(params)
        self.model, self.data = rod.model, rod.data
        self.data.qpos[:] = start_angles
        mujoco.mj_forward(self.model, self.data)

    @property
    def state(self) -> np.ndarray:
        return np.concatenate([self.data.qpos, self.data.qvel])

    def advance(self, torque) -> np.ndarray:
        """Hold the torque (N*m) for one control period, return the new state."""
        self.data.ctrl[:] = torque
        mujoco.mj_step(self.model, self.data, PHYSICS_STEPS)
        return self.state


def tilt(states: np.ndarray) -> np.ndarray:
    """Angle between the rod and vertical (rad), from cos(tilt) = cos q1 cos q2."""
    return np.arccos(np.clip(np.cos(states[..., 0]) * np.cos(states[..., 1]), -1.0, 1.0))
