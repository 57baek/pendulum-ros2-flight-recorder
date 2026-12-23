"""PD and LQR from repo 1, both holding the rod upright."""
from inverted_pendulum.control import pd_controller  # type: ignore
from inverted_pendulum.lqr import lqr_controller  # type: ignore

from .settings import ROD

PD_GAINS = (9.81, 2.52)  # kp (N*m/rad), kd (N*m*s/rad), the values used in repo 1


def make_controller(name: str):
    """torque = controller(angles, rates, time), in N*m."""
    if name == "pd":
        return pd_controller(*PD_GAINS)
    if name == "lqr":
        return lqr_controller([0.0, 0.0], ROD)
    raise ValueError(f"unknown controller {name!r}, use 'pd' or 'lqr'")


def gains(name: str) -> tuple:
    """(kp, kd) on the first hinge. Near upright the two hinges are decoupled and alike."""
    if name == "pd":
        return PD_GAINS
    k = make_controller("lqr").gain
    return float(k[0, 0]), float(k[0, 2])
