"""Find what went wrong from the controller's side of the log only.

Input: the readings the controller received and the torques it sent. Nothing else:
not the fault settings, not the true motion, not which controller was flying.

Lost readings   a lost reading leaves an exact copy of the previous one. Count the copies.

Delay           the law of motion says, for each hinge,
                    change in angular momentum = sum of (torques * time).
                The readings arrive d steps late, so they only agree with the torques
                sent d steps earlier. Try every d and keep the one that fits best.

Noise           what is still left over at the best d.

Controller      fit torque = -(kp * angle + kd * rate). With kp and kd known, the theory
                gives the delay limit, so the measured delay can be judged.
"""
from dataclasses import dataclass

import numpy as np  # type: ignore

from .plant import tilt
from .settings import CONTROL_PERIOD, RATE_NOISE_RATIO, ROD
from .theory import added_delay_limit

WINDOW = 50  # steps, shortest momentum check (0.25 s). Must be longer than MAX_DELAY: the noise
#              in the first reading also drives the torque sent at that moment, and a fair
#              comparison needs that torque inside the window for every delay tried
SKIP = 50  # steps, ignore the release so the start itself cannot give the delay away
MAX_DELAY = 45  # steps, largest delay tried (225 ms)
SENSOR_NOISE = 0.001  # rad, normal noise of a healthy sensor (its data sheet value)

# Decision thresholds, chosen on practice runs that are not part of the blind test
NOISE_FACTOR = 1.5  # 1, call it noisy above this many times the data sheet value
DROP_LIMIT = 0.01  # 1, call it dropping above this fraction
DELAY_EVIDENCE = 3.0   # 1, how much better d must fit than zero delay

SHAKING = np.radians(3.0)  # rad, received swing in the last 2 s that counts as shaking


@dataclass
class Report:
    delay: float  # s
    noise: float  # rad, angle noise
    drop: float  # 1, fraction of readings lost
    has_delay: bool
    has_noise: bool
    has_drop: bool
    kp: float  # N*m/rad
    kd: float  # N*m*s/rad
    delay_limit: float  # s, predicted from kp and kd
    outcome: str  # "fell", "shaking" or "steady"

    @property
    def faults(self) -> tuple:
        flags = {"delay": self.has_delay, "noise": self.has_noise, "drop": self.has_drop}
        return tuple(name for name, found in flags.items() if found)


def diagnose(received: np.ndarray, torque: np.ndarray, params=ROD) -> Report:
    """received (n, 4) in rad and rad/s, torque (n, 2) in N*m, one row per control step."""
    fresh = np.r_[True, np.any(np.diff(received, axis=0) != 0, axis=1)]
    drop = 1.0 - fresh[SKIP:].mean()

    costs = np.array([momentum_mismatch(received, torque, fresh, d, params)
                      for d in range(MAX_DELAY + 1)])
    best = int(np.argmin(costs[:, 0]))
    cost, checks = costs[best]
    # windows overlap, so only checks / WINDOW of them are independent
    evidence = checks / WINDOW * (costs[0, 0] / cost - 1.0)
    # each check compares two noisy rate readings: variance = 2 * (I_p * rate noise)^2
    noise = np.sqrt(cost / 2.0) / params.pivot_inertia / RATE_NOISE_RATIO

    kp, kd = fit_gains(received, torque, params)
    return Report(delay=best * CONTROL_PERIOD, noise=float(noise), drop=float(drop),
                  has_delay=bool(best > 0 and evidence > DELAY_EVIDENCE),
                  has_noise=bool(noise > NOISE_FACTOR * SENSOR_NOISE),
                  has_drop=bool(drop > DROP_LIMIT),
                  kp=kp, kd=kd, delay_limit=added_delay_limit(kp, kd, params),
                  outcome=outcome(received))


def momentum_mismatch(received, torque, fresh, delay: int, params) -> tuple:
    """Mean squared mismatch ((N*m*s)^2) if the readings were `delay` steps late, and the
    number of checks used.

    Hinge 1: p1 = M11 q1',   p1' = u1 - b q1' + U0 sin q1 cos q2
    Hinge 2: p2 = I_p q2',   p2' = u2 - b q2' + U0 cos q1 sin q2 + (Izz - I_p) sin q2 cos q2 q1'^2
    with M11 = I_p cos^2 q2 + Izz sin^2 q2. This is Lagrange's equation from repo 1.
    """
    steps = np.arange(len(received))
    # fill lost readings with a straight line between the good ones
    q1, q2, w1, w2 = (np.interp(steps, steps[fresh], column[fresh]) for column in received.T)
    ip, izz, u0, b = (params.pivot_inertia, params.axial_inertia,
                      params.gravity_energy_scale, params.viscous_damping)
    momentum = np.column_stack([(ip * np.cos(q2)**2 + izz * np.sin(q2)**2) * w1, ip * w2])
    passive = np.column_stack([
        -b * w1 + u0 * np.sin(q1) * np.cos(q2),
        -b * w2 + u0 * np.cos(q1) * np.sin(q2) + (izz - ip) * np.sin(q2) * np.cos(q2) * w1**2])
    motor = np.clip(torque, -params.motor_torque_limit, params.motor_torque_limit)

    def running_sum(values):
        return np.vstack([np.zeros(2), np.cumsum(values, axis=0)]) * CONTROL_PERIOD

    passive_sum = running_sum((passive[:-1] + passive[1:]) / 2)  # trapezoid rule
    motor_sum = running_sum(motor)  # exact: the torque is held for the whole step

    start = np.arange(max(SKIP, MAX_DELAY), len(received) - WINDOW)
    start = start[fresh[start]]
    good = steps[fresh]  # each check ends at the first good reading at least WINDOW steps later
    after = np.searchsorted(good, start + WINDOW)
    start, end = start[after < len(good)], good[after[after < len(good)]]
    if len(start) < 2:
        raise ValueError("the log is too short to diagnose")
    mismatch = (momentum[end] - momentum[start]
                - (passive_sum[end] - passive_sum[start])
                - (motor_sum[end - delay] - motor_sum[start - delay]))
    return float(np.mean(mismatch**2)), mismatch.size


def fit_gains(received, torque, params) -> tuple:
    """Least squares for torque = -(kp * angle + kd * rate), clipped torques left out."""
    free = np.abs(torque).ravel() < params.motor_torque_limit
    columns = -np.column_stack([received[:, :2].ravel(), received[:, 2:].ravel()])
    kp, kd = np.linalg.lstsq(columns[free], torque.ravel()[free], rcond=None)[0]
    return float(kp), float(kd)


def outcome(received) -> str:
    # average over 0.1 s first, so sensor noise is not mistaken for motion
    average = np.ones(20) / 20
    tilts = tilt(np.column_stack([np.convolve(column, average, "valid") for column in received[:, :2].T]))
    if tilts[-1] > np.radians(60):
        return "fell"
    return "shaking" if tilts[-round(2.0 / CONTROL_PERIOD):].max() > SHAKING else "steady"
