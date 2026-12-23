"""How much delay one hinge can take before it starts to shake.

Small tilt, feedback that arrives T seconds late:

    I_p q'' + b q' - U0 q = -(kp q(t - T) + kd q'(t - T))

Put q = exp(s t):

    I_p s^2 + b s - U0 + (kp + kd s) exp(-s T) = 0

At the edge between dying out and growing, s = j w (a steady oscillation).

Size:   (I_p w^2 + U0)^2 + (b w)^2 = kp^2 + (kd w)^2           -> gives w
Angle:  w T = atan(kd w / kp) + atan(b w / (I_p w^2 + U0))     -> gives T
"""
import math

from .settings import CONTROL_PERIOD, ROD


def delay_limit(kp: float, kd: float, params=ROD) -> tuple:
    """(T in s, w in rad/s): total delay where shaking starts, and its frequency."""
    inertia, u0, b = params.pivot_inertia, params.gravity_energy_scale, params.viscous_damping
    if kp <= u0:
        return 0.0, 0.0  # too weak to hold the rod up, even with no delay
    # the size equation is a quadratic in x = w^2
    a2, a1, a0 = inertia**2, 2 * inertia * u0 + b**2 - kd**2, u0**2 - kp**2
    w = math.sqrt((-a1 + math.sqrt(a1**2 - 4 * a2 * a0)) / (2 * a2))
    phase = math.atan2(kd * w, kp) + math.atan2(b * w, inertia * w**2 + u0)
    return phase / w, w


def added_delay_limit(kp: float, kd: float, params=ROD) -> float:
    """Limit on the delay we ADD (s). Holding each torque for one control period already
    acts like half a period of delay, so that part is subtracted."""
    return delay_limit(kp, kd, params)[0] - CONTROL_PERIOD / 2
