"""Tests that need no running ROS nodes."""
import numpy as np
import pytest
from inverted_pendulum.control import pd_controller
from inverted_pendulum.mujoco_model import MujocoPendulum

from flight_recorder.controllers import PD_GAINS, gains
from flight_recorder.diagnose import SENSOR_NOISE, diagnose
from flight_recorder.faults import FaultyLine
from flight_recorder.flight import fly
from flight_recorder.plant import tilt
from flight_recorder.settings import CONTROL_PERIOD, PHYSICS_STEPS, ROD, to_nanoseconds, to_step
from flight_recorder.theory import added_delay_limit, delay_limit

START = [0.0873, 0.0]


def readings(n=50):
    return np.arange(4.0 * n).reshape(n, 4)


def test_healthy_line_changes_nothing():
    line, x = FaultyLine(), readings()
    assert np.array_equal([line.send(row) for row in x], x)


def test_delay_is_an_exact_shift():
    line, x = FaultyLine(delay_steps=7), readings()
    out = np.array([line.send(row) for row in x])
    assert np.array_equal(out[7:], x[:-7])
    assert np.array_equal(out[:7], np.tile(x[0], (7, 1)))


def test_lost_readings_repeat_the_last_one():
    line, x = FaultyLine(drop=0.4, seed=1), readings(5000)
    out = np.array([line.send(row) for row in x])
    lost = np.all(out[1:] == out[:-1], axis=1)
    assert lost.mean() == pytest.approx(0.4, abs=0.03)
    assert np.array_equal(out[1:][~lost], x[1:][~lost])


def test_noise_has_the_requested_size():
    line = FaultyLine(noise=0.01, seed=2)
    out = np.array([line.send(np.zeros(4)) for _ in range(20000)])
    assert out.std(axis=0) == pytest.approx([0.01, 0.01, 0.1, 0.1], rel=0.03)


def test_step_survives_the_message_stamp():
    assert all(to_step(*divmod(to_nanoseconds(k), 10**9)) == k for k in range(5000))


def test_same_motion_as_repo_1():
    """Repo 1 updates its torque every 1 ms, here every 5 ms, so feed repo 1 a held torque."""
    control, held = pd_controller(*PD_GAINS), {}

    def held_control(angles, rates, time):
        k = round(time / 0.001)
        if k % PHYSICS_STEPS == 0:
            held["u"] = control(angles, rates, time)
        return held["u"]

    repo1 = MujocoPendulum(ROD).run(np.array(START), 2000, held_control)
    here = fly("pd", START, 2.0)["true"]
    assert here[1:, :2] == pytest.approx(repo1["angles"][PHYSICS_STEPS - 1::PHYSICS_STEPS][:399], abs=1e-12)


@pytest.mark.parametrize("name", ["pd", "lqr"])
def test_delay_limit_solves_the_characteristic_equation(name):
    kp, kd = gains(name)
    t, w = delay_limit(kp, kd)
    s = 1j * w
    value = (ROD.pivot_inertia * s**2 + ROD.viscous_damping * s - ROD.gravity_energy_scale
             + (kp + kd * s) * np.exp(-s * t))
    assert abs(value) < 1e-9


@pytest.mark.parametrize("name", ["pd", "lqr"])
def test_rod_is_quiet_below_the_limit_and_shakes_above(name):
    limit = added_delay_limit(*gains(name)) / CONTROL_PERIOD  # steps
    swing = {}
    for steps in (int(limit) - 1, int(limit) + 3):
        true = fly(name, START, 20.0, delay_steps=steps)["true"]
        swing[steps] = np.degrees(tilt(true)[-400:].max())
    below, above = swing.values()
    assert below < 0.5 and above > 1.0


@pytest.mark.parametrize("fault, expected", [
    ({"noise": SENSOR_NOISE}, ()),
    ({"noise": SENSOR_NOISE, "delay_steps": 20}, ("delay",)),
    ({"noise": 0.01}, ("noise",)),
    ({"noise": SENSOR_NOISE, "drop": 0.3}, ("drop",)),
    ({"noise": 0.004, "drop": 0.3, "delay_steps": 25}, ("delay", "noise", "drop")),
])
def test_diagnosis_names_the_faults(fault, expected):
    log = fly("pd", [0.08, -0.05], 10.0, seed=5, **fault)
    report = diagnose(log["received"], log["torque"])
    assert report.faults == expected
    assert (report.kp, report.kd) == pytest.approx(PD_GAINS, rel=1e-6)
    if "delay" in expected:
        assert report.delay == pytest.approx(fault["delay_steps"] * CONTROL_PERIOD, abs=0.0101)
