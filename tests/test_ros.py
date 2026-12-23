"""One real flight through ROS 2: nodes, launch file and recorder must equal the plain loop."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from launcher import record_flight  # noqa: E402

from flight_recorder.bag import read_controller_side, read_true_motion  # noqa: E402
from flight_recorder.flight import fly  # noqa: E402


def test_recorded_flight_equals_the_plain_loop(tmp_path):
    fault = {"delay_steps": 6, "noise": 0.002, "drop": 0.2, "seed": 3}
    bag = record_flight(tmp_path / "flight", controller="lqr", start_q1=0.05, start_q2=-0.03,
                        seconds=3.0, **fault)
    plain = fly("lqr", [0.05, -0.03], 3.0, **fault)
    received, torque = read_controller_side(bag)
    assert np.array_equal(read_true_motion(bag), plain["true"])
    assert np.array_equal(received, plain["received"])
    assert np.array_equal(torque, plain["torque"])
