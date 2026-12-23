"""Read one recording and say what went wrong. Opens only what the controller saw and sent.

Run:  pixi run analyze results/my_run
"""
import sys

import numpy as np  # type: ignore

from flight_recorder.bag import read_controller_side
from flight_recorder.diagnose import SENSOR_NOISE, Report, diagnose


def explain(report: Report) -> str:
    found = {
        "delay": f"readings arrive {1000 * report.delay:.0f} ms late",
        "noise": f"sensor noise is {np.degrees(report.noise):.2f} deg, "
                 f"{report.noise / SENSOR_NOISE:.0f} times the data sheet value",
        "drop": f"{100 * report.drop:.0f}% of the readings are lost",
    }
    lines = [f"outcome      {report.outcome}",
             "faults       " + ("; ".join(found[f] for f in report.faults) or "none found"),
             f"controller   kp = {report.kp:.2f} N*m/rad, kd = {report.kd:.2f} N*m*s/rad (fitted)",
             f"delay limit  {1000 * report.delay_limit:.0f} ms for these gains"]
    if report.has_delay:
        past = report.delay > report.delay_limit
        lines.append("verdict      the delay is " + ("PAST the limit: this alone makes the rod shake"
                                                     if past else "below the limit: the rod can live with it"))
    return "\n".join(lines)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: pixi run analyze <bag folder>")
    print(explain(diagnose(*read_controller_side(sys.argv[1]))))
