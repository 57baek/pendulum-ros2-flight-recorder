"""How much delay before the rod starts shaking? Flies PD and LQR through ROS 2.

Run:  pixi run sweep          (about 5 minutes)
      pixi run sweep --plot   (redraw from results/sweep.json)
"""
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt  # type: ignore
import numpy as np  # type: ignore
from figstyle import PALETTE, REF_LW, SERIES_LW, TEXT_FS, framed_legend, style_axes

from flight_recorder.bag import read_true_motion
from flight_recorder.controllers import gains
from flight_recorder.flight import FALLEN
from flight_recorder.plant import tilt
from flight_recorder.settings import CONTROL_PERIOD
from flight_recorder.theory import added_delay_limit
from launcher import record_flight

ROOT = Path(__file__).resolve().parents[1]
DATA, FIGURE = ROOT / "results" / "sweep.json", ROOT / "docs" / "figures" / "delay_sweep.png"
DELAYS = {  # ms, finer near the predicted limit
    "pd": [0, 50, 100, 130, 145, 150, 155, 160, 165, 170, 180, 190, 200],
    "lqr": [0, 25, 45, 50, 55, 60, 65, 70, 85, 100, 120, 140, 150, 160, 170, 180],
}
SECONDS = 20.0  # s, length of a run
START = 0.0873  # rad, 5 degrees on the outer hinge
QUIET = 1.0  # deg, more swing than this in the last 2 s counts as shaking
CEILING = 40.0  # deg, where falls are drawn


def fly_all() -> dict:
    result = {}
    for controller, delays in DELAYS.items():
        result[controller] = []
        for delay in delays:
            bag = record_flight(ROOT / "results" / "sweep" / f"{controller}_{delay}ms",
                                controller=controller, start_q1=START, seconds=SECONDS,
                                delay_steps=round(delay / 1000 / CONTROL_PERIOD))
            tilts = tilt(read_true_motion(bag))
            row = {"delay_ms": delay, "fell": bool(tilts[-1] > FALLEN),
                   "swing_deg": float(np.degrees(tilts[-round(2 / CONTROL_PERIOD):].max()))}
            result[controller].append(row)
            print(f"{controller:3s} {delay:4d} ms   "
                  + ("fell" if row["fell"] else f"swing {row['swing_deg']:6.2f} deg"), flush=True)
    return result


def report(result: dict):
    print("\ncontroller   predicted limit   last quiet   first shaking   first fall")
    for controller, rows in result.items():
        limit = 1000 * added_delay_limit(*gains(controller))
        first = next(i for i, r in enumerate(rows) if r["fell"] or r["swing_deg"] > QUIET)
        fall = next((f"{r['delay_ms']} ms" for r in rows if r["fell"]), "none")
        print(f"{controller:10s}   {limit:12.1f} ms   {rows[first - 1]['delay_ms']:7d} ms"
              f"   {rows[first]['delay_ms']:10d} ms   {fall:>10s}")


def draw(result: dict):
    fig, ax = plt.subplots(figsize=(13, 7))
    colors = {"pd": PALETTE["primary"], "lqr": PALETTE["secondary"]}
    for controller, rows in result.items():
        standing = [r for r in rows if not r["fell"]]
        ax.plot([r["delay_ms"] for r in standing], [r["swing_deg"] for r in standing], "-o",
                color=colors[controller], lw=SERIES_LW, ms=9, label=controller.upper(), zorder=4)
        falls = [r["delay_ms"] for r in rows if r["fell"]]
        if falls:
            ax.plot(falls, [CEILING] * len(falls), "x", color=colors[controller], ms=14, mew=4,
                    label=f"{controller.upper()} fell", zorder=4)
        limit = 1000 * added_delay_limit(*gains(controller))
        ax.axvline(limit, color=PALETTE["ref"], ls="--", lw=REF_LW, zorder=3,
                   label="predicted limit" if controller == "lqr" else None)
        ax.text(limit - 2, 24, f"{limit:.0f} ms", color=PALETTE["ref"], fontsize=TEXT_FS, ha="right")
    ax.set_xlim(-5, 210)
    ax.set_ylim(-1.5, 45)
    style_axes(ax, "How much delay before the rod starts shaking?", "Added sensor delay (ms)",
               "Swing after 18 s (deg)")
    framed_legend(ax, loc="upper left")
    fig.tight_layout()
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    print(f"saved {FIGURE.relative_to(ROOT)}")


if __name__ == "__main__":
    if "--plot" not in sys.argv:
        data = fly_all()
        DATA.write_text(json.dumps(data, indent=1))
    data = json.loads(DATA.read_text())
    report(data)
    draw(data)
