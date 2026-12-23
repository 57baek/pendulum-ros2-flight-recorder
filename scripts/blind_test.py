"""Blind test: 40 flights with random faults, then name the faults from the logs alone.

Each flight gets delay, extra noise and lost readings independently, each with a 50% chance.
Controller, start tilt and fault sizes are random too. The settings go to truth.json. The
diagnosis never opens that file; only the scoring at the end does.

Run:  pixi run blind          (about 5 minutes)
      pixi run blind --score  (diagnose and score the existing recordings again)
"""
import json
import sys
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt  # type: ignore
import numpy as np  # type: ignore
from figstyle import PALETTE, REF_LW, framed_legend, style_axes

from flight_recorder.bag import read_controller_side
from flight_recorder.diagnose import SENSOR_NOISE, diagnose
from flight_recorder.settings import CONTROL_PERIOD, ROD
from launcher import record_flight

ROOT = Path(__file__).resolve().parents[1]
FOLDER, FIGURE = ROOT / "results" / "blind", ROOT / "docs" / "figures" / "blind_test.png"
FLIGHTS = 40
FAULTS = ("delay", "noise", "drop")


def random_settings(seed: int) -> dict:
    """Seeds 0 to 39 are the test. The thresholds were chosen on seeds 1000 to 1199."""
    rng = np.random.default_rng(seed)
    q1, q2 = np.radians(rng.uniform(-6, 6, 2))
    return {
        "controller": str(rng.choice(["pd", "lqr"])),
        "start_q1": float(q1), "start_q2": float(q2), "seed": seed,
        "delay_steps": int(rng.integers(1, 41)) if rng.random() < 0.5 else 0,  # 5 to 200 ms
        "noise": float(10 ** rng.uniform(np.log10(0.002), np.log10(0.05)))  # rad, 2 to 50 times normal
                 if rng.random() < 0.5 else SENSOR_NOISE,
        "drop": float(rng.uniform(0.05, 0.9)) if rng.random() < 0.5 else 0.0,
    }


def true_faults(settings: dict) -> tuple:
    flags = (settings["delay_steps"] > 0, settings["noise"] > SENSOR_NOISE, settings["drop"] > 0)
    return tuple(name for name, on in zip(FAULTS, flags) if on)


def score(params=ROD, show=False) -> list:
    bags = [FOLDER / f"flight_{k:02d}" for k in range(FLIGHTS)]
    reports = [diagnose(*read_controller_side(bag), params) for bag in bags]
    truth = json.loads((FOLDER / "truth.json").read_text())  # opened after every diagnosis is done
    rows = list(zip(truth, reports))
    if show:
        for k, (t, r) in enumerate(rows):
            good = true_faults(t) == r.faults
            print(f"{k:2d} {t['controller']:3s} {r.outcome:7s} true {'+'.join(true_faults(t)) or 'none':16s} "
                  f"found {'+'.join(r.faults) or 'none':16s} {'' if good else '<- wrong'}")
    return rows


def summary(rows: list) -> str:
    right = sum(true_faults(t) == r.faults for t, r in rows)
    parts = [f"all faults named exactly: {right} of {len(rows)}"]
    for name in FAULTS:
        there = [name in r.faults for t, r in rows if name in true_faults(t)]
        absent = [name in r.faults for t, r in rows if name not in true_faults(t)]
        parts.append(f"  {name:5s} found {sum(there)} of {len(there)}, false alarms {sum(absent)} of {len(absent)}")
    errors = [abs(1000 * (r.delay - t["delay_steps"] * CONTROL_PERIOD)) for t, r in rows
              if r.has_delay and t["delay_steps"]]
    parts.append(f"  delay error when found: median {np.median(errors):.0f} ms, worst {max(errors):.0f} ms")
    return "\n".join(parts)


def draw(rows: list):
    fig, axes = plt.subplots(1, 3, figsize=(13, 5))
    panels = [
        ("delay", "Delay (ms)", lambda t: 1000 * CONTROL_PERIOD * t["delay_steps"], lambda r: 1000 * r.delay, 210),
        ("noise", "Noise (deg)", lambda t: np.degrees(t["noise"]), lambda r: np.degrees(r.noise), 3.1),
        ("drop", "Lost readings (%)", lambda t: 100 * t["drop"], lambda r: 100 * r.drop, 100),
    ]
    for ax, (name, title, true, found, top) in zip(axes, panels):
        groups = {"found": [], "missed": []}
        for t, r in rows:
            if name in true_faults(t):
                groups["found" if name in r.faults else "missed"].append((true(t), found(r)))
        ax.plot([0, top], [0, top], "--", color=PALETTE["ref"], lw=REF_LW, zorder=2, label="exact")
        for label, color, marker in (("found", PALETTE["primary"], "o"), ("missed", PALETTE["accent"], "X")):
            if groups[label]:
                ax.plot(*zip(*groups[label]), marker, color=color, ms=10, mec=PALETTE["dark"], mew=1,
                        label=label, zorder=4)
        ax.set_xlim(0, top)
        ax.set_ylim(0, top)
        ax.locator_params(nbins=5)
        style_axes(ax, title, "True", "From the log" if name == "delay" else "")
    framed_legend(axes[0], loc="upper left")
    fig.tight_layout()
    fig.savefig(FIGURE, dpi=150)
    print(f"saved {FIGURE.relative_to(ROOT)}")


if __name__ == "__main__":
    if "--score" not in sys.argv:
        settings = [random_settings(seed) for seed in range(FLIGHTS)]
        for k, chosen in enumerate(settings):
            record_flight(FOLDER / f"flight_{k:02d}", **chosen)
            print(f"recorded flight {k + 1} of {FLIGHTS}", flush=True)
        (FOLDER / "truth.json").write_text(json.dumps(settings, indent=1))
    rows = score(show=True)
    print("\n" + summary(rows))
    for error in (0.9, 1.1):
        print(f"\nsame logs, but the diagnosis believes the rod weighs {error:.0%} of its real mass")
        print(summary(score(replace(ROD, mass=error * ROD.mass))))
    draw(rows)
