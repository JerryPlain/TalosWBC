"""Measure what the README reports. Writes docs/data/results.json.

    python scripts/evaluate.py standing     # the strongest push the robot survives, by direction and strategy
    python scripts/evaluate.py walking      # pushes at every moment of a step, with fixed and with free footsteps
    python scripts/evaluate.py nominal      # accuracy and speed without a push

Every run is a simulation of its own, and they are spread over ``--jobs`` processes.
"""

from __future__ import annotations

import os

os.environ.setdefault("OMP_NUM_THREADS", "1")  # before numpy: one thread per process

import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from taloswbc import experiments
from taloswbc.experiments import Push
from taloswbc.mpc import MPCConfig
from taloswbc.walk import WalkConfig

OUT = Path(__file__).resolve().parent.parent / "docs" / "data" / "results.json"

STANDING = {"ankle": ("ankle",), "ankle + hip": ("ankle", "hip"), "ankle + hip + step": ("ankle", "hip", "step")}
ANGLES = np.arange(0, 360, 15)
RESOLUTION = 10.0  # [N]

WALKING = {
    "fixed footsteps": (False, False),
    "footsteps move": (True, False),
    "footsteps move and hurry": (True, True),
}
WALK_FORCES = [100, 150, 200, 250, 300, 350, 400]
WALK_ANGLES = np.arange(0, 360, 45)
LIFT_OFF = 2.30  # the third foot leaves the floor; from here a step takes 0.75 s
MOMENTS = [0.05, 0.20, 0.35, 0.50, 0.65]


def strongest_push(job) -> float:
    """Raise the force until the robot falls. The answer is the last force before the first fall."""
    name, angle = job
    force = 100.0
    while force < 1000:
        run = experiments.stand(Push(force, angle), STANDING[name], duration=4.0, every=50)
        if run.fell or np.linalg.norm(run["com_velocity"][-1]) > 0.2:
            return force - RESOLUTION
        force += RESOLUTION
    return force


def survives(job) -> bool:
    name, force, angle, moment = job
    move, hurry = WALKING[name]
    run = experiments.walking(
        Push(force, angle, at=LIFT_OFF + moment), steps=7,
        mpc=MPCConfig(move_steps=move), config=WalkConfig(hurry=hurry), every=50,
    )  # fmt: skip
    return not run.fell


def nominal(job) -> dict:
    length, turn = job
    run = experiments.walking(steps=12, length=length, turn=turn)
    if run.fell:
        return {"length": length, "turn": turn, "fell": True}
    error = [np.linalg.norm(a.position - b.position) for a, b in zip(run.footsteps[2:], run.landed[2:])]
    walking = (run["t"] > 1.5) & (run["t"] < 7.0)
    speed = np.linalg.norm(run["com"][walking][-1] - run["com"][walking][0]) / np.ptp(run["t"][walking])
    share = np.abs(run["torque"]).max(0) / experiments.load_talos().effort_limit
    return {
        "length": length,
        "turn": turn,
        "fell": False,
        "speed": float(speed),
        "footstep_error_cm": {"mean": 100 * float(np.mean(error)), "max": 100 * float(np.max(error))},
        "height_range_cm": 100 * float(np.ptp(run["com"][run["t"] > 0.7, 2])),
        "torque_share": float(share.max()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", nargs="*", default=["standing", "walking", "nominal"])
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    args = parser.parse_args()
    results = json.loads(OUT.read_text()) if OUT.exists() else {}
    for what in args.what:
        start = time.time()
        with ProcessPoolExecutor(args.jobs) as pool:
            results[what] = {"standing": standing, "walking": walking, "nominal": walks}[what](pool)
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(results, indent=1))
        print(f"{what}: {time.time() - start:.0f} s")


def standing(pool) -> dict:
    jobs = [(name, float(angle)) for name in STANDING for angle in ANGLES]
    force = np.array(list(pool.map(strongest_push, jobs))).reshape(len(STANDING), -1)
    for name, row in zip(STANDING, force):
        print(f"  {name:20s} mean {row.mean():4.0f} N, worst {row.min():.0f} N, best {row.max():.0f} N")
    table = {name: row.tolist() for name, row in zip(STANDING, force)}
    return {"angles": ANGLES.tolist(), "resolution": RESOLUTION, "force": table}


def walking(pool) -> dict:
    shape = (len(WALKING), len(WALK_FORCES), len(WALK_ANGLES), len(MOMENTS))
    jobs = [(n, f, float(a), m) for n in WALKING for f in WALK_FORCES for a in WALK_ANGLES for m in MOMENTS]
    ok = np.array(list(pool.map(survives, jobs))).reshape(shape)
    for name, x in zip(WALKING, ok):
        print(f"  {name:26s}", *(f"{f} N: {100 * r.mean():3.0f} %" for f, r in zip(WALK_FORCES, x)))
    table = {name: x.astype(int).tolist() for name, x in zip(WALKING, ok)}
    return {"forces": WALK_FORCES, "angles": WALK_ANGLES.tolist(), "moments": MOMENTS, "survived": table}


def walks(pool) -> list[dict]:
    jobs = [(length, turn) for length in (0.1, 0.15, 0.2, 0.25, 0.3, 0.35) for turn in (0.0, 10.0)]
    rows = list(pool.map(nominal, jobs))
    for row in rows:
        print("  " + json.dumps(row))
    return rows


if __name__ == "__main__":
    main()
