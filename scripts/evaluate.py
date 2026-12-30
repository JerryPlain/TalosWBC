"""Measure what the README reports. Writes docs/data/results.json.

    python scripts/evaluate.py standing     # the strongest push the robot survives, by direction and strategy
    python scripts/evaluate.py barrage      # push after push from random directions
    python scripts/evaluate.py walking      # pushes at every moment of a step, with fixed and with free footsteps
    python scripts/evaluate.py nominal      # accuracy and speed without a push
    python scripts/evaluate.py interfaces   # the same pushes when the joints take positions in place of torques
    python scripts/evaluate.py reality      # how much delay, noise, ... the walk bears

Every run is a simulation of its own, and they are spread over ``--jobs`` processes.

The same measurements in a second physics engine go to docs/data/results_mujoco.json. There, ``--setting`` changes one
thing about the physics, to see whether the answers depend on it: stiff-floor, half-timestep or soft-stops.

    python scripts/evaluate.py --engine mujoco
    python scripts/evaluate.py standing walking --engine mujoco --setting stiff-floor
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
from taloswbc.reality import Reality
from taloswbc.walk import WalkConfig

DATA = Path(__file__).resolve().parent.parent / "docs" / "data"
PHYSICS = {}  # goes into every simulation, see `use`
SETTINGS = {
    "stiff-floor": {"solref": (0.005, 1.0)},
    "half-timestep": {"substeps": 2},
    "soft-stops": {"stops": (0.02, 1.0)},  # at the ends of the joints, as MuJoCo has them by itself
}

STANDING = {"ankle": ("ankle",), "ankle + hip": ("ankle", "hip"), "ankle + hip + step": ("ankle", "hip", "step")}
ANGLES = np.arange(0, 360, 15)
RESOLUTION = 10.0  # [N]

BARRAGE_FORCES = [300, 350, 400, 450]
SEQUENCES, PUSHES = 24, 6
PAUSES = [3.2, 4.0]  # between two pushes [s]

WALKING = {  # may the footsteps move, may they hurry, and does a hurried foot rise to its full height?
    "fixed footsteps": (False, False, False),
    "footsteps move": (True, False, False),
    "footsteps move and hurry": (True, True, False),
    "footsteps move and hurry, full height": (True, True, True),
}
WALK_FORCES = [100, 150, 200, 250, 300, 350, 400]
WALK_ANGLES = np.arange(0, 360, 45)
LIFT_OFF = 1.80  # the third foot leaves the floor; from here a step takes 0.5 s
MOMENTS = [0.03, 0.13, 0.23, 0.33, 0.43]

INTERFACES = ["torque", "position", "position, no limit"]
REALITY = {
    "delay": [0.002, 0.004, 0.006, 0.008, 0.010, 0.012, 0.015, 0.020],
    "weak": [0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20],
    "load": [2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0],
    "noise": [0.005, 0.01, 0.02, 0.03, 0.04, 0.05, 0.07, 0.10],
    "floor": [0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.15, 0.1],
}


def use(physics: dict) -> None:
    """All simulations of this process run in this engine, with these settings."""
    PHYSICS.update(physics)


def strongest_push(job) -> float:
    """Raise the force until the robot falls. The answer is the last force before the first fall."""
    name, angle, interface = job
    force = 100.0
    while force < 1000:
        run = experiments.stand(
            Push(force, angle), STANDING[name], duration=4.0, every=50, interface=interface, **PHYSICS
        )
        if run.fell or np.linalg.norm(run["com_velocity"][-1]) > 0.2:
            return force - RESOLUTION
        force += RESOLUTION
    return force


def withstood(job) -> int:
    """How many pushes of a sequence the robot survives."""
    pause, force, angles = job
    run = experiments.barrage([(force, angle) for angle in angles], pause, every=20, **PHYSICS)
    came = int(np.sum(np.diff(np.any(run["push"], axis=1).astype(int)) == 1))
    return came - run.fell


def survives(job) -> bool:
    name, force, angle, moment = job
    move, hurry, tall = WALKING[name]
    run = experiments.walking(
        Push(force, angle, at=LIFT_OFF + moment), steps=7,
        mpc=MPCConfig(move_steps=move), config=WalkConfig(hurry=hurry, tall=tall), every=50, **PHYSICS,
    )  # fmt: skip
    return not run.fell


def deviation(job) -> float | None:
    """How far the footsteps of a walk are from the plan at most [m]; ``None`` if the robot falls."""
    name, value = job
    run = experiments.walking(steps=12, reality=Reality(**{name: value}), every=50, **PHYSICS)
    return None if run.fell else max(_error(run))


def _error(run) -> list[float]:
    return [float(np.linalg.norm(a.position - b.position)) for a, b in zip(run.footsteps[2:], run.landed[2:])]


def nominal(job) -> dict:
    length, turn = job
    run = experiments.walking(steps=12, length=length, turn=turn, **PHYSICS)
    if run.fell:
        return {"length": length, "turn": turn, "fell": True}
    error = _error(run)
    steps = run["com"][230:531:50, :2]  # once per step, on six steps of the same length
    speed = np.linalg.norm(np.diff(steps, axis=0), axis=1).sum() / 3.0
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
    parser.add_argument("what", nargs="*", default=list(PARTS), help=", ".join(PARTS))
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    parser.add_argument("--engine", choices=list(experiments.ENGINES), default="pybullet")
    parser.add_argument("--setting", choices=list(SETTINGS), help="of MuJoCo")
    args = parser.parse_args()
    if args.setting and args.engine != "mujoco":
        parser.error("--setting needs --engine mujoco")
    physics = {"engine": args.engine} | SETTINGS.get(args.setting, {})
    out = DATA / ("results.json" if args.engine == "pybullet" else f"results_{args.engine}.json")
    for what in args.what:
        start = time.time()
        with ProcessPoolExecutor(args.jobs, initializer=use, initargs=(physics,)) as pool:
            found = PARTS[what](pool)
        out.parent.mkdir(parents=True, exist_ok=True)
        results = json.loads(out.read_text()) if out.exists() else {}
        part = results.setdefault(args.setting, {}) if args.setting else results
        part[what] = found
        out.write_text(json.dumps(results, indent=1))
        print(f"{what}: {time.time() - start:.0f} s")


def standing(pool) -> dict:
    jobs = [(name, float(angle), "torque") for name in STANDING for angle in ANGLES]
    force = np.array(list(pool.map(strongest_push, jobs))).reshape(len(STANDING), -1)
    for name, row in zip(STANDING, force):
        print(f"  {name:20s} mean {row.mean():4.0f} N, worst {row.min():.0f} N, best {row.max():.0f} N")
    table = {name: row.tolist() for name, row in zip(STANDING, force)}
    return {"angles": ANGLES.tolist(), "resolution": RESOLUTION, "force": table}


def barrage(pool) -> dict:
    angles = np.random.default_rng(0).uniform(0, 360, (SEQUENCES, PUSHES)).round(1).tolist()
    jobs = [(p, f, a) for p in PAUSES for f in BARRAGE_FORCES for a in angles]
    count = np.array(list(pool.map(withstood, jobs))).reshape(len(PAUSES), len(BARRAGE_FORCES), -1)
    for pause, rows in zip(PAUSES, count):
        came = np.minimum(rows + 1, PUSHES).sum(1)  # the push that fells the robot is the last one
        shares = (f"{f} N: {100 * s:.0f} %" for f, s in zip(BARRAGE_FORCES, rows.sum(1) / came))
        print(f"  {pause} s apart, pushes survived:", ", ".join(shares), "| whole sequences:", (rows == PUSHES).sum(1))
    return {"pauses": PAUSES, "forces": BARRAGE_FORCES, "angles": angles, "survived": count.tolist()}


def interfaces(pool) -> dict:
    names = ["ankle", "ankle + hip + step"]
    jobs = [(name, float(angle), i) for name in names for i in INTERFACES for angle in ANGLES[::3]]
    force = np.array(list(pool.map(strongest_push, jobs))).reshape(len(names), len(INTERFACES), -1)
    table = {n: {i: float(row.mean()) for i, row in zip(INTERFACES, rows)} for n, rows in zip(names, force)}
    print(json.dumps(table, indent=1))
    return table


def reality(pool) -> dict:
    jobs = [(name, value) for name, values in REALITY.items() for value in values]
    found = dict(zip(jobs, pool.map(deviation, jobs)))
    table = {name: [[value, found[name, value]] for value in values] for name, values in REALITY.items()}
    for name, rows in table.items():
        words = (f"{value:g}: {'falls' if far is None else f'{100 * far:.1f} cm'}" for value, far in rows)
        print(f"  {name:6s}", ", ".join(words))
    return table


def walking(pool) -> dict:
    shape = (len(WALKING), len(WALK_FORCES), len(WALK_ANGLES), len(MOMENTS))
    jobs = [(n, f, float(a), m) for n in WALKING for f in WALK_FORCES for a in WALK_ANGLES for m in MOMENTS]
    ok = np.array(list(pool.map(survives, jobs))).reshape(shape)
    for name, x in zip(WALKING, ok):
        print(f"  {name:38s}", *(f"{f} N: {100 * r.mean():3.0f} %" for f, r in zip(WALK_FORCES, x)))
    table = {name: x.astype(int).tolist() for name, x in zip(WALKING, ok)}
    return {"forces": WALK_FORCES, "angles": WALK_ANGLES.tolist(), "moments": MOMENTS, "survived": table}


def walks(pool) -> list[dict]:
    jobs = [(length, turn) for length in (0.1, 0.2, 0.3, 0.4, 0.45, 0.5) for turn in (0.0, 10.0)]
    rows = list(pool.map(nominal, jobs))
    for row in rows:
        print("  " + json.dumps(row))
    return rows


PARTS = {
    "standing": standing, "barrage": barrage, "walking": walking, "nominal": walks, "interfaces": interfaces,
    "reality": reality,
}  # fmt: skip

if __name__ == "__main__":
    main()
