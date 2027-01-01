"""Record the push that the overview figure shows: 250 N to the left at 0.8 m/s, with fixed and with moved footsteps.

python scripts/figures/overview/record_push.py     # writes push.json next to this file, about 15 s
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from taloswbc import experiments
from taloswbc.model import load_talos
from taloswbc.mpc import MPCConfig
from taloswbc.walk import WalkConfig

START = 1.85  # when the push begins, s
MOMENTS = {"scene030": 0.3, "scene240": 2.4}  # what the scene shows of the run with moved footsteps, s after the push


def feet(steps, sole) -> list:
    return [{"at": s.position.tolist(), "corners": s.corners(sole).tolist()} for s in steps]


def main() -> None:
    config = WalkConfig(hurry=False)

    def walk(force, **options):
        push = experiments.Push(force, 90, at=START)
        return experiments.walking(push, steps=8, every=1, config=config, **options)

    def at(run, when) -> int:
        return min(np.searchsorted(run.log["t"], START + when), len(run.log["t"]) - 1)

    def side(run) -> list:
        """How far the push takes the DCM to the side, compared with the walk without a push; None after a fall."""
        there = [run.log["dcm"][at(run, s)][1] - calm.log["dcm"][at(calm, s)][1] for s in since]
        return [None if START + s > run.log["t"][-1] else x for s, x in zip(since, there)]

    moved, fixed, calm = walk(250), walk(250, mpc=MPCConfig(move_steps=False)), walk(0)
    sole = load_talos().sole
    now = at(moved, 0.3)
    keys = ("q", "com", "dcm", "zmp", "com_velocity")
    limit = load_talos().effort_limit
    robots = {name: {k: moved.log[k][at(moved, s)].tolist() for k in keys} for name, s in MOMENTS.items()}
    robots["scene030"]["load"] = (moved.log["torque"][now] / limit).tolist()  # share of its limit, joint by joint
    robots["scenefall"] = {k: fixed.log[k][-1].tolist() for k in keys}
    since = np.arange(-0.1, 2.41, 0.025)
    out = {
        "start": START,
        "planned": feet(moved.footsteps, sole),
        "landed": feet(moved.landed, sole),
        "t": moved.log["t"][::20].tolist(),
        "dcm": moved.log["dcm"][::20].tolist(),
        "dcm_fixed": fixed.log["dcm"][::20].tolist(),
        "plan": {"footsteps": moved.log["footsteps"][now].tolist(), "dcm": moved.log["preview"][now].tolist()},
        "robots": robots,
        "shift": {"t": since.tolist(), "moved": side(moved), "fixed": side(fixed)},
    }
    Path(__file__).with_name("push.json").write_text(json.dumps(out))
    print(f"moved footsteps: fell {moved.fell}; fixed: fell {fixed.fell}, {fixed.log['t'][-1] - START:.2f} s later")


if __name__ == "__main__":
    main()
