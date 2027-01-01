"""Write the recorded push and the test results as TikZ commands for overview.tex -> numbers.tex

python scripts/figures/overview/write_numbers.py     # after record_push.py
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from render_scene import BOX, project

HERE = Path(__file__).resolve().parent
DATA = HERE.parents[2] / "docs/data"


def shares(points) -> str:
    """A path in the room, in metres -> the same path in the picture, in shares of its width from the lower left."""
    points = np.atleast_2d(np.asarray(points, float))
    if points.shape[1] == 2:
        points = np.c_[points, np.zeros(len(points))]
    x, y = project(points).T
    wide = BOX[2] - BOX[0]
    return " -- ".join(f"({a:.4f},{b:.4f})" for a, b in zip((x - BOX[0]) / wide, (BOX[3] - y) / wide))


def curve(points) -> str:
    return " -- ".join(f"({x:.3f},{y:.3f})" for x, y in points)


def scene(push: dict) -> dict:
    now, t = push["robots"]["scene030"], np.array(push["t"])
    com, speed = np.array(now["com"]), np.array(now["com_velocity"])
    lead = com[:2] + speed[:2] / np.sqrt(9.81 / com[2])  # the DCM, at the height of the centre of mass
    chest = np.array([com[0], com[1] - 0.17, 1.24])
    moved = [p for p, s in zip(push["dcm"], t) if 1.5 <= s <= push["start"] + 2.4]
    fixed = [p for p, s in zip(push["dcm_fixed"], t) if s >= push["start"] + 0.1]
    grid = [[[x, -0.20], [x, 1.15]] for x in np.arange(0.70, 2.4, 0.45)] + [
        [[0.25, y], [2.50, y]] for y in (0.25, 0.70)
    ]
    return {
        "floorPlate": shares([[0.25, -0.20], [2.50, -0.20], [2.50, 1.15], [0.25, 1.15]]) + " -- cycle",
        "floorGrid": " ".join(map(shares, grid)),
        "plannedFeet": " ".join(shares(s["corners"]) + " -- cycle" for s in push["planned"][4:8]),
        "landedFeet": " ".join(shares(s["corners"]) + " -- cycle" for s in push["landed"][3:9]),
        "xiMoving": shares(moved),
        "xiFixed": shares(fixed),
        "xiEnd": shares(push["dcm_fixed"][-1]),
        "atC": shares(com),
        "atLead": shares([*lead, com[2]]),
        "atXi": shares(now["dcm"]),
        "atP": shares(now["zmp"]),
        "atChest": shares(chest),
        "atTail": shares(chest - [0, 0.62, 0]),
    }


def plan(push: dict) -> dict:
    now = push["robots"]["scene030"]
    before = np.array([s["at"][:2] for s in push["planned"]])[4:8]
    after = np.array(push["plan"]["footsteps"])[4:8]
    print("the next footsteps move by, cm:", (100 * (after - before)[:, 1]).round(1))
    return {
        "plannedSteps": ",".join(f"{x:.3f}/{y:.3f}" for x, y in before),
        "movedSteps": ",".join(f"{x:.3f}/{y:.3f}/{b:.3f}" for (x, y), (_, b) in zip(after, before)),
        "pathAhead": curve(push["plan"]["dcm"]),
        "nowDcm": "{:.3f},{:.3f}".format(*now["dcm"]),
        "nowZmp": "{:.3f},{:.3f}".format(*now["zmp"]),
        "motorLoads": ",".join(f"{k}/{x:.3f}" for k, x in enumerate(now["load"])),
    }


def above(force, angle, start: float, scale: float) -> tuple[float, float]:
    """A push on the map, in centimetres: seen from above, the robot in the middle looks up the page."""
    r, a = start + scale * force, np.radians(angle)
    return -r * np.sin(a), r * np.cos(a)


def results() -> dict:
    tests = json.loads((DATA / "results.json").read_text())
    walking, standing, out = tests["walking"], tests["standing"], {}
    for key, name in (("fixed footsteps", "fixed"), ("footsteps move", "moved")):
        survived = np.array(walking["survived"][key], bool)  # force, direction, moment of the step
        dots = {True: [], False: []}
        for (i, j, k), up in np.ndenumerate(survived):
            x, y = above(walking["forces"][i], walking["angles"][j] + 7.4 * (k - 2), 0.28, 0.0035)
            dots[bool(up)].append(f"{x:.3f}/{y:.3f}")
        print(f"{key}: {survived.sum()} of {survived.size} pushes survived")
        out |= {f"{name}Up": ",".join(dots[True]), f"{name}Down": ",".join(dots[False])}
    for key, name in (("ankle", "ankles"), ("ankle + hip", "hips"), ("ankle + hip + step", "steps")):
        force = standing["force"][key]
        out[name] = curve(above(f, a, 0, 0.00252) for f, a in zip(force, standing["angles"])) + " -- cycle"
        print(f"{key}: {np.mean(force):.0f} N on average")
    return out


def main() -> None:
    push = json.loads((HERE / "push.json").read_text())
    lines = [f"\\newcommand{{\\{k}}}{{{v}}}" for k, v in (scene(push) | plan(push) | results()).items()]
    (HERE / "numbers.tex").write_text("% written by write_numbers.py\n" + "\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
