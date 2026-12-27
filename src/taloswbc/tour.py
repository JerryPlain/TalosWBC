"""Everything the robot can do, in one go: 37 seconds of commands for a `Pilot`.

The same list drives the simulation in one process (``taloswbc tour``) and, sent as ROS 2 messages, the one in several.
"""

from __future__ import annotations

import numpy as np

Cue = tuple[float, str, tuple]  # when [s], which command, with which values


def circle(start: float, turns: float, period: float = 2.5, centre=(0.40, -0.20, 1.10), radius: float = 0.20,
           hand: str = "right") -> list[Cue]:  # fmt: skip
    """The hand draws circles in the air in front of the robot, fifty points a second."""
    x, y, z = centre
    points = []
    for s in np.arange(0.0, turns * period, 0.02):
        a = 2 * np.pi * s / period
        points.append((start + s, "reach", (hand, (x, y - radius * np.sin(a), z + radius * np.cos(a)))))
    return points


def wave(start: float, times: int, period: float = 0.9, hand: str = "right") -> list[Cue]:
    points = []
    for s in np.arange(0.0, times * period, 0.02):
        side = -0.58 + 0.13 * np.sin(2 * np.pi * s / period)
        points.append((start + s, "reach", (hand, (0.25, side if hand == "right" else -side, 1.42))))
    return [*points, (start + times * period, "reach", (hand, None))]


TOUR: list[Cue] = [
    # squat on one leg while the hand draws circles
    (0.2, "balance", ("right",)),
    (0.8, "reach", ("right", (0.40, -0.20, 1.30))),
    *circle(2.4, turns=3),
    (3.0, "lower", (0.18,)),
    (4.5, "lower", (0.0,)),
    (6.0, "lower", (0.18,)),
    (7.5, "lower", (0.0,)),
    (9.9, "reach", ("right", None)),
    (9.0, "balance", ("both",)),
    # down on both, and up
    (12.0, "lower", (0.30,)),
    (13.4, "lower", (0.0,)),
    # walk, take a push, go round a bend
    (14.8, "walk", (0.8, 0.0, 0.0)),
    (18.55, "push", (250.0, 90.0)),
    (20.5, "walk", (0.6, 0.0, 0.6)),
    (25.7, "walk", (0.0, 0.0, 0.0)),
    # a few steps to the side, and goodbye
    (27.6, "walk", (0.0, -0.15, 0.0)),
    (30.1, "walk", (0.0, 0.0, 0.0)),
    *wave(31.8, times=4),
]
LENGTH = 37.0
