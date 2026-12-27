"""Where the feet go, and when.

The feet are numbered in the order in which they carry the robot. Foot 0 and foot 1 are where the robot stands at the
start; foot ``j`` lands while the robot stands on foot ``j - 1``.
"""

from __future__ import annotations

from copy import copy
from dataclasses import dataclass, replace

import numpy as np
import pinocchio as pin


@dataclass(frozen=True)
class Footstep:
    side: str
    position: np.ndarray  # x, y of the middle of the sole [m]
    yaw: float = 0.0

    @property
    def rotation(self) -> np.ndarray:
        """2 x 2, from the foot to the world."""
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return np.array([[c, -s], [s, c]])

    def pose(self) -> pin.SE3:
        return pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, self.yaw), np.append(self.position, 0.0))

    def corners(self, sole, scale: float = 1.0) -> np.ndarray:
        """Corners of the sole on the floor, 4 x 2."""
        return self.position + (self.rotation @ sole.corners(scale)[:2]).T


@dataclass(frozen=True)
class Timing:
    single: float = 0.60  # one foot on the floor [s]
    double: float = 0.15  # both feet on the floor, between two steps
    start: float = 0.80  # shift the weight before the first step
    stop: float = 0.60  # and come to rest after the last one


def other(side: str) -> str:
    return "right" if side == "left" else "left"


def walk(
    left: pin.SE3, right: pin.SE3, steps: int, length: float = 0.25, turn: float = 0.0, first: str = "left"
) -> list[Footstep]:
    """Plan ``steps`` steps from where the feet are now. ``length`` is metres per step, ``turn`` radians per step.

    The body moves along an arc, and the feet are set to its left and right. The first step is half as long, the one
    before the last a third, and the last one puts the feet side by side: a walking robot cannot stop within one step.
    """
    width = float(np.linalg.norm(left.translation[:2] - right.translation[:2]))
    centre = (left.translation[:2] + right.translation[:2]) / 2
    yaw = float(pin.log3(right.rotation)[2])
    now = {"left": left, "right": right}
    plan = [
        Footstep(s, now[s].translation[:2].copy(), float(pin.log3(now[s].rotation)[2])) for s in (first, other(first))
    ]
    side = first
    for i in range(steps):
        share = {0: 0.5, steps - 2: 1 / 3, steps - 1: 0.0}.get(i, 1.0)
        yaw += share * turn / 2
        centre = centre + share * length * np.array([np.cos(yaw), np.sin(yaw)])
        yaw += share * turn / 2
        offset = width / 2 * (1 if side == "left" else -1)
        plan.append(Footstep(side, centre + offset * np.array([-np.sin(yaw), np.cos(yaw)]), yaw))
        side = other(side)
    return plan


@dataclass(frozen=True)
class Phase:
    start: float
    end: float
    weights: tuple[dict[int, float], dict[int, float]]  # which foot carries the robot at the start and at the end
    swing: int | None = None  # the foot that is in the air


class Schedule:
    """Turns a list of footsteps into time: which foot carries the robot at time ``t``, and which one swings."""

    def __init__(self, count: int, timing: Timing, start: float = 0.0):
        self.count = count
        middle = {0: 0.5, 1: 0.5}
        t = start + timing.start
        self.phases = [Phase(start, t, (middle, {1: 1.0}))]
        for j in range(2, count):
            self.phases.append(Phase(t, t + timing.single, ({j - 1: 1.0}, {j - 1: 1.0}), swing=j))
            t += timing.single
            last = j == count - 1
            end = t + (timing.stop if last else timing.double)
            self.phases.append(Phase(t, end, ({j - 1: 1.0}, {j - 1: 0.5, j: 0.5} if last else {j: 1.0})))
            t = end
        self.end = t

    def phase(self, t: float) -> Phase:
        for p in self.phases:
            if t < p.end:
                return p
        return self.phases[-1]

    def sooner(self, t: float, by: float) -> Schedule:
        """The same schedule, but the foot that is in the air at time ``t`` lands ``by`` seconds earlier."""
        new = copy(self)
        k = self.phases.index(self.phase(t))
        now, later = self.phases[k], self.phases[k + 1 :]
        moved = [replace(p, start=p.start - by, end=p.end - by) for p in later]
        new.phases = [*self.phases[:k], replace(now, end=now.end - by), *moved]
        new.end = self.end - by
        return new

    def weights(self, t: float) -> np.ndarray:
        """Share of every foot in carrying the robot: the planned ZMP is ``weights @ positions``."""
        p = self.phase(t)
        s = float(np.clip((t - p.start) / (p.end - p.start), 0.0, 1.0))
        w = np.zeros(self.count)
        for share, side in ((1 - s, p.weights[0]), (s, p.weights[1])):
            for foot, value in side.items():
                w[foot] += share * value
        return w
