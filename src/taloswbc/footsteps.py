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
    single: float = 0.40  # one foot on the floor [s]
    double: float = 0.10  # both feet on the floor, between two steps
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


class Route:
    """Footsteps for a speed that may change at any time.

    Every time a foot lands, ``ahead`` plans the way from there: a few steps at the speed that is asked for, then as
    many as it takes to stop. So there is always a complete plan that ends at rest, even if no command ever comes again.
    """

    def __init__(self, width: float, timing: Timing, steps: int = 5, change: float = 0.25, spin: float = 0.25):
        self.width = width
        self.timing = timing
        self.steps = steps
        self.wanted = np.zeros(3)  # forward, to the left [m/s], turning to the left [rad/s]
        self.speed = np.zeros(3)  # of the step that is being made
        self.change = np.array([change, change, spin])  # how much the speed may change from one step to the next
        self.closing = False  # is this the step that puts the feet side by side?

    def ahead(self, before: Footstep, last: Footstep) -> list[Footstep]:
        """The two feet on the floor, and the footsteps to come. Only the first two, if the robot has arrived."""
        speeds = []
        for wanted in [self.wanted] * self.steps + [np.zeros(3)] * 20:
            now = speeds[-1] if speeds else self.speed
            if len(speeds) >= (self.steps if self.wanted.any() else 1) and not now.any():
                break
            speeds.append(now + np.clip(wanted - now, -self.change, self.change))
        if self.closing and not speeds[0].any():
            return [before, last]
        self.speed, self.closing = speeds[0], not speeds[0].any()
        feet = [before, last]
        for speed in speeds:
            feet.append(self._next(feet[-1], speed))
        return feet

    def _next(self, foot: Footstep, speed: np.ndarray) -> Footstep:
        forward, left, turn = speed * (self.timing.single + self.timing.double)
        side = other(foot.side)
        sign = 1 if side == "left" else -1
        # sideways the feet must not cross: the outer foot makes the way, the inner one only follows
        apart = self.width + (2 * abs(left) if left * sign > 0 else 0.0)
        middle = foot.position + foot.rotation @ np.array([0.0, sign * self.width / 2])
        yaw = foot.yaw + turn / 2
        middle = middle + forward * np.array([np.cos(yaw), np.sin(yaw)])
        yaw += turn / 2
        offset = sign * (apart - self.width / 2)
        return Footstep(side, middle + offset * np.array([-np.sin(yaw), np.cos(yaw)]), yaw)


@dataclass(frozen=True)
class Phase:
    start: float
    end: float
    weights: tuple[dict[int, float], dict[int, float]]  # which foot carries the robot at the start and at the end
    swing: int | None = None  # the foot that is in the air


class Schedule:
    """Turns a list of footsteps into time: which foot carries the robot at time ``t``, and which one swings."""

    def __init__(self, count: int, timing: Timing, start: float = 0.0, walking: bool = False):
        """``walking``: the robot does not start from rest, foot 1 has just landed."""
        self.count = count
        first = {0: 1.0} if walking else {0: 0.5, 1: 0.5}
        t = start + (timing.double if walking else timing.start)
        self.phases = [Phase(start, t, (first, {1: 1.0}))]
        for j in range(2, count):
            self.phases.append(Phase(t, t + timing.single, ({j - 1: 1.0}, {j - 1: 1.0}), swing=j))
            t += timing.single
            last = j == count - 1
            end = t + (timing.stop if last else timing.double)
            self.phases.append(Phase(t, end, ({j - 1: 1.0}, {j - 1: 0.5, j: 0.5} if last else {j: 1.0})))
            t = end
        self.end = t

        self._share = np.zeros((2, len(self.phases), count))  # of every foot, at the start and at the end of a phase
        for k, p in enumerate(self.phases):
            for share, feet in zip(self._share, p.weights):
                share[k, list(feet)] = list(feet.values())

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

    def weights(self, t: float | np.ndarray) -> np.ndarray:
        """Share of every foot in carrying the robot: the planned ZMP is ``weights @ positions``. One row per time."""
        start, end = np.array([[p.start, p.end] for p in self.phases]).T
        k = np.minimum(np.searchsorted(end, t, side="right"), len(end) - 1)
        s = np.clip((t - start[k]) / (end[k] - start[k]), 0.0, 1.0)[..., None]
        return (1 - s) * self._share[0, k] + s * self._share[1, k]
