"""Standing, and the three things a person does when pushed: use the ankles, use the hips, take a step."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from taloswbc.balance import GRAVITY, convex_hull, dcm, margin, omega, project
from taloswbc.footsteps import Footstep, Timing, other, walk
from taloswbc.model import SIDES
from taloswbc.swing import Quintic
from taloswbc.walk import Walker
from taloswbc.wbc import Command, WholeBodyController

STRATEGIES = ("ankle", "hip", "step")


@dataclass(frozen=True)
class StandConfig:
    gain: float = 1.0  # how hard the DCM is pulled back
    sole_margin: float = 0.85  # share of the soles that the ZMP may use
    hip_start: float = 0.005  # how much the ankles have to fall short before the hips help [m]
    hip_reach: float = 0.12  # how far hips and arms may carry the CMP out of the soles [m]
    hip_lean: float = 0.6  # the upper body brakes before it leans further than this [rad]
    hip_brake: float = 12.0  # how fast it can slow down [rad/s^2]
    hip_return: float = 0.4  # how fast it comes back up [rad/s]
    step_margin: float = 0.01  # step when the DCM is closer than this to the edge of the soles [m]
    steps: int = 5
    timing: Timing = Timing(single=0.45, double=0.08, start=0.06, stop=0.5)


class Stander:
    """Stand on both feet and stay there. ``strategies`` is any of "ankle", "hip", "step"; the ankles always work.

    **Ankle.** Shift the pressure under the feet to push the DCM back. This ends at the edge of the soles.

    **Hip.** Beyond the edge, throw the upper body and the arms around: turning them needs a moment, and its counterpart
    pushes the centre of mass back. This ends when the joints do, and the body has to come up again.

    **Step.** Put a foot to where the robot is falling. The model predictive controller of the walk finds the place;
    which foot goes first is tried out in the prediction.
    """

    def __init__(self, wbc: WholeBodyController, strategies=STRATEGIES, config: StandConfig | None = None):
        unknown = set(strategies) - set(STRATEGIES)
        if unknown:
            raise ValueError(f"unknown strategy: {', '.join(sorted(unknown))}; choose from {', '.join(STRATEGIES)}")
        self.wbc = wbc
        self.strategies = tuple(strategies)
        self.config = config or StandConfig()
        self.goal = wbc.com[:2]
        self.height = float(wbc.com[2])
        self.omega = omega(self.height)
        self.stand_on(SIDES)
        self.zmp = self.goal.copy()
        self.walker: Walker | None = None  # takes over once the robot steps
        self._throwing = False
        self._lean: np.ndarray | None = None  # what the body holds after a swing of the hips
        self._last = 0.0

    def stand_on(self, sides) -> None:
        """Which feet carry the robot."""
        feet = [Footstep(s, self.wbc.foot(s).translation[:2].copy()) for s in sides]
        sole = self.wbc.talos.sole
        self.support, self._usable = (
            convex_hull(np.vstack([f.corners(sole, scale) for f in feet])) for scale in (1.0, self.config.sole_margin)
        )

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        if self.walker is not None:
            return self.walker.update(t, q, v, touching)
        self.wbc.observe(q, v)
        dt, self._last = t - self._last, t
        xi = dcm(self.wbc.com, self.wbc.com_velocity)
        if "step" in self.strategies and margin(xi, self.support) < self.config.step_margin:
            self.wbc.spend_momentum(None)
            self.walker = self._step(t, xi)
            return self.walker.update(t, q, v, touching)

        wanted = xi + self.config.gain * (xi - self.goal)
        self.zmp = project(wanted, self._usable)
        beyond = wanted - self.zmp
        reach = float(np.linalg.norm(beyond))
        push_from = self.zmp
        if "hip" in self.strategies and reach > self.config.hip_start and self._may_lean(beyond):
            offset = beyond * min(1.0, self.config.hip_reach / reach)
            weight = self.wbc.talos.mass * GRAVITY
            self.wbc.spend_momentum(weight * np.array([-offset[1], offset[0], 0.0]))
            push_from = self.zmp + offset
            self._throwing = True
        elif self._throwing:
            self._come_back(reach, dt)
        com, velocity = self.wbc.com, self.wbc.com_velocity
        acceleration = self.omega**2 * (com[:2] - push_from)
        self.wbc.set_com([*com[:2], self.height], [*velocity[:2], 0.0], [*acceleration, 0.0])
        return self.wbc.update(t, q, v)

    # --- hip ---

    def _may_lean(self, beyond: np.ndarray) -> bool:
        """Is this the first swing, and is there still room to brake before the upper body leans too far?"""
        if self._lean is not None:
            return False
        axis = np.array([-beyond[1], beyond[0], 0.0]) / np.linalg.norm(beyond)
        angle, rate = self.wbc.lean()
        speed = max(axis @ rate, 0.0)
        return axis @ angle + speed**2 / (2 * self.config.hip_brake) < self.config.hip_lean

    def _come_back(self, reach: float, dt: float) -> None:
        """Stay bent until the ankles can cope alone, and come up slowly.

        The way back needs the opposite moment, which pushes the robot to where it was falling.
        """
        if self._lean is None:
            self.wbc.spend_momentum(None)
            angle, rate = self.wbc.lean()
            self._lean = angle + rate * np.linalg.norm(rate) / (2 * self.config.hip_brake)
        size = float(np.linalg.norm(self._lean))
        if reach == 0.0:
            self._lean = self._lean * max(0.0, 1.0 - self.config.hip_return * dt / max(size, 1e-9))
        self.wbc.set_heading(0.0, self._lean)
        if size < 1e-3:
            self._lean, self._throwing = None, False

    # --- step ---

    def _step(self, t: float, xi: np.ndarray) -> Walker:
        c = self.config
        candidates = []
        for first in SIDES:
            feet = walk(*(self.wbc.foot(s) for s in SIDES), c.steps, length=0.0, first=first)
            walker = Walker(self.wbc, feet, c.timing, start=t)
            candidates.append((walker.mpc.solve(t, xi, feet, walker.schedule, walker.moved).cost, first, walker))
        return min(candidates, key=lambda x: x[0])[2]


class OneLeg(Stander):
    """Shift the weight onto one foot, then lift the other one and hold it up."""

    def __init__(self, wbc: WholeBodyController, side: str = "left", lift: float = 0.15, shift: float = 1.5):
        super().__init__(wbc, ("ankle",))
        self.side, self.free = side, other(side)
        self.shift = shift
        rest = np.zeros(3)
        start = np.append(self.goal, 0.0)
        end = np.append(wbc.foot(side).translation[:2], 0.0)
        self._path = Quintic((start, rest, rest), (end, rest, rest), shift)
        self._down = wbc.foot(self.free).copy()
        self._up = Quintic((rest[:1], rest[:1], rest[:1]), ([lift], rest[:1], rest[:1]), 1.0)

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        position, velocity, _ = self._path(t)
        self.goal = position[:2] + velocity[:2] / self.omega
        if t > self.shift + 0.3:
            if self.wbc.in_contact[self.free]:
                self.wbc.remove_contact(self.free)
                self.stand_on([self.side])
            z, dz, ddz = (float(x[0]) for x in self._up(t - self.shift - 0.3))
            pose = pin.SE3(self._down.rotation, self._down.translation + [0.0, 0.0, z])
            self.wbc.set_foot(self.free, pose, [0, 0, dz, 0, 0, 0], [0, 0, ddz, 0, 0, 0])
        return super().update(t, q, v, touching)


class Squat(Stander):
    """Move the centre of mass up and down over the same point."""

    def __init__(self, wbc: WholeBodyController, depth: float = 0.18, period: float = 3.0):
        super().__init__(wbc, ("ankle",))
        self.top, self.depth, self.rate = self.height, depth, 2 * np.pi / period

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        self.height = self.top - self.depth * (1 - np.cos(self.rate * t)) / 2
        self.omega = omega(self.height)
        return super().update(t, q, v, touching)
