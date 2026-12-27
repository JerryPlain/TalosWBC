"""Standing, and the three things a person does when pushed: use the ankles, use the hips, take a step."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from taloswbc.balance import GRAVITY, convex_hull, dcm, margin, omega, project
from taloswbc.footsteps import Footstep, Timing, other, walk
from taloswbc.model import SIDES
from taloswbc.swing import Quintic
from taloswbc.walk import Walker, yaw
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
        self.home = np.mean([wbc.foot(s).translation[:2] for s in SIDES], axis=0)  # the middle between the feet
        self.goal = self.home.copy()
        self.height = np.array([wbc.com[2], 0.0, 0.0])  # of the centre of mass, with its velocity and acceleration
        self.stand_on(SIDES)
        self.zmp = self.goal.copy()
        self.walker: Walker | None = None  # takes over once the robot steps
        self._throwing = False
        self.heading = float(np.mean(np.unwrap([yaw(wbc.foot(s).rotation) for s in SIDES])))
        wbc.set_heading(self.heading)
        self._lean: np.ndarray | None = None  # what the body holds after a swing of the hips
        self._last: float | None = None

    @property
    def omega(self) -> float:
        return omega(self.height[0])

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
        dt, self._last = 0.0 if self._last is None else t - self._last, t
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
        z, dz, ddz = self.height
        self.wbc.set_com([*com[:2], z], [*velocity[:2], dz], [*acceleration, ddz])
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
        self.wbc.set_heading(self.heading, self._lean)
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
    """Shift the weight onto one foot, lift the other one, and hold it up until `put_down`."""

    def __init__(self, wbc: WholeBodyController, side: str = "left", lift: float = 0.15, shift: float = 1.2,
                 start: float = 0.0):  # fmt: skip
        super().__init__(wbc, ("ankle",))
        self.side, self.free = side, other(side)
        self.shift, self.lift = shift, lift
        self.done = False
        self._floor = wbc.foot(self.free).copy()
        self._weight = _line(self.goal, wbc.foot(side).translation[:2], shift)
        self._foot = _line([0.0], [lift], 1.0)
        self._begin = start  # of the part that is going on
        self._part = "shift"

    def put_down(self) -> None:
        """Back to both feet, as soon as the foot is up."""
        if self._part == "up":
            self._part = "ready"

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        since = t - self._begin
        if self._part == "shift" and since > self.shift + 0.2:
            self._next("lift", t)
            self.wbc.observe(q, v)
            self.wbc.remove_contact(self.free)
            self.stand_on([self.side])
        elif self._part == "lift" and since > 1.0:
            self._next("up", t)
        elif self._part == "ready":
            self._foot = _line([self.lift], [0.0], 1.0)
            self._next("lower", t)
        elif self._part == "lower" and (since > 1.05 or since > 0.8 and (touching or {}).get(self.free)):
            self._next("back", t)
            self.wbc.observe(q, v)
            self.wbc.add_contact(self.free)
            self.stand_on(SIDES)
            self._weight = _line(self.goal, self.home, self.shift)
        elif self._part == "back" and since > self.shift:
            self.done = True

        since = t - self._begin
        if self._part in ("shift", "back"):
            position, velocity, _ = self._weight(since)
            self.goal = position + velocity / self.omega
        else:
            z, dz, ddz = (float(x[0]) for x in self._foot(since if self._part in ("lift", "lower") else 1.0))
            pose = pin.SE3(self._floor.rotation, self._floor.translation + [0.0, 0.0, z])
            self.wbc.set_foot(self.free, pose, [0, 0, dz, 0, 0, 0], [0, 0, ddz, 0, 0, 0])
        return super().update(t, q, v, touching)

    def _next(self, part: str, t: float) -> None:
        self._part, self._begin = part, t


def _line(start, end, duration: float) -> Quintic:
    """From rest to rest."""
    still = np.zeros(len(start))
    return Quintic((start, still, still), (end, still, still), duration)
