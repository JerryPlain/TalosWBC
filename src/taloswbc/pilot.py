"""One controller for everything the robot can do. Commands may come at any time and in any order.

========  ===========================================================================================================
walk      at this speed, from now on: forward and to the left [m/s], turning to the left [rad/s]. Zero means stop.
balance   on ``"left"`` or ``"right"``, or on ``"both"`` feet
lower     the centre of mass, by so many metres
reach     with a hand to a point: metres ahead of the robot, to its left, and above the floor. ``None`` lets it go.
========  ===========================================================================================================

The last command counts, and the pilot sees to it that one thing ends before the next begins: a robot that is told to
walk while it stands on one leg puts the foot down first, and one that is told to balance while it walks stops first.
"""

from __future__ import annotations

import numpy as np
import pinocchio as pin

from taloswbc.footsteps import Footstep, Route, Timing, other
from taloswbc.model import SIDES
from taloswbc.mpc import MPCConfig
from taloswbc.stand import OneLeg, Stander
from taloswbc.swing import Smooth
from taloswbc.walk import WalkConfig, Walker, yaw
from taloswbc.wbc import Command, WholeBodyController

DEEPEST = 0.30  # how far the centre of mass goes down at most [m]


class Pilot:
    def __init__(
        self,
        wbc: WholeBodyController,
        timing: Timing | None = None,
        config: WalkConfig | None = None,
        mpc: MPCConfig | None = None,
        lift: float = 0.25,
    ):
        self.wbc = wbc
        self.timing = timing or Timing()
        self.config, self.mpc = config, mpc
        self.lift = lift
        self.speed = np.zeros(3)
        self.leg = "both"
        self.depth = 0.0
        self.body: Stander | Walker = Stander(wbc)
        self.top = float(wbc.com[2])
        self._height = Smooth(self.top, 8.0, speed=0.35, acceleration=2.0)
        self._width = float(np.linalg.norm(wbc.foot("left").translation - wbc.foot("right").translation))
        self._goals: dict[str, np.ndarray] = {}
        self._hands: dict[str, Smooth] = {}
        self._places: dict[str, np.ndarray] = {}
        self._frame_of = None
        self._last = 0.0

    # --- commands ---

    def walk(self, forward: float = 0.0, left: float = 0.0, turn: float = 0.0) -> None:
        self.speed = np.array([forward, left, turn], dtype=float)
        if self.speed.any():
            self.leg = "both"

    def balance(self, leg: str = "both") -> None:
        if leg not in ("both", *SIDES):
            raise ValueError(f"unknown leg: {leg}; choose from both, left, right")
        self.leg = leg
        if leg != "both":
            self.speed = np.zeros(3)

    def lower(self, depth: float = 0.0) -> None:
        self.depth = float(np.clip(depth, 0.0, DEEPEST))

    def reach(self, side: str, point=None) -> None:
        if point is None:
            self._goals.pop(side, None)
        else:
            self._goals[side] = np.asarray(point, dtype=float)

    # --- what it is doing ---

    def reaching(self, side: str) -> bool:
        """Does this hand have a goal?"""
        return side in self._goals

    @property
    def walker(self) -> Walker | None:
        return self.body if isinstance(self.body, Walker) else self.body.walker

    @property
    def zmp(self) -> np.ndarray:
        return (self.walker or self.body).zmp

    @property
    def frame(self) -> tuple[np.ndarray, np.ndarray]:
        """Where hand goals are measured from: a point on the floor under the robot, and the axes ahead, left, up."""
        point = self.wbc.com[:2] if self.walker else self.body.home
        return np.append(point, 0.0), pin.rpy.rpyToMatrix(0.0, 0.0, (self.walker or self.body).heading)

    # --- a thousand times a second ---

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        dt, self._last = t - self._last, t
        self.wbc.observe(q, v)
        self._choose(t)
        self._height.follow(self.top - self.depth, dt)
        if self.walker is None:
            self.body.height = np.array([self._height.value, self._height.velocity, self._height.acceleration])
        self._move_hands(dt)
        return self.body.update(t, q, v, touching)

    def _choose(self, t: float) -> None:
        body, walker = self.body, self.walker
        if walker is not None:
            walker.hands_free = {s: s not in self._hands for s in SIDES}
            if walker is body:
                walker.route.wanted = self.speed
            if t >= walker.schedule.end:
                self._stand()
        elif isinstance(body, OneLeg):
            if self.leg != body.side:
                body.put_down()
            if body.done:
                self._stand()
        elif self.speed.any():
            self.depth = 0.0
            self.body = self._set_off(t)
        elif self.leg != "both":
            self.body = OneLeg(self.wbc, self.leg, self.lift, start=t)

    def _stand(self) -> None:
        self.body = Stander(self.wbc)
        self._height.value, self._height.velocity = np.array(self.wbc.com[2]), np.array(0.0)
        for s in SIDES:
            if s not in self._goals:
                self.wbc.free_hand(s)

    def _set_off(self, t: float) -> Walker:
        route = Route(self._width, self.timing)
        route.wanted = self.speed
        # to the left with the left foot first, to the right with the right one
        first = "left" if self.speed[1] + 0.1 * self.speed[2] >= 0 else "right"
        now = {s: self.wbc.foot(s) for s in SIDES}
        feet = [Footstep(s, now[s].translation[:2].copy(), yaw(now[s].rotation)) for s in (first, other(first))]
        return Walker(self.wbc, route.ahead(*feet), self.timing, self.mpc, self.config, t, route)

    def _move_hands(self, dt: float) -> None:
        origin, turn = self.frame
        moving = np.append(self.wbc.com_velocity[:2], 0.0) if self.walker else np.zeros(3)
        if self._frame_of is not self.walker:  # the frame has jumped, the hands must not
            self._frame_of = self.walker
            for side, hand in self._hands.items():
                hand.value = turn.T @ (self._places[side] - origin)
        for side in SIDES:
            goal = self._goals.get(side)
            if goal is None:
                if self._hands.pop(side, None) and self.walker is None:
                    self.wbc.free_hand(side)
                continue
            if side not in self._hands:
                self._hands[side] = Smooth(turn.T @ (self.wbc.hand(side) - origin), 12.0, 0.8, 6.0)
            p, v, a = self._hands[side].follow(goal, dt)
            self._places[side] = origin + turn @ p
            self.wbc.set_hand(side, self._places[side], moving + turn @ v, turn @ a)
