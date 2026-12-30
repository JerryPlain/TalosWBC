"""Walking: footsteps, model predictive control, swing foot and whole-body control in one loop."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from taloswbc.balance import dcm, omega
from taloswbc.footsteps import Footstep, Route, Schedule, Timing
from taloswbc.model import SIDES
from taloswbc.mpc import MPCConfig, WalkingMPC
from taloswbc.swing import SwingFoot, TallSwingFoot
from taloswbc.wbc import Command, WholeBodyController


@dataclass(frozen=True)
class WalkConfig:
    height: float = 0.84  # of the centre of mass; lower means longer steps, but more load on the knees [m]
    step_height: float = 0.06
    replan: float = 0.02  # the MPC runs every so many seconds
    hurry: bool = True  # after a push, a foot may land earlier than planned
    hurry_error: float = 0.03  # how far the DCM has to be off for that [m]
    hurry_cost: float = 5.0  # price of landing one second earlier, squared
    tall: bool = False  # a foot that is hurried still rises to its full height
    shortest_swing: float = 0.28
    arm_swing: float = 0.35  # the hands go to and fro with this share of the distance between the feet


class Walker:
    """Feed it the state every millisecond, and it answers with joint torques.

    With a ``route`` the footsteps are planned anew each time a foot lands, for the speed that the route asks for then.
    """

    def __init__(
        self,
        wbc: WholeBodyController,
        feet: list[Footstep],
        timing: Timing | None = None,
        mpc: MPCConfig | None = None,
        config: WalkConfig | None = None,
        start: float = 0.0,
        route: Route | None = None,
    ):
        self.wbc = wbc
        self.feet = feet
        self.route = route
        self.timing = timing or Timing()
        self.hands_free = {s: True for s in SIDES}  # these swing; the others have something to do
        self.config = config or WalkConfig()
        self.schedule = Schedule(len(feet), self.timing, start)
        self.height = min(self.config.height, float(wbc.com[2]))
        self.omega = omega(self.height)
        self.mpc = WalkingMPC(wbc.talos.sole, self.height, mpc)
        self.moved = np.zeros((len(feet), 2))  # how far each footstep has been moved from the plan
        self.plan = None
        self._foot: SwingFoot | None = None
        self._swinging: int | None = None
        self._start, self._start_height = start, float(wbc.com[2])
        self._next = self._last = start
        self._com, self._velocity = wbc.com[:2], wbc.com_velocity[:2]
        self.heading = self._heading(start)
        self._rest = {s: _turn(self.heading).T @ (wbc.hand(s) - wbc.com) for s in SIDES}

    def update(self, t: float, q: np.ndarray, v: np.ndarray, touching: dict[str, bool] | None = None) -> Command:
        """``touching`` tells which feet feel the floor. With it, a foot that lands early is used at once."""
        self.wbc.observe(q, v)
        self._land_early(t, touching or {})
        self._switch_contacts(t)
        if t >= self._next - 1e-9:
            self._think(t)
            self._next += self.config.replan
        self._move_com(t)
        self._move_foot(t)
        self.heading = self._heading(t)
        self.wbc.set_heading(self.heading)
        self._swing_arms()
        return self.wbc.update(t, q, v)

    @property
    def zmp(self) -> np.ndarray:
        """The ZMP that the plan asks for right now."""
        return self.plan.zmp[0]

    @property
    def swinging(self) -> int | None:
        """Number of the footstep that the foot in the air is heading for."""
        return self._swinging

    def footstep(self, j: int) -> Footstep:
        """Footstep ``j`` where it is now, after all corrections."""
        f = self.feet[j]
        return Footstep(f.side, f.position + self.moved[j], f.yaw)

    # --- planning, 50 times a second ---

    def _think(self, t: float) -> None:
        # Start from the measured state every time: this is where the feedback comes in.
        self._com, self._velocity = self.wbc.com[:2], self.wbc.com_velocity[:2]
        xi = dcm(self.wbc.com, self.wbc.com_velocity)
        plans = [(self.mpc.solve(t, xi, self.feet, s, self.moved), s, by) for s, by in self._options(t, xi)]
        self.plan, self.schedule, _ = min(plans, key=lambda p: p[0].cost + self.config.hurry_cost * p[2] ** 2)
        self.moved = self.plan.offsets

    def _options(self, t: float, xi: np.ndarray) -> list[tuple[Schedule, float]]:
        """The schedule as it is and, when the robot is off balance, schedules that put the foot down earlier."""
        options = [(self.schedule, 0.0)]
        phase = self.schedule.phase(t)
        if not self.config.hurry or phase.swing is None:
            return options
        expected = self.mpc.reference(self.feet, self.schedule, t) + self.moved[phase.swing - 1]
        slack = min(phase.end - max(t, phase.start) - 0.12, phase.end - phase.start - self.config.shortest_swing)
        if np.linalg.norm(xi - expected) > self.config.hurry_error and slack > 0.02:
            options += [(self.schedule.sooner(t, by), by) for by in (slack / 2, slack)]
        return options

    # --- acting, 1000 times a second ---

    def _land_early(self, t: float, touching: dict[str, bool]) -> None:
        phase = self.schedule.phase(t)
        if phase.swing is None or phase.swing != self._swinging or not touching.get(self.feet[phase.swing].side):
            return
        if t - phase.start > 0.6 * (phase.end - phase.start):
            self.schedule = self.schedule.sooner(t, phase.end - t)

    def _switch_contacts(self, t: float) -> None:
        phase = self.schedule.phase(t)
        if phase.swing == self._swinging:
            return
        if self._swinging is not None:  # touch-down
            j, side = self._swinging, self.feet[self._swinging].side
            pose = self.wbc.foot(side)
            position = np.append(pose.translation[:2], 0.0)
            self.wbc.add_contact(side, pin.SE3(_turn(yaw(pose.rotation)), position))
            self.moved[j] = position[:2] - self.feet[j].position
            self._foot = None
            if self.route is not None:
                self._go_on(j, phase.start)
                phase = self.schedule.phase(t)
        if phase.swing is not None:  # lift-off
            side = self.feet[phase.swing].side
            pose = self.wbc.foot(side)
            self.wbc.remove_contact(side)
            goal, now = self.feet[phase.swing].yaw, yaw(pose.rotation)
            now += 2 * np.pi * np.round((goal - now) / (2 * np.pi))  # take the short way round
            here = np.array([*pose.translation[:2], now])
            foot = TallSwingFoot if self.config.tall else SwingFoot
            self._foot = foot(here, self._target(phase.swing), phase.start, phase.end, self.config.step_height)
        self._swinging = phase.swing

    def _go_on(self, j: int, start: float) -> None:
        """Foot ``j`` has landed: plan the way from here."""
        feet = self.route.ahead(self.footstep(j - 1), self.footstep(j))
        if len(feet) > 2:
            self.feet, self.moved = feet, np.zeros((len(feet), 2))
            self.schedule = Schedule(len(feet), self.timing, start, walking=True)
            self._next = start

    def _target(self, j: int) -> np.ndarray:
        f = self.footstep(j)
        return np.array([*f.position, f.yaw])

    def _move_com(self, t: float) -> None:
        """Let the pendulum move on under the planned ZMP, and make the whole body follow it."""
        dt, self._last = t - self._last, t
        acceleration = self.omega**2 * (self._com - self.zmp)
        self._velocity = self._velocity + dt * acceleration
        self._com = self._com + dt * self._velocity
        s = np.clip((t - self._start) / 0.6, 0.0, 1.0)
        height = self._start_height + (self.height - self._start_height) * s * s * (3 - 2 * s)
        self.wbc.set_com([*self._com, height], [*self._velocity, 0.0], [*acceleration, 0.0])

    def _move_foot(self, t: float) -> None:
        if self._foot is None:
            return
        target, landing = self._target(self._swinging), self.schedule.phase(t).end
        if np.abs(target - self._foot.target).max() > 1e-4 or abs(landing - self._foot.t1) > 1e-6:
            self._foot.replan(t, target, landing)
        p, v, a = self._foot(t)
        pose = pin.SE3(_turn(p[3]), p[:3])
        self.wbc.set_foot(self.feet[self._swinging].side, pose, [*v[:3], 0, 0, v[3]], [*a[:3], 0, 0, a[3]])

    def _swing_arms(self) -> None:
        """Each hand goes with the foot of the other side, which takes the twist out of the walk."""
        turn = _turn(self.heading)
        ahead = turn[:, 0]
        gap = self.wbc.foot("left").translation - self.wbc.foot("right").translation
        rate = self.wbc.foot_velocity("left") - self.wbc.foot_velocity("right")
        com = np.array([*self._com, self.wbc.com[2]])
        for side in SIDES:
            if self.hands_free[side]:
                share = self.config.arm_swing / 2 * (-1 if side == "left" else 1)
                position = com + turn @ self._rest[side] + share * (ahead @ gap) * ahead
                self.wbc.set_hand(side, position, [*self._velocity, 0.0] + share * (ahead @ rate) * ahead)

    def _heading(self, t: float) -> float:
        """The body faces the mean direction of the feet."""
        p = self.schedule.phase(t)
        if p.swing is None:
            return float(np.mean([self.feet[j].yaw for j in {j for w in p.weights for j in w}]))
        s = np.clip((t - p.start) / (p.end - p.start), 0.0, 1.0)
        a, b, c = (self.feet[j].yaw for j in (p.swing - 2, p.swing - 1, p.swing))
        return float((1 - s) * (a + b) / 2 + s * (b + c) / 2)


def yaw(rotation: np.ndarray) -> float:
    return float(np.arctan2(rotation[1, 0], rotation[0, 0]))


def _turn(yaw: float) -> np.ndarray:
    return pin.rpy.rpyToMatrix(0.0, 0.0, float(yaw))
