"""Model predictive control of the walk.

A walking humanoid is modelled as an inverted pendulum of constant height. Its motion splits into two halves: one that
settles by itself, and one that runs away from the ZMP, the DCM ``xi``::

    d(xi)/dt = omega * (xi - zmp)

Only the second half needs a plan. Fifty times a second a small quadratic program looks 1.6 s ahead and chooses

* where in the sole the floor should push back (the ZMP), and
* how far the next footsteps should move from the plan,

so that the ZMP stays inside the feet, and the DCM ends up where the walk can go on from.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import proxsuite

from taloswbc.balance import omega
from taloswbc.footsteps import Footstep, Schedule


@dataclass(frozen=True)
class MPCConfig:
    dt: float = 0.05
    knots: int = 30
    w_zmp: float = 1.0  # keep the ZMP in the middle of the foot
    w_smooth: float = 3.0  # move it gently
    w_step: float = 10.0  # keep the planned length and width of a step
    w_path: float = 1.0  # go back to the planned path
    w_terminal: float = 1000.0  # end where the walk can go on: the condition that keeps the robot from falling
    sole_margin: float = 0.8  # share of the sole that the ZMP may use
    move_steps: bool = True
    freeze: float = 0.10  # the foot in the air keeps its target for the last moment before it lands [s]
    max_length: float = 0.75  # how far a foot may land from the other one [m]
    min_width: float = 0.14
    max_width: float = 0.55


@dataclass
class Plan:
    zmp: np.ndarray  # knots x 2
    dcm: np.ndarray  # (knots + 1) x 2, the prediction
    offsets: np.ndarray  # how far every footstep moves from the plan
    cost: float


class WalkingMPC:
    def __init__(self, sole, height: float, config: MPCConfig | None = None):
        self.sole = sole
        self.config = config or MPCConfig()
        self.omega = omega(height)
        self.growth = float(np.exp(self.omega * self.config.dt))

    def reference(self, feet: list[Footstep], schedule: Schedule, t: float) -> np.ndarray:
        """The DCM at time ``t`` if everything goes to plan.

        Forward in time the DCM is unstable, backward it is stable. So start at the end of the walk, where the robot is
        at rest, and go back.
        """
        positions = np.array([f.position for f in feet])
        dt = 0.02
        a = np.exp(-self.omega * dt)
        until = min(schedule.end, t + 3.0)  # what comes later than that has died out
        times = np.arange(until - dt / 2, t, -dt)
        fading = a ** np.arange(len(times), -1, -1.0)
        zmp = schedule.weights(np.append(until, times)) @ positions
        return np.append(1.0, np.full(len(times), 1 - a)) * fading @ zmp

    def solve(self, t: float, dcm: np.ndarray, feet: list[Footstep], schedule: Schedule, moved: np.ndarray) -> Plan:
        """Plan from the measured ``dcm``. ``moved`` holds how far each footstep has been moved so far.

        The unknowns are, for x and for y, the ZMP relative to the feet (``n`` knots) and the offsets of the ``m``
        footsteps that are still open. The cost is a sum of squares ``weight * (A @ unknowns - b)**2``.
        """
        c, n, g = self.config, self.config.knots, self.growth
        times = t + (np.arange(n) + 0.5) * c.dt
        W = schedule.weights(times)
        free = self._open_steps(t, schedule, times[-1])
        m = len(free)

        # zmp = base + Z @ unknowns
        kept = moved.copy()
        kept[free] = 0.0
        base = W @ (np.array([f.position for f in feet]) + kept)
        Z = np.hstack([np.eye(n), W[:, free]])
        # dcm after n knots = g^n * dcm + ahead @ zmp
        ahead = (1 - g) * g ** np.arange(n - 1, -1, -1.0)
        goal = self.reference(feet, schedule, t + n * c.dt)

        no_steps, no_zmp = np.zeros((n, m)), np.zeros((m, n))
        steady = np.eye(m) - np.eye(m, k=-1)
        before = np.zeros((m, 2))
        final = ahead @ Z
        drift = goal - g**n * dcm - ahead @ base
        if m:
            before[0] = moved[free[0] - 1]
            final[-1] -= 1.0  # the rest of the walk moves along with the last open footstep
        else:
            drift = drift + moved[-1]
        A = np.vstack([
            np.hstack([np.eye(n), no_steps]),
            np.hstack([np.diff(np.eye(n), axis=0), no_steps[1:]]),
            np.hstack([no_zmp, steady]),
            np.hstack([no_zmp, np.eye(m)]),
            final,
        ])  # fmt: skip
        b = np.vstack([np.zeros((n, 2)), np.zeros((n - 1, 2)), before, np.zeros((m, 2)), drift])
        w = np.repeat([c.w_zmp, c.w_smooth, c.w_step, c.w_path, c.w_terminal], [n, n - 1, m, m, 1])

        H = np.kron(np.eye(2), A.T @ (w[:, None] * A))
        gradient = -(A.T @ (w[:, None] * b)).T.ravel()
        rows, low, high = self._limits(n, W, free, feet, moved)
        qp = proxsuite.proxqp.dense.QP(len(gradient), 0, len(rows))
        qp.settings.eps_abs = 1e-5
        qp.settings.max_iter = 100
        qp.init(H, gradient, None, None, rows, low, high)
        qp.solve()
        x = qp.results.x.reshape(2, n + m).T

        offsets = moved.copy()
        if m:
            offsets[free] = x[n:]
            offsets[free[-1] :] = x[-1]
        zmp = base + Z @ x
        xi = np.empty((n + 1, 2))
        xi[0] = dcm
        for k in range(n):
            xi[k + 1] = g * xi[k] + (1 - g) * zmp[k]
        cost = float((w[:, None] * (A @ x - b) ** 2).sum())
        return Plan(zmp, xi, offsets, cost)

    def _open_steps(self, t: float, schedule: Schedule, horizon: float) -> list[int]:
        """Footsteps that can still be moved, and that land before the horizon ends."""
        if not self.config.move_steps:
            return []
        latest = t + self.config.freeze
        return [p.swing for p in schedule.phases if p.swing is not None and latest < p.end < horizon]

    def _limits(self, n: int, W: np.ndarray, free: list[int], feet: list[Footstep], moved: np.ndarray):
        """The ZMP stays inside the soles, and no step is longer, wider or narrower than the legs allow."""
        c, size = self.config, n + len(free)
        rows, low, high = [], [], []

        def add(columns, direction, lo, hi):
            row = np.zeros((2, size))
            for column, sign in columns:
                row[:, column] = sign * direction
            rows.append(row.ravel())
            low.append(lo)
            high.append(hi)

        half = c.sole_margin * np.array([(self.sole.front + self.sole.back) / 2, self.sole.half_width])
        yaws = W @ [f.yaw for f in feet]
        for k in range(n):
            cos, sin = np.cos(yaws[k]), np.sin(yaws[k])
            add([(k, 1.0)], np.array([cos, sin]), -half[0], half[0])
            add([(k, 1.0)], np.array([-sin, cos]), -half[1], half[1])
        for i, j in enumerate(free):
            before = feet[j - 1]
            step = feet[j].position - before.position
            columns = [(n + i, 1.0)]
            if i:
                columns.append((n + i - 1, -1.0))
            else:
                step = step - moved[j - 1]
            ahead, aside = before.rotation.T
            aside = aside if feet[j].side == "left" else -aside
            add(columns, ahead, -c.max_length - ahead @ step, c.max_length - ahead @ step)
            add(columns, aside, c.min_width - aside @ step, c.max_width - aside @ step)
        return np.array(rows), np.array(low), np.array(high)
