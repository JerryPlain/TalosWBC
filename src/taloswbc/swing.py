"""Smooth motions: from point to point, for a foot through the air, and after a target that jumps."""

from __future__ import annotations

import numpy as np


class Quintic:
    """The polynomial of degree five with given position, velocity and acceleration at both ends."""

    def __init__(self, start, end, duration: float):
        p0, v0, a0 = (np.asarray(x, dtype=float) for x in start)
        p1, v1, a1 = (np.asarray(x, dtype=float) for x in end)
        T = self.duration = max(duration, 1e-3)
        c3 = 10 * (p1 - p0) / T**3 - (6 * v0 + 4 * v1) / T**2 - (3 * a0 - a1) / (2 * T)
        c4 = -15 * (p1 - p0) / T**4 + (8 * v0 + 7 * v1) / T**3 + (3 * a0 - 2 * a1) / (2 * T**2)
        c5 = 6 * (p1 - p0) / T**5 - 3 * (v0 + v1) / T**4 - (a0 - a1) / (2 * T**3)
        self.c = np.array([p0, v0, a0 / 2, c3, c4, c5])

    def __call__(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        t = min(max(t, 0.0), self.duration)
        k = np.arange(6)
        p = t**k @ self.c
        v = (k[1:] * t ** k[:-1]) @ self.c[1:]
        a = (k[2:] * k[1:-1] * t ** k[:-2]) @ self.c[2:]
        return p, v, a


class Smooth:
    """Follows a target that may jump, without jumping itself: a critically damped spring pulls it there.

    ``rate`` [1/s] says how fast; after ``5 / rate`` seconds it is there, but for 4 %. Long ways take longer, because
    neither ``speed`` nor ``acceleration`` goes beyond its limit.
    """

    def __init__(self, value, rate: float, speed: float = np.inf, acceleration: float = np.inf):
        self.value = np.array(value, dtype=float)
        self.velocity = np.zeros_like(self.value)
        self.acceleration = np.zeros_like(self.value)
        self.rate = rate
        self.limits = speed, acceleration

    def follow(self, target, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        fastest, hardest = self.limits
        velocity = _shorten(self.rate / 2 * (target - self.value), fastest)
        self.acceleration = _shorten(2 * self.rate * (velocity - self.velocity), hardest)
        self.velocity = self.velocity + dt * self.acceleration
        self.value = self.value + dt * self.velocity
        return self.value, self.velocity, self.acceleration


def _shorten(vector: np.ndarray, longest: float) -> np.ndarray:
    size = float(np.linalg.norm(vector))
    return vector * (longest / size) if size > longest else vector


class SwingFoot:
    """x, y and yaw follow a quintic, the height is a smooth bump.

    Speed and acceleration are zero at lift-off and at touch-down, so the foot neither tears off nor stamps. When the
    target or the time of landing changes, the rest of the path is planned again from the motion the foot has just then.
    A new landing time also replaces the bump, so a foot that is hurried right after lift-off stays low.
    """

    def __init__(self, start: np.ndarray, target: np.ndarray, t0: float, t1: float, height: float = 0.06):
        self.t0, self.t1, self.height = t0, t1, height
        self.target = np.asarray(target, dtype=float)
        self._since = t0
        self._flat = Quintic((start, np.zeros(3), np.zeros(3)), (self.target, np.zeros(3), np.zeros(3)), t1 - t0)
        self._down: Quintic | None = None  # replaces the bump once the landing time has changed

    def replan(self, t: float, target: np.ndarray, t1: float) -> None:
        rest = np.zeros(3)
        p, v, a = self(t)
        flat = [0, 1, 3]
        self.target = np.asarray(target, dtype=float)
        self._flat = Quintic((p[flat], v[flat], a[flat]), (self.target, rest, rest), t1 - t)
        if self._down is not None or abs(t1 - self.t1) > 1e-6:
            self._down = Quintic((p[2:3], v[2:3], a[2:3]), (rest[:1], rest[:1], rest[:1]), t1 - t)
        self._since, self.t1 = t, t1

    def __call__(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Position, velocity and acceleration of (x, y, z, yaw)."""
        flat = self._flat(t - self._since)
        up = self._bump(t) if self._down is None else [x[0] for x in self._down(t - self._since)]
        return tuple(np.array([x[0], x[1], h, x[2]]) for x, h in zip(flat, up))

    def _bump(self, t: float) -> tuple[float, float, float]:
        T = self.t1 - self.t0
        s = min(max((t - self.t0) / T, 0.0), 1.0)
        u, du, peak = s * (1 - s), 1 - 2 * s, 64 * self.height
        return peak * u**3, peak * 3 * u**2 * du / T, peak * (6 * u * du**2 - 6 * u**2) / T**2


class TallSwingFoot(SwingFoot):
    """A foot that rises to its full height even when it is hurried: it goes through the rest of the bump faster."""

    _done: Quintic | None = None  # the share of the bump that lies behind it, once the landing time has changed

    def replan(self, t: float, target: np.ndarray, t1: float) -> None:
        if self._done is None:
            now = (t - self.t0) / (self.t1 - self.t0), 1 / (self.t1 - self.t0), 0.0
        else:
            now = [float(x[0]) for x in self._done(t - self._since)]
        super().replan(t, target, t1)
        if self._down is not None:
            left = max(t1 - t, 1e-3)
            self._done = Quintic([[x] for x in now], ([1.0], [(1 - now[0]) / left], [0.0]), left)

    def __call__(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        p, v, a = super().__call__(t)
        if self._done is not None:
            s, rate, change = (float(x[0]) for x in self._done(t - self._since))
            s = min(max(s, 0.0), 1.0)
            u, du, peak = s * (1 - s), 1 - 2 * s, 64 * self.height
            slope = peak * 3 * u**2 * du
            p[2], v[2] = peak * u**3, slope * rate
            a[2] = peak * (6 * u * du**2 - 6 * u**2) * rate**2 + slope * change
        return p, v, a
