"""Three points on the floor that tell whether a humanoid keeps its balance.

========  =========================================================================================================
ZMP       Where the floor pushes back. It can never leave the area under the feet.
CMP       Where that force would have to act to pass through the centre of mass. ZMP and CMP are the same point as
          long as the body does not start to turn; the gap between them is what the hips and arms contribute.
DCM       Where the robot is falling to: the centre of mass, plus its speed times ``1 / omega``. Also called the
          capture point: put a foot there and the robot comes to rest.
========  =========================================================================================================
"""

from __future__ import annotations

import numpy as np

GRAVITY = 9.81


def omega(height: float) -> float:
    """Natural frequency of the inverted pendulum [1/s]."""
    return float(np.sqrt(GRAVITY / height))


def zmp(force: np.ndarray, moment: np.ndarray) -> np.ndarray:
    """Zero-moment point on the floor, from the total contact force and its moment about the world origin."""
    return np.array([-moment[1], moment[0]]) / force[2]


def cmp(com: np.ndarray, force: np.ndarray) -> np.ndarray:
    """Centroidal moment pivot: follow the contact force from the centre of mass down to the floor."""
    return com[:2] - force[:2] / force[2] * com[2]


def dcm(com: np.ndarray, com_velocity: np.ndarray) -> np.ndarray:
    """Divergent component of motion, the unstable half of the inverted pendulum."""
    return com[:2] + com_velocity[:2] / omega(com[2])


def convex_hull(points: np.ndarray) -> np.ndarray:
    """Corners of the convex hull of 2-D points, counter-clockwise (Andrew's monotone chain)."""
    pts = sorted(map(tuple, np.round(points, 9)))

    def half(sequence):
        chain = []
        for p in sequence:
            while len(chain) > 1 and _cross(chain[-2], chain[-1], p) <= 1e-12:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return np.array(half(pts) + half(pts[::-1]))


def _cross(a, b, c) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def margin(point: np.ndarray, polygon: np.ndarray) -> float:
    """Distance from a point to the nearest edge of a polygon: positive inside, negative outside."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    edge = (b - a) / np.linalg.norm(b - a, axis=1, keepdims=True)
    inside = edge[:, 0] * (point[1] - a[:, 1]) - edge[:, 1] * (point[0] - a[:, 0])
    if inside.min() >= 0:
        return float(inside.min())
    return -float(np.linalg.norm(point - project(point, polygon)))


def project(point: np.ndarray, polygon: np.ndarray) -> np.ndarray:
    """The point of a convex polygon that is closest to ``point``."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    ab = b - a
    if (ab[:, 0] * (point[1] - a[:, 1]) - ab[:, 1] * (point[0] - a[:, 0])).min() >= 0:
        return np.array(point, dtype=float)
    s = np.clip(((point - a) * ab).sum(1) / (ab * ab).sum(1), 0.0, 1.0)
    candidates = a + s[:, None] * ab
    return candidates[np.argmin(np.linalg.norm(candidates - point, axis=1))]
