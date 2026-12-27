"""What the simulation leaves out: a real robot is late, noisy, and not quite the one in the model.

`Reality` puts some of it back between the controller and the simulated robot, to find out how much the controller
bears. `Integrator` is for robots whose joints take positions in place of torques.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from taloswbc.wbc import Command


@dataclass(frozen=True)
class Reality:
    delay: float = 0.0  # from the measurement to the torque [s]
    weak: float = 0.0  # share of the torque that is lost in the gears
    load: float = 0.0  # mass on the chest that the controller does not know of [kg]
    noise: float = 0.0  # of all measured velocities, standard deviation [m/s, rad/s]
    floor: float = 0.8  # friction

    def __post_init__(self):
        object.__setattr__(self, "_line", deque())
        object.__setattr__(self, "_random", np.random.default_rng(0))

    def measure(self, v: np.ndarray) -> np.ndarray:
        return v + self.noise * self._random.standard_normal(len(v)) if self.noise else v

    def drive(self, torque: np.ndarray, dt: float) -> np.ndarray:
        """The torque that reaches the joints now."""
        self._line.append(torque)
        late = self._line[0] if len(self._line) <= round(self.delay / dt) else self._line.popleft()
        return (1.0 - self.weak) * late


class Integrator:
    """Turns the accelerations that the controller finds into positions, for joints that follow a position."""

    def __init__(self, q: np.ndarray):
        self.position, self.velocity = q[7:].copy(), np.zeros(len(q) - 7)

    def update(self, command: Command, dt: float) -> tuple[np.ndarray, np.ndarray]:
        self.velocity = self.velocity + dt * command.acceleration[6:]
        self.position = self.position + dt * self.velocity
        return self.position, self.velocity
