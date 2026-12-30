"""Put robot, controller and floor together, run them, and write down what happens."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from importlib import import_module

import numpy as np

from taloswbc import balance
from taloswbc.footsteps import Footstep, Timing, walk
from taloswbc.model import SIDES, load_talos
from taloswbc.mpc import MPCConfig
from taloswbc.pilot import Pilot
from taloswbc.reality import Integrator, Reality
from taloswbc.stand import STRATEGIES, StandConfig, Stander
from taloswbc.tour import LENGTH, TOUR, circle
from taloswbc.walk import WalkConfig, Walker, yaw
from taloswbc.wbc import Gains, WholeBodyController

ENGINES = {"pybullet": "taloswbc.sim", "mujoco": "taloswbc.sim_mujoco"}  # imported when used: MuJoCo is optional
AHEAD = 6  # so many footsteps of a pilot are logged
BARRAGE = [(600, 150), (380, 270), (600, 330), (380, 90), (600, 180), (600, 0)]  # force [N], and where to [degrees]


@dataclass(frozen=True)
class Push:
    force: float  # [N], on the middle of the torso
    angle: float = 0.0  # where it pushes to [degrees]: 0 forward, 90 to the left
    at: float = 0.5  # [s]
    duration: float = 0.1

    @property
    def vector(self) -> np.ndarray:
        a = np.radians(self.angle)
        return self.force * np.array([np.cos(a), np.sin(a), 0.0])

    def __call__(self, t: float) -> np.ndarray | None:
        return self.vector if self.force and self.at <= t < self.at + self.duration else None


@dataclass
class Run:
    """What happened, a hundred times a second. Every entry of ``log`` is an array with one row per sample."""

    name: str
    fell: bool
    log: dict[str, np.ndarray]
    footsteps: list[Footstep] = field(default_factory=list)  # where they were planned
    landed: list[Footstep] = field(default_factory=list)  # where they ended up

    def __getitem__(self, key: str) -> np.ndarray:
        return self.log[key]

    def save(self, path) -> None:
        def table(feet):
            return np.array([[f.side == "left", *f.position, f.yaw] for f in feet]).reshape(-1, 4)

        np.savez_compressed(
            path, name=self.name, fell=self.fell, planned=table(self.footsteps), landed=table(self.landed), **self.log
        )


def simulate(
    name: str,
    make_controller,
    duration: float | None,
    push: Push | None = None,
    gui: bool = False,
    gains: Gains | None = None,
    every: int = 10,
    after_fall: float = 0.0,
    cues=(),
    reality: Reality | None = None,
    interface: str = "torque",
    engine: str = "pybullet",
    **physics,
) -> Run:
    """Run ``make_controller(wbc)`` until ``duration`` is over or the robot has fallen.

    ``duration=None`` lets a walk end by itself, a second after the last step. ``every`` is the number of milliseconds
    between two samples of the log, and ``after_fall`` how long to keep watching once the motors are off. ``cues`` are
    commands for a `Pilot`: a list of (time, name, values). ``reality`` adds what the simulation leaves out, and
    ``interface="position"`` sends positions to the joints in place of torques; with ``"position, no limit"`` the
    motors that follow them are as strong as they need to be. ``engine`` is one of `ENGINES`, and ``physics`` are
    further settings of its `Simulator`.
    """
    talos = load_talos()
    reality = reality or Reality()
    simulator = import_module(ENGINES[engine]).Simulator
    sim = simulator(talos, friction=reality.floor, gui=gui, load=reality.load, **physics)
    positions = Integrator(talos.q_home) if interface.startswith("position") else None
    strongest = np.full(len(talos.effort_limit), 1e4) if interface.endswith("no limit") else None
    wbc = WholeBodyController(talos, gains)
    controller = make_controller(wbc)
    log: dict[str, list] = {}
    cues = deque(sorted(cues, key=lambda cue: cue[0]))
    fell, step = None, 0
    while True:
        if fell is None and sim.fallen():
            fell = sim.time
        end = fell + after_fall if fell is not None else duration
        if sim.time >= (end if end is not None else _walker(controller).schedule.end + 1.0):
            break
        while cues and cues[0][0] <= sim.time + 1e-9:
            _, command, values = cues.popleft()
            if command == "push":
                push = Push(*values, at=sim.time)
            else:
                getattr(controller, command)(*values)
        q, v = sim.state()
        contacts = sim.contacts()
        shove = push(sim.time) if push else None
        if fell is None:
            seen = reality.measure(v)
            command = controller.update(sim.time, q, seen, {s: c.touching for s, c in contacts.items()})
            torque = reality.drive(command.torque, sim.dt)
        else:
            wbc.observe(q, v)
            torque = -2.0 * v[6:]
            if positions:
                sim.release()
                positions = None
        if step % every == 0:
            for key, value in _measure(sim, wbc, controller, contacts, torque, shove, q).items():
                log.setdefault(key, []).append(value)
        if positions:
            sim.follow(*positions.update(command, sim.dt), shove, strongest)
        else:
            sim.step(torque, shove)
        if gui:
            _keep_real_time(sim)
        step += 1
    sim.close()
    walker = _walker(controller)
    feet = walker.feet if walker else []
    landed = [walker.footstep(j) for j in range(len(feet))]
    return Run(name, fell is not None, {k: np.array(v) for k, v in log.items()}, feet, landed)


def _walker(controller) -> Walker | None:
    return controller if isinstance(controller, Walker) else controller.walker


def _measure(sim, wbc, controller, contacts, torque, shove, q) -> dict:
    force = sum(c.force for c in contacts.values())
    moment = sum(c.moment for c in contacts.values())
    com, velocity = wbc.com, wbc.com_velocity
    nowhere = np.full(2, np.nan)
    walker = _walker(controller)
    row = {
        "t": sim.time,
        "q": q,
        "com": com,
        "com_velocity": velocity,
        "dcm": balance.dcm(com, velocity),
        "zmp": balance.zmp(force, moment) if force[2] > 20 else nowhere,
        "cmp": balance.cmp(com, force) if force[2] > 20 else nowhere,
        "zmp_target": (walker or controller).zmp.copy(),
        "load": [contacts[s].force[2] for s in SIDES],
        "foot": [wbc.foot(s).translation for s in SIDES],
        "yaw": [yaw(wbc.foot(s).rotation) for s in SIDES],
        "swing": [not wbc.in_contact[s] for s in SIDES],
        "torque": torque.copy(),
        "push": np.zeros(3) if shove is None else shove,
    }
    if isinstance(controller, Pilot):
        steps = np.full((AHEAD, 4), np.nan)
        for j, f in enumerate(map(walker.footstep, range(min(AHEAD, len(walker.feet)))) if walker else ()):
            steps[j] = f.side == "left", *f.position, f.yaw
        row["ahead"] = steps
        row["preview"] = walker.plan.dcm if walker else np.full((MPCConfig().knots + 1, 2), np.nan)
        row["hand"] = [wbc.hand(s) for s in SIDES]
        row["hand_busy"] = [controller.reaching(s) for s in SIDES]
    elif walker is controller:
        row["footsteps"] = np.array([f.position for f in walker.feet]) + walker.moved
        row["preview"] = walker.plan.dcm  # where the DCM goes in the next 1.5 s, if the plan holds
    return row


def _keep_real_time(sim) -> None:
    import time

    now = time.perf_counter()
    sim._wall = getattr(sim, "_wall", now - sim.time)
    time.sleep(max(0.0, sim._wall + sim.time - now))


# --- the experiments ---


def stand(push: Push | None = None, strategies=STRATEGIES, duration: float = 5.0, config: StandConfig | None = None,
          **options) -> Run:  # fmt: skip
    return simulate("stand", lambda wbc: Stander(wbc, strategies, config), duration, push, **options)


def pilot(name: str, cues, duration: float, push: Push | None = None, **options) -> Run:
    """Give commands to a `Pilot`: ``cues`` is a list of (time, name of the command, values)."""
    return simulate(name, Pilot, duration, push, cues=cues, **options)


def one_leg(push: Push | None = None, side: str = "right", depth: float = 0.18, draw: bool = True, **options) -> Run:
    """Stand on one leg, squat on it twice, and draw circles with the right hand meanwhile."""
    cues = [(0.2, "balance", (side,)), (9.0, "balance", ("both",))]
    cues += [(3.0, "lower", (depth,)), (4.5, "lower", (0.0,)), (6.0, "lower", (depth,)), (7.5, "lower", (0.0,))]
    if draw:
        cues += [(0.8, "reach", ("right", (0.40, -0.20, 1.30))), *circle(2.4, 3), (9.9, "reach", ("right", None))]
    return pilot("one-leg", cues, 12.0, push, **options)


def squat(push: Push | None = None, depth: float = 0.30, **options) -> Run:
    return pilot("squat", [(0.5, "lower", (depth,)), (2.2, "lower", (0.0,))], 4.0, push, **options)


def barrage(pushes=BARRAGE, pause: float = 3.2, **options) -> Run:
    """Push after push, from all sides, with just enough time between them to come to a stand."""
    cues = [(0.5 + pause * k, "push", push) for k, push in enumerate(pushes)]
    return pilot("barrage", cues, 1.0 + pause * len(pushes), **options)


def tour(push: Push | None = None, **options) -> Run:
    return pilot("tour", TOUR, LENGTH, push, **options)


def walking(push: Push | None = None, steps: int = 10, length: float = 0.40, turn: float = 0.0,
            timing: Timing | None = None, mpc: MPCConfig | None = None, config: WalkConfig | None = None,
            **options) -> Run:  # fmt: skip
    """``turn`` is in degrees per step."""

    def make(wbc):
        feet = walk(wbc.foot("left"), wbc.foot("right"), steps, length, np.radians(turn))
        return Walker(wbc, feet, timing, mpc, config)

    return simulate("walk", make, None, push, **options)
