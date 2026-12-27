"""Whole-body control: from "where should the body go" to 30 joint torques, a thousand times a second.

Every millisecond a quadratic program (built with TSID) looks for joint accelerations and contact forces that

* obey the equations of motion and respect friction and torque limits: these are *constraints*, they always hold;
* come as close as possible to what the tasks ask for: these have *weights*, they compete with each other. Keeping the
  standing feet still has the largest weight. It is not a constraint, because then a robot that is falling over would
  have no solution at all, and the solver would not return.

The torques then follow from the equations of motion.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

from taloswbc._quiet import quiet
from taloswbc.model import SIDES, Talos

with quiet():
    import tsid

FLOOR = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True)
class Gains:
    """Weights say what matters more, ``kp`` how hard an error is pulled back. All tasks are critically damped."""

    w_contact: float = 1e4  # more would cost accuracy: the solver misses the torque limits by w_contact * 1e-5 Nm
    w_com: float = 1e3
    w_angular_momentum: float = 5e-3
    w_spend: float = 2e-2  # angular momentum again, while it is spent on purpose
    w_upright: float = 1.0
    w_foot: float = 20.0
    w_hand: float = 2.0
    w_posture: float = 1e-2
    w_force: float = 1e-5

    kp_com: float = 30.0
    kp_angular_momentum: float = 10.0
    kp_upright: float = 100.0
    kp_foot: float = 400.0
    kp_hand: float = 200.0
    kp_contact: float = 30.0
    kp_posture: float = 40.0
    kp_posture_upper: float = 80.0

    friction: float = 0.5  # what the controller counts on; the floor has more
    force_min: float = 5.0
    force_max: float = 3000.0
    sole_scale: float = 0.95  # what the controller uses of the sole


@dataclass
class Command:
    torque: np.ndarray
    acceleration: np.ndarray
    ok: bool
    forces: dict[str, np.ndarray] = field(default_factory=dict)


class WholeBodyController:
    def __init__(self, talos: Talos, gains: Gains | None = None):
        self.talos = talos
        self.gains = g = gains or Gains()
        self.robot = tsid.RobotWrapper(str(talos.urdf), [str(talos.urdf.parent)], pin.JointModelFreeFlyer(), False)
        self.model = self.robot.model()
        self.nv = self.robot.nv
        q, v = talos.q_home.copy(), np.zeros(self.nv)

        self.qp = tsid.InverseDynamicsFormulationAccForce("tsid", self.robot, False)
        self.qp.computeProblemData(0.0, q, v)
        self.data = self.qp.data()
        self.frames = {s: self.model.getFrameId(talos.sole_frame(s)) for s in SIDES}
        self._palms = {s: self.model.getFrameId(talos.hand_frame(s)) for s in SIDES}

        self._contacts, self._feet = {}, {}
        self.in_contact = {s: False for s in SIDES}
        for s in SIDES:
            frame = talos.sole_frame(s)
            contact = tsid.Contact6d(
                f"contact-{s}", self.robot, frame, talos.sole.corners(g.sole_scale), FLOOR, g.friction, g.force_min,
                g.force_max,
            )  # fmt: skip
            contact.setKp(g.kp_contact * np.ones(6))
            contact.setKd(2 * np.sqrt(g.kp_contact) * np.ones(6))
            self._contacts[s] = contact
            foot = tsid.TaskSE3Equality(f"foot-{s}", self.robot, frame)
            foot.setKp(g.kp_foot * np.ones(6))
            foot.setKd(2 * np.sqrt(g.kp_foot) * np.ones(6))
            foot.useLocalFrame(False)
            self._feet[s] = foot
            self._stand_on(s, self.foot(s))

        # A hand follows a point; how it turns on the way is left to the posture.
        self._hands = {}
        self.hand_busy = {s: False for s in SIDES}
        for s in SIDES:
            hand = tsid.TaskSE3Equality(f"hand-{s}", self.robot, talos.hand_frame(s))
            hand.setKp(g.kp_hand * np.ones(6))
            hand.setKd(2 * np.sqrt(g.kp_hand) * np.ones(6))
            hand.setMask(np.array([1, 1, 1, 0, 0, 0.0]))
            hand.useLocalFrame(False)
            self._hands[s] = hand

        self._com = tsid.TaskComEquality("com", self.robot)
        self._com.setKp(g.kp_com * np.ones(3))
        self._com.setKd(2 * np.sqrt(g.kp_com) * np.ones(3))
        self.qp.addMotionTask(self._com, g.w_com, 1, 0.0)

        self._momentum = tsid.TaskAMEquality("angular-momentum", self.robot)
        self._momentum.setKp(g.kp_angular_momentum * np.ones(3))
        self._momentum.setKd(np.zeros(3))
        self.qp.addMotionTask(self._momentum, g.w_angular_momentum, 1, 0.0)

        # Pelvis and chest stay upright. Only the orientation is asked for; the position follows from the rest.
        self._upright = []
        for frame in ("base_link", "torso_2_link"):
            task = tsid.TaskSE3Equality(f"upright-{frame}", self.robot, frame)
            task.setKp(g.kp_upright * np.ones(6))
            task.setKd(2 * np.sqrt(g.kp_upright) * np.ones(6))
            task.setMask(np.array([0, 0, 0, 1, 1, 1.0]))
            task.useLocalFrame(False)
            self.qp.addMotionTask(task, g.w_upright, 1, 0.0)
            self._upright.append(task)

        kp = np.where([n.startswith("leg") for n in talos.joint_names], g.kp_posture, g.kp_posture_upper)
        self._posture = tsid.TaskJointPosture("posture", self.robot)
        self._posture.setKp(kp)
        self._posture.setKd(2 * np.sqrt(kp))
        self.qp.addMotionTask(self._posture, g.w_posture, 1, 0.0)

        # TSID does not own what it is given: every task has to stay referenced here, or the next solve crashes.
        self._limits = tsid.TaskActuationBounds("torque-limits", self.robot)
        self._limits.setBounds(-talos.effort_limit, talos.effort_limit)
        self.qp.addActuationTask(self._limits, 1.0, 0, 0.0)

        self._spending = False
        self._solver = tsid.SolverHQuadProgFast("qp")
        self._size = None
        self.torque = np.zeros(self.robot.na)

        self.set_com(self.com)
        self.set_angular_momentum(np.zeros(3))
        self.set_heading(0.0)
        self.set_posture(q[7:])

    # --- measured quantities, valid after `update` or `observe` ---

    def observe(self, q: np.ndarray, v: np.ndarray) -> None:
        """Update the kinematics without solving anything."""
        self.robot.computeAllTerms(self.data, q, v)

    @property
    def com(self) -> np.ndarray:
        return self.robot.com(self.data).copy()

    @property
    def com_velocity(self) -> np.ndarray:
        return self.robot.com_vel(self.data).copy()

    @property
    def angular_momentum(self) -> np.ndarray:
        """About the centre of mass, in the world frame [Nms]."""
        return pin.computeCentroidalMomentum(self.model, self.data).angular.copy()

    def foot(self, side: str) -> pin.SE3:
        return self.robot.framePosition(self.data, self.frames[side])

    def foot_velocity(self, side: str) -> np.ndarray:
        """Linear velocity of the sole in the world frame."""
        return self.foot(side).rotation @ self.robot.frameVelocity(self.data, self.frames[side]).linear

    def hand(self, side: str) -> np.ndarray:
        """Where the palm is."""
        return self.robot.framePosition(self.data, self._palms[side]).translation.copy()

    # --- targets ---

    def set_com(self, position, velocity=None, acceleration=None) -> None:
        self._com.setReference(_sample(position, velocity, acceleration))

    def set_angular_momentum(self, value, rate=None) -> None:
        self._momentum.setReference(_sample(value, rate, None))

    def spend_momentum(self, rate: np.ndarray | None) -> None:
        """Let hips and arms turn the body on purpose, with ``rate`` of angular momentum [Nm]. ``None`` ends it.

        While this is on, staying upright and keeping the posture count for little.
        """
        g, on = self.gains, rate is not None
        if on:
            self._momentum.setReference(_sample(self.angular_momentum, rate, None))
        elif self._spending:
            self.set_angular_momentum(np.zeros(3))
        if on == self._spending:
            return
        self._spending = on
        self.qp.updateTaskWeight("angular-momentum", g.w_spend if on else g.w_angular_momentum)
        self.qp.updateTaskWeight("posture", g.w_posture * (0.1 if on else 1.0))
        for task in self._upright:
            self.qp.updateTaskWeight(task.name, g.w_upright * (0.01 if on else 1.0))
        for side in SIDES:
            if on:
                self.free_hand(side)

    def lean(self) -> tuple[np.ndarray, np.ndarray]:
        """How far the chest leans, as a rotation vector in the world frame, and how fast it turns [rad, rad/s]."""
        frame = self.model.getFrameId("torso_2_link")
        rotation = self.robot.framePosition(self.data, frame).rotation
        up = rotation[:, 2]
        axis = np.cross([0.0, 0.0, 1.0], up)
        size = np.linalg.norm(axis)
        angle = np.arctan2(size, up[2]) * axis / size if size > 1e-9 else np.zeros(3)
        return angle, rotation @ self.robot.frameVelocity(self.data, frame).angular

    def set_heading(self, yaw: float, lean: np.ndarray | None = None) -> None:
        """Where the body faces. It is upright, unless ``lean`` asks for something else (a rotation vector)."""
        rotation = pin.rpy.rpyToMatrix(0.0, 0.0, float(yaw))
        if lean is not None:
            rotation = pin.exp3(np.asarray(lean, dtype=float)) @ rotation
        for task in self._upright:
            task.setReference(_pose_sample(pin.SE3(rotation, np.zeros(3)), None, None))

    def set_posture(self, joints: np.ndarray) -> None:
        self._posture.setReference(_sample(joints, None, None))

    def set_foot(self, side: str, pose: pin.SE3, velocity=None, acceleration=None) -> None:
        self._feet[side].setReference(_pose_sample(pose, velocity, acceleration))

    def set_hand(self, side: str, position, velocity=None, acceleration=None) -> None:
        """The palm follows this point of the world, until `free_hand`."""
        v = None if velocity is None else [*velocity, 0, 0, 0]
        a = None if acceleration is None else [*acceleration, 0, 0, 0]
        pose = pin.SE3(np.eye(3), np.asarray(position, dtype=float))
        self._hands[side].setReference(_pose_sample(pose, v, a))
        if not self.hand_busy[side]:
            self.qp.addMotionTask(self._hands[side], self.gains.w_hand, 1, 0.0)
            self.hand_busy[side] = True

    def free_hand(self, side: str) -> None:
        """The arm goes back to the posture."""
        if self.hand_busy[side]:
            self.qp.removeTask(f"hand-{side}", 0.0)
            self.hand_busy[side] = False

    # --- contacts ---

    def add_contact(self, side: str, pose: pin.SE3 | None = None) -> None:
        """The foot stands from now on: it must not move, and it may carry weight."""
        if not self.in_contact[side]:
            self.qp.removeTask(f"foot-{side}", 0.0)
            self._stand_on(side, pose or self.foot(side))

    def _stand_on(self, side: str, pose: pin.SE3) -> None:
        self._contacts[side].setReference(pose)
        self.qp.addRigidContact(self._contacts[side], self.gains.w_force, self.gains.w_contact, 1)
        self.in_contact[side] = True

    def remove_contact(self, side: str) -> None:
        """The foot swings from now on: it carries nothing, and it follows `set_foot`."""
        if self.in_contact[side]:
            self.qp.removeRigidContact(f"contact-{side}", 0.0)
            self.set_foot(side, self.foot(side))
            self.qp.addMotionTask(self._feet[side], self.gains.w_foot, 1, 0.0)
            self.in_contact[side] = False

    # --- the quadratic program ---

    def update(self, t: float, q: np.ndarray, v: np.ndarray) -> Command:
        problem = self.qp.computeProblemData(t, q, v)
        size = (self.qp.nVar, self.qp.nEq, self.qp.nIn)
        if size != self._size:
            self._solver.resize(*size)
            self._size = size
        solution = self._solver.solve(problem)
        if solution.status != 0:  # keep the last torque for a millisecond rather than let go
            return Command(self.torque, np.zeros(self.nv), False)
        self.torque = self.qp.getActuatorForces(solution)
        return Command(self.torque, self.qp.getAccelerations(solution), True)


def _sample(position, velocity, acceleration) -> tsid.TrajectorySample:
    n = len(position)
    sample = tsid.TrajectorySample(n, n)
    sample.value(np.asarray(position, dtype=float))
    sample.derivative(np.zeros(n) if velocity is None else np.asarray(velocity, dtype=float))
    sample.second_derivative(np.zeros(n) if acceleration is None else np.asarray(acceleration, dtype=float))
    return sample


def _pose_sample(pose: pin.SE3, velocity, acceleration) -> tsid.TrajectorySample:
    sample = tsid.TrajectorySample(12, 6)
    sample.value(pose)
    sample.derivative(np.zeros(6) if velocity is None else np.asarray(velocity, dtype=float))
    sample.second_derivative(np.zeros(6) if acceleration is None else np.asarray(acceleration, dtype=float))
    return sample
