"""The physics: TALOS on a flat floor in PyBullet, driven by joint torques.

States go in and out in Pinocchio's convention: ``q`` is the base position, the base quaternion (x, y, z, w) and the
joint angles; ``v`` is the base velocity *in the frame of the base* and the joint velocities.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from taloswbc._quiet import quiet
from taloswbc.model import SIDES, Talos, load_talos

with quiet():
    import pybullet as pb
    from pybullet_utils.bullet_client import BulletClient


@dataclass
class Contact:
    """What the floor does to one foot, in the world frame. The moment is taken about the world origin."""

    force: np.ndarray
    moment: np.ndarray

    @property
    def touching(self) -> bool:
        return self.force[2] > 1.0


class Simulator:
    def __init__(self, talos: Talos | None = None, dt: float = 1e-3, friction: float = 0.8, gui: bool = False,
                 load: float = 0.0):  # fmt: skip
        self.talos = talos or load_talos()
        self.dt = dt
        self.steps = 0
        with quiet():
            self.pb = BulletClient(pb.GUI if gui else pb.DIRECT)
        self.pb.setGravity(0, 0, -9.81)
        self.pb.setPhysicsEngineParameter(fixedTimeStep=dt, numSolverIterations=100, numSubSteps=0)
        plane = self.pb.createCollisionShape(pb.GEOM_PLANE)
        self.floor = self.pb.createMultiBody(0, plane)
        self.pb.changeDynamics(self.floor, -1, lateralFriction=friction)

        with quiet():
            self.body = self.pb.loadURDF(str(self.talos.urdf), flags=pb.URDF_USE_INERTIA_FROM_FILE)
        info = [self.pb.getJointInfo(self.body, i) for i in range(self.pb.getNumJoints(self.body))]
        index = {i[1].decode(): i[0] for i in info}
        self.joints = [index[name] for name in self.talos.joint_names]
        self.feet = {s: index[f"leg_{s}_6_joint"] for s in SIDES}
        self.torso = index["torso_2_joint"]
        self.effort = self.talos.effort_limit
        for link in range(-1, len(info)):
            self.pb.changeDynamics(
                self.body, link, linearDamping=0, angularDamping=0, jointDamping=0, lateralFriction=1.0
            )
        if load:  # a mass on the chest that is not in the model
            mass = self.pb.getDynamicsInfo(self.body, self.torso)[0]
            self.pb.changeDynamics(self.body, self.torso, mass=mass + load)
        # PyBullet starts with a motor in every joint that holds it still. Switch them off.
        n = len(self.joints)
        self.pb.setJointMotorControlArray(self.body, self.joints, pb.VELOCITY_CONTROL, forces=np.zeros(n))
        # PyBullet talks about the centre of mass of the base link, Pinocchio about the frame of the link.
        dynamics = self.pb.getDynamicsInfo(self.body, -1)
        self._com_in_base = np.array(dynamics[3])
        self._rot_in_base = np.array(self.pb.getMatrixFromQuaternion(dynamics[4])).reshape(3, 3)
        self.reset(self.talos.q_home)

    def close(self) -> None:
        self.pb.disconnect()

    @property
    def time(self) -> float:
        """Counted, not summed up, so that the same moment is the same number everywhere [s]."""
        return round(self.steps * self.dt, 9)

    # --- state ---

    def reset(self, q: np.ndarray) -> None:
        rot = np.array(self.pb.getMatrixFromQuaternion(q[3:7])).reshape(3, 3)
        inertial = self.pb.getDynamicsInfo(self.body, -1)[4]
        _, quat = self.pb.multiplyTransforms([0, 0, 0], q[3:7], [0, 0, 0], inertial)
        self.pb.resetBasePositionAndOrientation(self.body, q[:3] + rot @ self._com_in_base, quat)
        self.pb.resetBaseVelocity(self.body, [0, 0, 0], [0, 0, 0])
        for joint, angle in zip(self.joints, q[7:]):
            self.pb.resetJointState(self.body, joint, angle, 0.0)
        self.steps = 0

    def state(self) -> tuple[np.ndarray, np.ndarray]:
        com, quat = self.pb.getBasePositionAndOrientation(self.body)
        lin, ang = self.pb.getBaseVelocity(self.body)
        rot = np.array(self.pb.getMatrixFromQuaternion(quat)).reshape(3, 3) @ self._rot_in_base.T
        offset = rot @ self._com_in_base
        joints = self.pb.getJointStates(self.body, self.joints)
        q = np.empty(7 + len(joints))
        v = np.empty(6 + len(joints))
        q[:3] = np.array(com) - offset
        q[3:7] = _quaternion(rot)
        v[:3] = rot.T @ (np.array(lin) - np.cross(ang, offset))
        v[3:6] = rot.T @ np.array(ang)
        q[7:] = [j[0] for j in joints]
        v[6:] = [j[1] for j in joints]
        return q, v

    def contacts(self) -> dict[str, Contact]:
        """Sum of all contact forces on each foot: what a perfect force sensor in the sole would read."""
        out = {}
        for side, link in self.feet.items():
            force, moment = np.zeros(3), np.zeros(3)
            for c in self.pb.getContactPoints(self.body, self.floor, linkIndexA=link):
                f = c[9] * np.array(c[7]) + c[10] * np.array(c[11]) + c[12] * np.array(c[13])
                (x, y, z), (fx, fy, fz) = c[5], f
                force += f
                moment += (y * fz - z * fy, z * fx - x * fz, x * fy - y * fx)
            out[side] = Contact(force, moment)
        return out

    def fallen(self) -> bool:
        """The pelvis is far too low, or leans by more than 60 degrees."""
        position, quat = self.pb.getBasePositionAndOrientation(self.body)
        up = self.pb.getMatrixFromQuaternion(quat)[8]
        return position[2] < 0.5 or up < 0.5

    # --- action ---

    def step(self, torque: np.ndarray, push: np.ndarray | None = None) -> None:
        """Advance one time step. ``push`` is a force [N] in the world frame on the middle of the torso."""
        torque = np.clip(torque, -self.effort, self.effort)
        self.pb.setJointMotorControlArray(self.body, self.joints, pb.TORQUE_CONTROL, forces=torque)
        self._advance(push)

    def follow(self, position: np.ndarray, velocity: np.ndarray, push: np.ndarray | None = None,
               limit: np.ndarray | None = None) -> np.ndarray:  # fmt: skip
        """The same for joints that follow a position. Returns the torques it took; ``limit`` replaces the usual."""
        limit = self.effort if limit is None else limit
        target = {"targetPositions": position, "targetVelocities": velocity, "forces": limit}
        self.pb.setJointMotorControlArray(self.body, self.joints, pb.POSITION_CONTROL, **target)
        self._advance(push)
        return np.array([state[3] for state in self.pb.getJointStates(self.body, self.joints)])

    def release(self) -> None:
        """Switch off the motors of `follow`."""
        still = np.zeros(len(self.joints))
        self.pb.setJointMotorControlArray(self.body, self.joints, pb.VELOCITY_CONTROL, forces=still)

    def _advance(self, push: np.ndarray | None) -> None:
        if push is not None:
            point = self.pb.getLinkState(self.body, self.torso)[0]
            self.pb.applyExternalForce(self.body, self.torso, push, point, pb.WORLD_FRAME)
        self.pb.stepSimulation()
        self.steps += 1


def _quaternion(rot: np.ndarray) -> np.ndarray:
    return pin.Quaternion(rot).coeffs()
