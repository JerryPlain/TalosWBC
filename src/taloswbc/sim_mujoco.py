"""The same robot on the same floor in MuJoCo, to find out what depends on the physics engine and what does not.

`Simulator` has the methods of the one in `sim.py`, and the same things go in and out. The robot is the same too: both
engines read one URDF file, its joints have no friction, no damping and no rotor inertia, and it touches the floor but
not itself. The feet slip at the same force, in a round friction cone.

The floor cannot be the same. PyBullet has a rigid one. In MuJoCo it gives way a little, and ``solref`` says how much:
the time in which a foot comes back out of it [s], and the damping ratio of that. The values here are what MuJoCo takes
when nobody sets any. Its manual calls that a hard rubber surface, and the standing robot sinks in by 0.7 mm.

``stops`` says the same for the ends of the joints, and there the usual value would change the robot: after a hard push
a knee swings more than 10 degrees beyond its stop. So they are as hard as MuJoCo allows, which is as hard as in
PyBullet.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pinocchio as pin

from taloswbc.model import SIDES, Talos, load_talos
from taloswbc.sim import Contact


class Simulator:
    """``dt`` is the time between two torques. The physics takes ``substeps`` steps in it."""

    def __init__(self, talos: Talos | None = None, dt: float = 1e-3, friction: float = 0.8, gui: bool = False,
                 load: float = 0.0, solref=(0.02, 1.0), stops=(0.002, 1.0), substeps: int = 1):  # fmt: skip
        self.talos = talos or load_talos()
        self.dt = dt
        self.substeps = substeps
        self.model = _build(self.talos, dt / substeps, friction, load, solref, stops)
        self.data = mujoco.MjData(self.model)
        # MuJoCo orders the joints as the URDF file does, Pinocchio by name
        joints = [self.model.joint(name) for name in self.talos.joint_names]
        self._angles = np.array([joint.qposadr[0] for joint in joints])
        self._speeds = np.array([joint.dofadr[0] for joint in joints])
        self.pelvis = self.model.body("base_link").id
        self.torso = self.model.body("torso_2_link").id
        self.feet = {self.model.body(f"leg_{s}_6_link").geomadr[0]: s for s in SIDES}
        self.effort = self.talos.effort_limit
        self.window = None
        if gui:
            from mujoco import viewer

            self.window = viewer.launch_passive(self.model, self.data, show_left_ui=False, show_right_ui=False)
            camera = self.window.cam
            camera.distance, camera.elevation, camera.lookat[:] = 4.5, -15, (0, 0, 0.8)
        self.reset(self.talos.q_home)

    def close(self) -> None:
        if self.window:
            self.window.close()

    @property
    def time(self) -> float:
        """Counted, not summed up, so that the same moment is the same number everywhere [s]."""
        return round(self.steps * self.dt, 9)

    # --- state ---

    def reset(self, q: np.ndarray) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:3] = q[:3]
        self.data.qpos[3:7] = np.roll(q[3:7], 1)  # w comes first
        self.data.qpos[self._angles] = q[7:]
        self.steps = 0

    def state(self) -> tuple[np.ndarray, np.ndarray]:
        """MuJoCo has the linear velocity of the base in the world frame, and the angular one in that of the base."""
        qpos, qvel = self.data.qpos, self.data.qvel
        q = np.concatenate([qpos[:3], np.roll(qpos[3:7], -1), qpos[self._angles]])
        v = np.concatenate([_rotation(q).T @ qvel[:3], qvel[3:6], qvel[self._speeds]])
        return q, v

    def contacts(self) -> dict[str, Contact]:
        """Sum of all contact forces on each foot in the last step."""
        out = {side: Contact(np.zeros(3), np.zeros(3)) for side in SIDES}
        local = np.zeros(6)
        for i, contact in enumerate(self.data.contact):
            side = self.feet.get(contact.geom2)
            if side:
                mujoco.mj_contactForce(self.model, self.data, i, local)
                force = local[:3] @ contact.frame.reshape(3, 3)
                out[side].force += force
                out[side].moment += np.cross(contact.pos, force)
        return out

    def fallen(self) -> bool:
        """The pelvis is far too low, or leans by more than 60 degrees."""
        q, _ = self.state()
        rot = _rotation(q)
        height = q[2] + rot[2] @ self.model.body_ipos[self.pelvis]  # of its centre of mass, as in `sim.py`
        return height < 0.5 or rot[2, 2] < 0.5

    # --- action ---

    def step(self, torque: np.ndarray, push: np.ndarray | None = None) -> None:
        """Advance one time step. ``push`` is a force [N] in the world frame on the middle of the torso."""
        self.data.qfrc_applied[self._speeds] = np.clip(torque, -self.effort, self.effort)
        self.data.xfrc_applied[self.torso, :3] = 0.0 if push is None else push
        mujoco.mj_step(self.model, self.data, self.substeps)
        self._advanced()

    def follow(self, position: np.ndarray, velocity: np.ndarray, push: np.ndarray | None = None,
               limit: np.ndarray | None = None) -> np.ndarray:  # fmt: skip
        """The same for joints that follow a position. Returns the torques it took; ``limit`` replaces the usual.

        A motor of PyBullet goes at the wanted speed and makes up a tenth of the missing way in every step, unless that
        takes more than its greatest torque. MuJoCo has no such motor, but dry friction in a joint is one that wants the
        speed zero. So the joints get friction here, and it is told another speed.
        """
        model, data = self.model, self.data
        model.dof_frictionloss[self._speeds] = self.effort if limit is None else limit
        data.qfrc_applied[:] = 0.0
        data.xfrc_applied[self.torso, :3] = 0.0 if push is None else push
        wanted, step = np.empty(model.nv), model.opt.timestep
        for _ in range(self.substeps):
            wanted[self._speeds] = velocity + 0.1 * (position - data.qpos[self._angles]) / self.dt
            mujoco.mj_step1(model, data)
            motors = data.efc_type == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF
            joints = data.efc_id[motors]
            data.efc_aref[motors] = (wanted[joints] - data.qvel[joints]) / step
            mujoco.mj_step2(model, data)
        self._advanced()
        torque = np.zeros(model.nv)
        torque[joints] = data.efc_force[motors]
        return torque[self._speeds]

    def release(self) -> None:
        """Switch off the motors of `follow`."""
        self.model.dof_frictionloss[:] = 0.0

    def _advanced(self) -> None:
        self.steps += 1
        if self.window and self.steps % 16 == 0:  # sixty pictures a second
            self.window.sync()


def _build(talos: Talos, dt: float, friction: float, load: float, solref, stops) -> mujoco.MjModel:
    robot = ET.parse(talos.urdf).getroot()
    extension = ET.SubElement(robot, "mujoco")
    # links that are fixed to each other stay apart, so that the chest is the same body as in PyBullet
    ET.SubElement(extension, "compiler", strippath="false", fusestatic="false")
    ET.SubElement(extension, "option", timestep=str(dt), cone="elliptic")
    spec = mujoco.MjSpec.from_string(ET.tostring(robot, encoding="unicode"))
    spec.body("base_link").add_freejoint()
    spec.body("torso_2_link").mass += load
    for geom in spec.geoms:
        geom.contype, geom.conaffinity = 0, 1
    spec.worldbody.add_geom(
        name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 1], contype=1, conaffinity=0,
        priority=1, friction=[friction, 0, 0], solref=solref,
    )  # fmt: skip
    model = spec.compile()
    model.jnt_solref[:] = stops
    model.dof_damping[:] = model.dof_frictionloss[:] = 0.0
    model.dof_solimp[:, :2] = 0.9999  # the motors of `follow` are as stiff as MuJoCo allows
    return model


def _rotation(q: np.ndarray) -> np.ndarray:
    return pin.Quaternion(q[3:7]).toRotationMatrix()
