"""The robot: TALOS by PAL Robotics, read from the ``example-robot-data`` package.

The physics engine and the controller read the same URDF file, so both know the same masses and inertias. Two things
are changed on the way: the grippers are fixed, and each foot gets a flat box as its contact shape.
"""

from __future__ import annotations

import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import lru_cache
from importlib.metadata import files
from pathlib import Path

import numpy as np
import pinocchio as pin

SIDES = ("left", "right")

# Half-sitting posture of TALOS. Every joint that is not named here stays at zero.
HOME = {
    "leg_{s}_3_joint": -0.411354,
    "leg_{s}_4_joint": 0.859395,
    "leg_{s}_5_joint": -0.448041,
    "torso_2_joint": 0.006761,
    "arm_{s}_4_joint": -0.525,
    "arm_{s}_7_joint": 0.1,
}
HOME_MIRRORED = {"arm_{s}_1_joint": 0.25, "arm_{s}_2_joint": 0.173}  # right arm: the opposite sign


@dataclass(frozen=True)
class Sole:
    """Contact rectangle of a foot, in the frame of the sole [m]."""

    front: float = 0.10
    back: float = 0.10
    half_width: float = 0.06
    ankle_height: float = 0.107

    def corners(self, scale: float = 1.0) -> np.ndarray:
        """The four corners as a 3 x 4 matrix, counter-clockwise."""
        x, xb, y = scale * self.front, -scale * self.back, scale * self.half_width
        return np.array([[x, xb, xb, x], [y, y, -y, -y], [0.0, 0.0, 0.0, 0.0]])


@dataclass(frozen=True)
class Talos:
    urdf: Path
    model: pin.Model
    sole: Sole
    q_home: np.ndarray

    @property
    def joint_names(self) -> list[str]:
        """The actuated joints, in the order of the controller."""
        return list(self.model.names[2:])

    @property
    def effort_limit(self) -> np.ndarray:
        return self.model.effortLimit[6:].copy()

    @property
    def mass(self) -> float:
        return float(sum(i.mass for i in self.model.inertias))

    @staticmethod
    def sole_frame(side: str) -> str:
        return f"{side}_sole_link"

    @staticmethod
    def hand_frame(side: str) -> str:
        """The palm, where the gripper is mounted."""
        return f"gripper_{side}_base_link"


def _source() -> Path:
    for f in files("example-robot-data") or []:
        if f.name == "talos_reduced.urdf":
            return Path(f.locate()).resolve()
    raise FileNotFoundError("talos_reduced.urdf is missing; install it with: pip install example-robot-data")


def _write_urdf(source: Path, target: Path, sole: Sole) -> None:
    share = next(p for p in source.parents if p.name == "example-robot-data").parent
    robot = ET.parse(source).getroot()
    for joint in robot.findall("joint"):
        if joint.get("name").startswith("gripper"):
            joint.set("type", "fixed")
            for tag in ("axis", "limit", "dynamics", "mimic", "safety_controller"):
                for child in joint.findall(tag):
                    joint.remove(child)
    for mesh in robot.iter("mesh"):
        mesh.set("filename", mesh.get("filename").replace("package://", f"{share}/"))
    thickness = 0.02
    for link in robot.findall("link"):
        if link.get("name") not in [f"leg_{s}_6_link" for s in SIDES]:
            continue
        for old in link.findall("collision"):
            link.remove(old)
        box = ET.SubElement(link, "collision")
        height = -sole.ankle_height + thickness / 2
        ET.SubElement(box, "origin", xyz=f"{(sole.front - sole.back) / 2} 0 {height}", rpy="0 0 0")
        size = f"{sole.front + sole.back} {2 * sole.half_width} {thickness}"
        ET.SubElement(ET.SubElement(box, "geometry"), "box", size=size)
    ET.ElementTree(robot).write(target)


@lru_cache(maxsize=1)
def load_talos() -> Talos:
    """Build the model. The adapted URDF lives in a temporary directory until Python exits."""
    sole = Sole()
    folder = tempfile.TemporaryDirectory(prefix="taloswbc-")
    urdf = Path(folder.name) / "talos.urdf"
    _write_urdf(_source(), urdf, sole)
    model = pin.buildModelFromUrdf(str(urdf), pin.JointModelFreeFlyer())
    model._folder = folder  # keeps the directory alive

    q = pin.neutral(model)
    for s in SIDES:
        sign = 1.0 if s == "left" else -1.0
        for name, value in HOME.items():
            q[model.joints[model.getJointId(name.format(s=s))].idx_q] = value
        for name, value in HOME_MIRRORED.items():
            q[model.joints[model.getJointId(name.format(s=s))].idx_q] = sign * value
    data = model.createData()
    pin.framesForwardKinematics(model, data, q)
    q[2] -= data.oMf[model.getFrameId(Talos.sole_frame("left"))].translation[2]  # soles on the floor
    return Talos(urdf, model, sole, q)
