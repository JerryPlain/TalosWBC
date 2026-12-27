"""The brain: listens to commands and to the state of the robot, and answers every state with joint torques."""

from __future__ import annotations

from array import array
from collections import deque

import numpy as np
import pinocchio as pin
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist, WrenchStamped
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float64, String
from taloswbc_msgs.msg import JointTorques, RobotState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from taloswbc import balance
from taloswbc.model import SIDES, load_talos
from taloswbc.pilot import Pilot
from taloswbc.wbc import WholeBodyController
from taloswbc_ros.convert import LATEST, fill_transform, fill_vector, run, seconds, state_arrays, vector

SHOW = 0.04  # what is only for the eye, 25 times a second
TRAIL = 2.4  # so long the path of a hand stays visible [s]
COLOURS = {
    "dcm": (0.93, 0.70, 0.25, 1.0),
    "zmp": (0.36, 0.62, 0.95, 1.0),
    "cmp": (0.90, 0.42, 0.50, 1.0),
    "com": (0.92, 0.95, 0.98, 1.0),
    "steps": (0.55, 0.76, 1.0, 0.85),
    "support": (0.92, 0.95, 0.98, 0.9),
}


class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        self.talos = load_talos()
        self.start()
        self.create_subscription(RobotState, "robot_state", self.on_state, LATEST)
        self.torques = self.create_publisher(JointTorques, "joint_torques", LATEST)

        self.create_subscription(Twist, "cmd_vel", self.on_speed, 10)
        self.create_subscription(String, "stance", self.on_stance, 10)
        self.create_subscription(Float64, "squat", lambda m: self.pilot.lower(m.data), 10)
        for side in SIDES:
            topic = f"{side}_hand_goal"
            self.create_subscription(PoseStamped, topic, lambda m, side=side: self.on_hand(side, m), 10)

        self.markers = self.create_publisher(MarkerArray, "balance_markers", 10)
        self.wrenches = {s: self.create_publisher(WrenchStamped, f"{s}_foot_wrench", 10) for s in SIDES}
        self.frames = TransformBroadcaster(self)

    def start(self) -> None:
        self.wbc = WholeBodyController(self.talos)
        self.pilot = Pilot(self.wbc)
        self.time, self.shown = -1.0, -1.0
        self.trails = {s: deque() for s in SIDES}

    # --- commands ---

    def on_speed(self, message: Twist) -> None:
        self.pilot.walk(message.linear.x, message.linear.y, message.angular.z)

    def on_stance(self, message: String) -> None:
        try:
            self.pilot.balance(message.data)
        except ValueError as error:
            self.get_logger().warn(str(error))

    def on_hand(self, side: str, message: PoseStamped) -> None:
        """In the frame ``base_footprint``, or in ``world``. A goal without a frame lets the hand go."""
        point, frame = vector(message.pose.position), message.header.frame_id
        if frame == "world":
            origin, turn = self.pilot.frame
            point = turn.T @ (point - origin)
        elif frame not in ("base_footprint", ""):
            self.get_logger().warn(f"hand goals come in base_footprint or world, not in {frame}")
            return
        self.pilot.reach(side, point if frame else None)

    # --- the fast loop ---

    def on_state(self, message: RobotState) -> None:
        t = seconds(message.header.stamp)
        if t < self.time:
            self.start()  # the simulation has started again, and so does the controller
        elif t == self.time:
            return  # already answered
        self.time = t
        q, v = state_arrays(message)
        touching = {"left": message.left_foot.force.z > 1.0, "right": message.right_foot.force.z > 1.0}
        torque = self.pilot.update(t, q, v, touching).torque
        answer = JointTorques(torque=array("d", np.asarray(torque, dtype=float).tobytes()))
        answer.header.stamp = message.header.stamp
        self.torques.publish(answer)
        if t >= self.shown + SHOW - 1e-9:
            self.shown = t
            self.show(message)

    # --- for the eye ---

    def show(self, state: RobotState) -> None:
        wbc, now = self.wbc, state.header.stamp
        origin, turn = self.pilot.frame
        frame = TransformStamped(child_frame_id="base_footprint")
        frame.header.stamp, frame.header.frame_id = now, "world"
        fill_transform(frame.transform, pin.SE3(turn, origin))
        self.frames.sendTransform(frame)

        force, moment, corners = np.zeros(3), np.zeros(3), []
        for side, wrench in (("left", state.left_foot), ("right", state.right_foot)):
            f, m, sole = vector(wrench.force), vector(wrench.torque), wbc.foot(side)
            force, moment = force + f, moment + m
            seen = WrenchStamped()
            seen.header.stamp, seen.header.frame_id = now, f"{side}_sole_link"
            fill_vector(seen.wrench.force, sole.rotation.T @ f)
            fill_vector(seen.wrench.torque, sole.rotation.T @ (m - np.cross(sole.translation, f)))
            self.wrenches[side].publish(seen)
            if f[2] > 1.0:
                corners.append((sole.rotation @ self.talos.sole.corners() + sole.translation[:, None]).T[:, :2])

        com = wbc.com
        out = [self.ball("com", com, 0.05), self.ball("dcm", [*balance.dcm(com, wbc.com_velocity), 0.0], 0.05)]
        if force[2] > 20.0:
            out.append(self.ball("zmp", [*balance.zmp(force, moment), 0.0], 0.04))
            out.append(self.ball("cmp", [*balance.cmp(com, force), 0.0], 0.03))
        if corners:
            hull = balance.convex_hull(np.vstack(corners))
            out.append(self.line("support", [*hull, hull[0]], 0.008, COLOURS["support"]))
        walker = self.pilot.walker
        if walker is not None:
            out.append(self.line("plan", walker.plan.dcm, 0.015, COLOURS["dcm"]))
            out.extend(self.sole(j, walker.footstep(j)) for j in range(2, len(walker.feet)))
        for side, trail in self.trails.items():
            if self.wbc.hand_busy[side] and self.pilot.reaching(side):
                trail.append((self.time, wbc.hand(side)))
            while trail and (trail[0][0] < self.time - TRAIL or not self.pilot.reaching(side)):
                trail.popleft()
            if len(trail) > 1:
                out.append(self.line(f"{side}_hand", [p for _, p in trail], 0.015, COLOURS["dcm"]))
        for marker in out:
            marker.header.stamp, marker.header.frame_id = now, "world"
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL), *out]))

    def ball(self, name: str, position, size: float) -> Marker:
        marker = Marker(ns=name, type=Marker.SPHERE, color=colour(COLOURS[name]))
        fill_vector(marker.pose.position, position)
        fill_vector(marker.scale, [size] * 3)
        return marker

    def line(self, name: str, points, width: float, rgba) -> Marker:
        marker = Marker(ns=name, type=Marker.LINE_STRIP, color=colour(rgba))
        marker.scale.x = width
        marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]) if len(p) > 2 else 0.010) for p in points]
        return marker

    def sole(self, number: int, step) -> Marker:
        marker = Marker(ns="footsteps", id=number, type=Marker.CUBE, color=colour(COLOURS["steps"]))
        fill_vector(marker.pose.position, [*step.position, 0.004])
        marker.pose.orientation.z, marker.pose.orientation.w = np.sin(step.yaw / 2), np.cos(step.yaw / 2)
        s = self.talos.sole
        fill_vector(marker.scale, [s.front + s.back, 2 * s.half_width, 0.006])
        return marker


def colour(rgba) -> ColorRGBA:
    r, g, b, a = rgba
    return ColorRGBA(r=r, g=g, b=b, a=a)


def main() -> None:
    run(Controller)
