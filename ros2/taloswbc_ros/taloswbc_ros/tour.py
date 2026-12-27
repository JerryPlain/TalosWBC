"""Shows everything the robot can do, by sending the commands of `taloswbc.tour` as ROS messages."""

from __future__ import annotations

from collections import deque

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64, String

from taloswbc.tour import LENGTH, TOUR
from taloswbc_ros.convert import fill_vector, run, seconds


class Commands:
    """Sends the commands of a `Pilot` as messages. The names are the same."""

    def __init__(self, node: Node):
        self.speed = node.create_publisher(Twist, "cmd_vel", 10)
        self.stance = node.create_publisher(String, "stance", 10)
        self.squat = node.create_publisher(Float64, "squat", 10)
        self.shove = node.create_publisher(Vector3, "push", 10)
        self.hands = {s: node.create_publisher(PoseStamped, f"{s}_hand_goal", 10) for s in ("left", "right")}

    def walk(self, forward: float = 0.0, left: float = 0.0, turn: float = 0.0) -> None:
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = forward, left, turn
        self.speed.publish(message)

    def balance(self, leg: str = "both") -> None:
        self.stance.publish(String(data=leg))

    def lower(self, depth: float = 0.0) -> None:
        self.squat.publish(Float64(data=depth))

    def reach(self, side: str, point=None) -> None:
        message = PoseStamped()  # without a frame it means: let go
        if point is not None:
            message.header.frame_id = "base_footprint"
            fill_vector(message.pose.position, point)
        self.hands[side].publish(message)

    def push(self, force: float, angle: float = 0.0) -> None:
        a = np.radians(angle)
        self.shove.publish(Vector3(x=float(force * np.cos(a)), y=float(force * np.sin(a))))


class Tour(Node):
    def __init__(self):
        super().__init__("tour")
        self.repeat = self.declare_parameter("repeat", True).value
        self.commands = Commands(self)
        self.cues: deque = deque()
        self.start, self.now = None, -1.0
        self.create_subscription(Clock, "clock", self.on_clock, 10)

    def on_clock(self, message: Clock) -> None:
        t = seconds(message.clock)
        if t < self.now:
            self.start = None  # the simulation has started again
        self.now = t
        if self.start is None or (self.repeat and t > self.start + LENGTH):
            self.start, self.cues = t, deque(sorted(TOUR, key=lambda cue: cue[0]))
        while self.cues and self.start + self.cues[0][0] <= t + 1e-9:
            _, command, values = self.cues.popleft()
            getattr(self.commands, command)(*values)


def main() -> None:
    run(Tour)
