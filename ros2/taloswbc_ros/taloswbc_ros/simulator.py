"""The robot: takes joint torques, answers with what its sensors say, five hundred times a second.

It moves on only when the torques for the current moment have arrived. So the result does not depend on how fast the
computer is, and a slow one simply takes longer.
"""

from __future__ import annotations

import time
from array import array

from geometry_msgs.msg import TransformStamped, Vector3
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from taloswbc_msgs.msg import JointTorques, RobotState
from tf2_ros import TransformBroadcaster

import taloswbc.sim
from taloswbc_ros.convert import LATEST, fill_vector, run, seconds, stamp, state_message, vector

PUSH = 0.1  # how long a push lasts [s]
SLOW = 10  # everything but the fast loop hears from the robot every tenth millisecond
DOWN = 2.0  # so long the robot lies on the floor before it is put back on its feet [s]


class Simulator(Node):
    def __init__(self):
        super().__init__("simulator")
        gui = self.declare_parameter("gui", False).value
        self.real_time = self.declare_parameter("real_time", True).value  # not faster than the clock on the wall
        rate = self.declare_parameter("rate", 500).value  # of the fast loop [Hz]
        if rate not in (250, 500, 1000):
            raise ValueError(f"the rate has to be 250, 500 or 1000 Hz, not {rate}")
        self.steps = 1000 // rate  # of the physics, which takes a millisecond per step
        self.sim = taloswbc.sim.Simulator(gui=gui)
        self.push, self.push_end = None, 0.0
        self.fell: float | None = None
        self._pace = None

        self.state = self.create_publisher(RobotState, "robot_state", LATEST)
        self.clock = self.create_publisher(Clock, "clock", 10)
        self.joints = self.create_publisher(JointState, "joint_states", 10)
        self.frames = TransformBroadcaster(self)
        self.create_subscription(JointTorques, "joint_torques", self.on_torques, LATEST)
        self.create_subscription(Vector3, "push", self.on_push, 10)
        self.create_service(Empty, "reset", self.on_reset)
        self.create_timer(0.5, self.on_silence)
        self.message, self.sent = None, 0.0
        self.publish()

    def on_torques(self, message: JointTorques) -> None:
        sim = self.sim
        if seconds(message.header.stamp) != sim.time:
            return  # the answer to an older state
        for _ in range(self.steps):
            sim.step(message.torque, self.push if sim.time < self.push_end else None)
        if self.fell is None and sim.fallen():
            self.fell = sim.time
            self.get_logger().warn(f"the robot fell after {sim.time:.1f} s")
        if self.fell is not None and sim.time > self.fell + DOWN:
            self.reset()
        if self.real_time:
            self.keep_pace()
        self.publish()

    def on_push(self, force: Vector3) -> None:
        self.push, self.push_end = vector(force), self.sim.time + PUSH
        self.get_logger().info(f"push: {force.x:.0f} N ahead, {force.y:.0f} N to the left")

    def on_reset(self, _, answer: Empty.Response) -> Empty.Response:
        self.reset()
        self.publish()
        return answer

    def on_silence(self) -> None:
        """No answer for a while: the controller may not have been there yet, so say it again."""
        if time.monotonic() - self.sent > 0.4:
            self.state.publish(self.message)

    def reset(self) -> None:
        self.sim.reset(self.sim.talos.q_home)
        self.push_end, self.fell, self._pace = 0.0, None, None

    def keep_pace(self) -> None:
        now = time.perf_counter()
        if self._pace is None or now - self._pace - self.sim.time > 0.05:
            self._pace = now - self.sim.time  # too late to catch up: go on from here
        ahead = self._pace + self.sim.time - now
        if ahead > 0:
            time.sleep(ahead)

    def publish(self) -> None:
        sim = self.sim
        q, v = sim.state()
        self.message = state_message(sim.time, q, v, sim.contacts())
        self.state.publish(self.message)
        self.sent = time.monotonic()
        if sim.steps % SLOW:
            return
        now = stamp(sim.time)
        self.clock.publish(Clock(clock=now))
        joints = JointState(name=sim.talos.joint_names)
        joints.header.stamp = now
        joints.position, joints.velocity = array("d", q[7:].tobytes()), array("d", v[6:].tobytes())
        self.joints.publish(joints)
        base = TransformStamped(child_frame_id="base_link")
        base.header.stamp, base.header.frame_id = now, "world"
        fill_vector(base.transform.translation, q[:3])
        base.transform.rotation = self.message.base_pose.orientation
        self.frames.sendTransform(base)


def main() -> None:
    run(Simulator)
