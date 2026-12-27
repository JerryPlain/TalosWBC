"""The nodes run as processes of their own, and only messages go in and out."""

import os
import signal
import subprocess
import time

import numpy as np
import pinocchio as pin
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float64
from std_srvs.srv import Empty
from taloswbc_msgs.msg import RobotState
from visualization_msgs.msg import InteractiveMarkerFeedback, MarkerArray

from taloswbc.model import load_talos
from taloswbc.pilot import Pilot
from taloswbc.sim import Simulator
from taloswbc.wbc import WholeBodyController
from taloswbc_ros.convert import LATEST, fill_vector, seconds, state_arrays

NODES = {"simulator": ["--ros-args", "-p", "real_time:=false"], "controller": [], "cockpit": []}


class Robot:
    """What the rest of the ROS graph sees of it."""

    def __init__(self, node):
        self.node, self.states, self.markers = node, {}, {}
        node.create_subscription(RobotState, "robot_state", self.on_state, LATEST)
        node.create_subscription(MarkerArray, "balance_markers", self.on_markers, 10)
        self.speed = node.create_publisher(Twist, "cmd_vel", 10)
        self.squat = node.create_publisher(Float64, "squat", 10)
        self.hand = node.create_publisher(PoseStamped, "right_hand_goal", 10)
        self.mouse = node.create_publisher(InteractiveMarkerFeedback, "cockpit/feedback", 10)
        self.reset = node.create_client(Empty, "reset")
        self.now = 0.0
        self.model = load_talos().model
        self.data = self.model.createData()

    def on_state(self, message):
        self.now = seconds(message.header.stamp)
        self.states[self.now] = state_arrays(message)

    def on_markers(self, message):
        self.markers = {m.ns: m for m in message.markers if m.ns}

    def wait(self, simulated: float, patience: float = 60.0):
        """Listen until so much simulated time has passed."""
        end, limit = self.now + simulated, time.time() + patience
        while self.now < end:
            assert time.time() < limit, f"the simulation stands still at {self.now} s"
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def q(self):
        return self.states[self.now][0]

    def palm(self):
        """The right hand, seen from the point under the pelvis."""
        q = self.q()
        pin.framesForwardKinematics(self.model, self.data, q)
        palm = self.data.oMf[self.model.getFrameId("gripper_right_base_link")].translation
        soles = [self.data.oMf[self.model.getFrameId(f"{s}_sole_link")].translation for s in ("left", "right")]
        return palm - [*np.mean(soles, axis=0)[:2], 0.0]


@pytest.fixture(scope="module")
def robot():
    env = os.environ | {"OMP_NUM_THREADS": "1"}
    commands = [["ros2", "run", "taloswbc_ros", name, *options] for name, options in NODES.items()]
    processes = [subprocess.Popen(c, env=env, start_new_session=True) for c in commands]
    rclpy.init()
    node = rclpy.create_node("test")
    yield Robot(node)
    node.destroy_node()
    rclpy.shutdown()
    for process in processes:
        os.killpg(process.pid, signal.SIGINT)
    for process in processes:
        process.wait(timeout=10)


def test_one_process_or_several_makes_no_difference(robot):
    robot.wait(0.5)
    t = max(robot.states)
    sim = Simulator()
    pilot = Pilot(WholeBodyController(sim.talos))
    while sim.time < t:
        touching = {side: c.touching for side, c in sim.contacts().items()}
        torque = pilot.update(sim.time, *sim.state(), touching).torque
        sim.step(torque)
        sim.step(torque)
    for here, there in zip(sim.state(), robot.states[t]):
        np.testing.assert_array_equal(here, there)


def test_hand_goes_where_it_is_told(robot):
    goal = PoseStamped()
    goal.header.frame_id = "base_footprint"
    fill_vector(goal.pose.position, (0.40, -0.25, 1.20))
    robot.hand.publish(goal)
    robot.wait(2.0)
    assert np.linalg.norm(robot.palm() - (0.40, -0.25, 1.20)) < 0.03


def test_hand_follows_the_ball_in_rviz(robot):
    drag = InteractiveMarkerFeedback(marker_name="right", event_type=InteractiveMarkerFeedback.POSE_UPDATE)
    drag.client_id = "test"
    drag.header.frame_id = "base_footprint"
    fill_vector(drag.pose.position, (0.35, -0.45, 1.00))
    drag.pose.orientation.w = 1.0
    robot.mouse.publish(drag)
    robot.wait(2.0)
    assert np.linalg.norm(robot.palm() - (0.35, -0.45, 1.00)) < 0.03


def test_squat(robot):
    before = robot.q()[2]
    robot.squat.publish(Float64(data=0.2))
    robot.wait(1.5)
    assert before - robot.q()[2] > 0.15
    robot.squat.publish(Float64(data=0.0))
    robot.wait(1.5)


def test_walk_and_stop(robot):
    x = robot.q()[0]
    ahead = Twist()
    ahead.linear.x = 0.8
    robot.speed.publish(ahead)
    robot.wait(4.0)
    assert {"dcm", "zmp", "cmp", "com", "footsteps", "plan"} <= set(robot.markers)
    robot.speed.publish(Twist())
    robot.wait(3.0)
    assert robot.q()[0] - x > 2.5
    assert abs(robot.states[robot.now][1][0]) < 0.05


def test_start_again(robot):
    assert robot.reset.wait_for_service(timeout_sec=5.0)
    robot.reset.call_async(Empty.Request())
    late = robot.now
    while robot.now >= late:
        rclpy.spin_once(robot.node, timeout_sec=0.1)
    robot.wait(0.5)
    assert abs(robot.q()[0]) < 0.05 and robot.q()[2] > 0.9
