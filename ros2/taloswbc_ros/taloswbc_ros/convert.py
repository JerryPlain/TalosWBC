"""Between ROS messages and the arrays of the controller."""

from __future__ import annotations

import signal
from array import array

import numpy as np
import pinocchio as pin
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, Wrench
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from taloswbc_msgs.msg import RobotState

LATEST = QoSProfile(depth=1)  # reliable, but only the newest message counts


def stamp(seconds: float) -> Time:
    ns = round(seconds * 1e9)
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def seconds(time: Time) -> float:
    """The same number that `Simulator.time` had."""
    return round(time.sec + time.nanosec * 1e-9, 9)


def fill_vector(message, values) -> None:
    message.x, message.y, message.z = map(float, values)


def vector(message) -> np.ndarray:
    return np.array([message.x, message.y, message.z])


def fill_wrench(message: Wrench, force, moment) -> None:
    fill_vector(message.force, force)
    fill_vector(message.torque, moment)


def state_message(time: float, q: np.ndarray, v: np.ndarray, contacts) -> RobotState:
    message = RobotState()
    message.header.stamp = stamp(time)
    message.header.frame_id = "world"
    fill_vector(message.base_pose.position, q[:3])
    o = message.base_pose.orientation
    o.x, o.y, o.z, o.w = map(float, q[3:7])
    fill_vector(message.base_twist.linear, v[:3])
    fill_vector(message.base_twist.angular, v[3:6])
    message.position = array("d", q[7:].tobytes())
    message.velocity = array("d", v[6:].tobytes())
    fill_wrench(message.left_foot, contacts["left"].force, contacts["left"].moment)
    fill_wrench(message.right_foot, contacts["right"].force, contacts["right"].moment)
    return message


def state_arrays(message: RobotState) -> tuple[np.ndarray, np.ndarray]:
    p, o = message.base_pose.position, message.base_pose.orientation
    v, w = message.base_twist.linear, message.base_twist.angular
    q = np.concatenate([(p.x, p.y, p.z, o.x, o.y, o.z, o.w), message.position])
    return q, np.concatenate([(v.x, v.y, v.z, w.x, w.y, w.z), message.velocity])


def fill_transform(message: Transform, pose: pin.SE3) -> None:
    fill_vector(message.translation, pose.translation)
    o, r = pin.Quaternion(pose.rotation), message.rotation
    r.x, r.y, r.z, r.w = float(o.x), float(o.y), float(o.z), float(o.w)


def run(make_node) -> None:
    """The main function of every node."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # rclpy hears Ctrl-C by itself, and ends the spinning in good order
    rclpy.init()
    node = make_node()
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    except Exception:
        if rclpy.ok():  # otherwise Ctrl-C has come in the middle of a callback
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
