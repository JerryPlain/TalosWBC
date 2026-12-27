"""Everything at once.

ros2 launch taloswbc_ros talos.launch.py               # drive it yourself: drag the hands, right-click the chest
ros2 launch taloswbc_ros talos.launch.py tour:=true    # or watch it show everything it can do
ros2 launch taloswbc_ros talos.launch.py rviz:=false   # without a screen
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription
from taloswbc.model import load_talos

HERE = "taloswbc_ros"


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory(HERE))
    # RViz wants a URL for every mesh
    robot = load_talos().urdf.read_text().replace('filename="/', 'filename="file:///')
    simulated = {"use_sim_time": True}
    choice = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz"),
        DeclareLaunchArgument("tour", default_value="false", description="play the tour, again and again"),
        DeclareLaunchArgument("gui", default_value="false", description="open the window of PyBullet as well"),
        DeclareLaunchArgument("real_time", default_value="true", description="not faster than the clock on the wall"),
        DeclareLaunchArgument("rate", default_value="500", description="of the fast loop [Hz]: 250, 500 or 1000"),
        SetEnvironmentVariable("OMP_NUM_THREADS", os.environ.get("OMP_NUM_THREADS", "1")),
        Node(package=HERE, executable="simulator", output="screen",
             parameters=[{"gui": choice("gui"), "real_time": choice("real_time"), "rate": choice("rate")}]),
        Node(package=HERE, executable="controller", output="screen"),
        Node(package=HERE, executable="cockpit", output="screen"),
        Node(package=HERE, executable="tour", output="screen", condition=IfCondition(choice("tour"))),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot, "publish_frequency": 50.0}, simulated]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "talos.rviz")],
             parameters=[simulated], condition=IfCondition(choice("rviz"))),
    ])  # fmt: skip
