"""Controls in RViz: a ball for each hand that can be dragged, and a menu on the chest for everything else."""

from __future__ import annotations

from functools import partial

from interactive_markers import InteractiveMarkerServer, MenuHandler
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

from taloswbc.model import SIDES
from taloswbc_ros.convert import fill_vector, run, vector
from taloswbc_ros.tour import Commands

REST = {"left": (0.40, 0.30, 1.05), "right": (0.40, -0.30, 1.05)}
AXES = {"x": (1.0, 0.0, 0.0), "y": (0.0, 0.0, 1.0), "z": (0.0, 1.0, 0.0)}  # which way RViz turns the arrows
DRAGGED = (InteractiveMarkerFeedback.POSE_UPDATE, InteractiveMarkerFeedback.MOUSE_UP)

MENU = {
    "Walk": {
        "ahead": ("walk", 0.8, 0.0, 0.0),
        "ahead, slowly": ("walk", 0.3, 0.0, 0.0),
        "back": ("walk", -0.4, 0.0, 0.0),
        "round a bend to the left": ("walk", 0.6, 0.0, 0.6),
        "round a bend to the right": ("walk", 0.6, 0.0, -0.6),
        "to the left": ("walk", 0.0, 0.15, 0.0),
        "to the right": ("walk", 0.0, -0.15, 0.0),
        "stop": ("walk", 0.0, 0.0, 0.0),
    },
    "Stand": {
        "on both feet": ("balance", "both"),
        "on the left": ("balance", "left"),
        "on the right": ("balance", "right"),
    },
    "Squat": {"down": ("lower", 0.18), "up": ("lower", 0.0)},
    "Push": {
        f"{force} N from {way}": ("push", float(force), angle)
        for force in (150, 250, 400)
        for way, angle in (("behind", 0.0), ("the front", 180.0), ("the right", 90.0), ("the left", -90.0))
    },
}  # fmt: skip


class Cockpit(Node):
    def __init__(self):
        super().__init__("cockpit")
        self.commands = Commands(self)
        self.server = InteractiveMarkerServer(self, "cockpit")
        self.menu, self.release = MenuHandler(), MenuHandler()
        for title, entries in MENU.items():
            parent = self.menu.insert(title)
            for name, command in entries.items():
                self.menu.insert(name, parent=parent, callback=partial(self.on_menu, command))
        self.release.insert("Let go", callback=self.on_release)
        for side in SIDES:
            self.add_hand(side)
        self.add_menu()
        self.server.applyChanges()

    def on_menu(self, command: tuple, _) -> None:
        name, *values = command
        getattr(self.commands, name)(*values)

    def on_hand(self, feedback: InteractiveMarkerFeedback) -> None:
        if feedback.event_type in DRAGGED:
            self.commands.reach(feedback.marker_name, vector(feedback.pose.position))

    def on_release(self, feedback: InteractiveMarkerFeedback) -> None:
        self.commands.reach(feedback.marker_name, None)

    def add_hand(self, side: str) -> None:
        marker = InteractiveMarker(name=side, scale=0.28)
        marker.header.frame_id = "base_footprint"
        fill_vector(marker.pose.position, REST[side])
        ball = InteractiveMarkerControl(name="ball", interaction_mode=InteractiveMarkerControl.MOVE_3D)
        ball.always_visible = True
        ball.markers.append(sphere(0.09, (0.93, 0.70, 0.25, 0.8)))
        marker.controls.append(ball)
        for name, (x, y, z) in AXES.items():
            arrow = InteractiveMarkerControl(name=name, interaction_mode=InteractiveMarkerControl.MOVE_AXIS)
            fill_vector(arrow.orientation, (x, y, z))
            arrow.orientation.w = 1.0
            marker.controls.append(arrow)
        self.server.insert(marker, feedback_callback=self.on_hand)
        self.release.apply(self.server, side)

    def add_menu(self) -> None:
        marker = InteractiveMarker(name="menu", scale=0.3, description="right-click for commands")
        marker.header.frame_id = "torso_2_link"
        marker.pose.position.z = 0.80
        button = InteractiveMarkerControl(name="menu", interaction_mode=InteractiveMarkerControl.MENU)
        button.always_visible = True
        button.markers.append(sphere(0.10, (0.36, 0.62, 0.95, 0.9)))
        marker.controls.append(button)
        self.server.insert(marker)
        self.menu.apply(self.server, "menu")


def sphere(size: float, rgba) -> Marker:
    r, g, b, a = rgba
    marker = Marker(type=Marker.SPHERE, color=ColorRGBA(r=r, g=g, b=b, a=a))
    fill_vector(marker.scale, [size] * 3)
    return marker


def main() -> None:
    run(Cockpit)
