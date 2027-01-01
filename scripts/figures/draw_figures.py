"""Draw the README figures (PNG and PDF, docs/assets).

python scripts/figures/draw_figures.py motions     # from the recordings of the demo page; needs a browser
python scripts/figures/draw_figures.py reality     # from docs/data/results.json
python scripts/figures/draw_figures.py ros         # around a picture of RViz, docs/assets/rviz.png

The pipeline figure and the results figure have a folder of their own: scripts/paper_figures.
"""

from __future__ import annotations

import json
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from style import ALL, ASSETS, LEAST, MUTED, TEXT, WIDTH, arrow, save, title, use_style

RESULTS = ASSETS.parent / "data" / "results.json"


def motions() -> None:
    """What the robot can do: moments of the tour, several of them in one picture where it moves."""
    from PIL import Image
    from render_film import portraits

    front = {"file": "tour", "name": "tour", "width": 760, "height": 1000, "fov": 18}
    one_leg = front | {"position": [4.6, -3.4, 1.5], "target": [0.06, -0.03, 0.80]}
    squat = front | {"position": [2.6, -5.0, 1.4], "target": [0.10, 0, 0.80]}
    where = {"position": [4.1, -9.2, 2.2], "target": [1.72, 0.06, 0.76], "fov": 17, "width": 1900, "height": 1000}
    walk = front | where
    groups = [
        [(one_leg | {"t": 7.72}, 1.0)],
        [(squat | {"t": 11.9, "marks": False}, 0.28), (squat | {"t": 13.35, "marks": False}, 1.0)],
        [(walk | {"t": t, "marks": False, "arrow": False}, a) for t, a in ((16.68, 0.22), (17.68, 0.42))]
        + [(walk | {"t": 18.62}, 1.0)],
    ]
    pictures = iter(portraits([shot for group in groups for shot, _ in group]))
    layers = []
    for group in groups:
        sheet = None
        for _, alpha in group:
            picture = next(pictures)
            picture.putalpha(picture.getchannel("A").point(lambda x, a=alpha: round(a * x)))
            sheet = picture if sheet is None else Image.alpha_composite(sheet, picture)
        layers.append(sheet)

    height = 3.55
    figure = plt.figure(figsize=(WIDTH, height))
    top, tall = 0.885, 0.70
    lefts = (0.0, 0.215, 0.43)
    words = [
        ("One leg", ("squats 18 cm deep while the", "hand draws circles")),
        ("Squat", ("30 cm down, and up again", "")),
        (
            "Walk",
            (
                "0.8 m/s, and 250 N from the side in mid-stride. Blue: the next",
                "footsteps. Gold: where the balance goes",
            ),
        ),
    ]
    for letter, left, sheet, (head, lines) in zip("abc", lefts, layers, words):
        wide = tall * height * sheet.width / sheet.height / WIDTH
        axes = figure.add_axes((left, top - tall - 0.03, wide, tall))
        axes.imshow(sheet, interpolation="hanning")
        axes.axis("off")
        title(figure, left + 0.015, 0.93, letter, head)
        for i, line in enumerate(lines):
            figure.text(left + 0.015, 0.085 - 0.055 * i, line, fontsize=9.2, color=TEXT, va="baseline")
    save(figure, "motions")


def ros() -> None:
    """The ROS 2 nodes, and what they tell each other."""
    height = 3.95
    figure = plt.figure(figsize=(WIDTH, height))
    page = figure.add_axes((0, 0, 1, 1))
    page.set(xlim=(0, 100), ylim=(0, 100 * height / WIDTH))
    page.axis("off")
    mono = {"family": "DejaVu Sans Mono", "fontsize": 7.6, "color": TEXT}

    def node(x, y, wide, tall, name, *lines) -> None:
        page.add_patch(Rectangle((x, y), wide, tall, fc="#faf7f3", ec=MUTED, lw=1.0, zorder=2))
        page.text(x + wide / 2, y + tall - 3.0, name, fontsize=11, weight="bold", ha="center", va="center", zorder=3)
        for i, line in enumerate(lines):
            page.text(x + wide / 2, y + tall - 6.1 - 2.45 * i, line, fontsize=8.8, color=TEXT, ha="center", va="center",
                      zorder=3)  # fmt: skip

    # the fast loop
    node(43.0, 25.5, 17.5, 13.0, "controller", "whole body, 500 Hz", "MPC, 50 Hz", "pilot: what comes next")
    node(80.0, 25.5, 17.5, 13.0, "simulator", "physics, 1000 Hz", "waits for the torques", "of every state")
    arrow(page, (60.5, 35.2), (80.0, 35.2), ALL, 2.4)
    arrow(page, (80.0, 28.8), (60.5, 28.8), ALL, 2.4)
    page.text(70.2, 36.4, "/joint_torques", ha="center", va="bottom", **mono)
    page.text(70.2, 30.0, "/robot_state", ha="center", va="bottom", **mono)
    page.text(70.2, 26.9, "500 Hz, in step", fontsize=8.8, color=ALL, ha="center", va="center")

    # commands
    node(1.5, 31.6, 17.5, 10.6, "cockpit", "balls to drag and", "a menu, in RViz")
    node(1.5, 18.4, 17.5, 10.6, "tour", "37 seconds of", "everything")
    page.plot([19.0, 21.5, 21.5, 19.0], [36.9, 36.9, 23.7, 23.7], color=MUTED, lw=1.3, solid_joinstyle="round")
    arrow(page, (21.5, 32.0), (43.0, 32.0))
    for i, topic in enumerate(["/cmd_vel", "/left_hand_goal", "/right_hand_goal"]):
        page.text(23.0, 38.9 - 2.3 * i, topic, va="center", **mono)
    for i, topic in enumerate(["/stance", "/squat"]):
        page.text(23.0, 29.8 - 2.3 * i, topic, va="center", **mono)
    page.plot([21.5, 21.5, 88.7], [36.9, 43.9, 43.9], color=MUTED, lw=1.3, solid_joinstyle="round")
    arrow(page, (88.7, 43.9), (88.7, 38.5))
    page.text(70.2, 44.8, "/push", ha="center", va="bottom", **mono)

    # what a person sees
    picture = plt.imread(ASSETS / "rviz.png")[20:620, 150:560]
    axes = figure.add_axes((0.445, 0.02, 0.145, 0.145 * WIDTH / height * picture.shape[0] / picture.shape[1]))
    axes.imshow(picture, interpolation="hanning")
    axes.set(xticks=[], yticks=[])
    for spine in axes.spines.values():
        spine.set(visible=True, color=MUTED, linewidth=1.0)
    page.text(43.2, 19.5, "RViz", fontsize=11, weight="bold", ha="right", va="center")
    arrow(page, (51.7, 25.5), (51.7, 22.4))
    page.plot([88.7, 88.7], [25.5, 11.0], color=MUTED, lw=1.3)
    arrow(page, (88.7, 11.0), (59.0, 11.0))
    page.text(43.2, 15.6, "/balance_markers", ha="right", va="center", **mono)
    page.text(43.2, 13.3, "/left_foot_wrench", ha="right", va="center", **mono)
    page.text(43.2, 11.0, "/right_foot_wrench", ha="right", va="center", **mono)
    page.text(43.2, 8.5, "25 Hz", fontsize=8.8, color=TEXT, ha="right", va="center")
    page.text(73.8, 14.6, "/joint_states", ha="center", va="center", **mono)
    page.text(73.8, 12.3, "/tf   /clock", ha="center", va="center", **mono)
    page.text(
        73.8, 9.3, "100 Hz; robot_state_publisher adds the links", fontsize=8.8, color=TEXT, ha="center", va="center"
    )
    save(figure, "ros")


def reality() -> None:
    """How far the footsteps of a walk leave the plan when the robot is not as expected."""
    rows = json.loads(RESULTS.read_text())["reality"]
    names = {
        "delay": ("Delay", "ms", 1000, "of the torque"),
        "weak": ("Weak motors", "%", 100, "torque lost"),
        "load": ("Extra load", "kg", 1, "on the chest"),
        "noise": ("Noise", "rad/s", 1, "on velocities"),
        "floor": ("Slippery floor", "", 1, "friction coefficient"),
    }
    figure = plt.figure(figsize=(WIDTH, 2.35))
    for k, (name, (head, unit, scale, words)) in enumerate(names.items()):
        axes = figure.add_axes((0.052 + 0.194 * k, 0.265, 0.150, 0.50))
        value = scale * np.array([v for v, _ in rows[name]])
        far = np.array([100 * f if f is not None else np.inf for _, f in rows[name]])
        good = far < 10  # after the first bad one, the plan is lost
        last = len(good) if good.all() else int(np.argmin(good))
        edge = (value[last - 1] + value[last]) / 2 if last < len(value) else value[-1]
        left, right = (value.min(), value.max())
        pad = 0.06 * (right - left)
        axes.axvspan(edge, right + pad if name != "floor" else left - pad, color=LEAST, alpha=0.13, lw=0)
        axes.plot(value[:last], far[:last], color=ALL, lw=2, marker="o", ms=5, mec="white", mew=1.1, clip_on=False)
        limits = (left - pad, right + pad)
        axes.set(xlim=limits if name != "floor" else limits[::-1], ylim=(0, 10), yticks=[0, 5, 10])
        axes.set_yticklabels(["0", "5", "10 cm"] if not k else [], fontsize=8.5)
        axes.tick_params(axis="x", labelsize=8.5)
        axes.grid(axis="y")
        axes.set_xlabel(f"{words} [{unit}]" if unit else words, fontsize=9.2)
        figure.text(0.052 + 0.194 * k, 0.86, head, fontsize=11, va="baseline")
    save(figure, "reality")


FIGURES = {"motions": motions, "ros": ros, "reality": reality}

if __name__ == "__main__":
    use_style()
    for name in sys.argv[1:] or FIGURES:
        FIGURES[name]()
