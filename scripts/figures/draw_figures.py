"""Draw the README figures (PNG and PDF, docs/assets).

python scripts/figures/draw_figures.py motions     # from the recordings of the demo page; needs a browser
python scripts/figures/draw_figures.py limits reality      # from docs/data/results.json and results_mujoco.json
python scripts/figures/draw_figures.py recovery    # simulates two walks
python scripts/figures/draw_figures.py overview    # simulates a walk; the robot comes from render_film.py
python scripts/figures/draw_figures.py ros         # around a picture of RViz, docs/assets/rviz.png
"""

from __future__ import annotations

import json
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon, Rectangle
from style import ALL, ASSETS, INK, LEAST, MORE, MUTED, PALE, TEXT, WIDTH, arrow, save, title, use_style

RESULTS = ASSETS.parent / "data" / "results.json"
SECOND = ASSETS.parent / "data" / "results_mujoco.json"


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


def limits() -> None:
    """How strong a push the robot takes: standing, by direction; walking, by force. Thin and dashed: MuJoCo."""
    results, second = json.loads(RESULTS.read_text()), json.loads(SECOND.read_text())
    figure = plt.figure(figsize=(WIDTH, 3.5))
    thin = {"lw": 1.1, "ls": (0, (3.2, 2)), "zorder": 5}

    polar = figure.add_axes((0.055, 0.1, 0.285, 0.684), projection="polar")
    polar.set_theta_zero_location("N")
    standing = results["standing"]
    angles = np.radians([*standing["angles"], 360])
    names = {"ankle": "ankles", "ankle + hip": "ankles, hips", "ankle + hip + step": "ankles, hips, a step"}
    for (name, force), colour in zip(standing["force"].items(), (LEAST, MORE, ALL)):
        force = np.array([*force, force[0]])
        polar.plot(
            angles, force, color=colour, lw=2, zorder=4, label=f"{names[name]}\nmean {np.mean(force[:-1]):.0f} N"
        )
        polar.fill(angles, force, color=colour, alpha=0.07, lw=0)
        again = second["standing"]["force"][name]
        polar.plot(angles, [*again, again[0]], color=INK, **thin)
    polar.set(ylim=(0, 760), yticks=[200, 400, 600], xticks=np.radians([0, 90, 180, 270]), yticklabels=[])
    polar.set_xticklabels(["forward", "left", "back", "right"])
    for label, (h, v) in zip(polar.get_xticklabels(), [("center", "bottom"), ("right", "center"), ("center", "top"),
                                                       ("left", "center")]):  # fmt: skip
        label.set(ha=h, va=v)
    polar.tick_params(axis="x", pad=-2)
    polar.spines["polar"].set_visible(False)
    for angle, radius, side, words in ((-112, 185, "right", "200 N"), (-135, 625, "left", "600 N")):
        polar.text(np.radians(angle), radius, words, fontsize=8.5, color=MUTED, ha=side, va="center")

    axes = figure.add_axes((0.665, 0.155, 0.31, 0.505))
    walking = results["walking"]
    force = walking["forces"]
    for (name, table), colour in zip(walking["survived"].items(), (LEAST, MORE, ALL)):
        share = 100 * np.array(table).reshape(len(force), -1).mean(1)
        axes.plot(force, share, color=colour, lw=2, marker="o", ms=6.5, mec="white", mew=1.3, label=name, clip_on=False)
        share = 100 * np.array(second["walking"]["survived"][name]).reshape(len(force), -1).mean(1)
        axes.plot(force, share, color=colour, clip_on=False, **thin)
    axes.set(xlim=(90, 410), ylim=(0, 102), xticks=[100, 200, 300, 400], yticks=[0, 25, 50, 75, 100])
    axes.set_yticklabels(["0", "25", "50", "75", "100 %"])
    axes.set_xlabel("force of the push [N]")
    axes.grid(axis="y")

    title(figure, 0.015, 0.93, "a", "Standing: the strongest push it survives")
    title(figure, 0.61, 0.93, "b", "Walking: share of pushes survived")
    style = {"fontsize": 9.5, "labelcolor": TEXT, "handlelength": 1.3}
    where = {"loc": "center left", "bbox_to_anchor": (0.418, 0.462), "labelspacing": 0.9}
    figure.legend(*polar.get_legend_handles_labels(), **where, **style)
    engines = [plt.Line2D([], [], color=INK, lw=2), plt.Line2D([], [], color=INK, **thin)]
    where = {"loc": "center left", "bbox_to_anchor": (0.418, 0.135), "labelspacing": 0.35}
    figure.legend(engines, ["PyBullet", "MuJoCo"], **where, **style)
    where = {"loc": "upper left", "bbox_to_anchor": (0.602, 0.905), "labelspacing": 0.2}
    figure.legend(*axes.get_legend_handles_labels(), **where, **style)
    save(figure, "limits")


def recovery() -> None:
    """The same push to the left in mid-stride, seen from above."""
    from taloswbc import experiments
    from taloswbc.footsteps import Schedule, Timing
    from taloswbc.model import load_talos
    from taloswbc.mpc import MPCConfig
    from taloswbc.walk import WalkConfig

    sole = load_talos().sole
    push = experiments.Push(150, 90, at=1.85)  # to the left, 0.05 s after the third foot has left the floor
    fixed = {"mpc": MPCConfig(move_steps=False), "config": WalkConfig(hurry=False)}
    figure = plt.figure(figsize=(WIDTH, 5.0))
    dashed = {"fill": False, "ec": MUTED, "lw": 0.9, "ls": (0, (3, 2.2))}
    schedule = Schedule(10, Timing())
    lands = {p.swing: p.end for p in schedule.phases if p.swing}
    for row, (options, colour) in enumerate(((fixed, LEAST), ({}, ALL))):
        axes = figure.add_axes((0.265, 0.565 - 0.435 * row, 0.72, 0.41))
        run = experiments.walking(push, steps=8, **options)
        t, com, xi, zmp = run["t"], run["com"], run["dcm"], run["zmp"]
        stop = int(np.argmax(np.abs(xi[:, 1]) > 0.48)) if run.fell else len(t) - 1  # beyond the reach of the feet
        for j, (planned, landed) in enumerate(zip(run.footsteps, run.landed)):
            axes.add_patch(Polygon(planned.corners(sole), zorder=2, **dashed))
            if not run.fell or lands.get(j, 0) < t[stop]:
                axes.add_patch(Polygon(landed.corners(sole), fc=colour, ec="none", alpha=0.24, zorder=1))
        axes.plot(*zmp[:stop].T, color="#b3a89d", lw=1, zorder=3, label="ZMP")
        axes.plot(*xi[:stop].T, color=MORE, lw=1.9, zorder=4, label="DCM")
        axes.plot(*com[:stop, :2].T, color=INK, lw=1.9, zorder=5, label="centre of mass")
        x, y = com[int(np.searchsorted(t, push.at)), :2]
        axes.annotate("", (x, y - 0.03), (x, -0.33), arrowprops={
            "arrowstyle": "-|>,head_length=0.5,head_width=0.24", "color": INK, "lw": 1.8, "shrinkA": 0, "shrinkB": 0,
        })  # fmt: skip
        axes.text(x + 0.03, -0.27, f"{push.force:.0f} N for 0.1 s", fontsize=9.5, va="center")
        if run.fell:
            axes.plot(*xi[stop - 1], marker="x", ms=7, mew=2, color=LEAST, zorder=6)
            axes.text(xi[stop - 1, 0] + 0.05, xi[stop - 1, 1], "falls", fontsize=9.5, va="center")
        axes.set_aspect("equal")
        axes.set(xlim=(-0.16, 2.50), ylim=(-0.37, 0.53), yticks=[-0.2, 0, 0.2, 0.4], xticks=[0, 0.5, 1, 1.5, 2])
        axes.set_yticklabels(["−0.2", "0", "0.2", "0.4 m"], fontsize=9)
        axes.set_xticklabels(["0", "0.5", "1", "1.5", "2 m"] if row else [], fontsize=9)
        axes.grid(axis="y")
        standing = ~run["swing"][:, 0]  # the left foot is the one in the air when the push comes
        down = t[(t > push.at) & standing][0]
        aside = [round(float(100 * (b.position - a.position)[1]), 1) for a, b in zip(run.footsteps, run.landed)]
        print(f"recovery: {'fell' if run.fell else 'stays up'}, foot down at {down:.2f} s, cm to the left: {aside}")

    texts = [
        (
            "a",
            "Fixed footsteps",
            ("The next foot lands where", "and when it was planned.", "The robot is past it by then."),
        ),
        ("b", "Free footsteps", ("The next foot lands 0.04 s", "earlier and 3 cm further left.", "That is enough.")),
    ]
    for (letter, words, lines), top in zip(texts, (0.92, 0.485)):
        title(figure, 0.015, top, letter, words)
        for i, line in enumerate(lines):
            figure.text(0.015, top - 0.05 - 0.037 * i, line, fontsize=9.5, color=TEXT, va="baseline")
    handles, labels = axes.get_legend_handles_labels()
    handles += [Polygon([(0, 0)], **dashed), Polygon([(0, 0)], fc=PALE)]
    figure.legend(
        handles,
        [*labels, "planned footstep", "where the foot stood"],
        loc="lower right",
        ncols=5,
        bbox_to_anchor=(0.995, -0.005),
        fontsize=9.5,
        labelcolor=TEXT,
        handlelength=1.4,
        columnspacing=1.6,
    )
    save(figure, "recovery")


def overview() -> None:
    """From footsteps to torques, with the real quantities of one moment of a walk."""
    from taloswbc import experiments
    from taloswbc.footsteps import walk
    from taloswbc.model import load_talos
    from taloswbc.wbc import Gains, WholeBodyController

    talos = load_talos()
    figure = plt.figure(figsize=(WIDTH, 3.1))
    page = figure.add_axes((0, 0, 1, 1))
    page.set(xlim=(0, 100), ylim=(0, 100 * 3.1 / WIDTH))
    page.axis("off")

    # a: the footsteps
    axes = figure.add_axes((0.01, 0.31, 0.225, 0.53))
    wbc = WholeBodyController(talos)
    feet = walk(wbc.foot("left"), wbc.foot("right"), 9, 0.27, np.radians(10))[
        :-1
    ]  # without the one that closes the feet
    for i, foot in enumerate(feet):
        axes.add_patch(Polygon(foot.corners(talos.sole), fc=ALL if foot.side == "left" else MORE, alpha=0.75, lw=0))
        if i > 1:
            axes.text(*foot.position, str(i - 1), color="white", fontsize=7.5, ha="center", va="center", weight="bold")
    axes.set_aspect("equal")
    axes.set(xlim=(-0.13, 1.62), ylim=(-0.3, 1.05))
    axes.axis("off")

    # b: what the MPC sees sideways, 1.5 s ahead
    run = experiments.walking(steps=10, every=1)
    k = int(np.searchsorted(run["t"], 2.72))
    axes = figure.add_axes((0.335, 0.39, 0.185, 0.42))
    dt, n = 0.05, run["preview"].shape[1]
    now = run["t"][k]
    ahead = now + dt * np.arange(n)
    from taloswbc.footsteps import Schedule, Timing

    schedule = Schedule(len(run.footsteps), Timing())
    middle = np.array([schedule.weights(s) @ [f.position[1] for f in run.footsteps] for s in ahead])
    half = talos.sole.half_width
    axes.fill_between(ahead - now, 100 * (middle - half), 100 * (middle + half), color=PALE, alpha=0.6, lw=0)
    axes.plot(ahead - now, 100 * run["preview"][k][:, 1], color=MORE, lw=2)
    since = (run["t"] > now - 0.6) & (run["t"] <= now)
    axes.plot(run["t"][since] - now, 100 * run["dcm"][since][:, 1], color=INK, lw=2)
    axes.plot(0, 100 * run["dcm"][k, 1], "o", ms=6, color=INK, mec="white", mew=1.2, zorder=5)
    axes.set(xlim=(-0.6, 1.5), xticks=[0, 0.5, 1, 1.5], yticks=[-10, 0, 10], ylim=(-17, 17))
    axes.set_xticklabels(["now", "0.5", "1", "1.5 s"], fontsize=8.5)
    axes.set_yticklabels(["−10", "0", "10 cm"], fontsize=8.5)

    # c: the tasks and their weights
    g = Gains()
    tasks = [("standing feet stay", g.w_contact), ("centre of mass", g.w_com), ("foot in the air", g.w_foot),
             ("hands", g.w_hand), ("chest upright", g.w_upright), ("posture", g.w_posture)]  # fmt: skip
    axes = figure.add_axes((0.70, 0.40, 0.085, 0.42))
    for i, (_, weight) in enumerate(tasks):
        axes.barh(-i, np.log10(weight) + 3, height=0.36, color=ALL)
    axes.set(xlim=(0, 7.4), ylim=(-5.5, 0.5), yticks=-np.arange(len(tasks)))
    axes.set_yticklabels([name for name, _ in tasks], fontsize=9)
    axes.set_xticks([])
    axes.spines["bottom"].set_visible(False)

    # d: the robot
    axes = figure.add_axes((0.865, 0.24, 0.13, 0.64))
    axes.imshow(plt.imread(ASSETS / "robot.png"), interpolation="hanning")
    axes.axis("off")

    heads = [
        (1.5, "a", "Footsteps"),
        (28.2, "b", "Balance, 50 times a second"),
        (57.3, "c", "Whole body, 1000 times a second"),
    ]
    for x, letter, words in heads:
        title(figure, x / 100, 0.905, letter, words)
    captions = [
        (1.5, "for the speed asked for, moved", "when the balance needs it"),
        (28.2, "sideways: a path for the DCM (gold)", "that the feet (grey) can support"),
        (57.3, "weights, on a log scale; physics, friction", "and torque limits always hold"),
    ]
    for x, *lines in captions:
        for i, line in enumerate(lines):
            figure.text(x / 100, 0.215 - 0.06 * i, line, fontsize=9.2, color=TEXT, va="baseline")
    arrow(page, (23.4, 21), (26.8, 21))
    arrow(page, (53.2, 21), (56.6, 21))
    arrow(page, (80.5, 21), (86.0, 21))
    page.text(83.2, 22.2, "30 torques", fontsize=8.8, color=TEXT, ha="center", va="bottom")
    for x in (41.5, 69.5):
        arrow(page, (x, 2.0), (x, 4.4))
    page.plot([41.5, 93, 93], [2.0, 2.0, 8.2], color=MUTED, lw=1.3, solid_joinstyle="round")
    page.text(81.3, 2.75, "measured state", fontsize=8.8, color=TEXT, ha="center", va="bottom")
    save(figure, "overview")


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


FIGURES = {
    "motions": motions, "overview": overview, "limits": limits, "recovery": recovery, "ros": ros, "reality": reality
}  # fmt: skip

if __name__ == "__main__":
    use_style()
    for name in sys.argv[1:] or FIGURES:
        FIGURES[name]()
