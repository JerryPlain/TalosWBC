"""The command line: ``taloswbc tour | stand | barrage | one-leg | squat | walk``."""

from __future__ import annotations

import argparse

import numpy as np

from taloswbc import experiments
from taloswbc.experiments import Push, Run
from taloswbc.mpc import MPCConfig
from taloswbc.stand import STRATEGIES
from taloswbc.walk import WalkConfig


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="taloswbc", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    output = argparse.ArgumentParser(add_help=False)
    output.add_argument("--gui", action="store_true", help="open the window of the physics engine")
    output.add_argument("--save", metavar="FILE.npz", help="write everything that was measured to a file")
    output.add_argument("--engine", choices=list(experiments.ENGINES), default="pybullet", help="the physics engine")
    common = argparse.ArgumentParser(add_help=False, parents=[output])
    common.add_argument("--push", type=float, default=0.0, metavar="N", help="push the torso with this force for 0.1 s")
    common.add_argument("--angle", type=float, default=0.0, help="where to: 0 forward, 90 left, 180 back [degrees]")
    common.add_argument("--at", type=float, default=None, help="when to push [s]")

    p = commands.add_parser("stand", parents=[common], help="stand on both feet, and take a push")
    p.add_argument("--use", default=",".join(STRATEGIES), help="what the robot may use, for example: ankle,hip")
    commands.add_parser("barrage", parents=[output], help="six pushes of up to 600 N from all sides, 3.2 s apart")
    p = commands.add_parser("one-leg", parents=[common], help="squat on one leg and draw circles with the right hand")
    p.add_argument("--side", choices=["left", "right"], default="right", help="the leg to stand on")
    p.add_argument("--depth", type=float, default=0.18, help="of the squats [m]")
    p = commands.add_parser("squat", parents=[common], help="go down and up again")
    p.add_argument("--depth", type=float, default=0.30, help="[m]")
    commands.add_parser("tour", parents=[common], help="everything in one go, 37 s")
    p = commands.add_parser("walk", parents=[common], help="walk")
    p.add_argument("--steps", type=int, default=10)
    p.add_argument("--length", type=float, default=0.40, help="metres per step")
    p.add_argument("--turn", type=float, default=0.0, help="degrees per step")
    p.add_argument("--fixed-steps", action="store_true", help="the controller must not move or hurry the footsteps")

    args = parser.parse_args(argv)
    physics = {"gui": args.gui, "engine": args.engine}
    push = None
    if getattr(args, "push", 0.0):
        default = {"stand": 0.5, "one-leg": 5.0, "squat": 1.5, "walk": 2.4, "tour": 16.0}[args.command]
        push = Push(args.push, args.angle, default if args.at is None else args.at)
    if args.command == "barrage":
        run = experiments.barrage(**physics)
    elif args.command == "stand":
        run = experiments.stand(push, tuple(args.use.split(",")), **physics)
    elif args.command == "one-leg":
        run = experiments.one_leg(push, args.side, args.depth, **physics)
    elif args.command == "squat":
        run = experiments.squat(push, args.depth, **physics)
    elif args.command == "tour":
        run = experiments.tour(push, **physics)
    else:
        fixed = args.fixed_steps
        run = experiments.walking(
            push, args.steps, args.length, args.turn, **physics,
            mpc=MPCConfig(move_steps=not fixed), config=WalkConfig(hurry=not fixed),
        )  # fmt: skip
    if args.save:
        run.save(args.save)
    print(report(run))
    return int(run.fell)


def report(run: Run) -> str:
    t, com = run["t"], run["com"]
    lines = [f"{run.name}: {'the robot fell' if run.fell else 'the robot is on its feet'} after {t[-1]:.1f} s"]
    if run.name in ("walk", "tour"):
        distance = np.linalg.norm(np.diff(com[:, :2], axis=0), axis=1).sum()
        lines.append(f"  walked {distance:.2f} m")
    if run.name == "walk":
        off = [np.linalg.norm(a.position - b.position) for a, b in zip(run.footsteps[2:], run.landed[2:])]
        lines[-1] += f"; footsteps moved by up to {100 * max(off):.1f} cm"
    elif run.name == "stand" and run.footsteps:
        far = max(np.linalg.norm(b.position - a.position) for a, b in zip(run.footsteps[2:], run.landed[2:]))
        lines.append(f"  took steps, the longest correction was {100 * far:.0f} cm")
    lines.append(f"  height of the centre of mass: {com[:, 2].min():.3f} to {com[:, 2].max():.3f} m")
    share = np.abs(run["torque"]).max(0) / experiments.load_talos().effort_limit
    joint = experiments.load_talos().joint_names[int(share.argmax())]
    lines.append(f"  highest torque: {100 * share.max():.0f} % of the limit, in {joint}")
    return "\n".join(lines)
