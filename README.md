<div align="center">

# TalosWBC

**Whole-Body Control and MPC Walking for a Humanoid Robot**

[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11-3776AB?logo=python&logoColor=white)](#1--install)
[![Robot](https://img.shields.io/badge/robot-TALOS-e8842c)](https://pal-robotics.com/robot/talos/)
[![Control](https://img.shields.io/badge/control-TSID%20%2B%20MPC-2f6db0)](#how-it-works)
[![Physics](https://img.shields.io/badge/physics-PyBullet-2a9d8f)](https://pybullet.org)
[![Tests](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml/badge.svg)](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

<a href="https://jerryplain.github.io/TalosWBC/"><img src="docs/assets/film.webp" width="100%" alt="Three pairs of humanoid robots take the same push. 250 N from behind: with its ankles only, the robot falls; with ankles and hips it stays up. 500 N from the front: with ankles and hips it falls; with a step it stays up. 250 N in mid-stride: with fixed footsteps it falls; with free footsteps it walks on."/></a>

<sub>The same push for both robots of a pair. The gold mark on the floor is where a robot is heading: it falls when the mark leaves its feet for good.</sub>

**[Interactive demo](https://jerryplain.github.io/TalosWBC/)** · **[Method in detail](docs/method.md)**

[Three ways to stay up](#three-ways-to-stay-up) · [How it works](#how-it-works) · [Results](#results) · [Getting started](#getting-started) · [Limits](#limits) · [Citation](#citation)

</div>

A humanoid is a tall body on two small soles. The floor can push back only inside their outline, so standing is already a control problem, and walking
means to fall on purpose and to catch the fall with the next step.

TalosWBC makes TALOS, a 90 kg humanoid with 30 actuated joints, stand, squat, balance on one leg, take pushes and walk, in simulation and with joint
torques only. Nothing is learned: every torque comes out of two small optimization problems that are built from the physics of the robot.

- **One controller for the whole body.** A quadratic program finds all 30 torques a thousand times a second, within friction and torque limits.
- **Three ways to stay up.** Shift the pressure under the feet, throw the upper body, take a step: the robot escalates by itself.
- **Walking that reacts.** Model predictive control plans 1.5 s ahead, moves the next footsteps and puts a foot down earlier when it has to.
- **Everything is measured.** Pushes from up to 24 directions, standing and walking, with each ability switched on and off.
- **Small and fast.** About 1,300 lines of Python. On one CPU core, the controller needs 0.4 ms for each millisecond of the robot.

## Three ways to stay up

People do the same when they are pushed on the bus.

| | what it does | where it ends |
|---|---|---|
| **Ankles** | shift the pressure under the feet against the fall | at the edge of the soles |
| **Hips** | throw the upper body and the arms around; turning them pushes the centre of mass back | when the body cannot bend further |
| **A step** | put a foot to where the robot is falling | when the foot cannot get there in time |

What decides is the *divergent component of motion* (DCM), also called the capture point: the centre of mass plus its speed times $\sqrt{h/g}$. That
is where the robot is falling to. Inside the soles, the ankles can hold it. Outside, only the hips or a new foothold can.

## How it works

<p align="center"><img src="docs/assets/overview.png" width="100%" alt="Three stages. a: footsteps, planned ahead and moved when the balance needs it. b: balance, 50 times a second: a path for the DCM that the feet can support. c: the whole body, 1000 times a second: tasks with weights, from the standing feet down to the posture, while physics, friction and torque limits always hold. The result is 30 torques for the robot, and the measured state goes back to b and c."/></p>

**a · Footsteps.** Length and turn per step give a plan: where every foot lands, and when.

**b · Balance.** The robot is modelled as an inverted pendulum. A model predictive controller looks 30 intervals of 50 ms ahead and chooses where in the
soles the floor should push, and how far the open footsteps move. After a push it also tries to land the foot earlier, and takes the schedule that costs
least. While the robot stands, the three strategies above do this job.

**c · Whole body.** The [TSID](https://github.com/stack-of-tasks/tsid) library turns the tasks into one quadratic program over the accelerations of all joints
and the contact forces. Tasks compete by weight. The equations of motion, friction cones and torque limits do not compete, they hold.

[docs/method.md](docs/method.md) has the formulas, the parameters, and the reasons behind them.

## Results

A push acts on the chest for 0.1 s: 250 N make the whole robot 28 cm/s faster.

<p align="center"><img src="docs/assets/limits.png" width="100%" alt="Left: the strongest push that the standing robot survives, by direction. With ankles 331 N on average, with ankles and hips 390 N, with ankles, hips and a step 557 N. Forward and back a step more than doubles the limit, sideways it adds nothing. Right: share of pushes survived while walking, from 100 to 400 N. At 250 N: 10 % with fixed footsteps, 78 % when footsteps move, 88 % when they move and hurry."/></p>

| standing, strongest push survived | mean of 24 directions | weakest direction | strongest direction |
|---|:---:|:---:|:---:|
| ankles | 331 N | 220 N | 440 N |
| ankles, hips | 390 N | 270 N | 520 N |
| **ankles, hips, a step** | **557 N** | **400 N** | **720 N** |

| walking, share of pushes survived | 150 N | 200 N | 250 N | 300 N | 400 N |
|---|:---:|:---:|:---:|:---:|:---:|
| fixed footsteps | 90 % | 60 % | 10 % | 5 % | 0 % |
| footsteps move | 100 % | 88 % | 78 % | 55 % | 32 % |
| **footsteps move and hurry** | **100 %** | **98 %** | **88 %** | **70 %** | **52 %** |

<sub>Standing: 24 directions, the force rises by 10 N until the robot falls. Walking: 40 pushes per cell, from 8 directions at 5 moments of a step.</sub>

It does not take much to save a walk. Here both robots are pushed to the left while the left foot is in the air:

<p align="center"><img src="docs/assets/recovery.png" width="100%" alt="Two walks seen from above, with footsteps, centre of mass, DCM and ZMP. a: with fixed footsteps the DCM leaves the feet after the push, and the robot falls. b: with free footsteps the next foot lands 0.13 s earlier and 3 cm further left, and the robot walks on."/></p>

Without a push, the robot walks with steps of up to 35 cm (0.45 m/s), straight or turning by 10° per step. It sets its feet down within 2.3 cm of the plan
and never needs more than 71 % of what a motor can give.

## Getting started

### 1 · Install

Python 3.10 or 3.11, because PyBullet has no wheels for later versions.

```bash
git clone https://github.com/JerryPlain/TalosWBC.git && cd TalosWBC
pip install -e ".[dev]"
pytest -q
```

### 2 · Push it

```bash
# 500 N to the back. It takes a step. Add --gui to watch
taloswbc stand --push 500 --angle 180

# the same with ankles and hips only. It falls
taloswbc stand --push 500 --angle 180 --use ankle,hip

taloswbc one-leg
taloswbc squat
```

### 3 · Let it walk

```bash
# 16 steps round a bend
taloswbc walk --steps 16 --length 0.25 --turn 14

# a push in mid-stride, and the same with footsteps that must not move
taloswbc walk --push 250 --angle 180 --at 2.35
taloswbc walk --push 250 --angle 180 --at 2.35 --fixed-steps
```

`--save run.npz` writes what was measured: joints, torques, contact forces, centre of mass, ZMP, CMP and DCM.

### 4 · Use it from Python

```python
from taloswbc import experiments
from taloswbc.experiments import Push

run = experiments.stand(Push(force=450, angle=60), strategies=("ankle", "hip", "step"))
print(run.fell, run["dcm"][-1])
```

### 5 · Repeat the measurements

```bash
# about 3,300 simulated pushes; 7 minutes on 64 cores
python scripts/evaluate.py

pip install -e ".[figures]"
python scripts/figures/draw_figures.py
```

## Repository

```text
src/taloswbc/
  model.py         the robot: URDF, soles, home posture
  sim.py           PyBullet: state, contact forces, pushes
  balance.py       ZMP, CMP, DCM and the support polygon
  wbc.py           whole-body control: tasks, weights, contacts, torques
  stand.py         ankle, hip and step strategy; one leg; squat
  footsteps.py     where the feet go, and when
  mpc.py           model predictive control of the DCM and the footsteps
  swing.py         the path of a foot through the air
  walk.py          all of it in one walking controller
  experiments.py   run, push, record
scripts/           measurements, figures, recordings for the demo page
tests/             30 checks, from the formulas to the walking robot
```

## Limits

- **Simulation only.** The controller sees the exact state and the exact model. A real robot needs state estimation and has motors with dynamics of their own.
- **Flat floor.** The footstep planner and the contact detection know nothing else.
- **Sideways, a step adds nothing.** The foot on the side of the fall carries the weight and cannot lift, and the other one must not cross it.
- **The arms do not catch anything.** They only swing. Collisions of the robot with itself are neither avoided nor simulated.
- **The numbers belong to this simulator.** Another contact model gives other limits; the ranking of the strategies is the point.

## Citation

```bibtex
@software{taloswbc,
  author = {Zhou, Shijie},
  title  = {TalosWBC: Whole-Body Control and MPC Walking for a Humanoid Robot},
  year   = {2025},
  url    = {https://github.com/JerryPlain/TalosWBC}
}
```

## License

[MIT](LICENSE). The robot model is installed separately and has a license of its own, and the demo page shows meshes from MuJoCo Menagerie:
see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
