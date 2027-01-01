<div align="center">

# TalosWBC

**Whole-Body Humanoid Control from Push Recovery to One-Leg Squats**

[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11-3776AB?logo=python&logoColor=white)](#1--set-up-the-environment)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](#ros-2)
[![Control](https://img.shields.io/badge/control-TSID%20%2B%20MPC-2f6db0)](#method)
[![Physics](https://img.shields.io/badge/physics-PyBullet%20%7C%20MuJoCo-2a9d8f)](#sim-to-sim-transfer-to-mujoco)
[![Tests](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml/badge.svg)](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

<a href="https://jerryplain.github.io/TalosWBC/"><img src="docs/assets/film.webp" width="100%" alt="Twelve TALOS robots in a circle are pushed outwards with 400 to 600 N and stay on their feet. One robot is pushed several times in a row. Two robots are pushed with 500 N from the front: the one that may not take a step falls, the other one stays up. The robot squats on one leg while a hand draws circles, walks, is pushed from the side, walks round a bend, and waves."/></a>

**[Interactive demo](https://jerryplain.github.io/TalosWBC/)** · **[Explained video](https://jerryplain.github.io/TalosWBC/#video)** · **[Method in detail](docs/method.md)**

[Motivation](#motivation) · [Method](#method) · [Results](#results) · [Limitations](#limitations) · [Getting started](#getting-started) · [ROS 2](#ros-2) · [Transfer to the real robot](#transfer-to-the-real-robot)

</div>

TalosWBC is a controller for the humanoid robot TALOS, which weighs 90 kg and has 30 actuated joints. With it, the robot walks, squats on one leg, uses its hands
and recovers from pushes, so far in simulation only. All joint torques are computed from the physics of the robot, and nothing is learned from data.

The difficult part is balance, because a humanoid is a tall body on two small soles. After a push it can shift the pressure under its soles, turn its upper body, or
take a step. This project combines the three reactions and measures how much each of them helps.

- **Standing.** With its ankles alone, the robot survives short pushes of 332 N on average. With its hips and a step as well, it survives 539 N.
- **Walking.** When the robot is pushed with 250 N at 0.8 m/s, it stays up in 82 % of the cases if the controller may move the next footsteps, and in 8 % if they are
  fixed.
- **Second simulator.** Both results also hold in the physics engine MuJoCo, for which nothing was tuned.

## What the robot can do

<p align="center"><img src="docs/assets/motions.png" width="100%" alt="a: on one leg, the robot squats 18 cm deep while a hand draws circles. b: a squat on both legs, 30 cm down and up again. c: a walk at 0.8 m/s with a push of 250 N from the side; the next footsteps and the planned path of the balance are drawn on the floor."/></p>

The robot walks forward at 0.8 m/s, and it can also walk backwards, sideways and round bends. It squats 30 cm deep on both legs. On one leg it squats 18 cm deep
while a hand draws circles 40 cm across. Commands can arrive at any time, because the controller finishes one motion before it begins the next.

## Motivation

The floor can push back only where the soles touch it. The resulting force therefore always acts inside the *support polygon*, the area under and between the feet,
which is small because the soles measure only 20 by 12 cm. If a push moves the body too far towards the edge of this area, the ankles can no longer bring it back,
however strong they are. The robot then has to turn its upper body or take a step, and it has to be quick, because a body that tips over falls faster and faster.

The arms and the legs also influence each other. A hand that reaches forward, for example, shifts the centre of mass. The torques of all joints are therefore computed
together, which is called *whole-body control*.

## Method

<p align="center"><img src="docs/assets/pipeline.png" width="100%" alt="Pipeline in five parts. a: a push of 250 N moves the point where the robot is falling to, the DCM, away from the point where the floor pushes back, the ZMP. b: model predictive control plans the ZMP and moves the next footsteps. c: a quadratic program weighs seven tasks and computes the torques of 30 joints. d: the three strategies of the standing robot, ankles, hips and a step. e: the variants that are compared."></p>

<sub>The controller measures where the robot is falling to (a), plans the balance and the next footsteps (b) and computes the torques of all joints (c). The standing robot has three strategies (d). The variants (e) show what the parts are worth.</sub>

<details>
<summary>What each part of the figure shows</summary>
<br>

The robot walks at 0.8 m/s and is pushed to the left with 250 N for 0.1 s. Parts (a) to (c) show the recorded values 0.3 s after the push begins.

- **(a)** For the plan, the robot is treated as one mass at a constant height *h*. The zero-moment point *p* (ZMP) is where the floor pushes back, and the divergent component of motion *ξ* (DCM) is where the robot is falling to. Here *c* is the centre of mass and *g* is gravity.
- **(b)** The model predictive control (MPC) chooses the ZMPs *p<sub>k</sub>* of the next 30 intervals of 0.05 s and the shifts Δ<sub>*j*</sub> of the footsteps that can still be moved. The cost terms say what each of them is for, and *f<sub>k</sub>* is the middle of the foot that carries the robot. The next footsteps move 17 to 20 cm to the left.
- **(c)** The quadratic program (QP) finds accelerations *v̇* and contact forces *λ* that fulfil the tasks of the whole body as well as possible, and the torques *τ* follow from them. The bars of the weights are on a logarithmic scale. The equations of motion, the friction cones 𝒦 and the torque limits are constraints. The right leg carries the robot, so its joints work hardest.
- **(d)** When the robot stands, it first uses only its ankles, which keep the ZMP inside the soles. If that is not enough, the hips turn the upper body, and the force acts as if the floor pushed from further ahead (CMP). If the DCM still comes closer than 1 cm to the edge of the soles, the robot takes a step. The curves show recorded pushes ahead with 200, 250 and 500 N, and grey is the area of the soles that carry the robot.
- **(e)** The variants change where and when the next foot lands, what the joints receive, and the physics engine.

</details>

The sections below follow the figure with one example, a robot that walks at 0.8 m/s and is pushed to the left with 250 N. The parts of the controller use
[published methods](docs/method.md#reading), and [docs/method.md](docs/method.md) explains the formulas and parameters.

### (a) Where the robot falls to

To plan ahead, the controller uses a simpler model than the whole robot with its 30 joints. It treats the robot as a single mass at a constant height, which is called
the *linear inverted pendulum model* (LIPM). Two points on the floor then describe the balance:

- The *zero-moment point* (ZMP) is where the floor pushes back. The robot can shift it by changing the pressure under its soles, but only inside the support polygon.
- The *divergent component of motion* (DCM), also called the capture point, is where the robot is falling to. It is the centre of mass plus its speed times
  $\sqrt{h/g}$, where $h$ is its height and $g$ is gravity.

The DCM moves away from the ZMP, and the distance between them doubles about every 0.2 s. To stop a fall, the controller has to place the ZMP even further out than the
DCM, which drives the DCM back. In the example, the push gives the body a speed to the left, so the DCM moves to the left, too.

### (b) Planning the balance and the footsteps

A walking robot mostly stands on one foot, and after a push it is often not enough to shift the ZMP under this foot. The next foot has to land in the right place. Since
a step takes half a second, this has to be planned ahead.

*Model predictive control* (MPC) does this 50 times a second. It predicts the DCM for the next 1.5 s and solves a small optimization problem. The solution says where the
ZMP should be and how far the next footsteps should move, so that the ZMP stays under the soles and the walk can go on afterwards. In the example, the next footsteps
move 17 to 20 cm to the left, and the robot walks on. If the footsteps are fixed, it falls 1.1 s after the push.

### (c) Torques for all joints

The plan describes one mass and two feet, but the robot needs a torque for each of its 30 joints. Several goals also need the same joints. When the robot squats on one
leg and draws a circle, for example, its centre of mass has to stay above the foot while the hand moves.

Each goal is therefore a *task* with a weight, which sets its priority. The standing foot has the highest weight, followed by the centre of mass. A *quadratic program*
(QP) finds the accelerations and contact forces that fulfil all tasks as well as possible, 1,000 times a second, and the torques follow from them. The equations of
motion, the friction of the floor and the torque limits are constraints, so they hold in every solution. The QP is built with
[TSID](https://github.com/stack-of-tasks/tsid) (Task Space Inverse Dynamics).

### (d) Standing: ankles, hips and a step

When the robot stands, the controller has three strategies to bring the DCM back. People use the same ones when they are pushed. The ankles are always in use, and the
next strategy is added when the ones before are no longer enough.

| strategy | what the robot does | when it is no longer enough |
|---|---|---|
| ankles | It shifts the pressure under its feet, and with it the ZMP, against the fall. | when the ZMP reaches the edge of the soles |
| hips | It also turns the upper body and the arms quickly. The reaction to this rotation pushes the centre of mass back. | when the DCM comes closer than 1 cm to the edge of the soles |
| step | It also puts a foot where the robot is falling to. | when the foot cannot get there in time |

### (e) Variants

To see what the parts are worth, we repeated the tests with one part changed at a time. The footsteps are fixed, moved, or moved and also landed earlier, which is
called *hurry* in the tables. The joints receive torques or positions. All tests run in PyBullet and in MuJoCo.

## Results

<p align="center"><img src="docs/assets/results.png" width="100%" alt="Results in eight parts. a, b: after a push of 250 N the robot falls with fixed footsteps and walks on with moved ones. c, d: of 280 pushes while walking, 56 are survived with fixed and 206 with moved footsteps in PyBullet, 55 and 200 in MuJoCo. e: strongest push survived while standing, 332 N with the ankles, 389 N with the hips and 539 N with a step. f: torques against positions. g: six pushes in a row. h: errors that the walk tolerates."></p>

<sub>Pushes while walking (a to d) and while standing (e to g), and the errors that the walk tolerates (h).</sub>

<details>
<summary>What each part of the figure shows</summary>
<br>

- **(a)** TALOS walks at 0.8 m/s and is pushed to the left with 250 N for 0.1 s. The orange arrow leads from the centre of mass *c* to the point above the DCM *ξ*, which is where the robot is falling to. With fixed footsteps, *ξ* runs away to the side (red path) and the robot falls. With moved footsteps, *ξ* stays near the feet (orange path) and the robot walks on.
- **(b)** How far this push moves the DCM to the side, compared with the same walk without a push.
- **(c)** Share of 40 pushes survived for each force. Solid lines are from PyBullet and dashed lines from MuJoCo, where nothing was tuned.
- **(d)** The same pushes one by one. Seen from above, the place of a dot shows in which direction and how strongly the robot was pushed, from 100 N on the inner circle to 400 N on the outer one. Five dots side by side are the same push at five moments of a step, and the robot fell after the red ones. Landing the foot earlier helps in PyBullet, but MuJoCo does not confirm this.
- **(e)** Strongest push that the standing robot survives in each of 24 directions, with the means in PyBullet beside it. A step helps most against pushes ahead and back, and adds nothing sideways.
- **(f)** The same test in 8 directions with torques or positions as commands for the joints. The bars are from PyBullet and the circles from MuJoCo. With positions, the hips and a step bring no gain.
- **(g)** Number of random sequences of six pushes, out of 24, that the standing robot survives with a pause of 3.2 or 4.0 s between the pushes.
- **(h)** The largest error of each kind with which a walk without a push stays within 10 cm of its footsteps in PyBullet. Only one error acts at a time.

</details>

A push acts on the chest for 0.1 s. With 250 N, it makes the whole robot 28 cm/s faster. If not stated otherwise, the numbers are from PyBullet.

### Standing

| standing, strongest push survived | mean of 24 directions | weakest direction | strongest direction |
|---|:---:|:---:|:---:|
| ankles | 332 N | 230 N | 440 N |
| ankles, hips | 389 N | 290 N | 510 N |
| **ankles, hips, a step** | **539 N** | **400 N** | **670 N** |

<sub>24 directions. The force rises by 10 N until the robot falls.</sub>

A step more than doubles the limit for pushes forward and back. Sideways it adds nothing, because the foot on the side of the fall carries the weight and cannot be
lifted, and the other foot must not cross it. If the joints receive positions instead of torques, the hips and a step
[bring no gain](docs/results.md#torques-or-joint-positions).

### Walking

| walking at 0.8 m/s, share of pushes survived | 100 N | 150 N | 200 N | 250 N | 300 N | 400 N |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| fixed footsteps | 72 % | 38 % | 20 % | 8 % | 2 % | 0 % |
| **footsteps move** | **100 %** | **100 %** | **90 %** | **82 %** | **62 %** | **35 %** |
| footsteps move and hurry | 100 % | 100 % | 95 % | 90 % | 70 % | 48 % |

<sub>40 pushes per cell, from 8 directions at 5 moments of a step.</sub>

With fixed footsteps, most pushes of 150 N already make the robot fall. If the footsteps may move, it survives all of them. Over all 280 pushes, moving the footsteps
prevents 150 falls and causes none. Further tests, for example with several pushes in a row, are described in [docs/results.md](docs/results.md).

### Sim-to-sim transfer to MuJoCo

Every simulator computes contact and friction in its own way, and a controller that was tuned in one of them may depend on such details. We therefore repeated the same
pushes in MuJoCo, with the same controller and the same gains. This is a cheap check before a test on a real robot, but it does not replace one.

| | PyBullet | MuJoCo |
|---|:---:|:---:|
| standing, strongest push: ankles / and hips / and a step | 332 / 389 / 539 N | 330 / 389 / 525 N |
| directions in which each further strategy helps, or costs nothing | 24 of 24 | 24 of 24 |
| walking, pushes of 100 to 400 N survived with fixed footsteps | 56 of 280 | 55 of 280 |
| when the footsteps may move | **206 of 280** | **200 of 280** |
| &emsp;falls that moving them prevents / causes | 150 / 0 | 145 / 0 |
| when they may also hurry | 223 of 280 | 200 of 280 |
| &emsp;falls that hurrying prevents / causes on top | 25 / 8 | 19 / 19 |

Two results hold in both engines. Each of the three strategies adds to the one before, and a footstep has to move to where the robot is falling. A stiffer floor and half
the time step do not change this either.

Landing the foot earlier is not confirmed. In PyBullet it looks like a clear gain (sign test, p = 0.005), but in MuJoCo it prevents as many falls as it causes
([details](docs/results.md#landing-the-foot-earlier)).

## Limitations

- The controller has only been tested in simulation, where it knows the exact state and the exact model of the robot. The two physics engines agree on the order of
  the strategies and nearly on the limits, but not on everything.
- The footstep planner and the contact detection only know a flat floor.
- Against a push from the side, taking a step adds nothing.
- The hands move to a point, but their orientation is free, and they do not grasp. Collisions of the robot with itself are neither avoided nor simulated.
- The controller does not know the joint limits. In the hardest pushes that the robot survives, a leg joint is at its stop.

## Getting started

Linux and Python 3.10 or 3.11 are required (PyBullet has no wheels for later versions), but no GPU. Steps 1 to 5 work without ROS.

### 1 · Set up the environment

```bash
git clone https://github.com/JerryPlain/TalosWBC.git
cd TalosWBC

conda create -n taloswbc python=3.10      # or: python3.10 -m venv .venv
conda activate taloswbc                   #     source .venv/bin/activate

python -m pip install --upgrade pip       # the pip of Ubuntu 22.04 is too old for this package
pip install -e ".[dev,mujoco]"            # mujoco: the second physics engine
```

This takes about a minute. The robot model comes with the packages.

### 2 · Check that it works

```bash
pytest -q -n auto
```

The 51 tests need a few minutes of computing, spread over all cores. The last line has to say `51 passed`.

### 3 · See every motion

Each command simulates one motion and prints what happened, which takes about as long as the motion itself. Add `--gui` to watch, and `--engine mujoco` for the second
physics engine, in which all of these motions end in the same way.

| command | what you should see |
|---|---|
| `taloswbc tour` | all motions in 37 s: one leg, squat, walk with a push, bend, sideways, wave |
| `taloswbc one-leg` | two squats of 18 cm on the right leg while the right hand draws circles |
| `taloswbc squat` | 30 cm down and up |
| `taloswbc walk` | 10 steps of 40 cm; the robot walks 3.2 m |
| `taloswbc walk --steps 22 --length 0.3 --turn 14` | a walk round a bend |
| `taloswbc stand --push 250 --use ankle` | **the robot falls**, because the push is too strong for the ankles |
| `taloswbc stand --push 250` | the robot also uses its hips and stays up |
| `taloswbc stand --push 500 --angle 180 --use ankle,hip` | **the robot falls**, because the push is too strong for the hips |
| `taloswbc stand --push 500 --angle 180` | the robot takes steps back and stays up |
| `taloswbc barrage` | six pushes of up to 600 N from all sides, one every 3.2 s; the robot stays up |
| `taloswbc walk --push 250 --angle 180 --at 1.95 --fixed-steps` | **the robot falls** |
| `taloswbc walk --push 250 --angle 180 --at 1.95` | the robot is thrown back and walks on |

A run without `--gui` ends like this:

```text
$ taloswbc walk
walk: the robot is on its feet after 7.3 s
  walked 3.20 m; footsteps moved by up to 3.2 cm
  height of the centre of mass: 0.840 to 0.877 m
  highest torque: 92 % of the limit, in leg_left_3_joint
```

`--angle` is the direction in which the push goes: 0 is ahead, 90 to the left and 180 back. `--save run.npz` writes the joints, torques, contact forces, centre of
mass, ZMP, DCM and [CMP](docs/method.md#three-points-on-the-floor) to a file. From Python:

```python
from taloswbc import experiments
from taloswbc.experiments import Push

run = experiments.stand(Push(force=450, angle=60), strategies=("ankle", "hip", "step"))
print(run.fell, run["dcm"][-1])
```

### 4 · Repeat the measurements

The measurements on this page come from [`scripts/evaluate.py`](scripts/evaluate.py), which writes [`docs/data/results.json`](docs/data/results.json).

| command | what it measures | with 96 processes |
|---|---|:---:|
| `python scripts/evaluate.py standing` | strongest push, 24 directions, 3 sets of strategies | 4 min |
| `python scripts/evaluate.py barrage` | six pushes in a row, 24 random sequences, 4 forces, 2 pauses | 1 min |
| `python scripts/evaluate.py walking` | 280 pushes in mid-stride: footsteps fixed, moving, moving and hurrying, and hurrying at full height | 1 min |
| `python scripts/evaluate.py nominal` | speed, accuracy and torques without a push | 10 s |
| `python scripts/evaluate.py interfaces` | torques compared with positions | 5 min |
| `python scripts/evaluate.py reality` | how much delay, noise, weakness, load and slip the walk tolerates | 10 s |

These commands repeat all of them, also in MuJoCo and with a changed physics:

```bash
python scripts/evaluate.py                     # everything in PyBullet; --jobs 4 leaves some cores free
python scripts/evaluate.py --engine mujoco     # everything in MuJoCo
python scripts/evaluate.py standing walking --engine mujoco --setting stiff-floor     # or half-timestep
```

Everything in PyBullet takes about 7 core-hours. On 8 cores, this is some 55 minutes. The results from MuJoCo go to
[`docs/data/results_mujoco.json`](docs/data/results_mujoco.json).

### 5 · Draw the figures, the film and the demo page

```bash
pip install -e ".[figures]"
playwright install chromium                           # draws the robot

python scripts/figures/draw_figures.py                # docs/assets/*.png, *.pdf
python scripts/paper_figures/draw.py                  # docs/assets/pipeline.* and results.*, needs lualatex
python scripts/export_demo.py pushes walks shoves     # recordings of the robot
python scripts/figures/render_film.py                 # docs/assets/film.webp
python -m http.server -d docs 8000                    # demo page: localhost:8000
```

Only the pictures of RViz are not made by a script. They are recordings of the screen.

### 6 · Run it with ROS 2

With Docker, nothing else has to be installed. The first build takes some minutes.

```bash
docker build -f ros2/Dockerfile -t taloswbc .

xhost +local:docker                            # lets RViz open a window
docker run -it --rm --name taloswbc -e DISPLAY -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix taloswbc
```

On Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop`), it runs without Docker:

```bash
conda deactivate                               # ROS uses the Python of the system
python3 -m pip install --user --upgrade pip
python3 -m pip install --user .

mkdir -p ~/talos_ws/src
ln -s "$PWD"/ros2/taloswbc_* ~/talos_ws/src/
cd ~/talos_ws && source /opt/ros/humble/setup.bash
colcon build && source install/setup.bash

ros2 launch taloswbc_ros talos.launch.py       # RViz opens: drag the golden balls
```

| launch option | effect |
|---|---|
| `tour:=true` | plays all motions, again and again |
| `rviz:=false` | runs without a window |
| `gui:=true` | opens the window of PyBullet as well |
| `real_time:=false` | runs as fast as the computer can |
| `rate:=1000` | rate of the fast loop: 250, 500 or 1000 Hz |

Commands can be sent from a second terminal (with Docker: `docker exec -it taloswbc bash`):

```bash
# walk round a bend, take a push from the right, stop
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"
ros2 topic pub --once /push geometry_msgs/msg/Vector3 "{y: 200.0}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# stand on the right leg, go down, put the right hand somewhere
ros2 topic pub --once /stance std_msgs/msg/String "{data: right}"
ros2 topic pub --once /squat std_msgs/msg/Float64 "{data: 0.15}"
ros2 topic pub --once /right_hand_goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.45, y: -0.2, z: 1.2}}}"

ros2 run teleop_twist_keyboard teleop_twist_keyboard   # or use the keyboard
ros2 topic hz /robot_state                             # 500 Hz
```

The six tests of the nodes drive the robot over topics only:

```bash
python3 -m pytest -q src/taloswbc_ros/test     # in the workspace
```

## ROS 2

The simulator and the controller can run as two separate ROS 2 nodes, which only exchange messages.

<p align="center"><img src="docs/assets/ros.png" width="100%" alt="The nodes and their topics. The simulator sends /robot_state to the controller, and the controller answers with /joint_torques, 500 times a second and in step. The cockpit in RViz or the tour sends the commands. RViz shows the robot at 100 Hz, and the balance markers and foot wrenches at 25 Hz."/></p>

Messages can arrive late, so the two nodes run in step. The simulator sends the complete state with a time stamp, the controller answers with 30 torques that carry the
same stamp, and only then does the simulation move on by 2 ms. A slow computer therefore makes the robot slower, but not less stable. The run over ROS gives
[exactly the same numbers](ros2/taloswbc_ros/test/test_loop.py) as the run in one process.

<table>
<tr>
<td width="50%"><img src="docs/assets/rviz.webp" width="100%" alt="RViz: the mouse drags a golden ball in front of the robot, and its right hand follows on a curved path"/></td>
<td>

RViz, the viewer of ROS, shows the robot, its DCM and ZMP, the next footsteps, and the force under each foot.

When a golden ball is dragged with the mouse, the hand on this side follows it. A right-click on the blue ball above the head opens a menu with the other commands.

</td>
</tr>
</table>

The commands are ordinary topics, so a keyboard, a joystick or another planner can send them, too:

| topic | type | meaning |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | walk: ahead and to the left [m/s], turn [rad/s]; zero means stop |
| `/stance` | `std_msgs/String` | `left`, `right` or `both`: stand on this foot |
| `/squat` | `std_msgs/Float64` | lower the centre of mass by so many metres, up to 0.30 |
| `/left_hand_goal`, `/right_hand_goal` | `geometry_msgs/PoseStamped` | a point for the hand, in `base_footprint` or `world`; an empty frame lets it go |
| `/push` | `geometry_msgs/Vector3` | push the chest with this force [N] for 0.1 s |
| `/reset` | service, `std_srvs/Empty` | begin again |
| `/robot_state` | [`RobotState`](ros2/taloswbc_msgs/msg/RobotState.msg) | simulator to controller, 500 Hz |
| `/joint_torques` | [`JointTorques`](ros2/taloswbc_msgs/msg/JointTorques.msg) | controller to simulator, 500 Hz |

## Transfer to the real robot

The controller has not been on a real robot. In simulation its task is easier, because it knows the exact state of the body, every torque arrives at once and as
commanded, and the masses are those of the model.

To see which of these differences matter most, [`reality.py`](src/taloswbc/reality.py) adds one error at a time between the controller and the robot. The curves show
how far the footsteps get from the plan in a walk at 0.8 m/s. In the red areas it is more than 10 cm, or the robot falls.

<p align="center"><img src="docs/assets/reality.png" width="100%" alt="How far the footsteps get from the plan with a delay, with lost torque, with extra load on the chest, with noise on the velocities, and with less friction. The limits are in docs/real-robot.md."/></p>

The accuracy of the torques matters most, because the walk tolerates a loss of 8 % of the torque, but not of 10 %. The delay from the measurement to the torque comes
next, with a limit between 8 and 10 ms. Several errors at once will leave less room than these single ones.

Before a test on the robot, these parts would have to be added:

1. a state estimator for the pose and velocity of the body
2. joints that deliver the commanded torque, with errors well below 8 %
3. a model with the measured masses of this particular robot
4. constraints in the QP for the joint limits and against collisions of the robot with itself
5. a real-time implementation in C++, because the QP in Python is not always solved in time
6. a separate safety monitor, which brings the robot down softly

In the ROS 2 setup, a bridge to the hardware would replace the simulator. [docs/real-robot.md](docs/real-robot.md) describes these parts, the limits for all errors, and
the order of the tests on the robot.

## Repository

The code consists of about 2,300 lines of Python, and 550 more for ROS 2.

```text
src/taloswbc/
  model.py         the robot: URDF, soles, home posture
  sim.py           PyBullet: state, contact forces, pushes
  sim_mujoco.py    the same in MuJoCo
  balance.py       ZMP, CMP, DCM and the support polygon
  wbc.py           whole-body control: tasks, weights, contacts, torques
  stand.py         ankle, hip and step strategy; one leg
  footsteps.py     where the feet go, and when
  mpc.py           model predictive control of the DCM and the footsteps
  swing.py         smooth paths for feet and hands
  walk.py          the walking controller, which combines the parts above
  pilot.py         one controller for all motions, driven by commands
  tour.py          the commands of the tour
  reality.py       delay, noise, weak motors, ...
  experiments.py   run, push, record
ros2/
  taloswbc_msgs/   RobotState and JointTorques
  taloswbc_ros/    the nodes, the launch file, the RViz layout, their tests
  Dockerfile       ROS 2 Humble with all of it
scripts/           measurements, figures, film, recordings for the demo page
tests/             51 tests, from the formulas to the walking robot, in both engines
docs/              method, further results, transfer to the real robot, demo page
```

## Citation

```bibtex
@software{taloswbc,
  author = {Zhou, Shijie},
  title  = {TalosWBC: Whole-Body Humanoid Control from Push Recovery to One-Leg Squats},
  year   = {2025},
  url    = {https://github.com/JerryPlain/TalosWBC}
}
```

## License

[MIT](LICENSE). The robot model is installed separately and has a license of its own, and the demo page shows meshes from MuJoCo Menagerie:
see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
