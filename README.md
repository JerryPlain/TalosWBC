<div align="center">

# TalosWBC

**Whole-Body Humanoid Control from Push Recovery to One-Leg Squats**

[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11-3776AB?logo=python&logoColor=white)](#1--set-up-the-environment)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](#ros-2)
[![Control](https://img.shields.io/badge/control-TSID%20%2B%20MPC-2f6db0)](#how-it-works)
[![Physics](https://img.shields.io/badge/physics-PyBullet%20%7C%20MuJoCo-2a9d8f)](#sim-to-sim-transfer-the-same-controller-in-mujoco)
[![Tests](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml/badge.svg)](https://github.com/JerryPlain/TalosWBC/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

<a href="https://jerryplain.github.io/TalosWBC/"><img src="docs/assets/film.webp" width="100%" alt="Twelve TALOS robots in a circle are pushed outwards at the same moment with 400 to 600 N, and all of them stay on their feet. Then one robot takes push after push from its right side, from the front and from behind. Two robots take 500 N from the front: the one that is not allowed to take a step falls, the one that takes a step stays up. The robot squats on one leg while its right hand draws circles in the air, walks at 0.8 m/s and takes a push of 250 N from the side, walks round a bend, and waves."/></a>

**[Interactive demo](https://jerryplain.github.io/TalosWBC/)** · **[Explained video](https://jerryplain.github.io/TalosWBC/#video)** · **[Method in detail](docs/method.md)**

[What it can do](#what-it-can-do) · [How it works](#how-it-works) · [ROS 2](#ros-2) · [Results](#results) · [Reproduce it step by step](#reproduce-it-step-by-step) · [Towards the real robot](#future-work-from-simulation-to-the-real-robot)

</div>

A humanoid is a tall body on two small soles. The floor can push back only inside their outline, so standing is already a control problem, and walking
means to fall on purpose and to catch the fall with the next step.

TalosWBC makes TALOS, a 90 kg humanoid with 30 actuated joints, balance, squat, reach, walk and take pushes, in simulation and with joint torques only.
Nothing is learned: every torque comes out of two small optimization problems that are built from the physics of the robot.

## What it can do

<p align="center"><img src="docs/assets/motions.png" width="100%" alt="a: on one leg, the robot squats 18 cm deep while a hand draws circles. b: a squat, 30 cm down and up again. c: a walk at 0.8 m/s with a push of 250 N from the side in mid-stride; the next footsteps and the planned path of the balance are drawn on the floor."/></p>

- **One controller for everything.** Walk at this speed, stand on that leg, go down, put a hand there: commands come at any time and in any order, and the
  robot finishes one thing before it begins the next.
- **Hands and legs at the same time.** It squats on one leg while a hand draws circles 40 cm across.
- **It walks at 0.8 m/s**, and also back, sideways and round bends. The footsteps follow the speed that is asked for, and it can change at any time.
- **It takes hard pushes from every side.** It shifts the pressure under its feet, throws its upper body, or takes a step, and it escalates by itself.
  Standing, it survives 400 N from any direction and up to 670 N from the best one.
- **It speaks ROS 2.** Simulator and controller are separate nodes. Drag a ball in RViz, and the hand follows.
- **Small, and measured.** About 2,300 lines of Python and 550 more for ROS 2. Every ability has been switched on and off against thousands of pushes,
  in two physics engines.

## How it works

<p align="center"><img src="docs/assets/overview.png" width="100%" alt="Three stages. a: footsteps for the speed asked for, moved when the balance needs it. b: balance, 50 times a second: a path for the DCM that the feet can support. c: the whole body, 1000 times a second: tasks with weights, from the standing feet, the centre of mass, the foot in the air and the hands down to the posture, while physics, friction and torque limits always hold. The result is 30 torques for the robot, and the measured state goes back to b and c."/></p>

**a · Footsteps.** A speed becomes a plan: where every foot lands, and when. The plan is made again with every step and always ends at rest, so the robot
can stop even if no command ever comes again.

**b · Balance.** What decides is the *divergent component of motion* (DCM), also called the capture point: the centre of mass plus its speed times
$\sqrt{h/g}$. That is where the robot is falling to. It runs away from the *zero-moment point* (ZMP), the point in the soles where the floor pushes back.
A model predictive controller looks 1.5 s ahead and chooses the ZMP, and how far the next footsteps move. After a push it may also land the foot
earlier, which [turned out to be worth little](#sim-to-sim-transfer-the-same-controller-in-mujoco).

**c · Whole body.** The [TSID](https://github.com/stack-of-tasks/tsid) library turns the tasks into one quadratic program over the accelerations of all joints
and the contact forces. Tasks compete by weight. The equations of motion, friction cones and torque limits do not compete, they hold.

While the robot stands, three strategies do the job of stage b. People do the same when they are pushed on the bus:

| | what it does | where it ends |
|---|---|---|
| **Ankles** | shift the pressure under the feet against the fall | at the edge of the soles |
| **Hips** | throw the upper body and the arms around; turning them pushes the centre of mass back | when the body cannot bend further |
| **A step** | put a foot to where the robot is falling | when the foot cannot get there in time |

[docs/method.md](docs/method.md) has the formulas, the parameters, and the reasons behind them.

## ROS 2

The same controller also runs as a ROS 2 node, next to a node for the robot. They share nothing but messages.

<p align="center"><img src="docs/assets/ros.png" width="100%" alt="The nodes and their topics. The simulator sends /robot_state to the controller, and the controller answers with /joint_torques, 500 times a second and in step. The cockpit in RViz or the tour sends commands to the controller: /cmd_vel, /left_hand_goal, /right_hand_goal, /stance and /squat, and /push to the simulator. RViz shows the joints and links at 100 Hz, and the balance markers and foot wrenches at 25 Hz."/></p>

<table>
<tr>
<td width="50%"><img src="docs/assets/rviz.webp" width="100%" alt="RViz: the mouse drags a golden ball in front of the robot, and its right hand follows on a curved path"/></td>
<td>

**Drag the ball, and the hand follows.** The mouse in RViz moves the goal, `cockpit` sends it, `controller` turns it into torques, `simulator` moves the
robot, and RViz shows the result.

**Right-click the blue ball** above the head for everything else: walk, stand on one leg, squat, push.

RViz also shows what the controller sees: DCM, ZMP and CMP, the outline of the feet, the next footsteps, and the force under each foot.

</td>
</tr>
</table>

**The fast loop runs in step.** `simulator` publishes one complete state: base, joints and foot forces, all with the same time stamp. `controller` answers
with 30 torques that carry the stamp of the state they belong to. Only then does the simulation move on, by 2 ms. So every torque acts on exactly
the state it was computed for, and a slow computer makes the robot slower, but never less stable. The run over ROS and the run in one process give the same numbers, down to the
last bit, and [a test](ros2/taloswbc_ros/test/test_loop.py) checks this.

**Commands are ordinary topics**, so a keyboard, a joystick or your own planner can send them:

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

[Step 6](#6--run-it-with-ros-2) shows how to start it.

## Results

A push acts on the chest for 0.1 s: 250 N make the whole robot 28 cm/s faster.

<p align="center"><img src="docs/assets/limits.png" width="100%" alt="Left: the strongest push that the standing robot survives, by direction. With ankles 332 N on average, with ankles and hips 389 N, with ankles, hips and a step 539 N. Forward and back a step more than doubles the limit, sideways it adds nothing. Right: share of pushes survived while walking, from 100 to 400 N. At 250 N: 8 % with fixed footsteps, 82 % when footsteps move, 90 % when they move and hurry. Dashed lines show the same in MuJoCo. They agree, except for the hurried footsteps, which are no better there than those that only move."/></p>

| standing, strongest push survived | mean of 24 directions | weakest direction | strongest direction |
|---|:---:|:---:|:---:|
| ankles | 332 N | 230 N | 440 N |
| ankles, hips | 389 N | 290 N | 510 N |
| **ankles, hips, a step** | **539 N** | **400 N** | **670 N** |

| walking at 0.8 m/s, share of pushes survived | 100 N | 150 N | 200 N | 250 N | 300 N | 400 N |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| fixed footsteps | 72 % | 38 % | 20 % | 8 % | 2 % | 0 % |
| **footsteps move** | **100 %** | **100 %** | **90 %** | **82 %** | **62 %** | **35 %** |
| footsteps move and hurry | 100 % | 100 % | 95 % | 90 % | 70 % | 48 % |

<sub>Standing: 24 directions, the force rises by 10 N until the robot falls. Walking: 40 pushes per cell, from 8 directions at 5 moments of a step.
In PyBullet; the dashed lines are the same in MuJoCo.</sub>

### Sim-to-sim transfer: the same controller in MuJoCo

Every simulator computes contact and friction in its own way, and a controller that is tuned in one of them may live on its habits. So the same robot takes the
same pushes in MuJoCo, with the same controller and the same gains. Nothing was tuned for it. What holds in both is a property of the controller; what holds in one
only may be an accident of that simulator. This is a cheap check before a real robot, and no replacement for it.

| | PyBullet | MuJoCo |
|---|:---:|:---:|
| standing, strongest push: ankles / and hips / and a step | 332 / 389 / 539 N | 330 / 389 / 525 N |
| directions in which each further strategy helps, or costs nothing | 24 of 24 | 24 of 24 |
| walking, pushes of 100 to 400 N survived with fixed footsteps | 56 of 280 | 55 of 280 |
| when the footsteps may move | **206 of 280** | **200 of 280** |
| &emsp;falls that moving them prevents / causes | 150 / 0 | 145 / 0 |
| when they may also hurry | 223 of 280 | 200 of 280 |
| &emsp;falls that hurrying prevents / causes on top | 25 / 8 | 19 / 19 |

**What holds in both:** the order of the three strategies, and that a footstep has to move to where the robot is falling. A stiffer floor and half the time
step do not change that either.

**What does not:** landing the foot earlier. In PyBullet alone it looks like a clear gain (sign test, p = 0.005). In MuJoCo it prevents as many falls as it
causes. A part of the reason is in the controller: a step that is hurried right after lift-off stays low, and four in ten shortened steps rise by less than
1.5 cm instead of 6. But with the full height (`WalkConfig(tall=True)`), hurrying gains nothing reliable in either engine: 21 falls prevented and 15 caused in
PyBullet, 19 and 19 in MuJoCo. So the step that saves the robot is the one that goes to the right place, not the one that comes early.

Without a push, all motions of [step 3](#3--see-every-motion) end the same way in both, the ones that should fall included.
<sub>[All numbers](docs/data/results_mujoco.json), measured by `python scripts/evaluate.py --engine mujoco`.</sub>

**Push after push.** The robot stands and takes six pushes in a row, each from a random direction, in 24 different sequences. With 4 s between them it
survives 431 of 432 pushes of 300 to 400 N. With 3.2 s it is 409 of 416, because the next push may arrive before the robot has recovered from the last one.
At 450 N about every fifth push knocks it over, nearly always one from the side.

**It does not take much to save a walk.** Both robots are pushed to the left while the left foot is in the air. One puts its foot down where it had planned
to, and falls two steps later. The other lands 0.04 s earlier and 3 cm further left:

<p align="center"><img src="docs/assets/recovery.png" width="100%" alt="Two walks seen from above, with footsteps, centre of mass, DCM and ZMP. a: with fixed footsteps the DCM leaves the feet after the push, and the robot falls. b: with free footsteps the next foot lands 0.04 s earlier and 3 cm further left, and the robot walks on."/></p>

**Accuracy.** Without a push, the feet land within 4.1 cm of the plan at 0.8 m/s, and within 1.6 cm at 0.4 m/s. At 0.8 m/s no motor needs more than 94 % of
what it can give. Steps of 45 cm (0.9 m/s) reach the torque limit of the hips, and steps of 50 cm fail.

**Torques or positions?** Many robots take joint positions instead of torques. For this comparison the accelerations of stage c are integrated, and position
motors follow them. Standing on the ankles, this is as good (10 % weaker in MuJoCo). The hips and a step gain nothing from it, because they need forces, not
postures. And
a walk with steps of 25 cm falls, where torques carry steps of 45 cm:

| strongest push survived, mean of 8 directions | torques | positions | positions, motors without a torque limit |
|---|:---:|:---:|:---:|
| ankles | 321 N | 316 N | 341 N |
| ankles, hips, a step | **505 N** | 310 N | 399 N |

## Reproduce it step by step

You need Linux and Python 3.10 or 3.11 (PyBullet has no wheels for later versions), and no GPU. Steps 1 to 5 work without ROS.

### 1 · Set up the environment

```bash
git clone https://github.com/JerryPlain/TalosWBC.git
cd TalosWBC

conda create -n taloswbc python=3.10      # or: python3.10 -m venv .venv
conda activate taloswbc                   #     source .venv/bin/activate

python -m pip install --upgrade pip       # the pip of Ubuntu 22.04 is too old for this package
pip install -e ".[dev,mujoco]"            # mujoco: the second physics engine
```

This takes about a minute. The robot model comes with the packages, there is nothing else to download.

### 2 · Check that it works

```bash
pytest -q -n auto
```

51 tests, from the formulas to the robot that walks, in both physics engines: a few minutes of computing, spread over all your cores. The last line has to
say `51 passed`.

### 3 · See every motion

Each command simulates one motion and prints what happened. That takes about as long as the motion itself. Add `--gui` to watch, and `--engine mujoco` for
the second physics engine.

| command | what you should see |
|---|---|
| `taloswbc tour` | everything in one go, 37 s: one leg, squat, walk with a push, bend, sideways, wave |
| `taloswbc one-leg` | two squats of 18 cm on the right leg while the right hand draws circles |
| `taloswbc squat` | 30 cm down and up |
| `taloswbc walk` | 10 steps of 40 cm; it walks 3.2 m |
| `taloswbc walk --steps 22 --length 0.3 --turn 14` | round a bend |
| `taloswbc stand --push 250 --use ankle` | **it falls**: too much for the ankles |
| `taloswbc stand --push 250` | the hips save it |
| `taloswbc stand --push 500 --angle 180 --use ankle,hip` | **it falls**: too much for the hips |
| `taloswbc stand --push 500 --angle 180` | it takes steps back and stays up |
| `taloswbc barrage` | six pushes of up to 600 N from all sides, one every 3.2 s; it stays up |
| `taloswbc walk --push 250 --angle 180 --at 1.95 --fixed-steps` | **it falls** |
| `taloswbc walk --push 250 --angle 180 --at 1.95` | it is thrown back, and walks on |

A run without `--gui` ends like this:

```text
$ taloswbc walk
walk: the robot is on its feet after 7.3 s
  walked 3.20 m; footsteps moved by up to 3.2 cm
  height of the centre of mass: 0.840 to 0.877 m
  highest torque: 92 % of the limit, in leg_left_3_joint
```

`--angle` is where the push goes: 0 ahead, 90 to the left, 180 back. `--save run.npz` writes joints, torques, contact forces, centre of mass, ZMP, CMP
and DCM to a file. From Python:

```python
from taloswbc import experiments
from taloswbc.experiments import Push

run = experiments.stand(Push(force=450, angle=60), strategies=("ankle", "hip", "step"))
print(run.fell, run["dcm"][-1])
```

### 4 · Repeat the measurements

Every number and curve on this page comes from [`scripts/evaluate.py`](scripts/evaluate.py), which writes [`docs/data/results.json`](docs/data/results.json).
A repetition in a new environment, with another version of Python, gave all of them again to five digits.

| command | what it measures | on a server with 96 processes |
|---|---|:---:|
| `python scripts/evaluate.py standing` | strongest push, 24 directions, 3 sets of strategies | 4 min |
| `python scripts/evaluate.py barrage` | six pushes in a row, 24 random sequences, 4 forces, 2 pauses | 1 min |
| `python scripts/evaluate.py walking` | 280 pushes in mid-stride: footsteps fixed, moving, moving and hurrying, and hurrying at full height | 1 min |
| `python scripts/evaluate.py nominal` | speed, accuracy and torques without a push | 10 s |
| `python scripts/evaluate.py interfaces` | torques against positions | 5 min |
| `python scripts/evaluate.py reality` | how much delay, noise, weakness, load and slip the walk bears | 10 s |

`python scripts/evaluate.py` runs all of them: about 7 core-hours, so some 55 minutes on 8 cores. `--jobs 4` leaves some cores free. With `--engine mujoco`
the same measurements go to [`docs/data/results_mujoco.json`](docs/data/results_mujoco.json).

### 5 · Draw the figures, the film and the demo page

```bash
pip install -e ".[figures]"
playwright install chromium                           # draws the robot

python scripts/figures/draw_figures.py                # docs/assets/*.png, *.pdf
python scripts/export_demo.py pushes walks shoves     # recordings of the robot
python scripts/figures/render_film.py                 # docs/assets/film.webp
python -m http.server -d docs 8000                    # demo page: localhost:8000
```

Only the pictures of RViz are not made by a script: they are a recording of the screen.

### 6 · Run it with ROS 2

**With Docker**, nothing else has to be installed. The first build takes some minutes:

```bash
docker build -f ros2/Dockerfile -t taloswbc .

xhost +local:docker                            # lets RViz open a window
docker run -it --rm --name taloswbc -e DISPLAY -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix taloswbc
```

**On Ubuntu 22.04 with ROS 2 Humble** (`ros-humble-desktop`):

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

| option | |
|---|---|
| `tour:=true` | plays everything the robot can do, again and again |
| `rviz:=false` | without a window |
| `gui:=true` | opens the window of PyBullet as well |
| `real_time:=false` | as fast as the computer can |
| `rate:=1000` | rate of the fast loop: 250, 500 or 1000 Hz |

Then talk to it from a second terminal (with Docker: `docker exec -it taloswbc bash`):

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

## Future work: from simulation to the real robot

**This project ends in the simulator. It has not been on a real robot.** This is what I would do next, and what the simulation already says about it.

### What the simulation gives away for free

| in the simulator | on the robot |
|---|---|
| position and speed of the body are known exactly | nobody measures them: they have to be estimated from the IMU, the leg joints and the foot forces |
| a torque arrives at once, and as commanded | gears have friction, motors have dynamics, and every message takes time |
| masses and lengths are those of the model | cables, covers and batteries are not in the CAD file |
| the floor is flat and hard, and the friction is known | it is none of these |
| hands and legs pass through each other | they collide |

### How much the walk bears already

[`reality.py`](src/taloswbc/reality.py) puts one of these errors at a time between the controller and the robot. The controller does not know about it. The
curves show how far the footsteps get from the plan during 12 steps at 0.8 m/s. In the red areas it is more than 10 cm, or the robot falls:

<p align="center"><img src="docs/assets/reality.png" width="100%" alt="How far the footsteps get from the plan. It stays below 10 cm up to a delay of 8 ms, 8 % of lost torque, 15 kg of extra load on the chest, 0.05 rad/s of noise on the velocities, and down to a friction coefficient of 0.2."/></p>

| error | still fine | too much |
|---|:---:|:---:|
| delay from the measurement to the torque | 8 ms | 10 ms |
| torque lost in the joints | 8 % | 10 % |
| unknown mass on the chest | 15 kg | 20 kg |
| noise on all velocities | 0.05 m/s, rad/s | 0.07 |
| friction of the floor | 0.2 | 0.15 |

So load and floor are not the problem. **Torque accuracy is**, and after it the delay: this decides the order of the work. MuJoCo gives the same limits, only
the delay may reach 10 ms there. The table is one walk with one error at a time. Errors that come together, or that are not in the list, will leave less.

### What has to be added

1. **A state estimator.** A Kalman filter that joins the IMU with the kinematics of the standing leg, and returns the pose and velocity of the base. Test
   it in the simulator first, in the loop, in place of the exact state.
2. **Joints that deliver the torque.** Identify the friction of every joint, compensate for it, and close a loop on the measured torque. The goal from the
   table: errors well below 8 %. Joints that only take positions need another loop, which corrects the footing by the measured foot forces: following
   positions alone, the walk falls in the simulation too.
3. **A model of this very robot.** Identify masses and centres of mass from slow motions, with the hands and covers it really wears.
4. **More limits in the quadratic program.** Joint positions and velocities, and the distance between hands, legs and body. TSID has the first two.
5. **A controller that is never late.** The whole-body problem has to be solved within every millisecond or two. Python does it on average, not every time.
   TSID, Pinocchio and ProxSuite are C++ libraries: the same few hundred lines belong into a
   [ros2_control](https://control.ros.org/humble/index.html) plugin with a real-time thread.
6. **Something that says no.** Limits on torque, speed and tilt, watched outside of the controller, that bring the robot down softly.

### How the ROS 2 layout helps

Only one node has to go. A **hardware bridge** takes the place of `simulator`: it fills `RobotState` from the estimator and the joint sensors, and passes
`JointTorques` on to the joints. `controller`, `cockpit`, `tour` and RViz stay as they are. One rule changes: the real robot does not wait. The bridge must
send at a fixed rate, and it must know what to do when an answer is late: hold the last torque for one cycle, then go to a safe stop.

### In which order

1. **All errors of the table at once**, drawn at random, in both physics engines. [What depends on one of them](#sim-to-sim-transfer-the-same-controller-in-mujoco)
   shows here, where nothing breaks: hurried footsteps have already failed this test.
2. **On the gantry, feet in the air**: signs and order of the joints, single joints, gravity compensation, the emergency stop.
3. **Feet on the floor, rope slack**: stand, shift the weight, small pushes by hand.
4. **Squat, then one leg.** Slow motions show the errors of the model.
5. **Steps on the spot**, then steps of 10 cm at 0.2 m/s, then longer ones. In the simulation such a walk needs 66 % of the torque limits, against 93 % at 0.8 m/s.
6. **Pushes while walking**, last, and still on the rope.

After each stage, play the recorded commands into the simulator and compare. Where the curves part is the next thing to model.

## Repository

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
  walk.py          all of it in one walking controller
  pilot.py         one controller for all motions, driven by commands
  tour.py          the commands of the tour
  reality.py       delay, noise, weak motors, ...
  experiments.py   run, push, record
ros2/
  taloswbc_msgs/   RobotState and JointTorques
  taloswbc_ros/    the nodes, the launch file, the RViz layout, their tests
  Dockerfile       ROS 2 Humble with all of it
scripts/           measurements, figures, film, recordings for the demo page
tests/             51 checks, from the formulas to the robot that walks, in both engines
docs/              method, results, demo page
```

## Limits

- **Simulation only.** The controller sees the exact state and the exact model; [the section above](#future-work-from-simulation-to-the-real-robot) says what that hides.
- **Flat floor.** The footstep planner and the contact detection know nothing else.
- **Sideways, a step adds nothing.** The foot on the side of the fall carries the weight and cannot lift, and the other one must not cross it.
- **Hands go to a point.** Their direction is free, and they do not grasp. Collisions of the robot with itself are neither avoided nor simulated.
- **The numbers belong to simulators.** A second one agrees on the ranking of the strategies and nearly on the limits, but not on everything:
  [see above](#sim-to-sim-transfer-the-same-controller-in-mujoco).
- **The controller knows no joint limits.** In the hardest pushes that it survives, a leg joint is at its stop.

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
