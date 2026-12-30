# The method in detail

Two controllers work together. A slow one (50 Hz) decides *where the floor should push and where the feet should land*. A fast one (1000 Hz) finds the
joint torques that make the whole body do it. Above both, a pilot turns commands into one motion after the other.

[Three points on the floor](#three-points-on-the-floor) · [Whole body](#whole-body-control) · [Hands](#hands) ·
[Standing](#standing-ankles-hips-a-step) · [One leg](#one-leg-and-squats) · [Walking](#walking) · [The pilot](#the-pilot) ·
[Over ROS 2](#the-same-loop-over-ros-2) · [Torques or positions](#torques-or-positions) · [Measurements](#the-measurements)

## Three points on the floor

[`balance.py`](../src/taloswbc/balance.py). Let $c$ be the centre of mass, $h$ its height, $f$ the total contact force, and $\omega = \sqrt{g / h}$.

| | | meaning |
|---|---|---|
| **ZMP** $p$ | $p = (-m_y, m_x) / f_z$, with $m$ the contact moment about the origin | where the floor pushes back; never outside the soles |
| **CMP** | $c_{xy} - h f_{xy} / f_z$ | where the same force would act if the body did not start to turn |
| **DCM** $\xi$ | $\xi = c_{xy} + \dot{c}_{xy} / \omega$ | where the robot is falling to |

At constant height, and as long as the body does not turn, the centre of mass moves like an inverted pendulum, which splits into two halves:

```math
\dot{c} = \omega (\xi - c), \qquad \dot{\xi} = \omega (\xi - p)
```

The first half is stable: the centre of mass follows the DCM. The second is not: the DCM runs away from the ZMP, and doubles its distance about every
0.2 s. So balance means to keep the ZMP on the far side of the DCM, and all planning is about the second equation.

## Whole-body control

[`wbc.py`](../src/taloswbc/wbc.py), with [TSID](https://github.com/stack-of-tasks/tsid). Every millisecond a quadratic program looks for the
accelerations $\dot{v} \in \mathbb{R}^{36}$ and the contact forces $\lambda$ (12 per standing foot):

```math
\min_{\dot{v}, \lambda} \; \sum_i w_i \lVert J_i \dot{v} + \dot{J}_i v - a_i \rVert^2
\quad \text{s.t.} \quad
\begin{aligned}
& M \dot{v} + b = S^\top \tau + J_c^\top \lambda \\
& \lambda \in \text{friction cones}, \quad |\tau| \le \tau_{\max}
\end{aligned}
```

The torques $\tau$ follow from the solution. Each task asks for an acceleration $a_i$ that pulls its error back, critically damped.

| task | weight | asks for |
|---|:---:|---|
| standing feet | $10^4$ | do not move |
| centre of mass | $10^3$ | follow the pendulum |
| foot in the air | 20 | follow its path to the next footstep |
| hands, when they have something to do | 2 | follow a point; their direction is free |
| pelvis and chest | 1 | upright, facing the way of the walk |
| posture | $10^{-2}$ | stay near the home posture |
| angular momentum | $5 \cdot 10^{-3}$ | do not spin |

**Why the standing feet are a task and not a constraint.** With a constraint, a robot that tips over an edge of its soles has no solution at all, and the
solver may not return. With a large weight there is always an answer, and while the robot stands, the feet do not move.

**Why the weight is not larger.** The solver keeps the torque limits up to a tolerance that grows with the largest weight. At $10^4$ the error stays below
0.1 Nm. The simulator clips the torques in any case.

## Hands

A hand is a task like the others: its palm follows a point $x^\ast$ in space, with $a = \ddot{x}^\ast + k_d (\dot{x}^\ast - \dot{x}) + k_p (x^\ast - x)$. Its
weight is far below that of the balance. So the robot leans, turns and bends to reach a point, but never gives up its footing for it.

Goals may jump, hands may not. [`swing.py`](../src/taloswbc/swing.py) puts a critically damped follower in between, with limits on speed (0.8 m/s) and
acceleration (6 m/s²). Goals are measured from a point on the floor under the robot that turns with it, so a hand keeps its place in front of the body
while the robot walks.

While a hand has no goal in a walk, it swings: it goes to and fro with 35 % of the distance between the feet, against the leg of its own side. This takes the
twist out of the walk. While the hips throw the body around, both hands are let go: then the arms are worth more as a flywheel.

## Standing: ankles, hips, a step

[`stand.py`](../src/taloswbc/stand.py). With the goal $\xi_0$ between the feet, the wanted ZMP is

```math
p^\ast = \xi + k (\xi - \xi_0), \qquad k = 1
```

**Ankles.** $p^\ast$ is moved to the nearest point inside 85 % of the soles. If it was inside already, the error decays like $e^{-k \omega t}$, and nothing
else is needed.

**Hips.** What is missing, $\delta = p^\ast - p$, up to 12 cm, can come from the CMP. The angular momentum task gets the rate

```math
\dot{L} = m g \, (-\delta_y, \delta_x)
```

with a higher weight, while upright and posture count for little. The body and the arms throw themselves round, and the counterpart of that moment pushes the
centre of mass back. This is a loan: the body has to stop and come up again, and that costs the same moment in the other direction. So the controller

1. brakes in time to stop at a lean of 0.6 rad,
2. holds the lean until the ankles can cope alone,
3. comes back up at no more than 0.4 rad/s.

**A step.** When the DCM comes closer than 1 cm to the edge of the soles, the walking controller takes over, with five steps on the spot. Which foot goes
first is not a rule: both are planned, and the cheaper plan is used.

## One leg, and squats

To stand on one leg, the DCM moves over that foot in 1.2 s, along a polynomial from rest to rest. Then the other foot becomes a foot in the air and goes
up by 25 cm. From there on the robot balances with the same law as before, only that the soles have shrunk to one. The way back is the same in reverse.

A squat is one more number: the height of the centre of mass, which goes through a follower of its own (0.35 m/s, 2 m/s²). It works on one leg and on two.
The legs find out by themselves how to bend, because nothing else fulfils all tasks at once.

## Walking

**Footsteps** ([`footsteps.py`](../src/taloswbc/footsteps.py)). The body moves along an arc and the feet are set to its left and right. A schedule says which foot
carries the robot when: 0.4 s on one foot, 0.1 s on both. So a step takes half a second, and 40 cm per step are 0.8 m/s.

For the measurements the number of steps is given. For commands it is not: each time a foot lands, the way is planned anew from there, with five steps at the
speed that is asked for *and then as many as it takes to stop*. From one step to the next the speed changes by at most 0.25 m/s. So the plan always ends at rest,
and the condition that keeps the robot from falling (below) always has an end to refer to.

**The plan** ([`mpc.py`](../src/taloswbc/mpc.py)). With the ZMP constant over an interval $T = 0.05$ s, the DCM moves by

```math
\xi_{k+1} = e^{\omega T} \xi_k + (1 - e^{\omega T}) \, p_k
```

The unknowns are 30 ZMPs, each relative to the feet that carry the robot at that time, and the offsets $\Delta_j$ of the footsteps that can still be changed.
The cost is a sum of squares:

| term | weight | why |
|---|:---:|---|
| ZMP away from the middle of the foot | 1 | reserve for what comes next |
| change of the ZMP | 3 | gentle on the ankles |
| $\Delta_j - \Delta_{j-1}$ | 10 | steps keep their length and width |
| $\Delta_j$ | 1 | go back to the planned path |
| $\xi_{30}$ away from its reference | 1000 | *the condition that keeps the robot from falling*: at the end of the plan, the walk can go on |

The reference of the DCM comes from the end of the walk, where the robot is at rest, integrated backward in time: in this direction the DCM is stable. The
constraints keep the ZMP inside 80 % of the soles, and every step within what the legs can do: up to 75 cm from the other foot, 14 to 55 cm aside, so
that they never cross. The problem has some 70 unknowns, [ProxSuite](https://github.com/Simple-Robotics/proxsuite) solves it, and one round takes about
2.5 ms.

**The feedback** is that every plan starts from the measured DCM. There is no other balance controller in the walk.

**Hurry** ([`walk.py`](../src/taloswbc/walk.py)). The DCM grows exponentially, so a foot that lands earlier has less to catch up with. When the DCM is more
than 3 cm off, the same problem is solved again with a landing that comes sooner, by all and by half of the time there is, and the cheapest of the three
plans is used, with a price on the time. The idea is plausible, and in PyBullet it looks right. But
[the transfer to a second simulator does not confirm it](../README.md#sim-to-sim-transfer-the-same-controller-in-mujoco). One weak point is known: a new landing time
replaces the rest of the foot's path, and with it the 6 cm by which the foot should rise. Right after lift-off, a hurried foot therefore stays low.

**The foot in the air** ([`swing.py`](../src/taloswbc/swing.py)) follows polynomials of degree five. A new target or landing time replaces the rest of the
path, starting from the position, speed and acceleration the foot has right then. A foot that feels the floor in the last 40 % of its way stands from there on.

## The pilot

[`pilot.py`](../src/taloswbc/pilot.py) is the only thing a user talks to. It has four commands: `walk`, `balance`, `lower` and `reach`. They may come at any
time, and the last one counts. The pilot sees to it that one motion ends before the next one begins:

```text
              walk                      at rest again
  stand  ──────────────▶  walk  ────────────────────────▶  stand
    │
    │  balance on one leg            balance on both, or walk
    └──────────────▶  one leg  ─────────────────────────▶  stand
```

A robot that is told to walk while it stands on one leg puts the foot down first. One that is told to stand on one leg while it walks stops first. A step that
saves the balance fits in without a special case: it is a walk, and it ends at rest.

## The same loop over ROS 2

[`ros2/taloswbc_ros`](../ros2/taloswbc_ros). One process or two should make no difference to the robot, but a network is late now and then. So the two nodes run
in step:

1. `simulator` publishes `RobotState`. Base, joints and foot forces are in one message with one time stamp, so they can never come from different moments.
2. `controller` computes the torques and publishes `JointTorques` with *the same stamp*.
3. `simulator` compares the stamp with its own time. Only a match moves the physics on, by two steps of 1 ms. Then it goes on with 1.

If a message is lost, for example because the controller started later, the simulator repeats its last state after half a second. When the stamp of a state goes back,
the simulation has been started again, and the controller begins anew as well. Everything else follows from the simulated time on `/clock`.

At 500 Hz the loop keeps up with the clock on the wall. The robot can live with less: the whole tour also succeeds at 250 Hz.

## Torques or positions

The program of stage c returns the accelerations $\dot{v}$ as well as the torques. For robots whose joints take positions, one can integrate them twice and
let the position motors follow:

```math
\dot{q}^\ast_{k+1} = \dot{q}^\ast_k + \Delta t \, \dot{v}, \qquad q^\ast_{k+1} = q^\ast_k + \Delta t \, \dot{q}^\ast_{k+1}
```

`experiments.stand(..., interface="position")` does this with the position motors of the simulator. Standing on the ankles, the robot takes the same pushes as
with torques (in MuJoCo, 10 % weaker ones).
With hips and a step it does not gain anything, and in the walk steps of 25 cm already make it fall. The motors hold a posture and do not know which force it takes to
push the floor in the right place. Without a limit on their torque they look better, but no such motor exists.

## Do both sides mean the same robot?

A simulator and a controller that disagree about the robot can hide each other's mistakes. PyBullet and Pinocchio read the same URDF file, and
[`tests/test_robot.py`](../tests/test_robot.py) puts both in the same crooked posture: mass, state and centre of mass agree. The velocity is checked against the
derivative of the position, which catches the usual trap: PyBullet reports the motion of the centre of mass of the base in the world frame, Pinocchio expects
that of the origin of the base in its own frame.

MuJoCo is the third opinion. It reads the same file, and [`tests/test_mujoco.py`](../tests/test_mujoco.py) compares masses, state and dynamics once more. What it does
differently is the contact between sole and floor, the part of a simulator that is the most of a choice. So a result that holds in both does not depend on that
choice. [The README](../README.md#sim-to-sim-transfer-the-same-controller-in-mujoco) lists what holds and what does not.

## The measurements

[`scripts/evaluate.py`](../scripts/evaluate.py) writes [`docs/data/results.json`](data/results.json), and with `--engine mujoco`
[`docs/data/results_mujoco.json`](data/results_mujoco.json). A robot has fallen when its pelvis is below 0.5 m or leans by
more than 60°. For standing, the force rises from 100 N by 10 N until the robot falls, or has not come to rest 3.4 s after the push; the last force before that
counts, even if a stronger one would work again. For walking, the push comes 0.03, 0.13, 0.23, 0.33 or 0.43 s after the third foot has left the floor.

For `reality`, [`reality.py`](../src/taloswbc/reality.py) stands between the controller and the simulator: it adds noise to the measured velocities, holds the
torques back for some milliseconds, takes a share of them away, hangs a mass on the chest, or lowers the friction, one at a time. The controller is not told. The
noise is the only random number in all of this, and its seed is fixed.

## Reading

- S. Kajita et al., *Biped walking pattern generation by using preview control of zero-moment point*, ICRA 2003
- J. Pratt et al., *Capture point: a step toward humanoid push recovery*, Humanoids 2006
- J. Englsberger, C. Ott, A. Albu-Schäffer, *Three-dimensional bipedal walking control based on divergent component of motion*, IEEE T-RO 2015
- A. Herdt et al., *Online walking motion generation with automatic footstep placement*, Advanced Robotics 2010
- A. Del Prete et al., *Implementing torque control with high-ratio gear boxes and without joint-torque sensors*, IJHR 2016 (TSID)
