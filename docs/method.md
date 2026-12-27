# The method in detail

Two controllers work together. A slow one (50 Hz) decides *where the floor should push and where the feet should land*. A fast one (1000 Hz) finds the
joint torques that make the whole body do it.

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
| pelvis and chest | 1 | upright, facing the way of the walk |
| posture | $10^{-2}$ | stay near the home posture |
| angular momentum | $5 \cdot 10^{-3}$ | do not spin |

**Why the standing feet are a task and not a constraint.** With a constraint, a robot that tips over an edge of its soles has no solution at all, and the
solver may not return. With a large weight there is always an answer, and while the robot stands, the feet do not move.

**Why the weight is not larger.** The solver keeps the torque limits up to a tolerance that grows with the largest weight. At $10^4$ the error stays below
0.1 Nm. The simulator clips the torques in any case.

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

## Walking

**Footsteps** ([`footsteps.py`](../src/taloswbc/footsteps.py)). The body moves along an arc and the feet are set to its left and right. The last two steps
get shorter, because a walking robot cannot stop within one step. A schedule says which foot carries the robot when: 0.6 s on one foot, 0.15 s on both.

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
constraints keep the ZMP inside 80 % of the soles, and every step within what the legs can do: up to 60 cm from the other foot, 14 to 50 cm aside, so
that they never cross. The problem has some 70 unknowns, [ProxSuite](https://github.com/Simple-Robotics/proxsuite) solves it, and one round takes about
2.5 ms.

**The feedback** is that every plan starts from the measured DCM. There is no other balance controller in the walk.

**Hurry** ([`walk.py`](../src/taloswbc/walk.py)). The DCM grows exponentially, so a foot that lands earlier has less to catch up with. When the DCM is more
than 3 cm off, the same problem is solved again with a landing that comes sooner, by all and by half of the time there is, and the cheapest of the three
plans is used, with a price on the time.

**The foot in the air** ([`swing.py`](../src/taloswbc/swing.py)) follows polynomials of degree five. A new target or landing time replaces the rest of the
path, starting from the position, speed and acceleration the foot has right then. A foot that feels the floor in the last 40 % of its way stands from there on.

## Do both sides mean the same robot?

A simulator and a controller that disagree about the robot can hide each other's mistakes. PyBullet and Pinocchio read the same URDF file, and
[`tests/test_robot.py`](../tests/test_robot.py) puts both in the same crooked posture: mass, state and centre of mass agree. The velocity is checked against the
derivative of the position, which catches the usual trap: PyBullet reports the motion of the centre of mass of the base in the world frame, Pinocchio expects
that of the origin of the base in its own frame.

## The measurements

[`scripts/evaluate.py`](../scripts/evaluate.py) writes [`docs/data/results.json`](data/results.json). A robot has fallen when its pelvis is below 0.65 m or leans by
more than 60°. For standing, the force rises from 100 N by 10 N until the robot falls, or has not come to rest 3.4 s after the push; the last force before that
counts, even if a stronger one would work again. For walking, the push comes 0.05, 0.20, 0.35, 0.50 or 0.65 s after the third foot has left the floor.

There is no random number in any of this: two runs of the same push differ by less than 1e-9 in the joint positions.

## Reading

- S. Kajita et al., *Biped walking pattern generation by using preview control of zero-moment point*, ICRA 2003
- J. Pratt et al., *Capture point: a step toward humanoid push recovery*, Humanoids 2006
- J. Englsberger, C. Ott, A. Albu-Schäffer, *Three-dimensional bipedal walking control based on divergent component of motion*, IEEE T-RO 2015
- A. Herdt et al., *Online walking motion generation with automatic footstep placement*, Advanced Robotics 2010
- A. Del Prete et al., *Implementing torque control with high-ratio gear boxes and without joint-torque sensors*, IJHR 2016 (TSID)
