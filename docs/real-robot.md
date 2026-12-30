# Transfer to the real robot

The controller has only been tested in simulation, and it has not been on a real robot. This page describes what the simulation leaves out, which errors the walk
tolerates, which parts would have to be added, and in which order they could be tested.

[What the simulation leaves out](#what-the-simulation-leaves-out) · [Which errors the walk tolerates](#which-errors-the-walk-tolerates) ·
[What has to be added](#what-has-to-be-added) · [Changes in the ROS 2 setup](#changes-in-the-ros-2-setup) · [Order of the tests](#order-of-the-tests)

## What the simulation leaves out

| in the simulator | on the robot |
|---|---|
| The position and speed of the body are known exactly. | They are not measured. They have to be estimated from the IMU, the leg joints and the foot forces. |
| A torque arrives at once and as commanded. | Gears have friction, motors have dynamics, and every message takes time. |
| Masses and lengths are those of the model. | Cables, covers and batteries are not in the CAD file. |
| The floor is flat and hard, and its friction is known. | None of this can be relied on. |
| Hands and legs pass through each other. | They collide. |

## Which errors the walk tolerates

[`reality.py`](../src/taloswbc/reality.py) adds one of these errors at a time between the controller and the robot, and the controller does not know about it. The
curves show how far the footsteps get from the plan during 12 steps at 0.8 m/s. In the red areas it is more than 10 cm, or the robot falls.

<p align="center"><img src="assets/reality.png" width="100%" alt="How far the footsteps get from the plan. It stays below 10 cm up to a delay of 8 ms, 8 % of lost torque, 15 kg of extra load on the chest, 0.05 rad/s of noise on the velocities, and down to a friction coefficient of 0.2."/></p>

| error | tolerated | too much |
|---|:---:|:---:|
| delay from the measurement to the torque | 8 ms | 10 ms |
| torque lost in the joints | 8 % | 10 % |
| unknown mass on the chest | 15 kg | 20 kg |
| noise on all velocities | 0.05 m/s, rad/s | 0.07 |
| friction of the floor | 0.2 | 0.15 |

The load and the floor are therefore not the main problem. The accuracy of the torques matters most, and the delay comes next, so these two should be improved first.
MuJoCo gives the same limits, except that the delay may reach 10 ms there. Every value in the table comes from one walk with one error at a time. Several errors at
once, or errors that are not in the list, will leave less room.

## What has to be added

1. The pose and velocity of the base have to be estimated. A Kalman filter can combine the IMU with the kinematics of the standing leg for this. It should first be
   tested in the simulator, where it replaces the exact state in the control loop.
2. The joints have to deliver the commanded torque. For this, the friction of every joint has to be identified and compensated, and a loop on the measured torque has
   to be closed. The table shows that the remaining errors should be well below 8 %. Joints that only accept positions need another loop, which corrects the contact
   with the floor by the measured foot forces. With positions alone, the walk [fails in the simulation, too](results.md#torques-or-joint-positions).
3. The model has to match this particular robot. Its masses and centres of mass can be identified from slow motions, with the hands and covers that it really wears.
4. The QP needs more constraints, for the positions and velocities of the joints and for the distance between hands, legs and body. TSID provides the first two.
5. The controller has to be on time in every cycle of 1 or 2 ms. In Python, this works on average, but not every time. TSID, Pinocchio and ProxSuite are C++
   libraries, so the same few hundred lines can become a [ros2_control](https://control.ros.org/humble/index.html) plugin with a real-time thread.
6. A safety monitor outside the controller has to watch the limits on torque, speed and tilt, and bring the robot down softly if one of them is exceeded.

## Changes in the ROS 2 setup

Only the node `simulator` has to be replaced. A bridge to the hardware takes its place. It fills `RobotState` from the estimator and the joint sensors, and it passes
`JointTorques` on to the joints. The nodes `controller`, `cockpit` and `tour` stay as they are, and so does RViz.

The simulator waits for the controller, but the real robot does not. The bridge therefore has to send at a fixed rate, and it needs a rule for late answers. It can hold
the last torque for one cycle, for example, and then go to a safe stop.

## Order of the tests

1. In simulation, all errors of the table at once, drawn at random, in both physics engines. Here nothing can break, and results that depend on one of the engines
   become visible, as happened with the [hurried footsteps](../README.md#sim-to-sim-transfer-to-mujoco).
2. With the robot hanging from a gantry and its feet in the air: the signs and the order of the joints, single joints, gravity compensation, and the emergency stop.
3. With the feet on the floor and a slack rope: standing, shifting the weight, and small pushes by hand.
4. Squats, and then standing on one leg. Slow motions show the errors of the model.
5. Steps on the spot, then steps of 10 cm at 0.2 m/s, and then longer ones. In the simulation, such a slow walk needs 66 % of the torque limits, compared with 93 % at
   0.8 m/s.
6. Pushes while walking come last, and the robot is still on the rope.

After each stage, the recorded commands should be replayed in the simulator and compared with the measurements. Where the curves differ, the model has to be improved
next.
