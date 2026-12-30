# Further measurements

These measurements add to the [results in the README](../README.md#results). They were made in simulation with [`scripts/evaluate.py`](../scripts/evaluate.py), in
PyBullet unless stated otherwise. The raw numbers are in [`data/results.json`](data/results.json) for PyBullet and in
[`data/results_mujoco.json`](data/results_mujoco.json) for MuJoCo, and [method.md](method.md#the-measurements) describes the procedure. A repetition in a new
environment, with another version of Python, gave all of them again to five digits.

[Several pushes in a row](#several-pushes-in-a-row) · [Accuracy and speed](#accuracy-and-speed-without-a-push) ·
[Landing the foot earlier](#landing-the-foot-earlier) · [Torques or joint positions](#torques-or-joint-positions)

## Several pushes in a row

The standing robot takes six pushes in a row, each from a random direction. For every force and every pause between the pushes, this was repeated with 24 different
sequences.

| pause between the pushes | pushes of 300 to 400 N survived |
|---|:---:|
| 4 s | 431 of 432 |
| 3.2 s | 409 of 416 |

With the shorter pause, the next push may arrive before the robot has recovered from the last one. The number of pushes is smaller there, because a sequence ends when
the robot falls. At 450 N, about every fifth push makes the robot fall, and nearly all of these pushes come from the side.

## Accuracy and speed without a push

When nobody pushes the robot, its feet land close to the planned footsteps:

| walking speed | largest distance of a foot from the plan |
|---|:---:|
| 0.4 m/s | 1.6 cm |
| 0.8 m/s | 4.1 cm |

At 0.8 m/s, no motor needs more than 94 % of its maximum torque. With steps of 45 cm, which means 0.9 m/s, the hips reach their torque limit. With steps of 50 cm, the
walk fails.

## Landing the foot earlier

After a push, the DCM moves away from the ZMP faster and faster. If the next foot lands earlier, the DCM has less time for this, so an earlier landing should help the
robot to recover. This option is called *hurry* in the figures and tables, and it is used in addition to the moving footsteps. The table shows how many falls it
prevents and causes in the 280 pushes of the walking test.

| falls prevented / caused by landing earlier | PyBullet | MuJoCo |
|---|:---:|:---:|
| as in the README and on the demo page | 25 / 8 | 19 / 19 |
| with the full step height | 21 / 15 | 19 / 19 |

In PyBullet, the first row looks like a clear gain (sign test, p = 0.005). In MuJoCo, the earlier landing prevents as many falls as it causes.

Part of the reason is in the controller. A new landing time replaces the rest of the foot's path, so a foot that is hurried right after lift-off stays low. Four in ten
shortened steps rise by less than 1.5 cm instead of 6 cm. The full step height can be switched on with `WalkConfig(tall=True)`, but then hurrying gains nothing
reliable in either engine. Whether the robot recovers therefore depends on the place where the foot lands, and an earlier landing does not reliably help.

## Torques or joint positions

Many robots accept joint positions instead of torques. To compare the two, the accelerations from the whole-body controller are integrated twice to get positions, and the
position motors of the simulator follow them. The formulas are in [method.md](method.md#torques-or-positions).

| strongest push survived, mean of 8 directions | torques | positions | positions, motors without a torque limit |
|---|:---:|:---:|:---:|
| ankles | 321 N | 316 N | 341 N |
| ankles, hips, a step | **505 N** | 310 N | 399 N |

If the standing robot only uses its ankles, positions work about as well as torques (10 % weaker in MuJoCo). The hips and a step bring no gain, however, because they
depend on the forces against the floor, which the position motors do not control. When the robot walks with positions, it already falls with steps of 25 cm, while torques
allow steps of 45 cm. Motors without a torque limit do better, but no such motor exists.
