# Third-party notices

TalosWBC's own code is under the [MIT License](LICENSE). This file lists what comes from others.

## Contained in this repository

| What | Where | From | License |
|---|---|---|---|
| Meshes of TALOS for the demo page: quantized, with new normals, without the camera | `docs/demo/data/talos.bin.gz`, `docs/demo/data/talos.json` | `pal_talos` in [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/pal_talos), derived from the robot description by [PAL Robotics](https://pal-robotics.com) | Apache 2.0 (`docs/demo/data/LICENSE-pal_talos.txt`) |
| Source Serif 4 | `scripts/figures/fonts` | [Adobe](https://github.com/adobe-fonts/source-serif) | SIL Open Font License 1.1 (`scripts/figures/fonts/OFL.txt`) |

The film and the figures in `docs/assets` show the same meshes. The pictures of RViz (`rviz.webp`, `rviz.png`, `ros.png`) show the model from example-robot-data.

## Installed with the package, not contained here

| What | Used for | License |
|---|---|---|
| [example-robot-data](https://github.com/Gepetto/example-robot-data) | the robot model that is simulated and controlled | BSD 3-Clause; the TALOS files name PAL Robotics and CC BY-NC-ND 3.0 in their header |
| [Pinocchio](https://github.com/stack-of-tasks/pinocchio) | rigid-body dynamics | BSD 2-Clause |
| [TSID](https://github.com/stack-of-tasks/tsid) | whole-body quadratic program | BSD 3-Clause |
| [ProxSuite](https://github.com/Simple-Robotics/proxsuite) | solver for the model predictive control | BSD 2-Clause |
| [PyBullet](https://pybullet.org) | physics | zlib |
| [MuJoCo](https://mujoco.org) | the second physics engine, optional | Apache 2.0 |
| [NumPy](https://numpy.org) | numerics | BSD 3-Clause |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) with RViz | only for `ros2/`: messages, launch, display | Apache 2.0, BSD 3-Clause |

**Mind the robot model:** the TALOS files in example-robot-data may not be used commercially according to their header. TalosWBC reads them from the
installed package, changes them in a temporary directory (fixed grippers, flat soles), and does not redistribute them.

## Loaded by the demo page

[three.js](https://threejs.org) (MIT), from jsDelivr.
