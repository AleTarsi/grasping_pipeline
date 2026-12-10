# grasping_pipeline: grasping known objects with a Franka arm in ROS 2

Picks up known objects with a Franka arm (FER or FR3) and a Franka hand, UMI fingers or an Allegro hand. One grasp
cycle looks at the table, gets the object poses, picks grasps from a precomputed archive, keeps one the arm can reach
without collisions, then executes it and lifts the object.

This repository ties together two components, each its own repository, pinned here as git submodules:

| Submodule | What it does |
|---|---|
| [`robot_interface`](robot_interface/) ([GitHub](https://github.com/AleTarsi/robot_interface)) | Robot description, ros2_control (fake or real hardware), grippers, MoveIt |
| [`motion_planning`](motion_planning/) ([GitHub](https://github.com/AleTarsi/motion_planning)) | Planning scene, grasp planner, collision check, motion planning |


## Quick start

You need Linux x86-64, [pixi](https://pixi.sh) and `git`. No robot is needed: everything runs on fake hardware.

**1. Clone the repository with its submodules:**

```bash
git clone --recursive https://github.com/AleTarsi/grasping_pipeline.git
cd grasping_pipeline
```

If you already cloned it without `--recursive`, run `git submodule update --init --recursive`.

**2. Build:**

```bash
pixi run build
```

The first build installs the environment, fetches `franka_description` 1.0.2 and builds libfranka 0.9.2, so it
takes a while. Later builds only rebuild what changed.

**3. Grasp the example mug, in four terminals:**

```bash
pixi run robot-fake       # terminal A: robot control, MoveIt and RViz
pixi run planner-fake     # terminal B: planning scene, collision check and motion services
pixi run grasp-planner    # terminal C: grasp planner
pixi run grasp-pipeline   # terminal D: press Enter to run a grasp cycle, type 'exit' to quit
```

In RViz, the arm moves to its observation pose, approaches the mug, closes the hand and lifts. The terminal prints
each step and ends with `Grasp result: True`.

To run the steps one by one instead, start `pixi run conductor` in terminal D. It opens a console with one command per
action: `grasp [object ...]`, `observe`, `up [m]`, `down [m]`, `open [m]`, `close`, `homing`, `clear`, `help`, `exit`.

**4. Try another hand:**

```bash
SETUP_NAME=Setup_01 pixi run robot-fake   # and the same SETUP_NAME in the three other terminals
```

`Setup_01` uses the Allegro hand; see [Setups](#setups) below.


## What a grasp cycle does

`pixi run grasp-pipeline` runs [scripts/GraspPipeline.py](scripts/GraspPipeline.py). Each cycle:

1. moves the arm to the observation pose;
2. gets a camera image and the pose of each target object (see [Camera and pose estimation](#camera-and-pose-estimation));
3. adds the objects to the MoveIt planning scene;
4. gets the object's grasps from its archive, best first;
5. opens the hand, then keeps the first grasps the arm can reach without collisions;
6. moves to the pre-grasp and approaches the object (Pilz planner);
7. closes the hand on the object and lifts it.


## Configuration

### Setups

A setup chooses the robot, the hand and the grasp cycle settings, for every module at once. Choose it with the
`SETUP_NAME` environment variable (default `Default`), and use the same value in every terminal:

| `SETUP_NAME` | Robot | Hand |
|---|---|---|
| `Default` | FER | Franka hand |
| `Setup_00` | FER | Franka hand (copy of `Default`, to edit) |
| `Setup_01` | FR3 | Allegro hand |
| `Setup_02` | FER | UMI fingers on the Franka hand |

A setup is described by two files:

| File | Content |
|---|---|
| [`config/<SETUP_NAME>/pipeline.yaml`](config/Default/pipeline.yaml) | Robot and hand (`robot_id`, `end_effector_id`, `default_planner`, ...); target objects, observation pose, fake object poses, collision check, lift |
| [`config/end_effectors.yaml`](config/end_effectors.yaml) | For each hand: finger joint names, `ee_depth`, gripper parameters |

To change the parameters, create your own setup instead of editing `config/Default/`:

```bash
cp -r config/Default config/my_setup                 # 1. create the setup from Default
# 2. edit config/my_setup/pipeline.yaml: robot, hand, objects, ...
SETUP_NAME=my_setup pixi run robot-fake               # 3. run with it (in every terminal)
```

A launch argument such as `pixi run robot-fake robot_id:=fr3` still overrides the setup, but only for that launch.

### Supported hardware

| | Fake hardware | Real hardware |
|---|---|---|
| Arm (`robot_id`) | `fer`, `fr3` | `fer`, `fr3` (see [Real robot](#real-robot)) |
| Hand (`end_effector_id`) | `franka_hand`, `UMI_gripper`, `wonik_allegro_hand` | same |

### Objects

Objects are read from `motion_planning/assets/object_data/models/<name>/`; `mug` and `earmuffs` are included. Each
object also needs a grasp archive for the hand you use: `motion_planning/assets/qd_archives/<end_effector_id>/<name>.jsonl`.
The included archives cover both objects for the three hands. Archives can be generated with
[qdgrasp2](https://github.com/AleTarsi/qdgrasp2).

To add an object:

1. put its mesh in `motion_planning/assets/object_data/models/<name>/<name>.<stl|ply|obj>`;
2. run `pixi run add_object <name>`: it centers and aligns the mesh, splits it into convex collision parts, and
   writes its info file and URDF;
3. add its grasp archive for your hand, `motion_planning/assets/qd_archives/<end_effector_id>/<name>.jsonl`;
4. add `<name>` to `target_objects` in `config/<SETUP_NAME>/pipeline.yaml`, and its pose to `fake_object_poses`.

The details are in [motion_planning/assets/object_data/models/README.md](motion_planning/assets/object_data/models/README.md).

### Camera and pose estimation

The pipeline assumes a camera image of the scene and an estimate of each object's pose from it, for example with the
object pose estimation module [ope](https://github.com/AleTarsi/ope). To use a real camera and pose
estimator, fill in `send_camera_request` and `send_ope_request` in [scripts/GraspPipeline.py](scripts/GraspPipeline.py).


### ROS 2 network settings

`env.sh` sets `ROS_DOMAIN_ID=42` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` unless they are already set. To use
other values, set them before running, in every terminal (e.g. `ROS_DOMAIN_ID=7 pixi run robot-fake`), or export them
in your shell. All the nodes of the pipeline, and any other machine talking to them, must use the same domain.


## Real robot

Both arms run on real hardware, with two drivers in the same environment:

| `robot_id` | ros2_control driver | libfranka |
|---|---|---|
| `fer` | `franka_hardware_fer` (built here) | 0.9.2, built from source by `pixi run setup` |
| `fr3` | `franka_hardware` from franka_ros2 1.0.0 (conda package `ros-humble-franka-hardware`) | 0.15.0 (conda package) |

The Franka hand gripper node (`franka_gripper`, franka_ros2 1.0.0) uses libfranka 0.15.0 for both arms. Before using an
FR3, check in Franka's compatibility table that its system version (Desk) works with libfranka 0.15.0.

Choose the arm with the setup's `robot_id` (for example `SETUP_NAME=Setup_01` for the FR3 with the Allegro hand), and
use the same setup in every terminal.

1. Set `robot_ip` in `robot_interface/franka_emika_robot/config/config.yaml` to your robot's address (the value
   there, `192.168.0.135`, is only an example).
2. Connect this PC to the robot's network. In Desk, unlock the joints and activate FCI.
3. Start the robot and the planner, then the grasp planner and the pipeline as in the [Quick start](#quick-start):

   ```bash
   pixi run robot-real       # terminal A: arm, hand and MoveIt on the robot
   pixi run planner-real     # terminal B: planning services
   ```

The full checklist and the error recovery are in [robot_interface/README.md](robot_interface/README.md)
(*Real robot (FER and FR3)*).


## Development

**Environment.** One pixi environment and one colcon workspace (`build/`, `install/` here) serve both submodules,
because `motion_planning` uses packages of `robot_interface`. `env.sh`, run by pixi on activation, sources each
submodule's `env.sh` and then `install/local_setup.bash`. The `pixi.toml` here is the union of the submodules'
`pixi.toml` files: keep it in step with them. Each submodule's own pixi workspace still works on its own.


## License

Copyright (c) 2026 Sorbonne Université, Institut des Systèmes Intelligents et de Robotique (ISIR)

Licensed under the EUPL

This project is distributed under the European Union Public Licence v. 1.2 (EUPL-1.2); see [LICENSE](LICENSE).
Both submodules are also licensed under the EUPL-1.2. The third-party code and robot models in
[robot_interface/](robot_interface/) (Franka, Wonik Allegro) keep their own licenses (Apache-2.0, BSD-3-Clause): see
[robot_interface/THIRD_PARTY_NOTICES.md](robot_interface/THIRD_PARTY_NOTICES.md).
