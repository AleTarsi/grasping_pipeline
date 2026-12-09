#!/usr/bin/env bash
# Environment of the whole pipeline: one pixi env and one colcon workspace (build/, install/) for every submodule.
# Sourced automatically by pixi on activation (`pixi run ...`, `pixi shell`), see [activation] in pixi.toml.

export GRASPING_PIPELINE_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Setup: config/<SETUP_NAME>/pipeline.yaml chooses the robot, the end effector and the grasp pipeline settings, for
# every module (main_robot_interface.utils.load_pipeline_config). Modules without their own config/<SETUP_NAME>/ use
# config/Default/. Choose it with `SETUP_NAME=<name> pixi run ...` (e.g. SETUP_NAME=Setup_01 for the Allegro hand).
export SETUP_NAME="${SETUP_NAME:-Default}"

# Each submodule's own variables (paths, SETUP_NAME, libfranka, ROS settings): one source of truth.
# robot_interface/env.sh skips its own install/ because GRASPING_PIPELINE_PATH is set.
source "$GRASPING_PIPELINE_PATH/motion_planning/env.sh"
source "$GRASPING_PIPELINE_PATH/robot_interface/env.sh"

# Packages of every submodule, once built with `pixi run build`.
if [ -f "$GRASPING_PIPELINE_PATH/install/local_setup.bash" ]; then
    source "$GRASPING_PIPELINE_PATH/install/local_setup.bash"
fi
