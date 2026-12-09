#!/usr/bin/env python3
"""Interactive console of the grasping pipeline: type a command, the robot does it.

Needs the same terminals as the grasp pipeline: robot control + MoveIt (pixi run robot-fake), the planning
services (pixi run planner-fake) and the grasp planner (pixi run grasp-planner). Configuration:
config/<SETUP_NAME>/pipeline.yaml (robot, objects, observation pose, lift) and config/end_effectors.yaml.

    pixi run conductor

Commands (type 'help' in the console):
    grasp [object ...]   one grasp cycle (default objects: target_objects of pipeline.yaml)
    observe              arm to the observation pose
    up [m] / down [m]    move the end effector along z of the base frame (default 0.10 m / 0.01 m)
    open [m] / close     open the gripper (default max_width; Allegro: open pose) / close it
    homing               gripper homing (Franka hand only)
    clear                remove the objects from the planning scene
    help / exit
"""

import rclpy

from GraspPipeline import GraspPipeline


class Conductor(GraspPipeline):
    def __init__(self):
        super().__init__()
        # command: (method, arguments, description)
        self.commands = {
            "grasp":   (self.grasp,   "[object ...]", "one grasp cycle"),
            "observe": (self.observe, "",             "arm to the observation pose"),
            "up":      (self.up,      "[m]",          "end effector up along z (default 0.10 m)"),
            "down":    (self.down,    "[m]",          "end effector down along z (default 0.01 m)"),
            "open":    (self.open,    "[m]",          "open the gripper (default max_width; Allegro: open pose)"),
            "close":   (self.close,   "",             "close the gripper"),
            "homing":  (self.homing,  "",             "gripper homing (Franka hand only)"),
            "clear":   (self.clear,   "",             "remove the objects from the planning scene"),
            "help":    (self.help,    "",             "list the commands"),
        }

    ### COMMANDS ###

    def grasp(self, *objects: str):
        target_objects = list(objects) or self.app_params["target_objects"]
        response = self.run(target_objects)
        self.get_logger().info(f"Grasp of {target_objects}: {'succeeded' if response.success else 'failed'}")

    def observe(self):
        self.move_to_observation()

    def up(self, distance: str = "0.10"):
        self.move_along_z(float(distance))

    def down(self, distance: str = "0.01"):
        self.move_along_z(-float(distance))

    def move_along_z(self, distance: float):
        if not self.robot.plan_along_axis([0.0, 0.0, 1.0 if distance > 0 else -1.0], abs(distance),
                                          disable_collision=True).success:
            self.get_logger().error("Planning along z failed")
            return
        self.robot.execute_plan()

    def open(self, width: str = None):
        self.gripper.open(width=None if width is None else float(width))

    def close(self):
        self.gripper.close()

    def homing(self):
        if not hasattr(self.gripper.node, "homing"):
            print(f"homing: not available for {self.end_effector_id}")
            return
        self.gripper.node.homing()

    def clear(self):
        self.send_scene_moveit_request()
        self.get_logger().info("Planning scene cleared")

    def help(self):
        for name, (_, args, description) in self.commands.items():
            print(f"  {(name + ' ' + args):<20} {description}")
        print(f"  {'exit':<20} quit")

    ### CONSOLE ###

    def execute(self, line: str):
        """Run one console line: '<command> [arguments]'."""
        name, *args = line.split()
        if name not in self.commands:
            print(f"Unknown command '{name}': type 'help'")
            return
        try:
            self.commands[name][0](*args)
        except (TypeError, ValueError) as ex:
            print(f"Wrong arguments for '{name}' ({ex}): type 'help'")


def main():
    rclpy.init()
    node = Conductor()
    node.help()
    try:
        while rclpy.ok():
            line = input("> ").strip()
            if line == "exit":
                break
            if line:
                node.execute(line)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
