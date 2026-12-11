"""End effectors of the grasp pipeline, behind one interface.

    gripper = make_gripper(end_effector_id, robot_id, params)   # params: "gripper" of the end effector (config/end_effectors.yaml)
    gripper.prepare(grasps)    # before the collision check: opens the fingers, returns their state (JointState)
    gripper.pregrasp(grasp)    # selected grasp, before the approach
    gripper.grasp(grasp)       # close on the object
    gripper.open() / gripper.close()

Supported: franka_hand and umi_gripper (Franka hand driver), wonik_allegro_hand (Allegro hand service).
"""
from sensor_msgs.msg import JointState

FRANKA_HANDS = ("franka_hand", "umi_gripper")
ALLEGRO_HANDS = ("wonik_allegro_hand",)
SUPPORTED_END_EFFECTORS = FRANKA_HANDS + ALLEGRO_HANDS


class FrankaHand:
    """Two parallel fingers, one prismatic joint each: commanded by opening width."""

    def __init__(self, robot_id: str, params: dict):
        from franka_emika_robot.gripper_control import RobotGripper
        self.node = RobotGripper(robot_id)
        self.params = params

    def width(self, q_fingers: JointState) -> float:
        """Opening of a finger configuration: the sum of the two finger joints, capped at max_width."""
        return float(min(sum(q_fingers.position), self.params["max_width"]))

    def prepare(self, grasps) -> JointState:
        """Open as much as the widest pre-grasp. Returns that state (half the width per finger joint): the collision
        check plans the motion to the pre-grasp pose with it."""
        width = max(self.width(grasp.q_fingers_pregrasp) for grasp in grasps)
        self.node.open(width=width)
        names = list(grasps[0].q_fingers_pregrasp.name)
        return JointState(name=names, position=[width / len(names)] * len(names))

    def pregrasp(self, grasp):
        pass  # already open enough (prepare)

    def grasp(self, grasp):
        self.node.force_control(width=self.width(grasp.q_fingers), speed=self.params["grasp_speed"],
                                force=self.params["grasp_force"], update_moveit=False)

    def open(self, width: float = None):
        self.node.open(width=self.params["max_width"] if width is None else width)

    def close(self):
        self.node.close()

    def destroy_node(self):
        self.node.destroy_node()


class AllegroHand:
    """16 joints, commanded by joint targets (allegro_hand_v4_description gripper_control.py service)."""

    def __init__(self, robot_id: str, params: dict):
        from allegro_hand_v4_description.gripper_client import AllegroGripper
        self.node = AllegroGripper()
        # Joint order of the service: wonik_allegro_joint00 ... joint33
        self.joint_names = [f"wonik_allegro_joint{finger}{joint}" for finger in range(4) for joint in range(4)]

    def positions(self, q_fingers: JointState) -> list:
        """Joint targets in the service order (by joint name when the grasp gives names)."""
        if q_fingers.name:
            by_name = dict(zip(q_fingers.name, q_fingers.position))
            return [by_name[name] for name in self.joint_names]
        return list(q_fingers.position)

    def prepare(self, grasps) -> JointState:
        """Open hand. Returns that state: the collision check plans the motion to the pre-grasp pose with it."""
        from allegro_hand_v4_description.gripper_client import OPEN_POSITION
        self.node.open()
        return JointState(name=list(self.joint_names), position=[float(v) for v in OPEN_POSITION])

    def pregrasp(self, grasp):
        self.node.move_fingers(self.positions(grasp.q_fingers_pregrasp))

    def grasp(self, grasp):
        self.node.move_fingers(self.positions(grasp.q_fingers))

    def open(self, width: float = None):
        self.node.open()  # one open pose: width does not apply

    def close(self):
        self.node.close()

    def destroy_node(self):
        self.node.destroy_node()


def make_gripper(end_effector_id: str, robot_id: str, params: dict):
    if end_effector_id in FRANKA_HANDS:
        return FrankaHand(robot_id, params)
    if end_effector_id in ALLEGRO_HANDS:
        return AllegroHand(robot_id, params)
    raise ValueError(f"Gripper control is not implemented for '{end_effector_id}': "
                     f"supported end effectors are {', '.join(SUPPORTED_END_EFFECTORS)}")
