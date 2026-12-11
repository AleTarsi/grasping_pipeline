#!/usr/bin/env python3
"""One grasp cycle:

ROBOT POSE -> CAMERA (fake) -> POSE ESTIMATION (fake) -> PLANNING SCENE -> GRASP PLANNING
-> GRIPPER PREPARATION -> COLLISION CHECK -> GRASP EXECUTION -> GRIPPER CONTROL -> LIFT OBJECT

Needs robot control + MoveIt (pixi run robot-fake), the planning services (pixi run planner-fake)
and the grasp planner (pixi run grasp-planner). Configuration: config/<SETUP_NAME>/pipeline.yaml.

    pixi run grasp-pipeline
"""

import os
from types import SimpleNamespace

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Float32, Float32MultiArray, Int32
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from planning_interfaces.srv import GraspCollisionCheck, GraspPlan, SceneUpdate
from motion_planner.robot_abstract import RobotAbstract
from grippers import make_gripper
from utils.vis_utils import object_mesh_markers
from main_robot_interface.utils import load_pipeline_config, pipeline_config_path

ROOT_DIR = os.environ.get("GRASPING_PIPELINE_PATH", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


### UTILS ###

def banner(text: str) -> str:
    """Blue section header (replaces mkcool)."""
    return f"\033[94m######### {text} #########\033[0m"


def H_to_TransformS(H: np.ndarray, frame_id: str, child_frame_id: str = "") -> TransformStamped:
    t = TransformStamped()
    t.header.frame_id = frame_id
    t.child_frame_id = child_frame_id
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = H[:3, 3].tolist()
    x, y, z, w = Rotation.from_matrix(H[:3, :3]).as_quat()
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = x, y, z, w
    return t


def pose_to_H(position: list, orientation_wxyz: list) -> np.ndarray:
    w, x, y, z = orientation_wxyz
    H = np.eye(4)
    H[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    H[:3, 3] = position
    return H


def load_base_H_workspace() -> np.ndarray:
    """Pose of the workspace (table) frame in base_link: base_H_workspace of the workspace.yaml used by the planning scene."""
    config_dir = os.path.join(os.environ["PLANNING_SCENE_MANAGER_DIR"], "config")
    path = os.path.join(config_dir, os.environ.get("SETUP_NAME", "Default"), "workspace.yaml")
    if not os.path.isfile(path):  # the setup uses the Default planning scene
        path = os.path.join(config_dir, "Default", "workspace.yaml")
    with open(path, "r") as f:
        return np.array(yaml.safe_load(f)["base_H_workspace"], dtype=float)


### SERVICE CLIENTS ###

class GraspServiceNode(Node):
    def __init__(self, node_name: str):
        super().__init__(node_name)
        self.get_logger().info(f"Node {node_name} has been started.")

        # Clients
        self.scene_moveit_cli      = self.create_client(SceneUpdate, 'update_planning_scene')
        self.grasp_cli             = self.create_client(GraspPlan, 'grasp_planning')
        self.collision_check_cli   = self.create_client(GraspCollisionCheck, 'grasp_collision_check_service')

        for cli in [self.scene_moveit_cli, self.grasp_cli, self.collision_check_cli]:
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f"Service {cli.srv_name} not available, waiting...")

        # TF listener (own thread: lookups work without spinning this node) and broadcaster
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.static_transforms: dict[str, TransformStamped] = {}  # child frame -> transform, all republished together

        # Meshes of the estimated objects, for RViz (MarkerArray display on /scene_objs)
        self.scene_objs_pub = self.create_publisher(MarkerArray, "scene_objs", 10)

    def wait_sync_response(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    ### TF ###

    def get_transform(self, target_frame: str, source: str = "base_link", timeout: float = 2.0):
        try:
            return self.tf_buffer.lookup_transform(source, target_frame, rclpy.time.Time(),
                                                   timeout=rclpy.duration.Duration(seconds=timeout))
        except TransformException as ex:
            self.get_logger().info(f"Could not get the transformation between {source} and {target_frame}: {ex}")
            return None

    def send_static_transform(self, t: TransformStamped, child_frame: str, parent_frame: str = "base_link"):
        t.header.frame_id = parent_frame
        t.child_frame_id = child_frame
        t.header.stamp = self.get_clock().now().to_msg()
        # rclpy's StaticTransformBroadcaster latches only its last message: resend every static frame each time
        self.static_transforms[child_frame] = t
        self.tf_static_broadcaster.sendTransform(list(self.static_transforms.values()))

    ### CAMERA ###

    def send_camera_request(self):
        """Fake camera query: returns the configured image paths and the camera pose (no image is loaded).
        Real camera: req = Camera.Request(); return self.wait_sync_response(self.camera_cli.call_async(req))"""
        w_h_c = self.get_transform(self.camera_frame, self.base_frame)
        return SimpleNamespace(
            success=w_h_c is not None,
            w_h_c=w_h_c,
            rgb=os.path.join(ROOT_DIR, self.camera_params["rgb_path"]),
            depth=os.path.join(ROOT_DIR, self.camera_params["depth_path"]),
            pointcloud=PointCloud2(),
        )

    ### POSE ESTIMATION ###

    def send_ope_request(self, w_h_c: TransformStamped, target_objects: list[str], rgb, depth):
        if not self.use_fake_ope:
            # Real pose estimation (a pose_interfaces/Pose service, not in this repo yet):
            # req = Pose.Request()
            # req.w_h_c, req.target_objects, req.rgb, req.depth = w_h_c, target_objects, rgb, depth
            # return self.wait_sync_response(self.ope_cli.call_async(req))
            raise NotImplementedError("Real pose estimation client not available yet: set use_fake_ope: true")

        # Fake: configured object poses in the workspace (table) frame, expressed in base_link
        base_H_workspace = load_base_H_workspace()
        w_h_objs, labels, scores = [], [], []
        for label in target_objects:
            if label not in self.fake_object_poses:
                self.get_logger().info(f"No fake pose for '{label}' in {pipeline_config_path()}")
                continue
            obj = self.fake_object_poses[label]
            base_H_obj = base_H_workspace @ pose_to_H(obj["position"], obj["orientation"])
            w_h_objs.append(H_to_TransformS(base_H_obj, self.base_frame, label))
            labels.append(label)
            scores.append(float(obj.get("score", 1.0)))

        # Meshes of the estimated objects in RViz, replacing the previous ones
        self.scene_objs_pub.publish(object_mesh_markers(w_h_objs, labels, self.get_clock().now().to_msg(),
                                                        self.get_logger()))

        return SimpleNamespace(success=len(labels) > 0, w_h_objs=w_h_objs, labels=labels,
                               scores=Float32MultiArray(data=scores))

    ### PLANNING SCENE ###

    def send_scene_moveit_request(self, w_h_objs: list[TransformStamped] = [], labels: list[str] = [],
                                  scores: Float32MultiArray = Float32MultiArray(),
                                  pointcloud: PointCloud2 = PointCloud2()) -> SceneUpdate.Response:
        req = SceneUpdate.Request()
        req.w_h_objs = w_h_objs
        req.labels = labels
        req.scores = scores
        req.pointcloud = pointcloud
        return self.wait_sync_response(self.scene_moveit_cli.call_async(req))

    ### GRASP PLANNER ###

    def send_grasp_plan_request(self, w_h_objs: list[TransformStamped], labels: list[str]) -> GraspPlan.Response:
        req = GraspPlan.Request()
        req.w_h_objs = w_h_objs
        req.labels = labels
        return self.wait_sync_response(self.grasp_cli.call_async(req))

    ### COLLISION CHECK (former grasp pruning) ###

    def send_collision_check_request(self, w_h_ee: list[TransformStamped], q_fingers_pregrasp: list[JointState],
                                     q_fingers_prepare: JointState = JointState(), time_budget: float = 30.0,
                                     max_grasp_poses: int = -1) -> GraspCollisionCheck.Response:
        req = GraspCollisionCheck.Request()
        req.w_h_ee = w_h_ee
        req.q_fingers_pregrasp = q_fingers_pregrasp
        req.q_fingers_prepare = q_fingers_prepare  # fingers during the PTP to the pre-grasp pose
        req.time_budget = Float32(data=float(time_budget))
        req.max_grasp_poses = Int32(data=int(max_grasp_poses))
        return self.wait_sync_response(self.collision_check_cli.call_async(req))


### APP ###

class GraspPipeline(GraspServiceNode):
    def __init__(self):
        # config/<SETUP_NAME>/pipeline.yaml + its end effector from config/end_effectors.yaml: what every module reads
        self.app_params = load_pipeline_config()

        # Storing useful params
        self.robot_id = self.app_params["robot_id"]
        self.end_effector_id = self.app_params["end_effector_id"]
        self.base_frame = self.app_params["base_frame"]
        # Fake camera frame: the end-effector link unless set in the config
        self.camera_frame = self.app_params.get("camera_frame") or self.end_effector_id
        self.camera_params = self.app_params["camera"]
        self.use_fake_ope = self.app_params["use_fake_ope"]
        self.fake_object_poses = self.app_params["fake_object_poses"]

        super().__init__("GraspPipeline")

        # Static TF: "world_frame" (identity) -> base_frame, and "world_frame" -> "workspace_frame", the workspace
        # (table) frame of workspace.yaml
        self.send_static_transform(H_to_TransformS(np.eye(4), "world_frame"), self.base_frame, "world_frame")
        self.send_static_transform(H_to_TransformS(load_base_H_workspace(), "world_frame"), "workspace_frame",
                                   "world_frame")

        # Robot Abstract (motion planning services) and gripper
        self.robot = RobotAbstract(self.robot_id)
        self.gripper = make_gripper(self.end_effector_id, self.robot_id, self.app_params["gripper"])

    ### LOGGING ###
    def error_msg(self, msg: str, response):
        response.success = False
        self.get_logger().error(msg)
        return response

    def move_to_observation(self) -> bool:
        """Arm to the observation pose of the config (joint target of <robot_id>_joint1..7)."""
        joint_values = self.app_params["observation_joints"]
        joint_names = [f"{self.robot_id}_joint{i + 1}" for i in range(len(joint_values))]
        if not self.robot.plan_to_joint_target(joint_names, joint_values).success:
            self.get_logger().error("Planning to the observation pose failed")
            return False
        exec_res = self.robot.execute_plan()
        if not exec_res.success:
            self.get_logger().error(f"Moving to the observation pose failed: {exec_res.return_code}")
            return False
        return True

    def shutdown(self):
        """Destroy the nodes of the app (stop the TF listener thread first, or it raises ExternalShutdownException)."""
        self.tf_listener.executor.shutdown()
        self.tf_listener.dedicated_listener_thread.join()
        self.gripper.destroy_node()
        self.robot.destroy_node()
        self.destroy_node()

    def run(self, target_objects: list[str]):
        response = SimpleNamespace(success=False)
        self.get_logger().info(f"Starting grasp of {target_objects}")

        # ROBOT POSE
        self.get_logger().info(banner("ROBOT POSE"))
        if not self.move_to_observation():
            return response

        # CAMERA
        self.get_logger().info(banner("CAMERA"))
        camera_res = self.send_camera_request()
        if not camera_res.success:
            return self.error_msg("Camera service failed", response)
        self.get_logger().info(f"Camera: rgb {camera_res.rgb}, depth {camera_res.depth}")

        # POSE ESTIMATION
        self.get_logger().info(banner("POSE ESTIMATION"))
        ope_res = self.send_ope_request(camera_res.w_h_c, target_objects, camera_res.rgb, camera_res.depth)
        if not ope_res.success:
            return self.error_msg("Pose estimation failed", response)
        self.get_logger().info(f"Pose estimation found {len(ope_res.w_h_objs)} objects: {ope_res.labels}")
        for w_h_obj, label in zip(ope_res.w_h_objs, ope_res.labels):
            self.send_static_transform(w_h_obj, label, self.base_frame)

        # PLANNING SCENE
        self.get_logger().info(banner("PLANNING SCENE"))
        scene_res = self.send_scene_moveit_request(ope_res.w_h_objs, ope_res.labels, ope_res.scores, camera_res.pointcloud)
        if not scene_res.success:
            return self.error_msg(f"Planning scene update failed: {scene_res.message}", response)
        self.get_logger().info("Planning scene updated")

        # GRASP PLANNING
        self.get_logger().info(banner("GRASP PLANNING"))
        grasp_res = self.send_grasp_plan_request(ope_res.w_h_objs, ope_res.labels)
        if not grasp_res.success:
            return self.error_msg(f"Grasp planning failed: {grasp_res.message}", response)
        grasps = grasp_res.grasps
        self.get_logger().info(f"Grasp planned successfully, {len(grasps)} options available")

        # GRIPPER PREPARATION
        self.get_logger().info(banner("GRIPPER PREPARATION"))
        pregrasp_q_fingers = [grasp.q_fingers_pregrasp for grasp in grasps]
        prepare_q_fingers = self.gripper.prepare(grasps)

        # COLLISION CHECK
        self.get_logger().info(banner("COLLISION CHECK"))
        check = self.app_params["collision_check"]
        check_res = self.send_collision_check_request([grasp.w_h_ee for grasp in grasps], pregrasp_q_fingers,
                                                      prepare_q_fingers, check["time_budget"],
                                                      check["max_grasp_poses"])
        if not check_res.success:
            return self.error_msg(f"Collision check failed: {check_res.message}", response)
        self.get_logger().info(f"Collision check: {check_res.message}")
        selected_traj = check_res.trajectories[0]  # best valid grasp
        selected_grasp = grasps[check_res.idxs[0].data]
        self.send_static_transform(selected_grasp.w_h_ee, "w_h_ee", self.base_frame)
        self.get_logger().info(f"Selected grasp {selected_grasp.info.grasp_id} of '{selected_grasp.info.label}', "
                               f"score {selected_grasp.score:.3f}")

        # GRASP EXECUTION
        self.get_logger().info(banner("GRASP EXECUTION"))
        # The collision check plans each valid grasp as two Pilz trajectories (CollisionCheck::evaluate_candidate in
        # planning_scene_manager/src/collision_check.cpp): [0] current state -> pre-grasp (PTP), the pre-grasp being
        # the grasp pose shifted by approach_offset along the approach axis of the end effector (planning_scene.yaml,
        # default -0.075 m: 7.5 cm back from the object; approach_axis in config/end_effectors.yaml), then
        # [1] pre-grasp -> grasp (LIN, straight approach). The fingers move to their pre-grasp configuration between
        # the two, once the arm is at the pre-grasp pose.
        to_pregrasp, to_grasp = selected_traj.trajectory_list
        exec_res = self.robot.pilz_plan_execution([to_pregrasp])
        self.get_logger().info(f"Executed motion to the pre-grasp pose, return code: {exec_res.return_code}")
        if exec_res.return_code != "SUCCESS":
            return self.error_msg("Motion to the pre-grasp pose failed", response)

        self.gripper.pregrasp(selected_grasp)

        exec_res = self.robot.pilz_plan_execution([to_grasp])
        self.get_logger().info(f"Executed approach return code: {exec_res.return_code}")
        if exec_res.return_code != "SUCCESS":
            return self.error_msg("Grasp approach execution failed", response)

        # Remove the grasped object from the planning scene: the closing fingers and the lift touch it
        self.send_scene_moveit_request()

        # GRIPPER CONTROL
        self.get_logger().info(banner("GRIPPER CONTROL"))
        self.gripper.grasp(selected_grasp)

        # LIFT OBJECT
        self.get_logger().info(banner("LIFT OBJECT"))
        lift = self.app_params["lift"]
        if not self.robot.plan_along_axis(axis=[0.0, 0.0, 1.0], distance=lift["distance"],
                                          speed_scaling_factor=lift["speed_scaling"], disable_collision=True).success:
            return self.error_msg("Planning the lift failed", response)
        exec_res = self.robot.execute_plan()
        if not exec_res.success:
            return self.error_msg(f"Lift execution failed: {exec_res.return_code}", response)

        response.success = True
        return response


def main():
    # 01 - Initialization
    rclpy.init()
    node = GraspPipeline()

    try:
        while rclpy.ok():  # Main loop
            key = input("Press Enter to run a grasp (or type 'exit' to quit): ")
            if key == "exit":
                break
            response = node.run(node.app_params["target_objects"])
            node.get_logger().info(f"Grasp result: {response.success}")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
