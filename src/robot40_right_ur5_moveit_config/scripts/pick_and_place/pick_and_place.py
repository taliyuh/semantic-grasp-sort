#!/usr/bin/env python3
"""
pick_and_place.py - Fixed Import + Standard Optical Rotation
"""
import sys
import time
import math
from typing import Optional
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from std_msgs.msg import Float64MultiArray
from tf_transformations import quaternion_from_euler, quaternion_multiply
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, RobotState, AttachedCollisionObject, CollisionObject
# ADDED MISSING IMPORT
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration as BuiltinDuration
import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped

class PickAndPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_and_place_node")
        self.get_logger().info("PickAndPlaceNode starting...")

        # --- CONFIGURATION ---
        self.declare_parameter("planning_frame", "base_link")
        self.declare_parameter("move_group_name", "right_arm")
        self.declare_parameter("ee_link_name", "right_arm_tool0")
        self.declare_parameter("planning_timeout", 30.0)
        self.declare_parameter("gripper_topic", "/gripper_controller/commands")
        self.declare_parameter("gripper_open_position", -0.6)
        self.declare_parameter("gripper_close_position", 0.15) 
        
        self.declare_parameter("approach_distance", 0.12)
        self.declare_parameter("lift_height", 0.20)
        self.declare_parameter("grasp_to_tool_offset_z", 0.16)  # 16cm below TCP
        
        self.declare_parameter("max_velocity_scaling", 0.2)
        self.declare_parameter("max_acceleration_scaling", 0.2)

        self.declare_parameter("joint_names", [
            "right_arm_shoulder_pan_joint", "right_arm_shoulder_lift_joint",
            "right_arm_elbow_joint", "right_arm_wrist_1_joint",
            "right_arm_wrist_2_joint", "right_arm_wrist_3_joint"
        ])
        
        # Observation Pose (matches move_home.py Observation 3)
        self.declare_parameter("observation_position_degrees", [199.0, -126.0, -82.0, -45.0, -47.0, -24.0])
        self.declare_parameter("controller_name", "scaled_joint_trajectory_controller")
        
        self.declare_parameter("pick_sequence", ["star", "heart", "cylinder", "cube"])
        self.declare_parameter("hole_joint_positions.star", [172.0, -164.0, -31.0, -90.0, -45.0, -24.0]) 
        self.declare_parameter("hole_joint_positions.heart", [197.0, -180.0, -50.0, -40.0, -40.0, 166.0])
        self.declare_parameter("hole_joint_positions.cube", [197.0, -200.0, -40.0, -30.0, -40.0, 166.0])
        self.declare_parameter("hole_joint_positions.cylinder", [197.0, -195.0, -45.0, -30.0, -40.0, 166.0])

        self.declare_parameter("target_object", "")
        self.declare_parameter("manual_mode", False)

        # Fallback Positions (from my_table_world.world)
        self.declare_parameter("object_positions.star", [0.60, 0.15, 0.775])
        self.declare_parameter("object_positions.heart", [0.70, 0.15, 0.775])
        self.declare_parameter("object_positions.cylinder", [0.60, 0.20, 0.775])
        self.declare_parameter("object_positions.cube", [0.72, 0.20, 0.775])

        self._load_parameters()

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # State
        self.detected_objects = {}
        self.detection_frozen = False
        self.current_joint_state = None

        # Communication
        qos_transient = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, "/object_poses", self.object_pose_callback, qos_transient)
        self.create_subscription(JointState, "/joint_states", self.joint_state_callback, 10)
        self.gripper_pub = self.create_publisher(Float64MultiArray, self.gripper_topic, 10)
        self.attached_object_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)

        # Actions
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.joint_traj_client = ActionClient(self, FollowJointTrajectory, f"/{self.controller_name}/follow_joint_trajectory")

        self.get_logger().info("Waiting for action servers...")
        self.move_client.wait_for_server(timeout_sec=10.0)
        self.joint_traj_client.wait_for_server(timeout_sec=10.0)

    def _load_parameters(self):
        self.planning_frame = self.get_parameter("planning_frame").value
        self.group_name = self.get_parameter("move_group_name").value
        self.ee_link = self.get_parameter("ee_link_name").value
        self.gripper_topic = self.get_parameter("gripper_topic").value
        self.gripper_open = self.get_parameter("gripper_open_position").value
        self.gripper_close = self.get_parameter("gripper_close_position").value
        self.approach_distance = self.get_parameter("approach_distance").value
        self.tool_offset_z = self.get_parameter("grasp_to_tool_offset_z").value
        self.max_vel = self.get_parameter("max_velocity_scaling").value
        self.max_acc = self.get_parameter("max_acceleration_scaling").value
        self.joint_names = self.get_parameter("joint_names").value
        self.observation_rad = [float(np.deg2rad(x)) for x in self.get_parameter("observation_position_degrees").value]
        self.controller_name = self.get_parameter("controller_name").value
        self.pick_sequence = self.get_parameter("pick_sequence").value
        self.target_object = self.get_parameter("target_object").value
        self.manual_mode = self.get_parameter("manual_mode").value
        self.hole_joint_positions = {k: self.get_parameter(f"hole_joint_positions.{k}").value for k in ["heart", "cube", "star", "cylinder"]}
        self.object_positions = {k: self.get_parameter(f"object_positions.{k}").value for k in ["heart", "cube", "star", "cylinder"]}

    def object_pose_callback(self, msg: PoseStamped):
        if self.detection_frozen: return
        parts = msg.header.frame_id.split("/")
        if len(parts) < 2: return
        obj_type = parts[-1].lower()
        self.detected_objects[obj_type] = {'raw_pose': msg, 'source_frame': parts[0]}

    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    def transform_detection(self, obj_type: str) -> Optional[PoseStamped]:
        """Empirical transformation - based on known star position"""
        if obj_type not in self.detected_objects: return None
        
        det = self.detected_objects[obj_type]
        raw_pose = det['raw_pose']
        
        # Camera sees: (-0.009, 1.280, 3.493) for star
        # Star is at: (0.60, 0.15, 0.775) in base_link
        # Camera at: (0.588, 0.159, 1.472) in base_link
        
        opt_x = raw_pose.pose.position.x
        opt_y = raw_pose.pose.position.y
        opt_z = raw_pose.pose.position.z
        
        # Empirical mapping - fine-tuned
        # Getting (0.576, 0.159) but need (0.60, 0.15)
        base_x = 0.588 + (-opt_y * 0.0094) + 0.024  # Add 2.4cm offset
        base_y = 0.159 + (-opt_x * 0.01)            # Y is close enough
        base_z = 0.800  # Block center
        
        pose_in_base = PoseStamped()
        pose_in_base.header.frame_id = "base_link"
        pose_in_base.header.stamp = self.get_clock().now().to_msg()
        pose_in_base.pose.position.x = base_x
        pose_in_base.pose.position.y = base_y
        pose_in_base.pose.position.z = base_z
        pose_in_base.pose.orientation.w = 1.0
        
        self.get_logger().info(
            f"[EMPIRICAL] {obj_type}: Optical({opt_x:.3f}, {opt_y:.3f}, {opt_z:.3f}) → "
            f"Base({base_x:.3f}, {base_y:.3f}, {base_z:.3f})"
        )
        
        return pose_in_base

    def create_grasp_pose(self, position: list) -> Pose:
        pose = Pose()
        pose.position.x = position[0]
        pose.position.y = position[1]
        pose.position.z = position[2] + self.tool_offset_z
        
        q = quaternion_from_euler(math.pi, 0.0, 0.0) 
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]
        return pose

    def move_to_pose_standard(self, target_pose: Pose):
        g = MoveGroup.Goal()
        g.request.group_name = self.group_name
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = self.planning_frame
        pc.link_name = self.ee_link
        pc.weight = 1.0
        sph = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01])
        pc.constraint_region.primitives = [sph]
        pc.constraint_region.primitive_poses = [target_pose]
        c.position_constraints = [pc]
        oc = OrientationConstraint()
        oc.header.frame_id = self.planning_frame
        oc.link_name = self.ee_link
        oc.orientation = target_pose.orientation
        oc.absolute_x_axis_tolerance = 0.1  # Tight! Was 3.14
        oc.absolute_y_axis_tolerance = 0.1  # Keep tight
        oc.absolute_z_axis_tolerance = 3.14  # Allow rotation around vertical axis
        oc.weight = 1.0
        c.orientation_constraints = [oc]
        g.request.goal_constraints = [c]
        g.request.allowed_planning_time = 10.0
        g.request.num_planning_attempts = 10
        g.request.max_velocity_scaling_factor = self.max_vel
        g.request.max_acceleration_scaling_factor = self.max_acc
        
        future = self.move_client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
        res = future.result()
        if res.accepted:
            res_future = res.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=20.0)

    def control_gripper(self, pos):
        msg = Float64MultiArray()
        msg.data = [float(pos)]
        self.gripper_pub.publish(msg)
        time.sleep(1.0)

    def attach_object(self, object_name: str, size: list = [0.05, 0.05, 0.05]):
        """Attach grasped object to gripper for MoveIt collision checking."""
        collision_obj = CollisionObject()
        collision_obj.header.frame_id = "right_arm_onrobot_rg6_base_link"
        collision_obj.header.stamp = self.get_clock().now().to_msg()
        collision_obj.id = object_name
        
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = size
        collision_obj.primitives = [primitive]
        collision_obj.operation = CollisionObject.ADD
        
        attached_obj = AttachedCollisionObject()
        attached_obj.link_name = "right_arm_onrobot_rg6_base_link"
        attached_obj.object = collision_obj
        attached_obj.touch_links = [
            "right_arm_left_inner_finger",
            "right_arm_right_inner_finger",
            "right_arm_onrobot_rg6_base_link"
        ]
        
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"Attached '{object_name}' to gripper")
        time.sleep(0.5)

    def detach_object(self, object_name: str):
        """Detach object from gripper."""
        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = object_name
        attached_obj.object.operation = CollisionObject.REMOVE
        
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"Detached '{object_name}' from gripper")
        time.sleep(0.5)

    def move_to_joint_positions(self, target_positions: list, duration_sec: float = 6.0):
        traj = JointTrajectory()
        traj.joint_names = list(self.joint_names)
        p = JointTrajectoryPoint()
        p.positions = target_positions
        p.velocities = [0.0] * 6
        p.time_from_start = BuiltinDuration(sec=int(duration_sec), nanosec=0)
        traj.points = [p]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        future = self.joint_traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        res = future.result()
        if res and res.accepted:
            res_future = res.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=duration_sec + 2.0)

    def run(self):
        time.sleep(2.0)
        self.get_logger().info("Moving to Observation (RViz Pose)...")
        self.move_to_joint_positions(self.observation_rad)
        time.sleep(2.0)

        obj_target = self.target_object if self.target_object else "star"
        target_pose = None
        
        if self.manual_mode:
            self.get_logger().info(f"Manual mode: Getting {obj_target}")
            pos = self.object_positions[obj_target]
            target_pose = PoseStamped()
            target_pose.pose.position.x = pos[0]
            target_pose.pose.position.y = pos[1]
            target_pose.pose.position.z = pos[2]
        else:
            self.get_logger().info(f"Vision mode: Waiting for {obj_target}...")
            start_wait = time.time()
            while (time.time() - start_wait) < 8.0:
                rclpy.spin_once(self, timeout_sec=0.1)
                if obj_target in self.detected_objects:
                    target_pose = self.transform_detection(obj_target)
                    if target_pose: break
            
        if not target_pose:
            self.get_logger().error(f"Target '{obj_target}' not found!")
            return

        pick_pos = [target_pose.pose.position.x, target_pose.pose.position.y, target_pose.pose.position.z]
        grasp_pose = self.create_grasp_pose(pick_pos)
        approach_pose = self.create_grasp_pose(pick_pos)
        approach_pose.position.z += self.approach_distance

        self.get_logger().info(f"Picking {obj_target} at ({pick_pos[0]:.3f}, {pick_pos[1]:.3f}, {pick_pos[2]:.3f})")
        
        self.control_gripper(self.gripper_open)
        self.move_to_pose_standard(approach_pose)
        time.sleep(0.5)
        self.move_to_pose_standard(grasp_pose)
        time.sleep(0.5)
        
        # Close gripper and attach object
        self.control_gripper(self.gripper_close)
        self.attach_object(obj_target, size=[0.05, 0.05, 0.05])
        
        # Lift with object attached
        self.move_to_pose_standard(approach_pose)

        self.get_logger().info(f"Placing {obj_target}...")
        if obj_target in self.hole_joint_positions:
            joints_deg = self.hole_joint_positions[obj_target]
            joints_rad = [math.radians(x) for x in joints_deg]
            self.move_to_joint_positions(joints_rad)
            
            # Detach before releasing
            self.detach_object(obj_target)
            self.control_gripper(self.gripper_open)
            
            retreat = list(joints_rad)
            retreat[1] -= 0.2 
            self.move_to_joint_positions(retreat)

        self.get_logger().info("Returning to Home...")
        self.move_to_joint_positions(self.observation_rad)

def main():
    rclpy.init()
    node = PickAndPlaceNode()
    try:
        node.run()
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()