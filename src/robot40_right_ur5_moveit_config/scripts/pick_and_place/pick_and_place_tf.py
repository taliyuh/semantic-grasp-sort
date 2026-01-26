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
from moveit_msgs.srv import GetPositionIK, GetCartesianPath
# ADDED MISSING IMPORT
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration as BuiltinDuration
import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped

# Try to import Rg6 service for real hardware gripper
try:
    from custom_interfaces.srv import Rg6
    RG6_AVAILABLE = True
except ImportError:
    RG6_AVAILABLE = False

class PickAndPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_and_place_node")
        self.get_logger().info("PickAndPlaceNode starting...")

        # --- CONFIGURATION ---
        self.declare_parameter("planning_frame", "base_link")
        self.declare_parameter("move_group_name", "right_arm_pick")
        self.declare_parameter("ee_link_name", "right_arm_tool0")
        self.declare_parameter("planning_timeout", 30.0)
        self.declare_parameter("gripper_topic", "/gripper_controller/commands")
        self.declare_parameter("gripper_open_position", -0.6)
        self.declare_parameter("gripper_close_position", 0.15)
        
        self.declare_parameter("approach_distance", 0.12)
        self.declare_parameter("lift_height", 0.20)
        self.declare_parameter("grasp_to_tool_offset_z", 0.215)  # 20cm gripper length
        self.declare_parameter("max_velocity_scaling", 0.2)
        self.declare_parameter("max_acceleration_scaling", 0.2)

        self.declare_parameter("joint_names", [
            "right_arm_shoulder_pan_joint", "right_arm_shoulder_lift_joint",
            "right_arm_elbow_joint", "right_arm_wrist_1_joint",
            "right_arm_wrist_2_joint", "right_arm_wrist_3_joint"
        ])
        
        # Observation Pose (matches move_home.py Observation 3)
        #self.declare_parameter("observation_position_degrees", [174.0, -176.0, -66.0, -31.37, -47.0, 198.0])

        self.declare_parameter("observation_position_degrees", [182.0, -160.0, -92.0, -32.0, -47.0, 186.0])

        self.declare_parameter("controller_name", "scaled_joint_trajectory_controller")
        
        self.declare_parameter("pick_sequence", ["star", "heart", "cylinder", "cube"])
        self.declare_parameter("hole_joint_positions.star", [197.4, -138.5, -54.7, -60.2, -49.6, 157.0]) 
        self.declare_parameter("hole_joint_positions.heart", [189.8, -141.6, -64.0, -54.2, -47.9, 166.6])
        self.declare_parameter("hole_joint_positions.cube", [191.3, -131.4, -83.0, -44.26, -49.05, -15.27])
        self.declare_parameter("hole_joint_positions.cylinder", [199.7, -126.8, -75.5, -49.2, -50.3, 154.0])

        self.declare_parameter("target_object", "")
        self.declare_parameter("manual_mode", False)
        self.declare_parameter("skip_ik_check", False)  # Set True to bypass IK pre-check and let MoveGroup try

        # Fallback Positions (from my_table_world.world)
        self.declare_parameter("object_positions.star", [0.60, -0.5, 0.775])
        self.declare_parameter("object_positions.heart", [0.70, 0.15, 0.775])
        self.declare_parameter("object_positions.cylinder", [0.60, 0.20, 0.775])
        self.declare_parameter("object_positions.cube", [0.72, 0.20, 0.775])

        self._load_parameters()

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # State
        self.detected_objects = {}
        self.detected_orientations = {}  # Store detected object orientations (yaw in radians)
        self.detection_frozen = False
        self.current_joint_state = None
        
        # Object symmetry angles (valid equivalent rotations in degrees)
        # These define which rotations are functionally identical for each shape
        # Set to None for infinite symmetry (no rotation from pick to place)
        self.object_symmetries = {
            'star': [0.0, 72.0, 144.0, 216.0, 288.0],       # 5-fold symmetry
            'heart': None,                                   # No rotation - preserve wrist from pick
            'cube': None,                                    # No rotation - preserve wrist from pick
            'cylinder': None,  # Infinite symmetry - any angle works
            'square': None,    # Alias for cube
            'circle': None,    # Alias for cylinder
        }
        
        # Target hole orientations (what angle each object should face when placed)
        self.hole_orientations = {
            'star': 0.0,
            'heart': 0.0,
            'cube': 0.0,
            'cylinder': 0.0,
        }
        
        # Grasp offset (degrees): rotation from symmetry axis to optimal grasp direction
        # Heart needs 90° offset - grasp across widest part, perpendicular to symmetry axis
        self.grasp_offset = {
            'star': 0.0,
            'heart': 0.0,
            'cube': 0.0,
            'cylinder': 0.0,
        }
        
        # Fixed grasp yaw (degrees): if set, ignores ICP orientation entirely
        # Use this for objects where ICP orientation is unreliable
        # Set to None to use ICP-based orientation
        self.fixed_grasp_yaw = {
            'star': 0.0,      # Fixed grasp angle to avoid big rotations
            'heart': 0.0,    # Always grasp at -6° - ignore ICP
            'cube': None,     # Use ICP orientation
            'cylinder': None, # Use ICP orientation (any works anyway)
        }
        
        # Per-object gripper close positions (more positive = narrower/tighter grip)
        # Default is 0.15, adjust as needed
        self.gripper_close_per_object = {
            'star': 0.0,      # 1cm narrower than default
            'heart': 0.0,     # Default
            'cube': 0.0,      # Default
            'cylinder': 0.0,  # Default
        }
        
        # Per-object calibration offsets (meters) - tune based on experimental measurements
        # Each object may have different detection errors due to mesh/shape differences
        # Offset = real_position - icp_position
        self.calibration_offsets = {
            'star':     {'x': -0.16, 'y': 0.30},   # ICP said (0.67,-0.14), real was (0.5, 0.2)
            'heart':    {'x': -0.16, 'y': 0.31},   # Apply same offset - adjust per object if needed
            'cube':     {'x': -0.16, 'y': 0.30},
            'cylinder': {'x': -0.16, 'y': 0.32},
            'circle':   {'x': -0.16, 'y': 0.32},   # Same as cylinder
            'square':   {'x': -0.16, 'y': 0.32},   # Same as cube
        }
        
        # Name mapping: user-friendly name -> ICP template name
        self.name_map = {
            'cylinder': 'circle',
            'cube': 'square',
            # Identity mappings
            'star': 'star',
            'heart': 'heart',
            'circle': 'circle',
            'square': 'square',
        }
        
        # Reverse mapping: ICP name -> hole position name (for placing)
        self.reverse_name_map = {
            'circle': 'cylinder',
            'square': 'cube',
            'star': 'star',
            'heart': 'heart',
        }

        # Communication - use TRANSIENT_LOCAL to receive latched ICP poses
        qos_latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, "/object_pose", self.object_pose_callback, qos_latched)
        self.create_subscription(JointState, "/joint_states", self.joint_state_callback, 10)
        self.gripper_pub = self.create_publisher(Float64MultiArray, self.gripper_topic, 10)
        self.attached_object_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
        self.collision_object_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        
        # Check if using simulation or real hardware
        self.use_sim = self.get_parameter("use_sim_time").get_parameter_value().bool_value
        self.gripper_client = None
        
        if not self.use_sim and RG6_AVAILABLE:
            # Real hardware: create RG6 gripper service client
            self.gripper_client = self.create_client(Rg6, '/rg6_gripper/control_width')
            self.get_logger().info("Waiting for RG6 gripper service...")
            if not self.gripper_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().warn("RG6 gripper service not available, using topic fallback")
                self.gripper_client = None
            else:
                self.get_logger().info("RG6 gripper service connected")
        else:
            self.get_logger().info("Using gripper topic for simulation")

        # Actions
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.joint_traj_client = ActionClient(self, FollowJointTrajectory, f"/{self.controller_name}/follow_joint_trajectory")
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        
        # Services
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')

        self.get_logger().info("Waiting for action servers...")
        self.move_client.wait_for_server(timeout_sec=10.0)
        self.joint_traj_client.wait_for_server(timeout_sec=10.0)
        self.execute_client.wait_for_server(timeout_sec=10.0)
        self.ik_client.wait_for_service(timeout_sec=5.0)
        self.cartesian_client.wait_for_service(timeout_sec=5.0)
        # Collision object management disabled - keeping only self-collision detection
        # self._clear_all_objects()
        pass

    def _clear_all_objects(self):
        """Remove all known objects from planning scene to avoid stale collisions."""
        # DISABLED - not using collision objects for grasped blocks
        pass
        # object_names = ['star', 'heart', 'cube', 'cylinder', 'circle', 'square']
        # self.get_logger().info("Clearing collision objects from previous runs...")
        # 
        # for obj_name in object_names:
        #     # First detach if attached
        #     attached_obj = AttachedCollisionObject()
        #     attached_obj.object.id = obj_name
        #     attached_obj.object.operation = CollisionObject.REMOVE
        #     self.attached_object_pub.publish(attached_obj)
        #     
        #     # Then remove from world
        #     collision_obj = CollisionObject()
        #     collision_obj.header.frame_id = self.planning_frame
        #     collision_obj.header.stamp = self.get_clock().now().to_msg()
        #     collision_obj.id = obj_name
        #     collision_obj.operation = CollisionObject.REMOVE
        #     self.collision_object_pub.publish(collision_obj)
        # 
        # time.sleep(0.5)
        # self.get_logger().info("Collision objects cleared")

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
        self.skip_ik_check = self.get_parameter("skip_ik_check").value
        self.hole_joint_positions = {k: self.get_parameter(f"hole_joint_positions.{k}").value for k in ["heart", "cube", "star", "cylinder"]}
        self.object_positions = {k: self.get_parameter(f"object_positions.{k}").value for k in ["heart", "cube", "star", "cylinder"]}

    def object_pose_callback(self, msg: PoseStamped):
        if self.detection_frozen: return
        parts = msg.header.frame_id.split("/")
        if len(parts) < 2: return
        obj_type = parts[-1].lower()
        self.detected_objects[obj_type] = {'raw_pose': msg, 'source_frame': parts[0]}
        
        # Store the detected orientation (yaw from quaternion)
        q = msg.pose.orientation
        yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.detected_orientations[obj_type] = yaw
    
    def quaternion_to_yaw(self, qx, qy, qz, qw):
        """Extract yaw (rotation around Z) from quaternion."""
        # For rotation around Z only: yaw = 2 * atan2(qz, qw)
        return 2.0 * math.atan2(qz, qw)

    def snap_to_nearest_symmetry(self, detected_yaw: float, hole_yaw: float, obj_type: str) -> float:
        """Find the minimal rotation to align object with hole, respecting symmetry.
        
        Args:
            detected_yaw: ICP-detected orientation in radians
            hole_yaw: Target hole orientation in radians
            obj_type: Object type for symmetry lookup
        
        Returns:
            Optimal wrist rotation correction in radians (shortest path)
        """
        symmetries = self.object_symmetries.get(obj_type)
        
        # Cylinder: infinite symmetry - no rotation needed at all
        if symmetries is None:
            self.get_logger().info(f"[SYMMETRY] {obj_type}: infinite symmetry, no rotation needed")
            return 0.0
        
        # Normalize detected yaw to [0, 2π)
        detected_norm = detected_yaw % (2 * math.pi)
        if detected_norm < 0:
            detected_norm += 2 * math.pi
        
        # Normalize hole yaw to [0, 2π)
        hole_norm = hole_yaw % (2 * math.pi)
        if hole_norm < 0:
            hole_norm += 2 * math.pi
        
        # Find which symmetry variant gives shortest rotation to hole
        best_correction = float('inf')
        best_sym = 0.0
        
        for sym_deg in symmetries:
            sym_rad = math.radians(sym_deg)
            # Object at (detected + sym) is equivalent to object at detected
            equivalent_yaw = (detected_norm + sym_rad) % (2 * math.pi)
            
            # Compute shortest angular difference to hole
            diff = hole_norm - equivalent_yaw
            # Normalize to [-π, π]
            while diff > math.pi:
                diff -= 2 * math.pi
            while diff < -math.pi:
                diff += 2 * math.pi
            
            if abs(diff) < abs(best_correction):
                best_correction = diff
                best_sym = sym_deg
        
        self.get_logger().info(
            f"[SYMMETRY] {obj_type}: detected={math.degrees(detected_yaw):.1f}°, "
            f"hole={math.degrees(hole_yaw):.1f}°, best_sym={best_sym:.0f}°, "
            f"correction={math.degrees(best_correction):.1f}°"
        )
        
        return best_correction

    def compute_grasp_yaw(self, detected_yaw: float, obj_type: str) -> float:
        """Compute optimal grasp yaw to align gripper with object's symmetry axis.
        
        For objects with finite symmetry, snaps to nearest symmetry axis.
        For infinite symmetry (cylinder), uses detected yaw directly.
        If fixed_grasp_yaw is set, ignores ICP entirely.
        
        Args:
            detected_yaw: ICP-detected orientation in radians
            obj_type: Object type for symmetry lookup
        
        Returns:
            Optimal grasp yaw in radians
        """
        # Check for fixed grasp yaw first - bypasses all ICP orientation
        fixed_yaw = self.fixed_grasp_yaw.get(obj_type)
        if fixed_yaw is not None:
            fixed_rad = math.radians(fixed_yaw)
            self.get_logger().info(f"[GRASP] {obj_type}: FIXED grasp_yaw={fixed_yaw:.1f}° (ignoring ICP)")
            return fixed_rad
        
        symmetries = self.object_symmetries.get(obj_type)
        
        # Cylinder: infinite symmetry - use detected orientation directly
        if symmetries is None:
            self.get_logger().info(f"[GRASP] {obj_type}: infinite symmetry, grasp_yaw={math.degrees(detected_yaw):.1f}°")
            return detected_yaw
        
        # Normalize detected yaw to [0, 2π)
        detected_norm = detected_yaw % (2 * math.pi)
        if detected_norm < 0:
            detected_norm += 2 * math.pi
        
        # Find nearest symmetry axis
        best_axis = 0.0
        min_distance = float('inf')
        
        for sym_deg in symmetries:
            sym_rad = math.radians(sym_deg)
            # Compute shortest angular distance
            diff = detected_norm - sym_rad
            while diff > math.pi:
                diff -= 2 * math.pi
            while diff < -math.pi:
                diff += 2 * math.pi
            
            if abs(diff) < min_distance:
                min_distance = abs(diff)
                best_axis = sym_rad
        
        # Apply grasp offset (e.g., 90° for heart to grasp perpendicular to symmetry axis)
        offset = math.radians(self.grasp_offset.get(obj_type, 0.0))
        final_yaw = best_axis + offset
        
        self.get_logger().info(
            f"[GRASP] {obj_type}: detected={math.degrees(detected_yaw):.1f}°, "
            f"axis={math.degrees(best_axis):.1f}°, offset={math.degrees(offset):.1f}°, "
            f"final={math.degrees(final_yaw):.1f}°"
        )
        
        return final_yaw

    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    def transform_detection(self, obj_type: str) -> Optional[PoseStamped]:
        """Transform using TF2 - ICP outputs reasonable coords, just need frame transform."""
        if obj_type not in self.detected_objects: return None
        
        det = self.detected_objects[obj_type]
        raw_pose = det['raw_pose']
        camera_frame = det['source_frame']  # "azure_rgb"
        
        self.get_logger().info(
            f"[TF2] {obj_type} RAW: frame={raw_pose.header.frame_id} "
            f"pos=({raw_pose.pose.position.x:.3f}, {raw_pose.pose.position.y:.3f}, {raw_pose.pose.position.z:.3f})"
        )
        
        # ICP already outputs reasonable coords - just need to transform frame
        try:
            # Set correct frame (strip the /object_type suffix)
            pose_to_transform = PoseStamped()
            pose_to_transform.header.frame_id = camera_frame  # azure_rgb
            pose_to_transform.header.stamp = self.get_clock().now().to_msg()
            pose_to_transform.pose = raw_pose.pose
            
            # Transform from camera frame to base_link
            transform = self.tf_buffer.lookup_transform(
                self.planning_frame,  # target: base_link
                camera_frame,         # source: azure_rgb
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            pose_in_base = do_transform_pose_stamped(pose_to_transform, transform)
            
            # Override Z to block center height (table at 0.775 + half of 7cm block = 0.81)
            pose_in_base.pose.position.z = 0.890  # Lowered 0.5cm (was 0.895)
            
            # Apply per-object calibration offset to correct systematic detection errors
            # Look up object-specific offset, fall back to default if not found
            default_offset = {'x': -0.025, 'y': -0.01}
            obj_offset = self.calibration_offsets.get(obj_type, default_offset)
            calibration_offset_x = obj_offset['x']
            calibration_offset_y = obj_offset['y']
            pose_in_base.pose.position.x += calibration_offset_x
            pose_in_base.pose.position.y += calibration_offset_y
            
            self.get_logger().info(
                f"[TF2] {obj_type} in base_link: "
                f"({pose_in_base.pose.position.x:.3f}, {pose_in_base.pose.position.y:.3f}, {pose_in_base.pose.position.z:.3f}) "
                f"[offset: x{calibration_offset_x*1000:+.0f}mm, y{calibration_offset_y*1000:+.0f}mm]"
            )
            
            return pose_in_base
            
        except Exception as e:
            self.get_logger().error(f"[TF2] Transform failed: {e}")
            return None

    def create_grasp_pose(self, position: list, grasp_yaw: float = 0.0) -> Pose:
        """Create a grasp pose at position with optional yaw rotation.
        
        Args:
            position: [x, y, z] in base_link frame
            grasp_yaw: rotation around Z axis (radians) to align with object
        """
        pose = Pose()
        pose.position.x = position[0]
        pose.position.y = position[1]
        pose.position.z = position[2] + self.tool_offset_z
        
        # Base orientation: gripper pointing down (rotate 180° around X)
        # Then apply grasp_yaw rotation around Z axis
        q = quaternion_from_euler(math.pi, 0.0, grasp_yaw) 
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]
        return pose

    def compute_ik(self, target_pose: Pose) -> bool:
        """Compute and display IK solution for target pose."""
        from moveit_msgs.msg import PositionIKRequest
        
        # Error code meanings for MoveIt
        ERROR_CODES = {
            1: "SUCCESS",
            -1: "FAILURE",
            -2: "PLANNING_FAILED", 
            -3: "INVALID_MOTION_PLAN",
            -4: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
            -5: "CONTROL_FAILED",
            -6: "UNABLE_TO_AQUIRE_SENSOR_DATA",
            -7: "TIMED_OUT",
            -10: "START_STATE_IN_COLLISION",
            -11: "START_STATE_VIOLATES_PATH_CONSTRAINTS",
            -12: "GOAL_IN_COLLISION",
            -31: "NO_IK_SOLUTION",
            -32: "INVALID_LINK_NAME",
            -33: "INVALID_GROUP_NAME",
            -34: "INVALID_GOAL_CONSTRAINTS",
            -35: "INVALID_ROBOT_STATE",
            -36: "INVALID_OBJECT_NAME",
        }
        
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group_name
        req.ik_request.ik_link_name = self.ee_link
        req.ik_request.robot_state.is_diff = True
        req.ik_request.avoid_collisions = False  # Don't check collisions in IK
        
        # Set target pose
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = self.planning_frame
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = target_pose
        req.ik_request.pose_stamped = pose_stamped
        
        # Timeout
        req.ik_request.timeout.sec = 5
        
        self.get_logger().info(f"[IK DEBUG] group={self.group_name}, link={self.ee_link}, frame={self.planning_frame}")
        self.get_logger().info(f"[IK DEBUG] target: pos=({target_pose.position.x:.3f}, {target_pose.position.y:.3f}, {target_pose.position.z:.3f})")
        self.get_logger().info(f"[IK DEBUG] target: quat=({target_pose.orientation.x:.3f}, {target_pose.orientation.y:.3f}, {target_pose.orientation.z:.3f}, {target_pose.orientation.w:.3f})")
        
        # Call IK service
        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if future.result() is None:
            self.get_logger().error("IK service call failed - no response!")
            return False
            
        result = future.result()
        error_name = ERROR_CODES.get(result.error_code.val, "UNKNOWN")
        
        if result.error_code.val == 1:  # SUCCESS
            joints = result.solution.joint_state
            self.get_logger().info(f"✓ IK SOLUTION FOUND for pose ({target_pose.position.x:.3f}, {target_pose.position.y:.3f}, {target_pose.position.z:.3f}):")
            for name, pos in zip(joints.name, joints.position):
                if 'right_arm' in name:
                    self.get_logger().info(f"  {name}: {math.degrees(pos):.1f}°")
            return True
        else:
            self.get_logger().error(f"✗ NO IK SOLUTION for pose ({target_pose.position.x:.3f}, {target_pose.position.y:.3f}, {target_pose.position.z:.3f})")
            self.get_logger().error(f"  Error code: {result.error_code.val} ({error_name})")
            return False

    def move_to_pose_standard(self, target_pose: Pose):
        g = MoveGroup.Goal()
        g.request.group_name = self.group_name
        g.request.pipeline_id = "ompl"  # Use OMPL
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
        oc.absolute_x_axis_tolerance = 0.1   # ~6° - nearly perpendicular to table
        oc.absolute_y_axis_tolerance = 0.1   # ~6° - nearly perpendicular to table  
        oc.absolute_z_axis_tolerance = 0.1  # Allow gripper rotation around vertical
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
        if res and res.accepted:
            self.get_logger().info("Motion goal accepted, executing...")
            res_future = res.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=20.0)
            self.get_logger().info("Motion completed")
            return True
        else:
            self.get_logger().error("Motion planning FAILED! Goal not accepted.")
            return False

    def control_gripper(self, pos, wait_time=1.0):
        """Control gripper using either topic (sim) or service (real hardware).
        
        Args:
            pos: Normalized position -0.6 (open) to 0.0 (closed)
                 For service: converted to mm (160 open to 0 closed)
        """
        if self.gripper_client is not None:
            # Real hardware: call RG6 service
            # Convert: position = -0.6 -> width = 160mm (open)
            #          position = 0.0 -> width = 0mm (closed)
            width_mm = (-pos) * (160.0 / 0.6)
            width_mm = max(0.0, min(160.0, width_mm))  # Clamp to valid range
            
            self.get_logger().info(f"Calling gripper service: {width_mm:.1f}mm (from pos {pos:.3f})")
            
            request = Rg6.Request()
            request.target_width = width_mm
            
            future = self.gripper_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=7.0)
            
            if future.done():
                response = future.result()
                if response and response.success:
                    self.get_logger().info(f"Gripper moved to {width_mm:.1f}mm")
                else:
                    self.get_logger().warn("Gripper service returned failure")
            else:
                self.get_logger().error("Gripper service call timed out")
        else:
            # Simulation: publish to topic
            self.get_logger().info(f"Publishing gripper command (sim): {pos:.3f}")
            msg = Float64MultiArray()
            msg.data = [float(pos)]
            self.gripper_pub.publish(msg)
        
        time.sleep(wait_time)

    def move_cartesian_lift(self, lift_height: float = 0.05):
        """Lift straight up by lift_height meters using Cartesian path."""
        if not self.current_joint_state:
            self.get_logger().warn("No joint state for Cartesian lift")
            return False
            
        # Create target pose as current pose + vertical lift
        target_pose = Pose()
        # Use the same XY as current, but we don't know exact current pose
        # So we'll use a simpler approach: just command relative motion
        # For now, get current EE pose from TF
        try:
            transform = self.tf_buffer.lookup_transform(
                self.planning_frame, self.ee_link, 
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)
            )
            target_pose.position.x = transform.transform.translation.x
            target_pose.position.y = transform.transform.translation.y
            target_pose.position.z = transform.transform.translation.z + lift_height
            target_pose.orientation.x = transform.transform.rotation.x
            target_pose.orientation.y = transform.transform.rotation.y
            target_pose.orientation.z = transform.transform.rotation.z
            target_pose.orientation.w = transform.transform.rotation.w
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed for Cartesian lift: {e}")
            return False
        
        req = GetCartesianPath.Request()
        req.header.frame_id = self.planning_frame
        req.group_name = self.group_name
        req.link_name = self.ee_link
        req.waypoints = [target_pose]
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.start_state = RobotState()
        req.start_state.joint_state = self.current_joint_state
        
        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        response = future.result()
        
        if response and response.fraction > 0.95:
            exec_goal = ExecuteTrajectory.Goal()
            exec_goal.trajectory = response.solution
            exec_future = self.execute_client.send_goal_async(exec_goal)
            rclpy.spin_until_future_complete(self, exec_future, timeout_sec=10.0)
            result = exec_future.result()
            if result and result.accepted:
                result_future = result.get_result_async()
                rclpy.spin_until_future_complete(self, result_future, timeout_sec=20.0)
                self.get_logger().info(f"Cartesian lift {lift_height*100:.0f}cm completed")
                return True
        
        self.get_logger().warn(f"Cartesian lift failed (fraction: {response.fraction if response else 0.0})")
        return False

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
            "right_arm_onrobot_rg6_base_link",
            "right_arm_wrist_1_link",
            "right_arm_wrist_2_link",
            "right_arm_wrist_3_link",
            "right_arm_tool0"
        ]
        
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"Attached '{object_name}' to gripper")
        time.sleep(0.5)

    def detach_object(self, object_name: str):
        """Detach object from gripper and remove from collision world."""
        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = object_name
        attached_obj.object.operation = CollisionObject.REMOVE
        
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"Detached '{object_name}' from gripper")
        time.sleep(0.3)
        
        # Also remove from collision world entirely
        collision_obj = CollisionObject()
        collision_obj.header.frame_id = self.planning_frame
        collision_obj.header.stamp = self.get_clock().now().to_msg()
        collision_obj.id = object_name
        collision_obj.operation = CollisionObject.REMOVE
        self.collision_object_pub.publish(collision_obj)
        self.get_logger().info(f"Removed '{object_name}' from collision world")
        time.sleep(0.5)

    def move_to_joint_positions(self, target_positions: list, duration_sec: float = 10.0):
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
        
        # Wait for TF and detection to stabilize after reaching observation pose
        self.get_logger().info("Waiting for detection to stabilize (6s)...")
        time.sleep(6.0)

        # Determine which objects to process
        if self.target_object:
            # Single object mode
            objects_to_pick = [self.target_object]
            self.get_logger().info(f"Single object mode: {self.target_object}")
        else:
            # Sequence mode - pick all objects in order
            objects_to_pick = self.pick_sequence
            self.get_logger().info(f"Sequence mode: {objects_to_pick}")
        
        for obj_target in objects_to_pick:
            self.get_logger().info(f"========== Processing: {obj_target} ==========")
            
            # Reset detection for next object
            self.detection_frozen = False
            # NOTE: Don't clear detected_objects - ICP publishes once and clearing loses those detections
            # self.detected_objects.clear()
            # self.detected_orientations.clear()
            
            # Wait for new detections to stabilize
            self.get_logger().info(f"Waiting for {obj_target} detection to stabilize (10s)...")
            time.sleep(10.0)
            
            target_pose = None
            
            if self.manual_mode:
                self.get_logger().info(f"Manual mode: Getting {obj_target}")
                pos = self.object_positions[obj_target]
                target_pose = PoseStamped()
                target_pose.pose.position.x = pos[0]
                target_pose.pose.position.y = pos[1]
                target_pose.pose.position.z = pos[2]
            else:
                # Map user-friendly name to ICP template name
                icp_name = self.name_map.get(obj_target, obj_target)
                self.get_logger().info(f"Vision mode: Waiting for {obj_target} (ICP: {icp_name})...")
                start_wait = time.time()
                while (time.time() - start_wait) < 15.0:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    if icp_name in self.detected_objects:
                        target_pose = self.transform_detection(icp_name)
                        if target_pose: break
                
            if not target_pose:
                self.get_logger().error(f"Target '{obj_target}' not found! Skipping...")
                continue
            
            # Run pick and place for this object
            self._pick_and_place_object(obj_target, target_pose)
        
        self.get_logger().info("========== Sequence complete! ==========")

    def _pick_and_place_object(self, obj_target: str, target_pose: PoseStamped):
        """Execute pick and place for a single object."""

        pick_pos = [target_pose.pose.position.x, target_pose.pose.position.y, target_pose.pose.position.z]
        
        # Freeze detection - use the orientation from when we first detected the object
        # This prevents ICP updates from corrupting the orientation once we start moving
        self.detection_frozen = True
        self.get_logger().info(f"[DETECTION] Frozen - using orientation captured at detection time")
        
        # Compute optimal grasp yaw to align with object symmetry axis
        grasp_yaw = 0.0
        icp_name = self.name_map.get(obj_target, obj_target)
        if icp_name in self.detected_orientations:
            detected_yaw = self.detected_orientations[icp_name]
            grasp_yaw = self.compute_grasp_yaw(detected_yaw, obj_target)
        
        grasp_pose = self.create_grasp_pose(pick_pos, grasp_yaw)
        approach_pose = self.create_grasp_pose(pick_pos, grasp_yaw)
        approach_pose.position.z += self.approach_distance

        self.get_logger().info(f"Picking {obj_target} at ({pick_pos[0]:.3f}, {pick_pos[1]:.3f}, {pick_pos[2]:.3f})")
        
        # Check IK for approach and grasp poses BEFORE attempting motion
        if not self.skip_ik_check:
            self.get_logger().info("=== Checking IK for approach pose ===")
            approach_ik_ok = self.compute_ik(approach_pose)
            self.get_logger().info("=== Checking IK for grasp pose ===")
            grasp_ik_ok = self.compute_ik(grasp_pose)
            
            # ABORT if IK fails for either pose - don't attempt impossible motions
            if not approach_ik_ok:
                self.get_logger().error(f"IK FAILED for approach pose! Cannot pick {obj_target}. Skipping.")
                return
            if not grasp_ik_ok:
                self.get_logger().error(f"IK FAILED for grasp pose! Cannot pick {obj_target}. Skipping.")
                return
        else:
            self.get_logger().warn("=== SKIPPING IK CHECK (skip_ik_check=True) - letting MoveGroup try directly ===")
        
        self.control_gripper(self.gripper_open)
        if not self.move_to_pose_standard(approach_pose):
            self.get_logger().error("Approach failed! Aborting.")
            return
        time.sleep(0.5)
        if not self.move_to_pose_standard(grasp_pose):
            self.get_logger().error("Grasp motion failed! Aborting.")
            return
        time.sleep(0.5)
        
        # Close gripper (use per-object grip if defined)
        # NOTE: attach_object disabled - not tracking grasped object collisions
        grip_close = self.gripper_close_per_object.get(obj_target, self.gripper_close)
        self.control_gripper(grip_close)
        # self.attach_object(obj_target, size=[0.05, 0.05, 0.05])
        
        # Go to observation pose but preserve current wrist_3 to prevent rotation
        self.get_logger().info("Lifting to observation pose (preserving wrist angle)...")
        lift_joints = list(self.observation_rad)  # Copy observation pose
        
        # Preserve current wrist_3 angle
        if self.current_joint_state:
            try:
                wrist_3_idx = list(self.current_joint_state.name).index('right_arm_wrist_3_joint')
                current_wrist_3 = self.current_joint_state.position[wrist_3_idx]
                
                # Cube: rotate counter-clockwise by 45 degrees after pick
                hole_name = self.reverse_name_map.get(obj_target, obj_target)
                if hole_name == 'cube':
                    current_wrist_3 += math.radians(45.0)  # Counter-clockwise
                    self.get_logger().info(f"Cube: adding +45° rotation, wrist_3={math.degrees(current_wrist_3):.1f}°")
                else:
                    self.get_logger().info(f"Preserving wrist_3={math.degrees(current_wrist_3):.1f}°")
                
                lift_joints[5] = current_wrist_3
            except ValueError:
                pass
        
        self.move_to_joint_positions(lift_joints)

        self.get_logger().info(f"Placing {obj_target}...")
        
        # Map ICP name to hole position name (circle->cylinder, square->cube, etc.)
        hole_name = self.reverse_name_map.get(obj_target, obj_target)
        
        if hole_name in self.hole_joint_positions:
            joints_deg = list(self.hole_joint_positions[hole_name])  # Make a copy
            
            # Get the ICP template name for orientation lookup
            icp_name = self.name_map.get(hole_name, obj_target)
            
            # Check if object has infinite symmetry (like cylinder, heart)
            symmetries = self.object_symmetries.get(hole_name)
            if symmetries is None:
                # Infinite symmetry: ALWAYS preserve current wrist_3 angle (no rotation)
                if self.current_joint_state:
                    try:
                        wrist_3_idx = list(self.current_joint_state.name).index('right_arm_wrist_3_joint')
                        current_wrist_3 = self.current_joint_state.position[wrist_3_idx]
                        joints_deg[5] = math.degrees(current_wrist_3)
                        self.get_logger().info(
                            f"[SYMMETRY] {hole_name}: NO ROTATION - preserving wrist_3={joints_deg[5]:.1f}°"
                        )
                    except ValueError:
                        self.get_logger().warn("Could not find wrist_3 joint state")
            elif icp_name in self.detected_orientations and hole_name in self.hole_orientations:
                # Finite symmetry: adjust wrist_3 to align object with hole
                detected_yaw = self.detected_orientations[icp_name]  # radians
                hole_yaw = math.radians(self.hole_orientations[hole_name])  # convert to radians
                
                # Finite symmetry: start from CURRENT wrist_3, not preset, and add correction
                yaw_correction = self.snap_to_nearest_symmetry(detected_yaw, hole_yaw, obj_target)
                
                # SAFETY: Limit rotation to ±90° to prevent cable damage
                MAX_ROTATION_DEG = 90.0
                yaw_correction_deg = math.degrees(yaw_correction)
                if abs(yaw_correction_deg) > MAX_ROTATION_DEG:
                    clamped = max(-MAX_ROTATION_DEG, min(MAX_ROTATION_DEG, yaw_correction_deg))
                    self.get_logger().warn(
                        f"[SAFETY] Rotation clamped: {yaw_correction_deg:.1f}° → {clamped:.1f}° (max ±{MAX_ROTATION_DEG}°)"
                    )
                    yaw_correction_deg = clamped
                
                if self.current_joint_state:
                    try:
                        wrist_3_idx = list(self.current_joint_state.name).index('right_arm_wrist_3_joint')
                        current_wrist_3_deg = math.degrees(self.current_joint_state.position[wrist_3_idx])
                        joints_deg[5] = current_wrist_3_deg + yaw_correction_deg
                        self.get_logger().info(
                            f"[SYMMETRY] {obj_target}: current_wrist={current_wrist_3_deg:.1f}°, "
                            f"correction={yaw_correction_deg:.1f}°, final={joints_deg[5]:.1f}°"
                        )
                    except ValueError:
                        # Fallback to preset if can't get current
                        joints_deg[5] += yaw_correction_deg
                else:
                    joints_deg[5] += yaw_correction_deg
            
            joints_rad = [math.radians(x) for x in joints_deg]
            self.move_to_joint_positions(joints_rad)
            
            # Detach before releasing - disabled since attach is disabled
            # self.detach_object(obj_target)
            self.control_gripper(self.gripper_open)

        self.get_logger().info("Returning to Observation...")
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