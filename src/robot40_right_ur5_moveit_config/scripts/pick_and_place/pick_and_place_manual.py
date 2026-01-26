#!/usr/bin/env python3
"""
pick_and_place_manual.py - Exact sequence: joint waypoints + Cartesian vertical moves
"""
import sys, time, math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from std_msgs.msg import Float64MultiArray
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, AttachedCollisionObject, CollisionObject, RobotState
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration as BuiltinDuration
from tf_transformations import quaternion_from_euler
from sensor_msgs.msg import JointState

class PickAndPlaceManualNode(Node):
    def __init__(self):
        super().__init__("pick_and_place_manual_node")
        
        # Hardcoded positions
        self.star_position = [0.60, 0.15, 0.800]
        self.observation_position_deg = [199.0, -126.0, -82.0, -45.0, -47.0, -24.0]
        self.star_hole_deg = [172.0, -164.0, -31.0, -90.0, -45.0, -24.0]
        
        self.gripper_open = -0.6
        self.gripper_close = 0.15
        self.tool_offset_z = 0.22
        
        self.gripper_pub = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.attached_object_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
        
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.joint_traj_client = ActionClient(self, FollowJointTrajectory, "/scaled_joint_trajectory_controller/follow_joint_trajectory")
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        
        self.get_logger().info("Waiting...")
        self.move_client.wait_for_server(timeout_sec=10.0)
        self.execute_client.wait_for_server(timeout_sec=10.0)
        self.joint_traj_client.wait_for_server(timeout_sec=10.0)
        self.cartesian_client.wait_for_service(timeout_sec=10.0)
        
        self.current_joint_state = None
        self.create_subscription(JointState, "/joint_states", lambda msg: setattr(self, 'current_joint_state', msg), 10)
        self.get_logger().info("✅ Ready!")

    def control_gripper(self, pos):
        msg = Float64MultiArray()
        msg.data = [float(pos)]
        self.gripper_pub.publish(msg)
        time.sleep(1.0)

    def attach_object(self, name):
        collision_obj = CollisionObject()
        collision_obj.header.frame_id = "right_arm_onrobot_rg6_base_link"
        collision_obj.header.stamp = self.get_clock().now().to_msg()
        collision_obj.id = name
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [0.05, 0.05, 0.05]
        collision_obj.primitives = [primitive]
        collision_obj.operation = CollisionObject.ADD
        attached_obj = AttachedCollisionObject()
        attached_obj.link_name = "right_arm_onrobot_rg6_base_link"
        attached_obj.object = collision_obj
        attached_obj.touch_links = ["right_arm_left_inner_finger", "right_arm_right_inner_finger", "right_arm_onrobot_rg6_base_link"]
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"✅ Attached '{name}'")
        time.sleep(0.5)

    def detach_object(self, name):
        attached_obj = AttachedCollisionObject()
        attached_obj.object.id = name
        attached_obj.object.operation = CollisionObject.REMOVE
        self.attached_object_pub.publish(attached_obj)
        self.get_logger().info(f"✅ Detached '{name}'")
        time.sleep(0.5)

    def move_to_joint_positions(self, positions_rad):
        traj = JointTrajectory()
        traj.joint_names = ["right_arm_shoulder_pan_joint", "right_arm_shoulder_lift_joint", "right_arm_elbow_joint", 
                           "right_arm_wrist_1_joint", "right_arm_wrist_2_joint", "right_arm_wrist_3_joint"]
        p = JointTrajectoryPoint()
        p.positions = [float(x) for x in positions_rad]
        p.velocities = [0.0] * 6
        p.time_from_start = BuiltinDuration(sec=6, nanosec=0)
        traj.points = [p]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        future = self.joint_traj_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        res = future.result()
        if res.accepted:
            res_future = res.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=10.0)

    def create_pose(self, x, y, z):
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        q = quaternion_from_euler(math.pi, 0.0, 0.0)
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]
        return pose

    def move_cartesian(self, target_pose):
        req = GetCartesianPath.Request()
        req.header.frame_id = "base_link"
        req.group_name = "right_arm"
        req.link_name = "right_arm_tool0"
        req.waypoints = [target_pose]
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        if self.current_joint_state:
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
            if result.accepted:
                result_future = result.get_result_async()
                rclpy.spin_until_future_complete(self, result_future, timeout_sec=20.0)
            return True
        else:
            self.get_logger().error(f"Cartesian fail (fraction: {response.fraction if response else 0.0})")
            return False

    def run(self):
        time.sleep(2.0)
        obs_rad = [math.radians(x) for x in self.observation_position_deg]
        hole_rad = [math.radians(x) for x in self.star_hole_deg]
        
        # 1. Home (joint)
        self.get_logger().info("1️⃣ HOME (joint)")
        self.move_to_joint_positions(obs_rad)
        time.sleep(1.0)
        self.control_gripper(self.gripper_open)
        
        # 2. 20cm above star (Cartesian for now)
        self.get_logger().info("2️⃣ 20cm above star")
        above_z = self.star_position[2] + self.tool_offset_z + 0.20
        above_pose = self.create_pose(self.star_position[0], self.star_position[1], above_z)
        self.move_cartesian(above_pose)
        time.sleep(1.0)
        
        # 3. Straight down (Cartesian)
        self.get_logger().info("3️⃣ DOWN to star (Cartesian)")
        grasp_z = self.star_position[2] + self.tool_offset_z
        grasp_pose = self.create_pose(self.star_position[0], self.star_position[1], grasp_z)
        self.move_cartesian(grasp_pose)
        time.sleep(0.5)
        
        # 4. Pick
        self.get_logger().info("4️⃣ GRASP & attach")
        self.control_gripper(self.gripper_close)
        self.attach_object("star")
        
        # 5. Straight up 10cm (Cartesian)
        self.get_logger().info("5️⃣ UP 10cm (Cartesian)")
        lift_z = grasp_z + 0.10
        lift_pose = self.create_pose(self.star_position[0], self.star_position[1], lift_z)
        self.move_cartesian(lift_pose)
        time.sleep(1.0)
        
        # 6. To place (joint)
        self.get_logger().info("6️⃣ To PLACE (joint)")
        self.move_to_joint_positions(hole_rad)
        time.sleep(1.0)
        
        # 7. Release
        self.get_logger().info("7️⃣ RELEASE")
        self.detach_object("star")
        self.control_gripper(self.gripper_open)
        time.sleep(1.0)
        
        # 8. Home (joint)
        self.get_logger().info("8️⃣ HOME (joint)")
        self.move_to_joint_positions(obs_rad)
        self.get_logger().info("✅ DONE!")

def main():
    rclpy.init()
    node = PickAndPlaceManualNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
