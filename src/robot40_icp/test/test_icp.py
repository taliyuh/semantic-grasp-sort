#!/usr/bin/env python3
"""
Test script for robot40_icp functionality
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
import cv2
from cv_bridge import CvBridge
import numpy as np
import json
import time

class ICPTester(Node):
    def __init__(self):
        super().__init__('icp_tester')
        self.bridge = CvBridge()
        
        # Publishers for testing
        self.mask_publisher = self.create_publisher(Image, '/segmentation/mask', 10)
        self.result_publisher = self.create_publisher(String, '/segmentation/result', 10)
        
        # Subscriber for poses
        self.pose_subscriber = self.create_subscription(
            PoseStamped,
            '/object_pose',
            self.pose_callback,
            10
        )
        
        self.received_poses = []
        
    def create_test_mask(self, shape_type, size=100, center=(320, 240)):
        """Create a test mask image with a specific shape"""
        mask = np.zeros((480, 640, 3), dtype=np.uint8)
        
        if shape_type == 'circle':
            cv2.circle(mask, center, size, (255, 255, 255), -1)
        elif shape_type == 'square':
            x, y = center
            cv2.rectangle(mask, (x-size, y-size), (x+size, y+size), (255, 255, 255), -1)
        elif shape_type == 'star':
            # Create star shape
            points = []
            cx, cy = center
            for i in range(10):
                angle = (i * 2 * np.pi) / 10
                if i % 2 == 0:
                    x = cx + size * np.cos(angle)
                    y = cy + size * np.sin(angle)
                else:
                    x = cx + size * 0.4 * np.cos(angle)
                    y = cy + size * 0.4 * np.sin(angle)
                points.append([int(x), int(y)])
            points = np.array(points)
            cv2.fillPoly(mask, [points], (255, 255, 255))
        
        return mask
    
    def test_basic_functionality(self):
        """Test basic ICP functionality"""
        self.get_logger().info("Testing basic ICP functionality...")
        
        # Test circle detection
        circle_mask = self.create_test_mask('circle')
        mask_msg = self.bridge.cv2_to_imgmsg(circle_mask, encoding="bgr8")
        
        result_data = {
            "objects": [
                {"class": "circle", "confidence": 0.95}
            ]
        }
        
        self.mask_publisher.publish(mask_msg)
        self.result_publisher.publish(String(data=json.dumps(result_data)))
        
        # Wait for response
        time.sleep(2)
        
        return len(self.received_poses) > 0
    
    def test_multiple_objects(self):
        """Test multiple object detection"""
        self.get_logger().info("Testing multiple object detection...")
        
        # Create mask with multiple shapes
        mask = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # Add circle
        cv2.circle(mask, (200, 200), 50, (255, 255, 255), -1)
        # Add square
        cv2.rectangle(mask, (350, 150), (450, 250), (255, 255, 255), -1)
        
        mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding="bgr8")
        
        result_data = {
            "objects": [
                {"class": "circle", "confidence": 0.9},
                {"class": "square", "confidence": 0.85}
            ]
        }
        
        self.mask_publisher.publish(mask_msg)
        self.result_publisher.publish(String(data=json.dumps(result_data)))
        
        time.sleep(2)
        
        return len(self.received_poses) >= 2
    
    def pose_callback(self, msg):
        """Callback for received poses"""
        self.received_poses.append(msg)
        self.get_logger().info(f"Received pose: {msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}")
    
    def run_tests(self):
        """Run all tests"""
        tests = [
            ("Basic functionality", self.test_basic_functionality),
            ("Multiple objects", self.test_multiple_objects)
        ]
        
        results = []
        
        for test_name, test_func in tests:
            try:
                result = test_func()
                results.append((test_name, result))
                self.get_logger().info(f"{test_name}: {'PASS' if result else 'FAIL'}")
            except Exception as e:
                self.get_logger().error(f"{test_name}: ERROR - {e}")
                results.append((test_name, False))
            
            # Clear received poses for next test
            self.received_poses.clear()
            time.sleep(1)
        
        # Summary
        self.get_logger().info("\n" + "="*50)
        self.get_logger().info("Test Results Summary")
        self.get_logger().info("="*50)
        
        passed = sum(1 for _, result in results if result)
        total = len(results)
        
        for test_name, result in results:
            status = "PASS" if result else "FAIL"
            self.get_logger().info(f"{test_name}: {status}")
        
        self.get_logger().info(f"\nPassed: {passed}/{total}")
        
        return passed == total

def main():
    rclpy.init()
    tester = ICPTester()
    
    try:
        # Wait a moment for connections
        time.sleep(1)
        
        # Run tests
        success = tester.run_tests()
        
        if success:
            print("\nAll tests passed!")
        else:
            print("\nSome tests failed!")
            
    except KeyboardInterrupt:
        print("\nTest interrupted by user")
    except Exception as e:
        print(f"\nTest error: {e}")
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()