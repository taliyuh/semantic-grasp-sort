#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import subprocess
import base64
from io import BytesIO
import json

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from PIL import Image as PILImage

import numpy as np
import time
import math

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data

# import the custom message
try:
    from robot40_sam.msg import ObjectMask
    from geometry_msgs.msg import Point
except ImportError:
    pass


class SegmentationNode(Node):
    def __init__(self):
        super().__init__("segmentation_node")
        self.bridge = CvBridge()
        
        # 1 frame per 4 seconds
        self.last_run_time = 0
        self.process_interval = 4.0

        # track what already published
        self.published_objects = set()
        
        # should the mask be published once? yes
        self.declare_parameter(
            "publish_once",
            True,
            ParameterDescriptor(description="Publish each object mask to ICP only once")
        )
        self.publish_once = self.get_parameter("publish_once").get_parameter_value().bool_value

        self.declare_parameter(
            "text_prompt",
            "green heart, blue cube, red star , cream circle", 
            ParameterDescriptor(description="comma-separated object prompts")
        )

        raw_prompt = self.get_parameter("text_prompt").get_parameter_value().string_value
        self.prompts = [p.strip() for p in raw_prompt.split(',') if p.strip()]

        self.mask_publisher = self.create_publisher(Image, "/segmentation/mask", 10)
        self.viz_publisher = self.create_publisher(Image, "/segmentation/combined", 10)

        self.image_sub = self.create_subscription(
            Image, "/azure_wrist/image_raw", self.image_callback, qos_profile_sensor_data
        )

        # initialisation of models
        self.get_logger().info("Starting GroundingDINO + SAM 2.1 subprocess...")
        wrapper_path = "/robot40human_ws/src/robot40_sam/robot40_sam/grounding_sam_wrapper.py"
        python_path = "/usr/bin/python3"
        
        try:
            self.sam_process = subprocess.Popen(
                [python_path, wrapper_path],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=None,
                text=True,
                bufsize=1
            )
            
            # waiting for ready signal
            import select
            
            start_time = time.time()
            timeout = 120
            
            while time.time() - start_time < timeout:
                # check if process is still alive
                if self.sam_process.poll() is not None:
                    raise RuntimeError("Subprocess died during initialisation")
                
                # try to read with short timeout
                ready = select.select([self.sam_process.stdout], [], [], 1.0)
                if ready[0]:
                    ready_response = self.sam_process.stdout.readline()
                    if ready_response:
                        try:
                            ready_data = json.loads(ready_response)
                            if ready_data.get("status") == "ready":
                                self.get_logger().info("GroundingDINO + SAM 2.1 subprocess ready!")
                                break
                            else:
                                raise RuntimeError(f"Models failed to initialise: {ready_data}")
                        except json.JSONDecodeError as e:
                            self.get_logger().error(f"JSON decode error: {e}, line: {ready_response}")
                            raise
            else:
                # timeout reached
                raise RuntimeError("Timeout waiting for model initialisation")
                
        except Exception as e:
            self.get_logger().error(f"Failed to start segmentation models: {e}")
            raise

        self.get_logger().info(f"Node ready. Processing every {self.process_interval}s.")

        self.object_mask_publisher = self.create_publisher(
            ObjectMask,
            "/object_mask",
            10
        )

        self.object_mask_publishing_delay = 0.5


    # pca determines the  initial guess angle
    def get_orientation(self, mask):
        y, x = np.where(mask > 0)
        if len(x) < 10: return 0.0, (0, 0), (0, 0)

        pts = np.column_stack((x, y)).astype(np.float32)
        mean, eigenvectors = cv2.PCACompute(pts, mean=None)
        
        cx, cy = int(mean[0][0]), int(mean[0][1])
        vx, vy = eigenvectors[0]
        
        angle_rad = math.atan2(vy, vx)
        line_len = 50
        p1 = (int(cx - vx * line_len), int(cy - vy * line_len))
        p2 = (int(cx + vx * line_len), int(cy + vy * line_len))
        
        return angle_rad, p1, p2

    def image_callback(self, msg):
        now = time.time()
        if now - self.last_run_time < self.process_interval:
            return
        
        self.last_run_time = now
        self.get_logger().info("--- Processing Frame ---")

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            h, w = cv_image.shape[:2]
            
            pil_image = PILImage.fromarray(cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB))
            buffer = BytesIO()
            pil_image.save(buffer, format="JPEG")
            image_bytes = buffer.getvalue()

            viz_image = cv_image.copy()
            combined_mask = np.zeros((h, w), dtype=np.uint8)
            
            found_count = 0

            singular_object = []

            for prompt in self.prompts:
                color = ((hash(prompt) * 37) % 255, (hash(prompt) * 71) % 255, (hash(prompt) * 13) % 255)

                try:
                    # encode image to base64
                    image_b64 = base64.b64encode(image_bytes).decode('utf-8')
                    
                    # create request for segmentation subprocess
                    request = {
                        "image_b64": image_b64,
                        "prompt": prompt
                    }
                    
                    # send request to subprocess
                    self.sam_process.stdin.write(json.dumps(request) + "\n")
                    self.sam_process.stdin.flush()
                    
                    # red received response
                    response_line = self.sam_process.stdout.readline()
                    response = json.loads(response_line)
                    
                    if response.get("status") == "success":
                        # draw bounding boxes for debugging
                        boxes = response.get("boxes", [])
                        scores = response.get("scores", [])
                        for i, (box, score) in enumerate(zip(boxes, scores)):
                            if len(box) == 4:
                                x1, y1, x2, y2 = map(int, box)
                                cv2.rectangle(viz_image, (x1, y1), (x2, y2), color, 2)
                                cv2.putText(viz_image, f"{prompt} {score:.2f}", 
                                          (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 
                                          0.5, color, 2)
                        
                        # decode mask from base64
                        mask_bytes = base64.b64decode(response["mask_b64"])
                        mask_pil = PILImage.open(BytesIO(mask_bytes)).convert("L")
                        mask_np = np.array(mask_pil)

                        if mask_np.shape[:2] != (h, w):
                            mask_np = cv2.resize(mask_np, (w, h), interpolation=cv2.INTER_NEAREST)

                        # check if mask has any content
                        if np.any(mask_np > 127):
                            self.get_logger().info(f"[FOUND] '{prompt}'")
                            found_count += 1
                            
                            # convert to  binary mask
                            mask_binary = (mask_np > 127).astype(np.uint8) * 255
                            
                            # add to combined binary mask
                            combined_mask = cv2.bitwise_or(combined_mask, mask_binary)

                            angle_rad, p1, p2 = self.get_orientation(mask_binary)

                            singular_object.append(
                                {"prompt": prompt,
                                 "mask": mask_binary,
                                 "angle_rad": angle_rad})

                            mask_bool = (mask_binary > 0)
                            roi = viz_image[mask_bool]
                            color_layer = np.full_like(roi, color)
                            viz_image[mask_bool] = cv2.addWeighted(roi, 0.4, color_layer, 0.6, 0) # 60% colour opacity

                        else:
                            self.get_logger().info(f"[MISS] '{prompt}'")

                except Exception as e:
                    self.get_logger().error(f"Req error '{prompt}': {e}")


            # publish Visualisation
            viz_msg = self.bridge.cv2_to_imgmsg(viz_image, encoding="bgr8")
            viz_msg.header = msg.header
            self.viz_publisher.publish(viz_msg)

            mask_msg = self.bridge.cv2_to_imgmsg(combined_mask, encoding="mono8")
            mask_msg.header = msg.header
            self.mask_publisher.publish(mask_msg)

            # publish to icp (one by one)
            for object_data in singular_object:
                object_name = object_data["prompt"]
                
                # check if we should publish this object
                if self.publish_once:
                    if object_name in self.published_objects:
                        self.get_logger().debug(f"Skipping '{object_name}' - already published to ICP")
                        continue
                    else:
                        self.published_objects.add(object_name)
                        self.get_logger().info(f"First detection of '{object_name}' - publishing to ICP")
                
                self.publish_singular_object(object_data, msg.header)
                time.sleep(self.object_mask_publishing_delay)
            
            self.get_logger().info(f"Published. Found {found_count}/{len(self.prompts)}")

        except Exception as e:
            self.get_logger().error(f"Callback error: {e}")
    def publish_singular_object(self, object_data, header):
        object_message = ObjectMask()
        object_message.header = header

        object_message.object_name = object_data["prompt"]
        object_message.orientation_angle = object_data["angle_rad"]

        object_message.mask = self.bridge.cv2_to_imgmsg(object_data["mask"], encoding="mono8")

        self.object_mask_publisher.publish(object_message)
        self.get_logger().info(f"Published ObjectMask for '{object_data['prompt']}'")

    def __del__(self):
        """Cleanup: Terminate segmentation subprocess."""
        if hasattr(self, 'sam_process') and self.sam_process:
            try:
                # send shutdown command
                shutdown_cmd = json.dumps({"command": "shutdown"}) + "\n"
                self.sam_process.stdin.write(shutdown_cmd)
                self.sam_process.stdin.flush()
                self.sam_process.wait(timeout=5)
            except Exception:
                # force terminate if graceful shutdown fails
                self.sam_process.terminate()
                self.sam_process.wait(timeout=2)

def main(args=None):

    rclpy.init(args=args)
    node = SegmentationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()