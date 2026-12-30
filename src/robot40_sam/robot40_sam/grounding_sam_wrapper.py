#!/usr/bin/env python3
"""
GroundingDINO + SAM 2.1 Wrapper for ROS Integration

This script provides a two-stage segmentation pipeline:
1. GroundingDINO: Text prompts → Bounding boxes
2. SAM 2.1: Bounding boxes → Segmentation masks

Communication Protocol:
- Input (stdin): JSON with {"image_b64": "<base64_image>", "prompt": "<text>"}
- Output (stdout): JSON with {"mask_b64": "<base64_mask>", "boxes": [[x1,y1,x2,y2],...], "scores": [...]}
"""

import sys
import json
import base64
import io
import traceback
from PIL import Image
import numpy as np
import torch
import cv2

# importing the dino
from groundingdino.util.inference import load_model, load_image, predict

# importing sam
from segment_anything import sam_model_registry, SamPredictor


class GroundingSAMWrapper:
    def __init__(self):
        """Initialise GroundingDINO and SAM 2.1 models."""
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        
        self.log(f"Initialising GroundingDINO + SAM 2.1 on device: {self.device}")

        import sys
        import os
        
        original_stdout = sys.stdout
        
        try:
            sys.stdout = open(os.devnull, 'w')
            
            self.log("Loading GroundingDINO from HuggingFace...")
            from huggingface_hub import hf_hub_download
            
            # load dino
            config_path = hf_hub_download(
                repo_id="ShilongLiu/GroundingDINO",
                filename="GroundingDINO_SwinT_OGC.cfg.py",
                cache_dir="/root/.cache/groundingdino"
            )
            
            checkpoint_path = hf_hub_download(
                repo_id="ShilongLiu/GroundingDINO", 
                filename="groundingdino_swint_ogc.pth",
                cache_dir="/root/.cache/groundingdino"
            )
            
            self.grounding_model = load_model(
                model_config_path=config_path,
                model_checkpoint_path=checkpoint_path,
                device=self.device
            )
            self.log("GroundingDINO loaded successfully")
            
            # load sam
            self.log("Loading SAM...")
            import urllib.request
            
            sam_checkpoint = "/root/.cache/sam/sam_vit_b_01ec64.pth"
            os.makedirs("/root/.cache/sam", exist_ok=True)
            
            if not os.path.exists(sam_checkpoint):
                self.log("Downloading SAM checkpoint...")
                url = "https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth"
                urllib.request.urlretrieve(url, sam_checkpoint)
                self.log("SAM checkpoint downloaded")
            
            model_type = "vit_b"
            sam = sam_model_registry[model_type](checkpoint=sam_checkpoint)
            sam.to(device=self.device)
            self.sam_predictor = SamPredictor(sam)
            self.log("SAM loaded successfully")
            
        except Exception as e:
            self.log(f"ERROR: Failed to initialise models: {e}")
            self.log(traceback.format_exc())
            sys.stdout.close()
            sys.stdout = original_stdout
            print(json.dumps({"status": "error", "message": str(e)}), flush=True)
            sys.exit(1)
        finally:
            if sys.stdout != original_stdout:
                sys.stdout.close()
                sys.stdout = original_stdout
        
        # the boxes config
        self.box_threshold = 0.35
        self.text_threshold = 0.35
        
        # confirm readiness
        print(json.dumps({"status": "ready"}), flush=True)
    
    def log(self, message):
        """Log to stderr (won't interfere with stdout communication)."""
        print(f"[GroundingSAM] {message}", file=sys.stderr, flush=True)
    
    def get_color_filter(self, prompt, hsv_image):
        """
        Get appropriate colour mask based on object prompt.
        
        Args:
            prompt (str): Object detection prompt (e.g., "yellow circle", "white cube")
            hsv_image (np.ndarray): Image in HSV colour space
        
        Returns:
            np.ndarray: Binary mask of pixels matching the expected top face colour
        """
        prompt_lower = prompt.lower()
        
        # determine top colour
        if "circle" in prompt_lower:
            # yellow
            lower = np.array([20, 100, 100])
            upper = np.array([30, 255, 255])
            color_mask = cv2.inRange(hsv_image, lower, upper)
        else:
            # white
            lower = np.array([0, 0, 50])
            upper = np.array([180, 30, 255])
            color_mask = cv2.inRange(hsv_image, lower, upper)
        
        return color_mask
    
    def process_request(self, request):
        """
        Process a single inference request.
        
        Args:
            request (dict): {"image_b64": str, "prompt": str}
        
        Returns:
            dict: {"mask_b64": str, "boxes": list, "scores": list}
        """
        try:
            # decode image
            image_bytes = base64.b64decode(request["image_b64"])
            image_pil = Image.open(io.BytesIO(image_bytes)).convert("RGB")
            image_np = np.array(image_pil)
            prompt = request["prompt"]
            
            self.log(f"Processing prompt: '{prompt}' | Image size: {image_pil.size}")
            
            # save temp image for the dino
            temp_path = "/tmp/temp_image.jpg"
            image_pil.save(temp_path)
            
            # dino - text to boxes
            _, image_tensor = load_image(temp_path)
            boxes, logits, phrases = predict(
                model=self.grounding_model,
                image=image_tensor,
                caption=prompt,
                box_threshold=self.box_threshold,
                text_threshold=self.text_threshold,
                device=self.device
            )
            
            self.log(f"GroundingDINO raw output: boxes={boxes.shape}, logits={logits.shape if len(logits) > 0 else 0}")
            self.log(f"GroundingDINO phrases: {phrases}")
            self.log(f"GroundingDINO logits: {logits.tolist() if len(logits) > 0 else []}")

            # boxes conversions
            h, w = image_np.shape[:2]
            boxes_cxcywh = boxes * torch.Tensor([w, h, w, h])
            boxes_cxcywh = boxes_cxcywh.cpu().numpy()
            
            boxes_xyxy = np.zeros_like(boxes_cxcywh)
            boxes_xyxy[:, 0] = boxes_cxcywh[:, 0] - boxes_cxcywh[:, 2] / 2
            boxes_xyxy[:, 1] = boxes_cxcywh[:, 1] - boxes_cxcywh[:, 3] / 2
            boxes_xyxy[:, 2] = boxes_cxcywh[:, 0] + boxes_cxcywh[:, 2] / 2
            boxes_xyxy[:, 3] = boxes_cxcywh[:, 1] + boxes_cxcywh[:, 3] / 2
            
            self.log(f"GroundingDINO found {len(boxes_xyxy)} boxes")
            
            if len(boxes_xyxy) == 0:
                # if nothing detected then emoty mask
                empty_mask = np.zeros((h, w), dtype=np.uint8)
                mask_pil = Image.fromarray(empty_mask, mode='L')
                mask_buffer = io.BytesIO()
                mask_pil.save(mask_buffer, format='PNG')
                mask_b64 = base64.b64encode(mask_buffer.getvalue()).decode('utf-8')
                
                return {
                    "status": "success",
                    "mask_b64": mask_b64,
                    "boxes": [],
                    "scores": [],
                    "num_instances": 0
                }
            
            # take only box with highest confidence
            top_box = boxes_xyxy[0:1]
            top_score = logits[0:1].cpu().numpy()
            
            self.log(f"Using top detection: box={top_box[0].tolist()}, score={top_score[0]}")
            
            # sam - box to mask
            self.sam_predictor.set_image(image_np)
            
            # mask only for the highest confidence box
            masks, scores, _ = self.sam_predictor.predict(
                box=top_box[0],
                multimask_output=False
            )
            sam_mask = (masks[0] * 255).astype(np.uint8)
            
            self.log(f"SAM 2.1 generated mask for top detection")
            
            # colour based filtering
            hsv_image = cv2.cvtColor(image_np, cv2.COLOR_RGB2HSV)
            color_mask = self.get_color_filter(prompt, hsv_image)
            
            # combine sam with the colour mask
            filtered_mask = cv2.bitwise_and(sam_mask, color_mask)
            
            # find the largest contour (the top face)
            contours, _ = cv2.findContours(filtered_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            if contours:
                # keep only the largest contour
                largest_contour = max(contours, key=cv2.contourArea)
                combined_mask = np.zeros_like(filtered_mask)
                cv2.drawContours(combined_mask, [largest_contour], -1, 255, -1)
                self.log(f"Colour filtering applied: {len(contours)} contours found, kept largest")
            else:
                # else retuen empty mask
                combined_mask = np.zeros_like(filtered_mask)
                self.log(f"WARNING: No pixels matching expected top face colour for '{prompt}'")
            
            # convert mask to base64
            mask_pil = Image.fromarray(combined_mask, mode='L')
            mask_buffer = io.BytesIO()
            mask_pil.save(mask_buffer, format='PNG')
            mask_b64 = base64.b64encode(mask_buffer.getvalue()).decode('utf-8')
            
            # prep response
            response = {
                "status": "success",
                "mask_b64": mask_b64,
                "boxes": [top_box[0].tolist()],
                "scores": [float(top_score[0])],
                "num_instances": 1
            }
            
            return response
            
        except Exception as e:
            self.log(f"ERROR during inference: {e}")
            self.log(traceback.format_exc())
            return {
                "status": "error",
                "message": str(e)
            }
    
    def run(self):
        """Main loop: read requests from stdin, process, write to stdout."""
        self.log("Ready to process requests")
        
        while True:
            try:
                # read line from stdin
                line = sys.stdin.readline()
                
                if not line:
                    self.log("EOF received, shutting down")
                    break
                
                line = line.strip()
                if not line:
                    continue
                
                # parse the request
                request = json.loads(line)
                
                # handle shutdown command
                if request.get("command") == "shutdown":
                    self.log("Shutdown command received")
                    print(json.dumps({"status": "shutdown"}), flush=True)
                    break
                
                # process inference request
                response = self.process_request(request)
                
                # finally send response
                print(json.dumps(response), flush=True)
                
            except json.JSONDecodeError as e:
                self.log(f"JSON decode error: {e}")
                print(json.dumps({"status": "error", "message": "Invalid JSON"}), flush=True)
            except KeyboardInterrupt:
                self.log("Interrupted by user")
                break
            except Exception as e:
                self.log(f"Unexpected error: {e}")
                self.log(traceback.format_exc())
                print(json.dumps({"status": "error", "message": str(e)}), flush=True)


def main():
    """Entry point."""
    wrapper = GroundingSAMWrapper()
    wrapper.run()


if __name__ == "__main__":
    main()
