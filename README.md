# Robotic System For Grasping and Sorting Objects of Given Shape

The project was an engineering thesis topic, created by Bartłomiej Hryniewski and Kamila Kiełb. The work is available on [Google Drive](https://drive.google.com/file/d/1-g2KR2vEGqs08c-eGh18Ury6Ij95Afkh/view?usp=sharing).
The following repository is based on the [Robot40](https://bitbucket.org/robot40proj/robot40human_ws/src/humble/) repository, created by researches and students from Poznan University of Technology. 

The following folders were created by the thesis authors:
- `src/robot40_sam`
- `src/robot40_icp`
- `src/robot40_right_ur5_moveit_config/scripts/pick_and_place`
- `.devcontainer`

The content of the following folders was modified by the authors:
- `src/robot40_simulation` - updated launch file, added map file
- `src/robot40_description` - added object meshes

The block diagram of the complete pipeline is as follows:
![Block Diagram of Perception](resources/diagram.png)

## Usage

In order to run the system:

1. Launch the Orbbec camera via SSH.

2. Connect to the robot and launch `move_group`:

3. Run the segmentation node:
    ```bash
    ros2 launch robot40_sam sam.launch.py
    ```

4. Run the ICP node:
    ```bash
    ros2 run robot40_icp c_node
    ```
    *Alternatively, use the launch file to run both nodes:*
    ```bash
    ros2 launch robot40_icp detect_objects.launch.py
    ```

5. Run the sorting script:
    ```bash
    python3 src/robot40_right_ur5_moveit_config/scripts/pick_and_place/pick_and_place_tf.py
    ```
Robot (UR5 arm + RG6 gripper) what we worked on:

![Robot](resources/robot.jpeg)

Results of segmentation:
![Segmentation results](resources/segmentation_results.png)

Results of pose refinement:
a) Pointcloud from camera feed
b) Detected objects in RVIz
c) both combined

![Pose refinement](resources/detection_results.png)

Example move sequence:

![Move sequence](resources/sequence.png)
