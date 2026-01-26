### tutorial ###
important! do NOT upgrade numpy to numpy>2.0

1. open simulation with azure wrist camera and selected world
ros2 launch robot40_simulation gazebo.launch.py world_name:=my_table_world.world simulate_wrist_camera:=true

2. launch move_group and rviz
ros2 launch robot40_right_ur5_moveit_config move_group.launch.py use_sim_time:=True
rviz2 -d src/robot40_simulation/rviz/sim_config.rviz

3. move arm to observation position
python3 src/robot40_right_ur5_moveit_config/scripts/move_home.py

4. run sam and icp nodes:
ros2 launch robot40_icp detect_objects.launch.py

visualising:
in rqt image view (ros2 run rqt_image_view rqt_image_view)
/segmentation/mask - displays mask that sam sends to icp
/segmentation/combined - displays results of groundingDino + sam 

in rviz:
/object_markers - to display obtained objects
/azure_wrist/points - to display points from RGB-D camera

output:
results are available on topic /object_poses 
ros2 topic echo /object_poses

format of the output is available in form:
def pose_callback(msg):
    # Extract object type from frame_id
    parts = msg.header.frame_id.split('/')
    if len(parts) == 2:
        object_type = parts[1]  # "heart", "cube", "star", or "cylinder"
        position = msg.pose.position
        orientation = msg.pose.orientation
        print(f"Object: {object_type}, Pos: ({position.x}, {position.y}, {position.z})")

### fixing errors ###

1. if groundingDino is not detected:

cd /opt
git clone https://github.com/IDEA-Research/GroundingDINO.git
cd GroundingDINO
pip3 install --no-cache-dir --no-deps .
pip3 install --no-cache-dir addict opencv-python-headless pycocotools 'supervision>=0.22.0' timm 'transformers>=4.30.0,<5.0' yapf
pip3 install 'numpy>=1.23.5,<2' --force-reinstall

# test it
python3 -c "import groundingdino; print('GroundingDINO installed successfully!')"

2. process dies quietly without publishing results - increase time in detect_objects.launch.py

3. build fail after opening in container
rm -rf build install log
colcon build

4. nothing happens when launching movement scripts
add --ros-args -p use_sim_time:=true
e.g.:
python3 src/robot40_right_ur5_moveit_config/scripts/move_home.py --ros-args -p use_sim_time:=true

### using moveit ###
1. launch simulation

2. launch move group
ros2 launch robot40_right_ur5_moveit_config move_group.launch.py use_sim_time:=True

3. launch rviz
rviz2 -d src/robot40_simulation/rviz/sim_config.rviz

4. run files
cd src/robot40_right_ur5_moveit_config/scripts

python3 grasp_publisher.py --ros-args --params-file settings.yaml
python3 move_home.py

# contant of files #
grasp_publisher.py - publishing data from anygrasp. run with settings.yaml
move_to_pose.py - moving to target given by coordinates. run with settings.yaml
move_home.py - moving to target given by joint positions
settings.yaml - settings for grasp_publisher and move_to_pose

poses of object in default position:
header:
  stamp:
    sec: 1902
    nanosec: 113000000
  frame_id: azure_rgb/heart
pose:
  position:
    x: -0.024557553231716156
    y: 0.06765357404947281
    z: 0.8553927826881409
  orientation:
    x: 0.028627004474401474
    y: 0.11278382688760757
    z: 0.9931090474128723
    w: -0.014043583534657955
---
header:
  stamp:
    sec: 1902
    nanosec: 945000000
  frame_id: azure_rgb/cube
pose:
  position:
    x: -0.1226305291056633
    y: 0.05228698253631592
    z: 0.864423303604126
  orientation:
    x: -0.11261723190546036
    y: 0.028632180765271187
    z: 0.022670282050967216
    w: 0.992967426776886
---
header:
  stamp:
    sec: 1903
    nanosec: 279000000
  frame_id: azure_rgb/star
pose:
  position:
    x: -0.014600534923374653
    y: 0.17762909829616547
    z: 0.8283629703521729
  orientation:
    x: -0.05911494046449661
    y: 0.10115614533424377
    z: 0.7186782360076904
    w: 0.6854019165039062
---
header:
  stamp:
    sec: 1903
    nanosec: 612000000
  frame_id: azure_rgb/cylinder
pose:
  position:
    x: -0.12756919860839844
    y: 0.16855637729167938
    z: 0.8377370524406433
  orientation:
    x: -0.11286621540784836
    y: 0.017164330929517746
    z: -0.045861199498176575
    w: 0.9924031496047974
---
