# ROS2 Humble on Ubuntu 22.04.

## Cloning the workspace
```bash
git clone --branch inz --recurse-submodules https://bitbucket.org/robot40proj/robot40human_ws 
```

## Update the workspace
```bash
git pull --recurse-submodules
./build_ws.sh
```

## Setup the workspace
### Docker
For setup instructions go to [Wiki](https://bitbucket.org/robot40proj/robot40human_ws/wiki/Docker%20&%20VS%20Code%20-%20Devcontainer%20Setup)

### ROS natively
Install required packages using the script:
```bash
sudo ./install_natively.sh
```

## Working with the repository:
### Docker
- in VS Code - go to
[Wiki](https://bitbucket.org/robot40proj/robot40human_ws/wiki/Docker%20&%20VS%20Code%20-%20Devcontainer%20Setup)
- in terminal:

    first enter the container, run command:
    ```bash
    ./enter.sh
    ```
    **build** the workspace and then configure ROS:
    ```bash
    ./build_ws.sh
    source install/setup.bash
    ```
- graphic enabled (in container directory in host terminal):
    ```bash
    xhost +local:docker
    ```
### ROS natively
Go to workspace folder, **build** workspace and then configure ROS:
```bash
./build_ws.sh
source install/setup.bash
```

### Architecture of the Driver

![Simplified architecture of the robot](figures/FinishedArchitecture.jpg)

The proposed driver, shown in the figure above, aims to control the robot and retrieve data from its sensors, integrating the functionality of the manipulator driver, sensor drivers, MoveIt planning framework, and gripper controller.

The UR5 driver communicates with the robot hardware via interfaces. During start-up, it references the robot description from the Parameter Server, which is loaded from Xacro files that expand into XML-formatted URDF. Using this data, the `robot_state_publisher` node publishes TF data on the appropriate topics. The manipulator driver calls the controller manager, which starts the necessary controllers and manages their lifecycle. The `joint_state_merge` node combines positions returned by the hardware and simulates non-integrated drivers. MoveIt plans trajectories and publishes them on the appropriate controller topics. The proposed driver integrates MoveIt and the UR5 driver to ensure proper communication.

At the same time, different nodes download data from sensors:
- **Azure Kinect Driver**: Publishes RGB and depth images from the Azure Kinect sensor onto specific ROS2 topics, enabling other nodes in the system to subscribe to and process the image data.
- **Kinect 2.0 Driver**: Downloads RGB and depth data from the Kinect 2.0 sensor and publishes them onto ROS2 topics for further use within the robotic system.
- **URG Driver**: Collects data from a Hokuyo 2D LIDAR sensor and publishes it on ROS2 topics, allowing nodes to utilize the laser scan data for tasks like mapping or obstacle detection.

The last piece of the driver is a gripper service, which sends URScript to the robot with instructions for the end effector. RViz2 takes data from topics and visualizes them in the scene.

## Robot Handling Guide

### Robot Setup

#### To Switch On:
1. Activate safety switches (see Figures below).
    ![Emergency stop buttons](figures/e_stop_2.jpg)
    ![Safety button](figures/e_stop_3.jpg)
2. Connect the robot's main power strip to the power supply.
    ![Main power strip](figures/power_supply.png)
3. Activate the main switch of the base (if using the mobile base or sensors connected to the base).
![Base power switch](figures/e_stop_1.png)
4. Ensure all necessary components are plugged into the main power strip and turned on.
5. Turn on the hardware via the operator panel, set the payload to 1.5 kg, and start the robot.
6. Switch on buttons for Hokuyo sensors if needed.
    ![Hokuyo switches placement](figures/hokuyo_switches.jpg)

#### To Switch Off:
1. Shutdown computers:
    ```bash
    sudo poweroff
    ```
2. Turn off the robot arm on the operator panel.
3. Switch off Hokuyo switches.
4. Switch off the main plug strip.
5. Deactivate safety switches.

### Computer Startup

The Robot 4.0 system uses two onboard computers: the base computer (`robot40base`) and the upper platform computer (`robot40`). To start these computers:
1. Locate the physical power buttons on both computers.
2. Press the power button on each computer to start them.

### Robot Driver

To launch the robot driver:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Launch the robot driver:
    ```bash
    ros2 launch robot40_start robot40_start_robot.launch.py
    ```
3. Verify the Robot 4.0 visualization in RViz2:
    ```bash
    rviz2
    ```
4. Set the Fixed Frame to `base_link`.

### Hokuyo Sensors

#### Power On:
1. Activate the mobile base and Hokuyo switches.
2. Verify power supply by checking the red LED indicators.

#### Launch Hokuyo LIDAR Driver:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Launch the Hokuyo LIDAR driver node:
    ```bash
    ros2 launch urg_node2 urg_node2.launch.py
    ```

### Kinect 2.0

To launch the Kinect 2.0 node:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Run the Kinect 2.0 node:
    ```bash
    ros2 run kinect2ros kinect2ros
    ```

### Azure Kinect

To launch the Azure Kinect driver:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Launch the Azure Kinect driver:
    ```bash
    ros2 launch azure_kinect_ros_driver driver.launch.py overwrite_robot_description:=False depth_enabled:=True
    ```

### Gamepad

To use a gamepad controller:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Run the gamepad node:
    ```bash
    ros2 run joy game_controller_node
    ```

### MoveIt

To use MoveIt with the UR5 robot:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Launch MoveIt:
    ```bash
    ros2 launch robot40_right_ur5_moveit_config move_group.launch.py
    ```

### Gripper

To use the gripper service:
1. Source the ROS2 workspace environment:
    ```bash
    source ~/robot40human_ws/install/setup.bash
    ```
2. Run the robot40_start package:
    ```bash
    ros2 launch robot40_start robot40_start_robot.launch.py
    ```

### Remote Control

To remotely access the robot:
1. Connect to the Wi-Fi network:
    - Wi-Fi name: `ROBOT4.0`
    - Wi-Fi password: `room_321`
2. SSH into the robot computers:
    ```bash
    ssh robot40@192.168.1.58
    ssh robot40base@192.168.1.61
    ```

### Slamtec Mapper M1M1

To operate the Slamtec Mapper M1M1 sensor:
1. Connect the sensor via Wi-Fi:
    ```bash
    sudo nmcli device wifi rescan
    nmcli device wifi
    nmcli device wifi connect ESSID
    ```
2. Start the ROS Noetic container.
3. Source the ROS workspace and launch the driver node:
    ```bash
    source devel/setup.bash
    roslaunch slamware_ros_sdk slamware_ros_sdk_server_node.launch ip_address:=192.168.11.1
    ```

## OTHER

## SIMULATION

### Gazebo (Classic)
```bash
ros2 launch robot40_simulation gazebo.launch.py
```
### Gazebo (Ignition)
```bash
ros2 launch robot40_simulation ignition.launch.py
```

By default robot is **attached to the ground**. If you want to simulate the robot with **movable base** and reduced mass of the UR5 arm add the param setting to the end of the command:

```bash
static_base:=false
```

### Moving the UR5 arm
To execute test movement:
```bash
ros2 launch robot40_simulation test_move.launch.py
```

> Here may appear an **error** with the start position of joints ([publisher_joint_trajectory_controller-1] KeyError: 'right_arm_finger_joint'). To **fix** open the file:
> ```bash
> code /opt/ros/humble/lib/python3.10/site-packages/ros2_controllers_test_nodes/publisher_joint_trajectory_controller.py
> ```
> and add the following code in line 192:
> ```python
> if enum not in self.starting_point.keys():
>    continue
> ``` 

To open/close the gripper (use values in range from -0.63 to 0.63):
```bash
ros2 topic pub /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [-0.6]}" --once
```

### MoveIt
To run MoveIt, first run simulation in Gazebo and then:
```bash
ros2 launch robot40_right_ur5_moveit_config move_group.launch.py use_sim_time:=True
```

After that you can run rviz2 and use MotionPlanning plugin to move the arm:
```bash
rviz2 -d src/robot40_simulation/rviz/sim_config.rviz
```

### Docker

A Docker container is a key element in providing the right working environment for a robotics project. By using containers, it is possible to isolate the working environment, which enables easy management of dependencies and software versions. The Docker container can be managed via a terminal, providing flexibility and full control over the working environment. Once the container is running, the user can use an interactive bash shell to work on code, run applications, test functions, or debug systems.

When using Visual Studio Code, access to the container can be realized through the "Dev Containers" extension. This tool allows you to directly switch between multiple, isolated dev environments fast and make updates with safety, without touching your local machine. 

The presented bash script is designed to manage the terminal application of a Docker container used to work on a robotics project using ROS2 Humble. The script is designed to automatically start, resume, and build the container environment, which is an important element in the development process of robotic applications.

#### Container Starting Bash Script

```bash
#!/bin/bash

if [ -z "$SUDO_USER" ]; then
    user=$USER
else
    user=$SUDO_USER
fi

xhost +local:root

CONTAINER_NAME="robot40-ros2-bash"
IMAGE_NAME="ros2-robot40:humble"

if [ -f "./Dockerfile" ]; then
    echo "Building Docker image..."
    docker build -t $IMAGE_NAME .
else
    echo "Dockerfile missing in current directory. Unable to continue."
    exit 1
fi

if [ ! "$(docker ps -q -f name=$CONTAINER_NAME)" ]; then
    if [ "$(docker ps -aq -f status=exited -f name=$CONTAINER_NAME)" ]; then
        echo "Starting stopped container..."
        docker start $CONTAINER_NAME
    else
        echo "Creating new container..."
        docker run -it \
            --name=$CONTAINER_NAME \
            --shm-size=1g \
            --ulimit memlock=-1 \
            --volume="/tmp/.X11-unix:/tmp/.X11-unix" \
            --env="DISPLAY=$DISPLAY" \
            --network=host \
            $IMAGE_NAME \
            bash
    fi
else
    echo "The container is already running. Entering the environment..."
    docker exec -it $CONTAINER_NAME bash
fi
```

#### Description of the Script's Operation

- **Checking user permissions (lines 1-7):**  
  The script starts by checking whether it has been started with sudo privileges. If the user uses administrator privileges, the script identifies the correct user (`$SUDO_USER` variable); otherwise, it uses the `$USER` environment variable, which allows the correct configuration of the working environment.

- **Configuring access to X11 (lines 8-10):**  
  To allow access to the X11 server, which is necessary to work with the GUI (e.g., visualization in ROS2), the script executes the `xhost +local:root` command. This ensures that the container can use the host's graphics resources, which is especially useful when working with ROS2 visualization tools such as RViz2.

- **Building a Docker image (lines 11-20):**  
  The script checks if there is a `Dockerfile` in the current directory. If the file exists, the `docker build` command is run, which creates a Docker image named `ros2-robot40:humble`, containing the appropriate dependencies to run the ROS2 environment. If the `Dockerfile` is not found, the script exits with an error message.

- **Checking container status (lines 21-37):**  
  The script checks if the container named `robot40-ros2-bash` is currently running. If not, it checks if the container exists but has been stopped. If so, the container is resumed using the `docker start` command. If the container does not exist, a new container is created using the `docker run` command, which starts an interactive environment with the ROS2 image, including mounting the appropriate volumes, setting memory and network parameters, and accessing the graphical display.

- **Entering the container (lines 38-41):**  
  If the container is already running, the script allows the user to enter the container's operating environment using the `docker exec` command. The user is taken to the bash shell, where they can continue working on the project.

#### Automating Docker Container Initialization

As part of the implementation of a Robot 4.0 system, a custom Linux service was created to automate the process of initializing a Docker container terminal environment at system startup. This ensures a streamlined and consistent development workflow for robot programming, leveraging the ROS2 Humble framework. 

The service is designed to:
- Automatically open a terminal window upon user login.
- Navigate to the working directory containing the robot project.
- Execute the starting script, setting up the required Docker container environment for Robot 4.0 development and execution.

## TODO
- Configure scanners and cameras for simulation in Gazebo Ignition.
- Add `robot40_bringup` package with launch files for the real robot and sensors.
- Implement MoveIt motion planning node (interface).
- Remove the temporary fix for the gripper joints issue.
- Define gripper controller as an action controller for MoveIt.
- Create a branch for ROS 2 Jazzy.
