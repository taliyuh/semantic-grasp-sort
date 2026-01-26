cmake_minimum_required(VERSION 3.8)
project(robot40_sam)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObjectMask.msg"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)

# Install Python modules manually
install(DIRECTORY robot40_sam
  DESTINATION lib/python3.10/site-packages
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

# Install Python executables
install(PROGRAMS
  robot40_sam/segmentation_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME segmentation_node
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
