cmake_minimum_required(VERSION 3.8)
project(robot40_icp)

# Set CMake Policy to suppress PCL_ROOT warning
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find ROS 2 Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(robot40_sam REQUIRED)

# Find Non-Ament Dependencies
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration segmentation)
find_package(Eigen3 REQUIRED)

# Create the executable
# Note: Using the path robot40_icp/icp_node.cpp as per your previous setup
add_executable(c_node robot40_icp/icp_node.cpp)

# Define include directories for non-ament packages
target_include_directories(c_node PUBLIC
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Use ament_target_dependencies for ROS packages (Handles include and linking)
ament_target_dependencies(c_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  cv_bridge
  pcl_conversions
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  robot40_sam
)

# Link non-ament libraries explicitly
target_link_libraries(c_node 
  ${PCL_LIBRARIES} 
  ${OpenCV_LIBS}
)

# Install
install(TARGETS
  c_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()