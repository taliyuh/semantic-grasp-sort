#!/bin/bash

# Installation and setup script for robot40_icp package
# This script assumes robot40_sam is already installed and working

echo "=========================================="
echo "robot40_icp Installation and Setup Script"
echo "=========================================="

# Check if ROS2 is sourced
if [ -z "$ROS_DISTRO" ]; then
    echo "ERROR: ROS2 environment not sourced!"
    echo "Please source your ROS2 installation first:"
    echo "source /opt/ros/<distro>/setup.bash"
    exit 1
fi

echo "ROS2 Distribution: $ROS_DISTRO"

# Navigate to workspace root
# FIXED: Changed from 3 levels (../../..) to 2 levels (../..)
echo "Navigating to workspace root..."
cd "$(dirname "$0")/../.."
echo "Current directory: $(pwd)"

# Check if robot40_sam exists
if [ ! -d "src/robot40_sam" ]; then
    echo "WARNING: robot40_sam not found in 'src/robot40_sam'!"
    echo "Current contents of src:"
    ls -F src/
    echo "Please ensure robot40_sam is installed first."
    read -p "Continue anyway? (y/n) " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        exit 1
    fi
fi

# Install dependencies
echo "Installing dependencies..."
# Added -qq to reduce output spam
sudo apt-get update -qq
sudo apt-get install -y \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-opencv \
    ros-$ROS_DISTRO-cv-bridge \
    ros-$ROS_DISTRO-sensor-msgs \
    ros-$ROS_DISTRO-geometry-msgs \
    ros-$ROS_DISTRO-tf2-ros \
    ros-$ROS_DISTRO-tf2-geometry-msgs

# Install Python packages
pip3 install trimesh scipy networkx

# Generate templates
echo "Generating object templates..."
# We are currently at workspace root
if [ -f "src/robot40_icp/robot40_icp/generate_templates.py" ]; then
    python3 src/robot40_icp/robot40_icp/generate_templates.py
elif [ -f "src/robot40_icp/scripts/generate_templates.py" ]; then
    python3 src/robot40_icp/scripts/generate_templates.py
else
    echo "ERROR: Could not find generate_templates.py"
    echo "Checked: src/robot40_icp/robot40_icp/ and src/robot40_icp/scripts/"
    exit 1
fi

# Build the package
echo "Building robot40_icp package..."
# We are already at workspace root
colcon build --packages-select robot40_icp

if [ $? -eq 0 ]; then
    echo "Build successful!"
else
    echo "Build failed!"
    exit 1
fi

# Source the workspace
echo "Sourcing workspace..."
source install/setup.bash

# Test the installation
echo "Testing installation..."
ros2 pkg list | grep robot40_icp

if [ $? -eq 0 ]; then
    echo "Installation completed successfully!"
    echo ""
    echo "To use the package:"
    echo "1. Source the workspace: source install/setup.bash"
    echo "2. Run ICP node: ros2 launch robot40_icp icp.launch.py"
    echo "3. Run SAM + ICP: ros2 launch robot40_icp sam_icp.launch.py"
    echo ""
    echo "Make sure LangSAM is running on localhost:8000"
else
    echo "Installation test failed!"
    exit 1
fi

echo "=========================================="
echo "Setup complete!"
echo "=========================================="