# Use NVIDIA CUDA base image with Ubuntu 22.04
FROM nvidia/cuda:12.4.1-devel-ubuntu22.04

# Prevent interactive prompts during build
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV ROS_WS=/robot40human_ws

# Enable universe repository (required for libsoundio1)
RUN apt-get update && \
    apt-get install -y --no-install-recommends software-properties-common && \
    add-apt-repository universe && \
    rm -rf /var/lib/apt/lists/*

# Install ROS 2 repository
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl ca-certificates gnupg lsb-release && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list && \
    rm -rf /var/lib/apt/lists/*

# Install system dependencies and ROS packages (libsoundio1 now available)
RUN apt-get update && apt-get install -y --no-install-recommends \
    apt-utils locales sudo \
    git nano python3 python3-pip python3-vcstool \
    python3-colcon-common-extensions python3-rosdep nodejs npm wget tmux \
    build-essential cmake pkg-config libusb-1.0-0-dev libturbojpeg0-dev \
    libgl1-mesa-glx libglib2.0-0 libxi6 libxinerama1 libxcursor1 \
    ros-humble-desktop ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-control-msgs ros-humble-xacro ros-humble-gazebo-ros \
    ros-humble-gazebo-ros2-control ros-humble-gazebo-plugins ros-humble-ros-gz \
    ros-humble-ur ros-humble-ign-ros2-control ros-humble-rosbridge-server \
    ros-humble-realsense2-camera ros-humble-realsense2-description \
    ros-humble-laser-proc ros-humble-image-publisher \
    nlohmann-json3-dev libmongoc-dev libbson-dev \
    && rm -rf /var/lib/apt/lists/*

# Install Azure Kinect SDK (with EULA auto-accept)
RUN echo 'libk4a1.4 libk4a1.4/accepted-eula-hash string 0f5d5c5de396e4fee4c0753a21fee0c1ed726cf0316204edda484f08cb266d76' | debconf-set-selections && \
    echo 'libk4a1.4 libk4a1.4/accept-eula boolean true' | debconf-set-selections && \
    cd /tmp && \
    wget -q https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4/libk4a1.4_1.4.1_amd64.deb && \
    wget -q https://packages.microsoft.com/ubuntu/18.04/prod/pool/main/libk/libk4a1.4-dev/libk4a1.4-dev_1.4.1_amd64.deb && \
    dpkg -i libk4a1.4_1.4.1_amd64.deb libk4a1.4-dev_1.4.1_amd64.deb && \
    rm -f *.deb && \
    echo 'export k4a_DIR=/usr/lib/x86_64-linux-gnu/cmake/k4a' >> /root/.bashrc

# Install GroundingDINO and SAM 2.1 dependencies for Python 3.10
# CRITICAL: Install NumPy <2 FIRST before any ML packages (cv_bridge compatibility)
RUN pip3 install --no-cache-dir 'numpy>=1.23.5,<2' 'opencv-python-headless<4.10'

# Install PyTorch with CUDA 12.4 support
RUN pip3 install --no-cache-dir \
    torch==2.4.1 torchvision==0.19.1 \
    --index-url https://download.pytorch.org/whl/cu124

# Install build tools for GroundingDINO CUDA compilation
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ninja-build \
    && rm -rf /var/lib/apt/lists/*

# Clone GroundingDINO (will be compiled in setup-workspace.sh with GPU access)
RUN cd /usr/local/src && \
    git clone https://github.com/IDEA-Research/GroundingDINO.git

# Install SAM 2.1 (Segment Anything) - this doesn't need CUDA at build time
RUN pip3 install --no-cache-dir \
    'segment-anything @ git+https://github.com/facebookresearch/segment-anything.git'

# Final check: Ensure NumPy stays <2 (some dependencies may try to upgrade)
RUN pip3 list | grep numpy && \
    python3 -c "import numpy; assert numpy.__version__ < '2', 'NumPy must be <2 for cv_bridge'"

# Copy workspace first to get .deb files
WORKDIR ${ROS_WS}
COPY . ${ROS_WS}

# Install Azure Kinect SDK from local .deb files
# Dependencies will be installed automatically via apt-get install -f
RUN if [ -f "${ROS_WS}/libk4a1.4_1.4.1_amd64.deb" ]; then \
        dpkg -i ${ROS_WS}/libk4a1.4_1.4.1_amd64.deb ${ROS_WS}/libk4a1.4-dev_1.4.1_amd64.deb || true && \
        apt-get update && apt-get install -f -y && \
        rm -rf /var/lib/apt/lists/*; \
    else \
        echo "WARNING: Azure Kinect .deb files not found, skipping installation"; \
    fi

# Configure locales and ROS
RUN locale-gen en_US.UTF-8 && \
    update-locale LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8 LANGUAGE=en_US:en && \
    echo "export LANG=en_US.UTF-8" >> /root/.bashrc && \
    echo "export LC_ALL=en_US.UTF-8" >> /root/.bashrc

RUN echo 'source /opt/ros/$ROS_DISTRO/setup.bash' >> /root/.bashrc

# Make setup script executable
RUN chmod +x ${ROS_WS}/.devcontainer/setup-workspace.sh

SHELL ["/bin/bash", "-c"]
