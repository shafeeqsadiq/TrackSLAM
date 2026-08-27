FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# Install required dependencies: Gazebo, SLAM Toolbox, OpenCV, cv_bridge, etc.
RUN apt-get update && apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-plugins \
    ros-humble-slam-toolbox \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-joint-state-publisher \
    ros-humble-xacro \
    python3-opencv \
    python3-numpy \
    python3-pip \
    python3-colcon-common-extensions \
    git \
    nano \
    && rm -rf /var/lib/apt/lists/*

# Set up workspace
ENV WS_DIR=/ros2_ws
WORKDIR ${WS_DIR}

# Copy workspace source code
COPY src/ ${WS_DIR}/src/

# Source ROS 2 environment and build workspace
RUN . /opt/ros/humble/setup.sh && \
    colcon build --symlink-install

# Configure entrypoint environment
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source ${WS_DIR}/install/setup.bash" >> ~/.bashrc

CMD ["bash"]
