FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV CCACHE_DIR=/ws/.ccache

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    ccache \
    gdb \
    git \
    pkg-config \
    libeigen3-dev \
    libtbb-dev \
    libomp-dev \
    libgtest-dev \
    python3-colcon-common-extensions \
    python3-pip \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-core \
    ros-humble-nav2-costmap-2d \
    ros-humble-nav2-behavior-tree \
    ros-humble-behaviortree-cpp-v3 \
    ros-humble-grid-map \
    ros-humble-pcl-conversions \
    ros-humble-cv-bridge \
    ros-humble-tf2-ros \
    ros-humble-tf2-eigen \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-sensor-msgs \
    ros-humble-visualization-msgs \
    ros-humble-rviz2 \
    ros-humble-ament-cmake-gtest \
  && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
    mujoco>=3.2 \
    onnxruntime \
    numpy \
    scipy \
    matplotlib \
    pyyaml \
    opencv-python-headless

WORKDIR /ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
