# Separate from the live coordinator and inference services.
FROM ros:jazzy-ros-base-noble
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-topic-tools ros-jazzy-rmw-cyclonedds-cpp \
    python3-colcon-common-extensions python3-yaml python3-numpy \
    libegl1 libgl1 libgl1-mesa-dri mesa-utils-extra procps \
    build-essential cmake && rm -rf /var/lib/apt/lists/*
ENV EDGEAI_ROS_BACKEND=native EDGEAI_BUILD_ROOT=/opt/edgeai/benchmark-build
WORKDIR /opt/edgeai/project
CMD ["sleep", "infinity"]
