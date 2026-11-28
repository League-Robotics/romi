# ROS 2 Kilted on Ubuntu 24.04 (arm64 on Apple Silicon, same architecture as
# the Pi) for building and testing the ROS packages, the host C++ build and the
# simulated robot. The official image is Ubuntu 24.04 + ROS 2 Kilted.
#
# Build:  docker build -t romi-ros-kilted docker/ros-kilted
# (scripts/ros-container.sh builds it on first use.)
FROM ros:kilted-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl ca-certificates \
      python3-pip python3-pytest python3-numpy python3-pil python3-serial \
      python3-colcon-common-extensions python3-rosdep \
      ros-kilted-rosidl-default-generators ros-kilted-rosidl-default-runtime \
      ros-kilted-launch-testing ros-kilted-launch-testing-ros \
      ros-kilted-tf2-ros ros-kilted-std-srvs ros-kilted-geometry-msgs \
      ros-kilted-nav-msgs ros-kilted-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

# Python dependencies of the Pi-side packages that are not available as apt
# packages in a suitable version. Ubuntu 24.04 marks the system Python as
# externally managed, hence --break-system-packages (this is a throwaway image).
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed typing_extensions \
      aiohttp websockets hatchling pytest-timeout pytest-asyncio

# The repo is mounted at /work at run time (scripts/ros-container.sh). The pure
# Python packages under python/*/src are made importable by PYTHONPATH (set by
# the script), which is equivalent to an editable install and always current.
ENV ROMI_REPO=/work
WORKDIR /work
