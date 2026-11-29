FROM ros:jazzy-ros-base

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions \
    ros-jazzy-behaviortree-cpp ros-jazzy-generate-parameter-library \
    ros-jazzy-lanelet2 ros-jazzy-vision-msgs ros-jazzy-ament-cmake-gtest \
    libeigen3-dev catch2 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
CMD ["bash", "/repo/docs/behaviour-v2/reproduction/check.sh"]
