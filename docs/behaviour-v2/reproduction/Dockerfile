FROM ros:jazzy-ros-base

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions python3-pyqt5 python3-pytest python3-pyproj \
    ros-jazzy-behaviortree-cpp ros-jazzy-generate-parameter-library \
    ros-jazzy-lanelet2 ros-jazzy-vision-msgs ros-jazzy-ament-cmake-gtest \
    ros-jazzy-ackermann-msgs ros-jazzy-bondcpp ros-jazzy-diagnostic-updater ros-jazzy-osqp-vendor \
    libeigen3-dev catch2 nlohmann-json3-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
CMD ["bash", "/repo/docs/behaviour-v2/reproduction/check.sh"]
