# Build from the monorepo root. See docs/eve.md for the reduced build context.
FROM ros:jazzy-ros-base AS eve
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /ws
ENV ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
RUN apt-get -o Acquire::Retries=3 update -qq && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
    build-essential git cmake ca-certificates python3-colcon-common-extensions \
    python3-pip python3-pil python3-numpy python3-scipy python3-pyproj \
    libpcl-dev libsqlite3-dev libeigen3-dev ros-jazzy-ackermann-msgs \
    ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-ros ros-jazzy-bondcpp ros-jazzy-osqp-vendor \
    ros-jazzy-rosidl-default-generators ros-jazzy-rclcpp-lifecycle ros-jazzy-rclcpp-components \
    ros-jazzy-eigen3-cmake-module ros-jazzy-diagnostic-updater ros-jazzy-pcl-conversions \
    ros-jazzy-gtsam ros-jazzy-pluginlib ros-jazzy-behaviortree-cpp ros-jazzy-generate-parameter-library \
    ros-jazzy-vision-msgs ros-jazzy-visualization-msgs ros-jazzy-small-gicp-vendor \
    ros-jazzy-lanelet2-core ros-jazzy-lanelet2-io ros-jazzy-lanelet2-routing \
    ros-jazzy-lanelet2-projection ros-jazzy-lanelet2-traffic-rules && \
    rm -rf /var/lib/apt/lists/* && \
    pip3 install --break-system-packages --no-cache-dir "embreex>=4.4,<5" "mcap>=1.2,<2" "mcap-ros2-support>=0.5,<1"
# The same commit as the WATO behaviour vendor, with explicit fetching by SHA.
RUN git init src/bt_vendor && \
    git -C src/bt_vendor fetch --depth 1 https://github.com/BehaviorTree/BehaviorTree.ROS2.git 6c6aa078ee7bc52fec98984bed4964556abf5beb && git -C src/bt_vendor checkout --detach FETCH_HEAD
COPY src/infrastructure/wato_lifecycle_manager src/wato_lifecycle_manager
COPY src/action/osqp_eigen_vendor src/osqp_eigen_vendor
COPY src/action/lattice_planning_msgs src/lattice_planning_msgs
COPY src/action/wato_trajectory_msgs src/wato_trajectory_msgs
COPY src/world_modeling/behaviour_msgs src/behaviour_msgs
COPY src/world_modeling/eidos_msgs src/eidos_msgs
COPY src/world_modeling/lanelet_msgs src/lanelet_msgs
COPY src/world_modeling/costmap_msgs src/costmap_msgs
COPY src/world_modeling/world_model_msgs src/world_model_msgs
COPY src/perception/tracking/bytetrack_cpp_vendor src/bytetrack_cpp_vendor
COPY src/perception/patchwork/patchworkpp_vendor src/patchworkpp_vendor
ENV CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install --parallel-workers 4 \
    --event-handlers console_direct+ --packages-select btcpp_ros2_interfaces behaviortree_ros2 \
    wato_lifecycle_manager osqp_eigen_vendor lattice_planning_msgs wato_trajectory_msgs \
    behaviour_msgs eidos_msgs lanelet_msgs costmap_msgs world_model_msgs bytetrack_cpp_vendor patchworkpp_vendor \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG"
COPY src/action/lattice_planning src/lattice_planning
COPY src/action/trajectory_planner src/trajectory_planner
COPY src/action/mpc_controller src/mpc_controller
COPY src/world_modeling/eidos src/eidos
COPY src/world_modeling/eidos_transform src/eidos_transform
COPY src/world_modeling/world_model src/world_model
COPY src/world_modeling/prediction src/prediction
COPY src/world_modeling/costmap src/costmap
COPY src/world_modeling/behaviour/behaviour src/behaviour
COPY src/perception/patchwork/patchwork src/patchwork
COPY src/perception/tracking/tracking src/tracking
# Generate a ROS executable for the tracking component using the ROS component macro.
RUN sed -i '/^rclcpp_components_register_nodes(/,/^)/c\rclcpp_components_register_node(tracking_lib PLUGIN "TrackingNode" EXECUTABLE tracking)' src/tracking/CMakeLists.txt && \
    source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
    colcon build --merge-install --parallel-workers 4 --continue-on-error --event-handlers console_direct+ \
    --packages-select eidos eidos_transform patchworkpp tracking prediction world_model costmap behaviour \
    lattice_planning trajectory_planner mpc_controller \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG" \
    -Dpatchworkpp_vendor_DIR=/ws/install/opt/patchworkpp_vendor/cmake \
    -DCMAKE_PREFIX_PATH=/ws/install/opt/osqp_eigen_vendor && \
    echo /ws/install/opt/osqp_eigen_vendor/lib >/etc/ld.so.conf.d/osqp-eigen.conf && ldconfig
COPY src/world_modeling/world_modeling_bringup/config install/share/world_modeling_bringup/config
COPY src/perception/perception_bringup/config install/share/perception_bringup/config
COPY src/action/action_bringup/config install/share/action_bringup/config
RUN touch install/share/ament_index/resource_index/packages/{world_modeling_bringup,perception_bringup,action_bringup}
# Pure pursuit runs as shipped. In the optional MPC controller OSQP may
# reuse borrowed buffers across a change of sparsity at standstill. Rebuild
# the solver at each sample in this isolated image, preserving its objective.
COPY src/action/ackermann_pure_pursuit src/ackermann_pure_pursuit
RUN set -e; source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; \
    src=src/mpc_controller/src/mpc_core.cpp; \
    grep -Fq 'bool needs_reinit = !solver_initialized_ || prev_N_ != N;' "$src"; \
    sed -i 's/bool needs_reinit = !solver_initialized_ || prev_N_ != N;/bool needs_reinit = true;/' "$src"; \
    cmake --build build/mpc_controller --parallel 2 && cmake --install build/mpc_controller && \
    colcon build --merge-install --packages-select ackermann_pure_pursuit \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
WORKDIR /app
COPY tools/watosim/CMakeLists.txt .
COPY tools/watosim/watosim/native watosim/native
RUN source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
    cmake -S . -B /ws/build/watosim -DWATOSIM_BUILD_TRAJECTORY=ON -DCMAKE_BUILD_TYPE=Release && \
    cmake --build /ws/build/watosim --target watosim_trajectory && \
    cmake --install /ws/build/watosim --prefix /ws/install
COPY tools/watosim/watosim watosim
RUN source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
    python3 -c 'from watosim.wato_pipeline import WatoPlan; WatoPlan()'
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && exec python3 -m watosim.eve_run \"$@\"", "watosim"]
