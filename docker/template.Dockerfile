# syntax=docker/dockerfile:1
ARG MODULE_SOURCE=interfacing:source
ARG MODULE_DEPS=interfacing:deps
ARG SEMVECNET_DEPLOY_BASE=deploy

################################ Rosdep Scan ################################
# Reference the 'source' stage from the module image
FROM ${MODULE_SOURCE} AS rosdep_scan
ARG MODULE_SOURCE
ARG MODULE_DEPS

# Scan for rosdeps from the source stage
# Only package.xml files are scanned, so this layer stays cacheable across
# source-code changes as long as the package manifests don't change.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN . "/opt/ros/${ROS_DISTRO}/setup.sh" && \
    if [ -n "${ISAAC_ROS_INSTALL:-}" ]; then \
      . "${ISAAC_ROS_INSTALL}/local_setup.sh"; \
    fi && \
    mkdir -p /tmp/pkgery && \
    find "${AMENT_WS}/src" -name package.xml -type f -exec cp --parents {} /tmp/pkgery \; && \
    apt-get -qq update && \
    rosdep install --from-paths /tmp/pkgery --ignore-src -r -s > /tmp/rosdep_output && \
    (grep 'apt-get install' /tmp/rosdep_output || true) \
        | awk '{print $3}' \
        | sort > /tmp/colcon_install_list && \
    (grep 'pip3 install' /tmp/rosdep_output || true) \
        | sed 's/.*pip3 install //' \
        | sed 's/ --hash=[^ ]*//g' \
        | sort > /tmp/colcon_pip_install_list

################################ Install Rosdeps ################################
# Use the dependencies stage from the module image
FROM ${MODULE_DEPS} AS rosdep_install
ARG MODULE_SOURCE
ARG MODULE_DEPS

# Install Rosdep requirements
COPY --from=rosdep_scan /tmp/colcon_install_list /tmp/colcon_install_list
COPY --from=rosdep_scan /tmp/colcon_pip_install_list /tmp/colcon_pip_install_list
RUN apt-get update && \
    if [ -s /tmp/colcon_install_list ]; then \
      xargs -a /tmp/colcon_install_list apt-fast install -qq -y --no-install-recommends; \
    fi && \
    rm -rf /var/lib/apt/lists/* && \
    if [ -s /tmp/colcon_pip_install_list ]; then \
      xargs -a /tmp/colcon_pip_install_list pip3 install --no-cache-dir; \
    fi

# Copy in source code from rosdep_scan stage (which comes from MODULE_SOURCE)
WORKDIR ${AMENT_WS}
COPY --from=rosdep_scan ${AMENT_WS}/src src

# Dependency Cleanup
WORKDIR /
RUN apt-get -qq autoremove -y && apt-get -qq autoclean && apt-get -qq clean && \
    rm -rf /root/* /root/.ros /tmp/* /var/lib/apt/lists/* /usr/share/doc/*

# RMW Configurations
COPY docker/config/rmw_zenoh_router_config.json5 ${WATONOMOUS_INSTALL}/rmw_zenoh_router_config.json5
COPY docker/config/rmw_zenoh_session_config.json5 ${WATONOMOUS_INSTALL}/rmw_zenoh_session_config.json5

# Entrypoint
COPY docker/config/wato_entrypoint.sh ${WATONOMOUS_INSTALL}/wato_entrypoint.sh
ENTRYPOINT ["/opt/watonomous/wato_entrypoint.sh"]

################################ Build ################################
FROM rosdep_install AS build

# CUDA compute capability used by CUDA-enabled vendored packages.
# Defaults to the vehicle/CI target; override with e.g. CUDASM=86 for Ampere.
ARG CUDASM=89
ARG COLCON_SKIP_PACKAGES=""

# Build and Install ROS2 packages
WORKDIR ${AMENT_WS}
RUN . "/opt/ros/${ROS_DISTRO}/setup.sh" && \
    if [ -n "${ISAAC_ROS_INSTALL:-}" ]; then \
      . "${ISAAC_ROS_INSTALL}/local_setup.sh"; \
    fi && \
    if [ -n "${COLCON_SKIP_PACKAGES}" ]; then \
      set -- --packages-skip ${COLCON_SKIP_PACKAGES}; \
    else \
      set --; \
    fi && \
    CUDASM="${CUDASM}" colcon build "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    cp -r install/. "${WATONOMOUS_INSTALL}"

################################ Test with SemVecNet ################################
# The build stage skips lanelets, so build it here, with tests, once the SDK is installed.
FROM build AS test_semvecnet
ARG CUDASM=89
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY docker/config/build_semvecnet_sdk.sh /tmp/build_semvecnet_sdk.sh
RUN --mount=type=bind,from=semvecnet_source,target=/tmp/semvecnet \
    source "/opt/ros/${ROS_DISTRO}/setup.bash" && \
    source "${ISAAC_ROS_INSTALL}/local_setup.bash" && \
    source "${WATONOMOUS_INSTALL}/local_setup.bash" && \
    CUDASM="${CUDASM}" bash /tmp/build_semvecnet_sdk.sh /tmp/semvecnet && \
    colcon build --packages-select lanelets --cmake-args -DCMAKE_BUILD_TYPE=Release \
      -Dsemvecnet_DIR="${WATONOMOUS_INSTALL}/semvecnet/lib/cmake/semvecnet" \
      -DONNXRUNTIME_ROOT="${WATONOMOUS_INSTALL}/onnxruntime_gpu_vendor"

################################ Deploy ################################
FROM build AS deploy

# Source Cleanup, Security Setup, and Workspace Setup
RUN rm -rf "${AMENT_WS:?}"/*

################################ Deploy with SemVecNet ################################
# The optional perception build points the semvecnet_source context at CUDA-SemVecNet.
FROM ${SEMVECNET_DEPLOY_BASE} AS deploy_semvecnet
ARG CUDASM=89
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR ${AMENT_WS}
# Older perception base images may predate lanelets' rosdep manifest.
RUN if [ ! -f "/opt/ros/${ROS_DISTRO}/share/lanelet2_core/cmake/lanelet2_coreConfig.cmake" ]; then \
      apt-get update && \
      apt-get install -y --no-install-recommends "ros-${ROS_DISTRO}-lanelet2-core" && \
      rm -rf /var/lib/apt/lists/*; \
    fi
COPY docker/config/wato_entrypoint.sh ${WATONOMOUS_INSTALL}/wato_entrypoint.sh
COPY src/perception/lanelets /tmp/lanelets
COPY docker/config/build_semvecnet_sdk.sh /tmp/build_semvecnet_sdk.sh
RUN --mount=type=bind,from=semvecnet_source,target=/tmp/semvecnet \
    source "/opt/ros/${ROS_DISTRO}/setup.bash" && \
    source "${ISAAC_ROS_INSTALL}/local_setup.bash" && \
    source "${WATONOMOUS_INSTALL}/local_setup.bash" && \
    gpu_ort="${WATONOMOUS_INSTALL}/onnxruntime_gpu_vendor" && \
    sdk="${WATONOMOUS_INSTALL}/semvecnet" && \
    CUDASM="${CUDASM}" bash /tmp/build_semvecnet_sdk.sh /tmp/semvecnet && \
    colcon --log-base /tmp/lanelets-log build --base-paths /tmp/lanelets \
      --build-base /tmp/lanelets-build --install-base "${WATONOMOUS_INSTALL}/lanelets_overlay" \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -Dsemvecnet_DIR="${sdk}/lib/cmake/semvecnet" -DONNXRUNTIME_ROOT="${gpu_ort}" && \
    rm -rf /tmp/build_semvecnet_sdk.sh /tmp/lanelets /tmp/lanelets-build /tmp/lanelets-log
COPY src/perception/perception_bringup/launch/perception.launch.yaml \
    ${WATONOMOUS_INSTALL}/perception_bringup/share/perception_bringup/launch/perception.launch.yaml
COPY src/perception/perception_bringup/config/perception_bringup.yaml \
    ${WATONOMOUS_INSTALL}/perception_bringup/share/perception_bringup/config/perception_bringup.yaml

################################ Develop ################################
FROM rosdep_install AS develop
ARG USERNAME
ARG USER_GID
ARG USER_UID
ARG CLAUDE_CODE

# Update Sources and Install Useful Developer Tools
# hadolint ignore=DL3009
RUN apt-get update && \
    apt-fast install -qq -y --no-install-recommends \
    tmux \
    git \
    curl \
    wget \
    htop \
    nano \
    tree \
    can-utils

# Set user in container to developer's user
# hadolint ignore=SC2086
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN existing_user=$(getent passwd ${USER_UID} | cut -d: -f1 || true) \
    && if [ -n "$existing_user" ]; then userdel -r "$existing_user" 2>/dev/null || true; fi \
    && if ! getent group ${USER_GID} >/dev/null; then groupadd --gid ${USER_GID} ${USERNAME}; fi \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m $USERNAME --shell /bin/bash \
    && apt-get update \
    && apt-get install -y --no-install-recommends sudo \
    && echo $USERNAME ALL=\(ALL\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME \
    && cp /etc/skel/.bashrc /home/$USERNAME/.bashrc \
    && cp /etc/skel/.profile /home/$USERNAME/.profile \
    && chown $USERNAME:$USERNAME /home/$USERNAME/.bashrc /home/$USERNAME/.profile \
    && chown -R "${USERNAME}":"${USERNAME}" "${AMENT_WS}" \
    && rm -rf /var/lib/apt/lists/*

USER $USERNAME

# Optionally install Claude Code
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN if [ "$CLAUDE_CODE" = "true" ]; then \
      curl -fsSL https://claude.ai/install.sh | bash; \
    fi

# Setup dev bashrc
COPY docker/config/wato_dev.bashrc ${WATONOMOUS_INSTALL}/wato_dev.bashrc
RUN echo "source ${WATONOMOUS_INSTALL}/wato_dev.bashrc" >> ~/.bashrc

# Default to opening in the AMENT_WS
WORKDIR ${AMENT_WS}
