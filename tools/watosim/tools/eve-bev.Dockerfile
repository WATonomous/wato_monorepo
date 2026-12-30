# Optional BEVFusion overlay. Build from the WATO monorepo root after the EVE image.
# No ONNX files or TensorRT engine plans are included.
ARG EVE_BASE=watosim:eve26
FROM ros:jazzy-ros-base AS sources
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /bev/src
ARG DEEP_COMMIT=29dea45ae2d3e2c7aa8c43fcdb9dbfbe65c3299e
ARG BEV_COMMIT=08ec4db80ec768e9410c11e032e2a26dd24ded52
RUN apt-get -o Acquire::Retries=3 update -qq && \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends ca-certificates curl git && \
    rm -rf /var/lib/apt/lists/*
RUN set -e; curl --retry 3 -fsSL "https://codeload.github.com/WATonomous/deep_ros/tar.gz/${DEEP_COMMIT}" \
      | tar -xz --strip-components=1 "deep_ros-${DEEP_COMMIT}/deep_msgs"
# Fetch only the CUDA source and the sparse-convolution runtime for x86_64.
# The Python bindings, visualization tool, training data and other binaries are unused.
WORKDIR /bev/src/wato-cuda-bevfusion
RUN set -e; export GIT_LFS_SKIP_SMUDGE=1 GIT_TERMINAL_PROMPT=0; \
    git init -q; \
    git remote add origin https://github.com/WATonomous/wato-cuda-bevfusion.git; \
    git config remote.origin.promisor true; git config remote.origin.partialclonefilter blob:none; \
    git fetch --depth=1 --filter=blob:none origin "${BEV_COMMIT}"; \
    git checkout FETCH_HEAD -- CUDA-BEVFusion/src CUDA-BEVFusion/CMakeLists.txt libraries/3DSparseConvolution/libspconv/include; \
    rm -rf .git; touch COLCON_IGNORE; \
    spconv=libraries/3DSparseConvolution/libspconv/lib/x86_64_cuda13.0/libspconv.so; \
    mkdir -p "$(dirname "$spconv")"; curl --retry 3 -fsSL -o "$spconv" \
      "https://media.githubusercontent.com/media/WATonomous/wato-cuda-bevfusion/${BEV_COMMIT}/${spconv}"

FROM ${EVE_BASE}
SHELL ["/bin/bash","-o","pipefail","-c"]
# Default SM 89 targets L40. Build TensorRT plans on the target GPU.
ARG CUDA_ARCH=89
ENV AMENT_WS=/bev CUDASM=${CUDA_ARCH} SPCONV_CUDA_VERSION=13.0 CUDA_HOME=/usr/local/cuda-13.0
ENV NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=compute,utility
ENV PATH=/usr/local/cuda-13.0/bin:${PATH}
WORKDIR /bev
ARG TRT=11.4.0.106-1+cuda13.4
RUN set -e; export DEBIAN_FRONTEND=noninteractive; apt-get -o Acquire::Retries=3 update -qq; \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends ca-certificates curl; \
    curl --retry 4 -fSLs -o /tmp/cuda-keyring.deb https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb; \
    echo 'd2a6b11c096396d868758b86dab1823b25e14d70333f1dfa74da5ddaf6a06dba  /tmp/cuda-keyring.deb' | sha256sum -c -; \
    dpkg -i /tmp/cuda-keyring.deb; apt-get -o Acquire::Retries=3 update -qq; \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends cuda-nvcc-13-0 cuda-cudart-dev-13-0 cuda-nvrtc-13-0 libcublas-dev-13-0 \
    libnvinfer11=${TRT} libnvinfer-plugin11=${TRT} libnvonnxparsers11=${TRT} \
    libnvinfer-dev=${TRT} libnvinfer-plugin-dev=${TRT} libnvonnxparsers-dev=${TRT} \
    libnvinfer-headers-dev=${TRT} libnvinfer-safe-headers-dev=${TRT} libnvinfer-headers-plugin-dev=${TRT}; \
    nvcc --version; test -e /usr/local/cuda/lib64/stubs/libcuda.so; rm -rf /var/lib/apt/lists/*
RUN set -e; export DEBIAN_FRONTEND=noninteractive; apt-get -o Acquire::Retries=3 update -qq; \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends build-essential cmake python3-colcon-common-extensions protobuf-compiler libprotobuf-dev \
    ros-jazzy-rclcpp-components ros-jazzy-rclcpp-lifecycle ros-jazzy-rosidl-default-generators ros-jazzy-message-filters \
    ros-jazzy-diagnostic-updater ros-jazzy-vision-msgs ros-jazzy-visualization-msgs ros-jazzy-tf2-ros \
    ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen libeigen3-dev libopencv-dev; rm -rf /var/lib/apt/lists/*
ENV CMAKE_BUILD_PARALLEL_LEVEL=5 MAKEFLAGS=-j5
COPY --from=sources /bev/src/deep_msgs src/deep_msgs
COPY src/perception/bevfusion/cuda_bevfusion_vendor src/cuda_bevfusion_vendor
COPY --from=sources /bev/src/wato-cuda-bevfusion src/wato-cuda-bevfusion
# Build only the core and layernorm plugin. The vendor demo uses unrelated
# visualization submodules and is unnecessary for the ROS executable.
RUN set -e; source /opt/ros/jazzy/setup.bash; \
    echo 'ce71e330d9fb218a798ccc37c9c42692f9a2c6bb0d48c53bfe7cdf874322e396  src/wato-cuda-bevfusion/libraries/3DSparseConvolution/libspconv/lib/x86_64_cuda13.0/libspconv.so' | sha256sum -c -; \
    sed -i '/--build <BINARY_DIR>$/s/$/ --target bevfusion_core custom_layernorm/' src/cuda_bevfusion_vendor/CMakeLists.txt; \
    colcon build --merge-install --parallel-workers 2 --packages-select deep_msgs cuda_bevfusion_vendor \
      --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
COPY src/perception/bevfusion/bevfusion src/bevfusion
RUN set -e; source /opt/ros/jazzy/setup.bash; source /bev/install/setup.bash; \
    colcon build --merge-install --packages-select bevfusion --event-handlers console_direct+ --cmake-args \
    -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O1 -DNDEBUG" -DBUILD_TESTING=OFF -DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCH} \
    -DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,/bev/install/opt/cuda_bevfusion_vendor/cuda_stubs; \
    test -e /bev/install/lib/bevfusion/bevfusion_node; rm -rf /bev/install/opt/cuda_bevfusion_vendor/cuda_stubs; \
    echo /bev/install/opt/cuda_bevfusion_vendor/lib > /etc/ld.so.conf.d/ros-bevfusion.conf; ldconfig
ENV ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
WORKDIR /app
ENTRYPOINT ["/bin/bash","-c","source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && source /bev/install/local_setup.bash && exec python3 -m watosim.eve_run \"$@\"","watosim"]
