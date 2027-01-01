ARG BASE_IMAGE=ghcr.io/watonomous/wato_monorepo/base:jazzy-ubuntu24.04

################################ Source ################################
# NOTE: You should add in the source stage in the following order:
#   - clone git repositories -> copy source code
# This will make your builds significantly faster
FROM ${BASE_IMAGE} AS source

WORKDIR ${AMENT_WS}/src

COPY src/simulation simulation
COPY src/infrastructure/vision_msgs_markers vision_msgs_markers
COPY src/interfacing/eve_description eve_description

COPY src/wato_test wato_test

################################# Dependencies ################################
# NOTE: You should be relying on ROSDEP as much as possible
# Use this stage as a last resort
FROM ${BASE_IMAGE} AS dependencies

# Install CARLA Client API (TODO, wait for 0.10.0 to exist in pypi)
# https://pypi.org/project/carla/#history
COPY src/simulation/carla_sim/dist /opt/carla/dist
RUN pip3 install --no-cache-dir /opt/carla/dist/carla-0.10.0-cp312-cp312-linux_x86_64.whl

# Install ScenarioRunner, which runs the tests in src/simulation/sim_automated_test
# It needs the `agents` folder from the CARLA repo, which the wheel leaves out
ENV SCENARIO_RUNNER_ROOT=/opt/scenario_runner
ENV PYTHONPATH=/opt/carla/PythonAPI/carla:${AMENT_WS}/src/simulation/sim_automated_test${PYTHONPATH:+:${PYTHONPATH}}
RUN git clone --depth 1 --branch v0.10.0 \
        https://github.com/carla-simulator/scenario_runner.git /opt/scenario_runner \
    && git clone --depth 1 --branch 0.10.0 --filter=blob:none --sparse \
        https://github.com/carla-simulator/carla.git /tmp/carla \
    && git -C /tmp/carla sparse-checkout set PythonAPI/carla/agents \
    && mkdir -p /opt/carla/PythonAPI/carla \
    && cp -r /tmp/carla/PythonAPI/carla/agents /opt/carla/PythonAPI/carla/agents \
    && rm -rf /tmp/carla /opt/scenario_runner/.git
COPY src/simulation/sim_automated_test/requirements.txt /opt/scenario_runner/wato_requirements.txt
RUN pip3 install --no-cache-dir -r /opt/scenario_runner/wato_requirements.txt
