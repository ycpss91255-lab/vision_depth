# Image of the mask_geometry module, in the stages base's build-worker
# builds (devel-test, then devel; no runtime stage yet):
#
#   devel-base  the ros_node-rs shared image (ROS 2 Humble + Rust 1.85 +
#               rosidl_generator_rs + colcon cargo plugins) plus the pinned
#               vision_interfaces install and the Python modules the param
#               lint needs
#   devel       development image (`just test` / `just lint` run in it with
#               the module mounted at /work)
#   test-tools-stage  base's tooling image, TEST_TOOLS_IMAGE (passed by the
#               worker, and by the module justfile from .base/.version)
#   devel-test  devel + bats from test-tools
#
# Build context: this module directory (the worker's context_path). Files
# from the repo's .base are available as the named context `base`
# (main.yaml build_contexts: base=.base), read with COPY --from=base.
ARG BASE_IMAGE="ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base"
# No default on purpose: the test-tools tag follows the base release.
ARG TEST_TOOLS_IMAGE

# ---- devel-base ----------------------------------------------------------------
FROM ${BASE_IMAGE} AS devel-base

SHELL ["/bin/bash", "-euo", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

# apt-retry.sh comes with the shared image (/usr/local/libexec/base/).
RUN /usr/local/libexec/base/apt-retry.sh 4 15 -- apt-get install -y --no-install-recommends \
        python3-yaml \
        python3-jsonschema \
        procps \
        && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

# Interfaces are pinned by tag; source /opt/vision_interfaces/install/setup.bash
# after /opt/ros/humble/setup.bash (script/in_env.sh).
ARG VISION_INTERFACES_REF="v0.1.0"
RUN mkdir -p /opt/vision_interfaces/src && \
    git clone --depth 1 --branch "${VISION_INTERFACES_REF}" \
        https://github.com/ycpss91255-lab/vision_interfaces.git \
        /opt/vision_interfaces/src/vision_interfaces && \
    cd /opt/vision_interfaces && \
    set +u && source /opt/ros/humble/setup.bash && set -u && \
    colcon build --base-paths src --event-handlers console_direct+ && \
    rm -rf build log && \
    echo "${VISION_INTERFACES_REF}" > /opt/vision_interfaces/REF

# Scheduler messages (StepCommand / StepStatus / Wiring) for
# pipeline_scheduler_step, pinned by tag; built like vision_interfaces until
# ros_node-rs#9 (interfaces.repos) lands. Source
# /opt/pipeline_scheduler_msgs/install/setup.bash after ROS (script/in_env.sh).
ARG PIPELINE_SCHEDULER_REF="v0.1.1"
RUN mkdir -p /opt/pipeline_scheduler_msgs/src && \
    git clone --depth 1 --branch "${PIPELINE_SCHEDULER_REF}" \
        https://github.com/ycpss91255-lab/pipeline_scheduler.git /tmp/pipeline_scheduler && \
    mv /tmp/pipeline_scheduler/pipeline_scheduler_msgs /opt/pipeline_scheduler_msgs/src/ && \
    rm -rf /tmp/pipeline_scheduler && \
    cd /opt/pipeline_scheduler_msgs && \
    set +u && source /opt/ros/humble/setup.bash && set -u && \
    colcon build --base-paths src --event-handlers console_direct+ && \
    rm -rf build log && \
    echo "${PIPELINE_SCHEDULER_REF}" > /opt/pipeline_scheduler_msgs/REF

# ---- devel ---------------------------------------------------------------------
FROM devel-base AS devel
WORKDIR /work

# ---- test-tools ----------------------------------------------------------------
FROM ${TEST_TOOLS_IMAGE} AS test-tools-stage

# ---- devel-test ----------------------------------------------------------------
FROM devel AS devel-test
COPY --from=test-tools-stage /opt/bats /opt/bats
COPY --from=test-tools-stage /usr/lib/bats /usr/lib/bats
RUN ln -sf /opt/bats/bin/bats /usr/local/bin/bats && \
    bats --version
ENV BATS_LIB_PATH="/usr/lib/bats"
