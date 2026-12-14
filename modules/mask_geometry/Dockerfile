ARG BASE_IMAGE="ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base"
ARG TEST_TOOLS_IMAGE

FROM ${BASE_IMAGE} AS devel-base

SHELL ["/bin/bash", "-euo", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

RUN /usr/local/libexec/base/apt-retry.sh 4 15 -- apt-get install -y --no-install-recommends \
        python3-yaml \
        python3-jsonschema \
        procps \
        && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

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

ARG PIPELINE_SCHEDULER_REF="v0.2.0-rc2"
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

FROM devel-base AS devel
WORKDIR /work

FROM ${TEST_TOOLS_IMAGE} AS test-tools-stage

FROM devel AS devel-test
COPY --from=test-tools-stage /opt/bats /opt/bats
COPY --from=test-tools-stage /usr/lib/bats /usr/lib/bats
RUN ln -sf /opt/bats/bin/bats /usr/local/bin/bats && \
    bats --version
ENV BATS_LIB_PATH="/usr/lib/bats"
