ARG BASE_IMAGE="ghcr.io/ycpss91255-lab/ros_node-rs:v0.1.0-rc3-rust-base"
ARG RUNTIME_IMAGE="ros:humble-ros-core"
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

FROM devel-base AS builder
WORKDIR /build_ws
COPY Cargo.toml Cargo.lock src/
COPY core/ src/core/
COPY ros/ src/ros/
COPY config/ src/config/
COPY schema/ src/schema/
COPY launch/ src/launch/
RUN set +u && \
    source /opt/ros/humble/setup.bash && \
    source /opt/vision_interfaces/install/local_setup.bash && \
    source /opt/pipeline_scheduler_msgs/install/local_setup.bash && \
    set -u && \
    colcon build --base-paths src/ros --install-base /opt/app/install --cargo-args --release && \
    awk '/^pub mod / {print $3}' build/*/release/build/ros-env-*/out/interfaces.rs | sort -u > /ros-env-packages

RUN find /opt/{app,vision_interfaces,pipeline_scheduler_msgs}/install \
        -type d -path '*/share/*/rust' -prune -exec rm -rf {} +

FROM ${RUNTIME_IMAGE} AS runtime
ARG DEBIAN_FRONTEND=noninteractive
RUN --mount=type=bind,from=base,source=dist/script/docker/build,target=/tmp/apt \
    --mount=type=bind,from=base,source=dist/script/docker/build/80-base-retries,target=/etc/apt/apt.conf.d/80-base-retries \
    bash /tmp/apt/apt-retry.sh 4 15 -- apt-get install -y --no-install-recommends \
        "ros-${ROS_DISTRO}-tf2-msgs" \
        "ros-${ROS_DISTRO}-rosbag2-interfaces" && \
    apt-get clean && rm -rf /var/lib/apt/lists/*

COPY --from=builder /opt/vision_interfaces/install /opt/vision_interfaces/install
COPY --from=builder /opt/pipeline_scheduler_msgs/install /opt/pipeline_scheduler_msgs/install
COPY --from=builder /opt/app/install /opt/app/install
COPY --chmod=0755 script/entrypoint.sh /entrypoint.sh
COPY --from=base --chmod=0755 /dist/script/docker/runtime/ /usr/local/lib/base/
ENTRYPOINT ["/usr/local/lib/base/entrypoint.sh"]
CMD ["bash"]

FROM runtime AS runtime-test
COPY --from=test-tools-stage /opt/bats /opt/bats
COPY --from=test-tools-stage /usr/lib/bats /usr/lib/bats
ENV BATS_LIB_PATH="/usr/lib/bats"
COPY --from=base /dist/test/bats/smoke/shared/ /smoke_test/
COPY --from=builder /ros-env-packages /smoke_test/ros-env-packages
COPY test/bats/smoke/runtime-test/ /smoke_test/
RUN /opt/bats/bin/bats /smoke_test/
