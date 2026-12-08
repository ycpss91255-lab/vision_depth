# Test/dev image of the mask_geometry node: the ros_node-rs shared image
# (ROS 2 Humble + Rust 1.85 + rosidl_generator_rs + colcon cargo plugins)
# plus what `just test` needs:
#   - vision_interfaces at a fixed tag, built once into /opt/vision_interfaces
#     (Rust bindings for ros_env::vision_interfaces); source its setup.bash
#     after /opt/ros/humble/setup.bash.
#   - PyYAML + jsonschema for script/lint/param_schema.sh.
#   - bats-core (pinned) for the node-level specs in test/bats/.
FROM ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base

SHELL ["/bin/bash", "-euo", "pipefail", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3-yaml \
        python3-jsonschema \
        procps \
        && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

ARG BATS_VERSION="v1.11.1"
RUN git clone --depth 1 --branch "${BATS_VERSION}" \
        https://github.com/bats-core/bats-core.git /tmp/bats-core && \
    /tmp/bats-core/install.sh /usr/local && \
    rm -rf /tmp/bats-core

# Interfaces are pinned by tag (vision_interfaces README; D23).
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
