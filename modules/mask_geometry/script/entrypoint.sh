#!/usr/bin/env bash
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash" --
source /opt/vision_interfaces/install/local_setup.bash --
source /opt/pipeline_scheduler_msgs/install/local_setup.bash --
source /opt/app/install/local_setup.bash --
set -u
