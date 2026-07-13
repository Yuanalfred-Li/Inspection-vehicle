#!/bin/bash
set +e

DATA="${1:-true}"

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash
source /home/nvidia/yuan_ws/install/setup.bash

ros2 service call /waypoint_nav_yuan/enable std_srvs/srv/SetBool "{data: $DATA}"

RUN_DIR="/home/nvidia/yuan_ws/logs/latest"
if [ -d "$RUN_DIR" ]; then
  echo "$(date) enable_nav_yuan $DATA" >> "$RUN_DIR/nav_enable_history.log"
fi
