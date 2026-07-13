#!/bin/bash
set +e

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash
source /home/nvidia/yuan_ws/install/setup.bash

RUN_DIR="/home/nvidia/yuan_ws/logs/latest"
echo "[yuan] call route save service..."
ros2 service call /route_recorder_yuan/save std_srvs/srv/Trigger "{}" | tee "$RUN_DIR/save_route_result.txt"

if [ -d "$RUN_DIR" ]; then
  /home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$RUN_DIR/debug_after_save" > "$RUN_DIR/collect_debug_after_save.log" 2>&1 || true
fi
