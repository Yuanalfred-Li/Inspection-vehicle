#!/bin/bash
set +e

OUT_DIR="${1:-/home/nvidia/yuan_ws/logs/debug_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT_DIR"

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash
source /home/nvidia/yuan_ws/install/setup.bash 2>/dev/null || true

echo "[yuan] collecting debug to $OUT_DIR"

date > "$OUT_DIR/time.txt"
ros2 topic list | sort > "$OUT_DIR/topic_list.txt" 2>&1
ros2 node list > "$OUT_DIR/node_list.txt" 2>&1
ros2 service list | sort > "$OUT_DIR/service_list.txt" 2>&1

for t in /gps/data /imu/status /imu/data /local_pose_yuan /local_odom_yuan /livox/lidar /vehicle/status /cmd_vel_raw_yuan /cmd_vel; do
  name=$(echo "$t" | sed 's#/#_#g' | sed 's#^_##')
  ros2 topic info "$t" > "$OUT_DIR/${name}_info.txt" 2>&1
  timeout 5 bash -lc "ros2 topic echo $t --once | head -120" > "$OUT_DIR/${name}_echo.txt" 2>&1
  timeout 6 bash -lc "ros2 topic hz $t" > "$OUT_DIR/${name}_hz.txt" 2>&1
done

ps aux | grep -E "ros2|livox|mins200|vehicle|serial|yuan" | grep -v grep > "$OUT_DIR/processes.txt" 2>&1
echo "[yuan] debug done."
