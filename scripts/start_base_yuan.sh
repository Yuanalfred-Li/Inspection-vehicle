#!/bin/bash
set -e

LOG_DIR="${1:-/home/nvidia/yuan_ws/logs/base_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$LOG_DIR"
ln -sfn "$LOG_DIR" /home/nvidia/yuan_ws/logs/latest_base

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash

echo "[yuan] base log dir: $LOG_DIR"

echo "[yuan] clean old processes..."
/home/nvidia/yuan_ws/scripts/kill_yuan.sh > "$LOG_DIR/kill.log" 2>&1 || true

echo "[yuan] configure sensor network..."
if [ -f /home/nvidia/ros2_humble_main/configure_network.sh ]; then
  (echo nvidia | sudo -S /home/nvidia/ros2_humble_main/configure_network.sh 30 > "$LOG_DIR/configure_network.log" 2>&1) &
fi

sleep 2

echo "[yuan] start MINS200..."
(ros2 launch mins200_tcp_demo mins200_tcp_demo.launch > "$LOG_DIR/mins200.log" 2>&1) &

sleep 2

echo "[yuan] start vehicle CAN interface..."
(ros2 launch vehicle_can_interface vehicle_interface.launch.py > "$LOG_DIR/vehicle_interface.log" 2>&1) &

sleep 2

echo "[yuan] start serial cmd_vel bridge..."
(ros2 launch serial_node serial_comm.launch.py > "$LOG_DIR/serial_comm.log" 2>&1) &

sleep 2

echo "[yuan] start Livox..."
(ros2 launch livox_ros_driver2 msg_MID360_launch.py > "$LOG_DIR/livox.log" 2>&1) &

sleep 8

ros2 topic list | sort > "$LOG_DIR/topic_list_after_base.txt" 2>&1 || true
ros2 node list > "$LOG_DIR/node_list_after_base.txt" 2>&1 || true

echo "[yuan] current topics:"
cat "$LOG_DIR/topic_list_after_base.txt"

echo ""
echo "[yuan] current nodes:"
cat "$LOG_DIR/node_list_after_base.txt"

echo ""
echo "[yuan] base logs saved in $LOG_DIR"
