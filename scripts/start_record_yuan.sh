#!/bin/bash
set -e

ROUTE_FILE="${1:-/home/nvidia/yuan_ws/routes/test_route.yaml}"
RUN_DIR="/home/nvidia/yuan_ws/logs/$(date +%Y%m%d_%H%M%S)_record"
mkdir -p "$RUN_DIR"
ln -sfn "$RUN_DIR" /home/nvidia/yuan_ws/logs/latest

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash
source /home/nvidia/yuan_ws/install/setup.bash

echo "[yuan] record run dir: $RUN_DIR"
echo "[yuan] route file: $ROUTE_FILE"

mkdir -p "$(dirname "$ROUTE_FILE")"

/home/nvidia/yuan_ws/scripts/start_base_yuan.sh "$RUN_DIR/base" | tee "$RUN_DIR/start_base_screen.log"

sleep 3

echo "[yuan] start record launch..."
(ros2 launch bringup_yuan record_yuan.launch.py route_file:="$ROUTE_FILE" > "$RUN_DIR/record_launch.log" 2>&1) &
echo $! > "$RUN_DIR/record_launch.pid"

sleep 6
/home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$RUN_DIR/debug_after_start" > "$RUN_DIR/collect_debug_after_start.log" 2>&1 || true

echo ""
echo "[yuan] recording started."
echo "[yuan] log dir: $RUN_DIR"
echo "[yuan] save route manually:"
echo "  /home/nvidia/yuan_ws/scripts/save_route_yuan.sh"
echo "[yuan] stop all:"
echo "  /home/nvidia/yuan_ws/scripts/kill_yuan.sh"
echo "[yuan] follow log:"
echo "  tail -f $RUN_DIR/record_launch.log"
