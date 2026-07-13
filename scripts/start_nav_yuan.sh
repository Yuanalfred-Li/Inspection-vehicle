#!/bin/bash
set -e

ROUTE_FILE="${1:-/home/nvidia/yuan_ws/routes/test_route.yaml}"

if [ ! -f "$ROUTE_FILE" ]; then
  echo "[yuan][ERROR] route file not found: $ROUTE_FILE"
  exit 1
fi

RUN_DIR="/home/nvidia/yuan_ws/logs/$(date +%Y%m%d_%H%M%S)_nav"
mkdir -p "$RUN_DIR"
ln -sfn "$RUN_DIR" /home/nvidia/yuan_ws/logs/latest

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash
source /home/nvidia/yuan_ws/install/setup.bash

ORIGIN_INFO=$(python3 - "$ROUTE_FILE" <<'PYEOF'
import sys, yaml
f = sys.argv[1]
data = yaml.safe_load(open(f)) or {}
lat = data.get("origin_lat", 0.0)
lon = data.get("origin_lon", 0.0)
alt = data.get("origin_alt", 0.0)
lat = 0.0 if lat is None else float(lat)
lon = 0.0 if lon is None else float(lon)
alt = 0.0 if alt is None else float(alt)
print(f"{lat} {lon} {alt}")
PYEOF
)

read ORIGIN_LAT ORIGIN_LON ORIGIN_ALT <<< "$ORIGIN_INFO"

echo "[yuan] nav run dir: $RUN_DIR"
echo "[yuan] route file: $ROUTE_FILE"
echo "[yuan] route origin: lat=$ORIGIN_LAT lon=$ORIGIN_LON alt=$ORIGIN_ALT"

if [ "$ORIGIN_LAT" = "0.0" ] && [ "$ORIGIN_LON" = "0.0" ]; then
  echo "[yuan][WARN] route has no valid origin. Please record a new global_wgs84 route."
fi

/home/nvidia/yuan_ws/scripts/start_base_yuan.sh "$RUN_DIR/base" | tee "$RUN_DIR/start_base_screen.log"

sleep 3

echo "[yuan] start nav launch..."
(
ros2 launch bringup_yuan nav_yuan.launch.py \
  route_file:="$ROUTE_FILE" \
  autostart:=false \
  origin_lat:="$ORIGIN_LAT" \
  origin_lon:="$ORIGIN_LON" \
  origin_alt:="$ORIGIN_ALT" \
  > "$RUN_DIR/nav_launch.log" 2>&1
) &
echo $! > "$RUN_DIR/nav_launch.pid"

sleep 6
/home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$RUN_DIR/debug_after_start" > "$RUN_DIR/collect_debug_after_start.log" 2>&1 || true

echo ""
echo "[yuan] nav stack started but NOT enabled."
echo "[yuan] log dir: $RUN_DIR"
echo "[yuan] enable nav:"
echo "  /home/nvidia/yuan_ws/scripts/enable_nav_yuan.sh true"
echo "[yuan] disable nav:"
echo "  /home/nvidia/yuan_ws/scripts/enable_nav_yuan.sh false"
echo "[yuan] follow log:"
echo "  tail -f $RUN_DIR/nav_launch.log"
