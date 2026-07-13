#!/bin/bash
set +e

OUT_DIR="/home/nvidia/yuan_ws/logs/status_$(date +%Y%m%d_%H%M%S)"
/home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$OUT_DIR"
echo "[yuan] status saved: $OUT_DIR"
