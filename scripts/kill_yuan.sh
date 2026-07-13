#!/bin/bash
set +e
echo "[yuan] killing old ROS processes..."

pkill -f "ros2 launch" || true
pkill -f "ros2 run" || true
pkill -f "gps_imu_localization_yuan" || true
pkill -f "route_recorder_yuan" || true
pkill -f "waypoint_nav_yuan" || true
pkill -f "obstacle_guard_yuan" || true
pkill -f "livox" || true
pkill -f "mins200" || true
pkill -f "vehicle_interface" || true
pkill -f "vehicle_state" || true
pkill -f "serial_twist" || true
pkill -f "pointcloud_to_laserscan" || true
pkill -f "robot_state_publisher" || true
pkill -f "joint_state_publisher" || true
pkill -f "uvicorn" || true
pkill -f "index.py" || true
pkill -f "laser_mapping" || true
pkill -f "nav2" || true
pkill -f "amcl" || true
pkill -f "map_server" || true

source /opt/ros/humble/setup.bash
ros2 daemon stop || true
ros2 daemon start || true

echo "[yuan] kill done."
