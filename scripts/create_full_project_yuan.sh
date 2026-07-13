#!/bin/bash
set -e

WS=/home/nvidia/yuan_ws
SRC=$WS/src
SCRIPTS=$WS/scripts
ROUTES=$WS/routes
LOGS=$WS/logs

mkdir -p "$SRC" "$SCRIPTS" "$ROUTES" "$LOGS"

source /opt/ros/humble/setup.bash
source /home/nvidia/ros2_humble_main/install/setup.bash

echo "[yuan] creating packages..."

# =========================
# localization_yuan
# =========================
mkdir -p "$SRC/localization_yuan/localization_yuan" "$SRC/localization_yuan/resource" "$SRC/localization_yuan/launch"
touch "$SRC/localization_yuan/localization_yuan/__init__.py"
echo localization_yuan > "$SRC/localization_yuan/resource/localization_yuan"

cat > "$SRC/localization_yuan/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>localization_yuan</name>
  <version>0.0.1</version>
  <description>GPS and IMU status localization for yuan outdoor patrol</description>
  <maintainer email="nvidia@example.com">nvidia</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>msg_out</exec_depend>
  <exec_depend>tf2_ros</exec_depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

cat > "$SRC/localization_yuan/setup.py" <<'PY'
from setuptools import setup
from glob import glob
import os

package_name = 'localization_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='GPS and IMU status localization for yuan outdoor patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_imu_localization_yuan = localization_yuan.gps_imu_localization_yuan:main',
        ],
    },
)
PY

cat > "$SRC/localization_yuan/localization_yuan/gps_imu_localization_yuan.py" <<'PY'
#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from msg_out.msg import ImuStatus
from tf2_ros import TransformBroadcaster


class GpsImuLocalizationYuan(Node):
    def __init__(self):
        super().__init__('gps_imu_localization_yuan')

        self.declare_parameter('gps_topic', '/gps/data')
        self.declare_parameter('imu_status_topic', '/imu/status')
        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('odom_topic', '/local_odom_yuan')
        self.declare_parameter('frame_id', 'local_enu')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('publish_tf', True)

        self.gps_topic = self.get_parameter('gps_topic').value
        self.imu_status_topic = self.get_parameter('imu_status_topic').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.yaw_offset_deg = float(self.get_parameter('yaw_offset_deg').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.origin_set = False
        self.lat0 = 0.0
        self.lon0 = 0.0
        self.alt0 = 0.0

        self.latest_yaw_deg = None
        self.last_x = 0.0
        self.last_y = 0.0
        self.last_stamp = None

        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(NavSatFix, self.gps_topic, self.gps_cb, 20)
        self.create_subscription(ImuStatus, self.imu_status_topic, self.imu_status_cb, 50)

        self.get_logger().info('localization_yuan started')
        self.get_logger().info(f'GPS: {self.gps_topic}, IMU status: {self.imu_status_topic}')
        self.get_logger().info(f'Publish: {self.pose_topic}, {self.odom_topic}')

    def imu_status_cb(self, msg: ImuStatus):
        self.latest_yaw_deg = float(msg.yaw)

    def valid_gps(self, msg: NavSatFix):
        if msg.status.status < 0:
            return False
        if abs(msg.latitude) < 1e-7 and abs(msg.longitude) < 1e-7:
            return False
        return True

    def latlon_to_local_enu(self, lat, lon, alt):
        r = 6378137.0
        dlat = math.radians(lat - self.lat0)
        dlon = math.radians(lon - self.lon0)
        lat0_rad = math.radians(self.lat0)
        x_east = r * dlon * math.cos(lat0_rad)
        y_north = r * dlat
        z_up = alt - self.alt0
        return x_east, y_north, z_up

    def heading_deg_to_ros_yaw_rad(self, heading_deg):
        # MINS 常见定义：0=北，90=东，顺时针为正
        # ROS ENU：x=东，y=北，逆时针为正
        return math.radians(90.0 - heading_deg + self.yaw_offset_deg)

    def yaw_to_quat(self, yaw_rad):
        q = Quaternion()
        q.z = math.sin(yaw_rad * 0.5)
        q.w = math.cos(yaw_rad * 0.5)
        return q

    def gps_cb(self, msg: NavSatFix):
        if self.latest_yaw_deg is None:
            self.get_logger().warn('waiting yaw from /imu/status...', throttle_duration_sec=2.0)
            return

        if not self.valid_gps(msg):
            self.get_logger().warn(
                f'waiting valid GPS: status={msg.status.status}, lat={msg.latitude}, lon={msg.longitude}',
                throttle_duration_sec=2.0
            )
            return

        if not self.origin_set:
            self.lat0 = float(msg.latitude)
            self.lon0 = float(msg.longitude)
            self.alt0 = float(msg.altitude)
            self.origin_set = True
            self.get_logger().info(
                f'origin set: lat0={self.lat0:.9f}, lon0={self.lon0:.9f}, alt0={self.alt0:.3f}'
            )

        x, y, z = self.latlon_to_local_enu(float(msg.latitude), float(msg.longitude), float(msg.altitude))
        yaw_rad = self.heading_deg_to_ros_yaw_rad(self.latest_yaw_deg)
        q = self.yaw_to_quat(yaw_rad)

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation = q
        self.pose_pub.publish(pose)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose = pose.pose

        if self.last_stamp is not None:
            t0 = self.last_stamp.sec + self.last_stamp.nanosec * 1e-9
            t1 = stamp.sec + stamp.nanosec * 1e-9
            dt = t1 - t0
            if dt > 1e-3:
                odom.twist.twist.linear.x = (x - self.last_x) / dt
                odom.twist.twist.linear.y = (y - self.last_y) / dt

        self.last_x = x
        self.last_y = y
        self.last_stamp = stamp
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.frame_id
            tf.child_frame_id = self.child_frame_id
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = z
            tf.transform.rotation = q
            self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = GpsImuLocalizationYuan()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
PY

cat > "$SRC/localization_yuan/launch/localization_yuan.launch.py" <<'PY'
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='localization_yuan',
            executable='gps_imu_localization_yuan',
            name='gps_imu_localization_yuan',
            output='screen',
            parameters=[{
                'gps_topic': '/gps/data',
                'imu_status_topic': '/imu/status',
                'pose_topic': '/local_pose_yuan',
                'odom_topic': '/local_odom_yuan',
                'frame_id': 'local_enu',
                'child_frame_id': 'base_link',
                'yaw_offset_deg': 0.0,
                'publish_tf': True,
            }]
        )
    ])
PY

# =========================
# route_yuan
# =========================
mkdir -p "$SRC/route_yuan/route_yuan" "$SRC/route_yuan/resource" "$SRC/route_yuan/launch"
touch "$SRC/route_yuan/route_yuan/__init__.py"
echo route_yuan > "$SRC/route_yuan/resource/route_yuan"

cat > "$SRC/route_yuan/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>route_yuan</name>
  <version>0.0.1</version>
  <description>Route recorder for yuan outdoor patrol</description>
  <maintainer email="nvidia@example.com">nvidia</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>std_srvs</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

cat > "$SRC/route_yuan/setup.py" <<'PY'
from setuptools import setup
from glob import glob
import os

package_name = 'route_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='Route recorder for yuan outdoor patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'route_recorder_yuan = route_yuan.route_recorder_yuan:main',
        ],
    },
)
PY

cat > "$SRC/route_yuan/route_yuan/route_recorder_yuan.py" <<'PY'
#!/usr/bin/env python3
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseStamped as GeoPoseStamped
from nav_msgs.msg import Path
from std_srvs.srv import Trigger

try:
    import yaml
except Exception:
    yaml = None


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RouteRecorderYuan(Node):
    def __init__(self):
        super().__init__('route_recorder_yuan')

        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('route_file', '/home/nvidia/yuan_ws/routes/test_route.yaml')
        self.declare_parameter('min_distance', 0.5)
        self.declare_parameter('autosave_period_sec', 10.0)

        self.pose_topic = self.get_parameter('pose_topic').value
        self.route_file = self.get_parameter('route_file').value
        self.min_distance = float(self.get_parameter('min_distance').value)
        self.autosave_period_sec = float(self.get_parameter('autosave_period_sec').value)

        self.points = []
        self.last_x = None
        self.last_y = None

        self.path_pub = self.create_publisher(Path, '/recorded_path_yuan', 10)
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_cb, 20)

        self.create_service(Trigger, '/route_recorder_yuan/save', self.save_srv)
        self.create_service(Trigger, '/route_recorder_yuan/clear', self.clear_srv)

        self.timer = self.create_timer(self.autosave_period_sec, self.autosave)
        self.get_logger().info(f'route recorder started, route_file={self.route_file}')

    def pose_cb(self, msg: PoseStamped):
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        yaw = yaw_from_quat(msg.pose.orientation)

        if self.last_x is not None:
            dist = math.hypot(x - self.last_x, y - self.last_y)
            if dist < self.min_distance:
                return

        self.points.append({
            'x': x,
            'y': y,
            'yaw': yaw,
            'stamp_sec': int(msg.header.stamp.sec),
            'stamp_nanosec': int(msg.header.stamp.nanosec),
        })
        self.last_x = x
        self.last_y = y

        self.publish_path(msg.header.frame_id)
        self.get_logger().info(f'recorded waypoint #{len(self.points)}: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}')

    def publish_path(self, frame_id):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = frame_id if frame_id else 'local_enu'

        for p in self.points:
            ps = GeoPoseStamped()
            ps.header = path.header
            ps.pose.position.x = p['x']
            ps.pose.position.y = p['y']
            ps.pose.orientation.z = math.sin(p['yaw'] * 0.5)
            ps.pose.orientation.w = math.cos(p['yaw'] * 0.5)
            path.poses.append(ps)

        self.path_pub.publish(path)

    def save_route(self):
        os.makedirs(os.path.dirname(self.route_file), exist_ok=True)
        data = {
            'frame': 'local_enu',
            'created_at': datetime.now().isoformat(timespec='seconds'),
            'min_distance': self.min_distance,
            'count': len(self.points),
            'waypoints': self.points,
        }

        if yaml is None:
            with open(self.route_file, 'w') as f:
                f.write('frame: local_enu\n')
                f.write(f'created_at: {data["created_at"]}\n')
                f.write(f'min_distance: {self.min_distance}\n')
                f.write(f'count: {len(self.points)}\n')
                f.write('waypoints:\n')
                for p in self.points:
                    f.write(f'  - x: {p["x"]:.6f}\n')
                    f.write(f'    y: {p["y"]:.6f}\n')
                    f.write(f'    yaw: {p["yaw"]:.6f}\n')
        else:
            with open(self.route_file, 'w') as f:
                yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)

        self.get_logger().info(f'saved route: {self.route_file}, points={len(self.points)}')

    def autosave(self):
        if len(self.points) > 0:
            self.save_route()

    def save_srv(self, request, response):
        self.save_route()
        response.success = True
        response.message = f'saved {len(self.points)} points to {self.route_file}'
        return response

    def clear_srv(self, request, response):
        self.points.clear()
        self.last_x = None
        self.last_y = None
        response.success = True
        response.message = 'route cleared'
        self.get_logger().warn('route cleared')
        return response


def main():
    rclpy.init()
    node = RouteRecorderYuan()
    try:
        rclpy.spin(node)
    finally:
        try:
            node.save_route()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
PY

# =========================
# waypoint_nav_yuan
# =========================
mkdir -p "$SRC/waypoint_nav_yuan/waypoint_nav_yuan" "$SRC/waypoint_nav_yuan/resource" "$SRC/waypoint_nav_yuan/launch"
touch "$SRC/waypoint_nav_yuan/waypoint_nav_yuan/__init__.py"
echo waypoint_nav_yuan > "$SRC/waypoint_nav_yuan/resource/waypoint_nav_yuan"

cat > "$SRC/waypoint_nav_yuan/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>waypoint_nav_yuan</name>
  <version>0.0.1</version>
  <description>Waypoint follower for yuan outdoor patrol</description>
  <maintainer email="nvidia@example.com">nvidia</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>std_srvs</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

cat > "$SRC/waypoint_nav_yuan/setup.py" <<'PY'
from setuptools import setup
from glob import glob
import os

package_name = 'waypoint_nav_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='Waypoint follower for yuan outdoor patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'waypoint_nav_yuan = waypoint_nav_yuan.waypoint_nav_yuan:main',
        ],
    },
)
PY

cat > "$SRC/waypoint_nav_yuan/waypoint_nav_yuan/waypoint_nav_yuan.py" <<'PY'
#!/usr/bin/env python3
import math
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_srvs.srv import SetBool, Trigger

try:
    import yaml
except Exception:
    yaml = None


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointNavYuan(Node):
    def __init__(self):
        super().__init__('waypoint_nav_yuan')

        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('cmd_topic', '/cmd_vel_raw_yuan')
        self.declare_parameter('route_file', '/home/nvidia/yuan_ws/routes/test_route.yaml')
        self.declare_parameter('autostart', False)
        self.declare_parameter('loop_route', True)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.65)
        self.declare_parameter('waypoint_tolerance', 0.8)
        self.declare_parameter('slow_radius', 2.0)
        self.declare_parameter('kp_yaw', 1.2)

        self.pose_topic = self.get_parameter('pose_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.route_file = self.get_parameter('route_file').value
        self.enabled = bool(self.get_parameter('autostart').value)
        self.loop_route = bool(self.get_parameter('loop_route').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.tol = float(self.get_parameter('waypoint_tolerance').value)
        self.slow_radius = float(self.get_parameter('slow_radius').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)

        self.waypoints = []
        self.current_idx = 0
        self.latest_pose = None

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_cb, 20)

        self.create_service(SetBool, '/waypoint_nav_yuan/enable', self.enable_srv)
        self.create_service(Trigger, '/waypoint_nav_yuan/reload', self.reload_srv)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.load_route()

        self.get_logger().info(f'waypoint_nav_yuan started, enabled={self.enabled}, route={self.route_file}')

    def load_route(self):
        self.waypoints.clear()
        self.current_idx = 0

        if not os.path.exists(self.route_file):
            self.get_logger().error(f'route file not found: {self.route_file}')
            return

        if yaml is None:
            self.get_logger().error('python yaml not available. install python3-yaml')
            return

        with open(self.route_file, 'r') as f:
            data = yaml.safe_load(f) or {}

        for p in data.get('waypoints', []):
            self.waypoints.append({
                'x': float(p['x']),
                'y': float(p['y']),
                'yaw': float(p.get('yaw', 0.0)),
            })

        self.get_logger().info(f'loaded route: {self.route_file}, points={len(self.waypoints)}')

    def pose_cb(self, msg):
        self.latest_pose = msg

    def enable_srv(self, request, response):
        self.enabled = bool(request.data)
        self.publish_stop()
        response.success = True
        response.message = f'waypoint_nav_yuan enabled={self.enabled}'
        self.get_logger().warn(response.message)
        return response

    def reload_srv(self, request, response):
        self.load_route()
        response.success = len(self.waypoints) > 0
        response.message = f'reloaded points={len(self.waypoints)}'
        return response

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if not self.enabled:
            self.publish_stop()
            return

        if self.latest_pose is None:
            self.get_logger().warn('waiting /local_pose_yuan...', throttle_duration_sec=2.0)
            self.publish_stop()
            return

        if len(self.waypoints) == 0:
            self.get_logger().error('no waypoints loaded', throttle_duration_sec=2.0)
            self.publish_stop()
            return

        x = self.latest_pose.pose.position.x
        y = self.latest_pose.pose.position.y
        yaw = yaw_from_quat(self.latest_pose.pose.orientation)

        if self.current_idx >= len(self.waypoints):
            if self.loop_route:
                self.current_idx = 0
                self.get_logger().warn('loop route restart')
            else:
                self.enabled = False
                self.publish_stop()
                self.get_logger().warn('route finished')
                return

        target = self.waypoints[self.current_idx]
        dx = target['x'] - x
        dy = target['y'] - y
        dist = math.hypot(dx, dy)

        while dist < self.tol and self.current_idx < len(self.waypoints) - 1:
            self.current_idx += 1
            target = self.waypoints[self.current_idx]
            dx = target['x'] - x
            dy = target['y'] - y
            dist = math.hypot(dx, dy)
            self.get_logger().info(f'switch waypoint: {self.current_idx + 1}/{len(self.waypoints)}')

        if dist < self.tol and self.current_idx == len(self.waypoints) - 1:
            if self.loop_route:
                self.current_idx = 0
                self.get_logger().warn('arrived final, loop restart')
            else:
                self.enabled = False
                self.publish_stop()
                self.get_logger().warn('arrived final, stop')
            return

        target_angle = math.atan2(dy, dx)
        yaw_err = norm_angle(target_angle - yaw)

        w = clamp(self.kp_yaw * yaw_err, -self.max_w, self.max_w)

        if abs(yaw_err) > 1.2:
            v = 0.0
        else:
            direction_scale = max(0.15, 1.0 - abs(yaw_err) / 1.2)
            distance_scale = clamp(dist / self.slow_radius, 0.2, 1.0)
            v = self.max_v * direction_scale * distance_scale

        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = WaypointNavYuan()
    try:
        rclpy.spin(node)
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
PY

# =========================
# obstacle_guard_yuan
# =========================
mkdir -p "$SRC/obstacle_guard_yuan/obstacle_guard_yuan" "$SRC/obstacle_guard_yuan/resource" "$SRC/obstacle_guard_yuan/launch"
touch "$SRC/obstacle_guard_yuan/obstacle_guard_yuan/__init__.py"
echo obstacle_guard_yuan > "$SRC/obstacle_guard_yuan/resource/obstacle_guard_yuan"

cat > "$SRC/obstacle_guard_yuan/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>obstacle_guard_yuan</name>
  <version>0.0.1</version>
  <description>Safety guard using Livox or LaserScan for yuan outdoor patrol</description>
  <maintainer email="nvidia@example.com">nvidia</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>livox_ros_driver2</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

cat > "$SRC/obstacle_guard_yuan/setup.py" <<'PY'
from setuptools import setup
from glob import glob
import os

package_name = 'obstacle_guard_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='Safety guard using Livox or LaserScan for yuan outdoor patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'obstacle_guard_yuan = obstacle_guard_yuan.obstacle_guard_yuan:main',
        ],
    },
)
PY

cat > "$SRC/obstacle_guard_yuan/obstacle_guard_yuan/obstacle_guard_yuan.py" <<'PY'
#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

try:
    from livox_ros_driver2.msg import CustomMsg
    HAS_LIVOX = True
except Exception:
    HAS_LIVOX = False


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ObstacleGuardYuan(Node):
    def __init__(self):
        super().__init__('obstacle_guard_yuan')

        self.declare_parameter('raw_cmd_topic', '/cmd_vel_raw_yuan')
        self.declare_parameter('safe_cmd_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('livox_topic', '/livox/lidar')
        self.declare_parameter('require_sensor', True)
        self.declare_parameter('stop_distance', 1.0)
        self.declare_parameter('slow_distance', 2.0)
        self.declare_parameter('front_width', 1.2)
        self.declare_parameter('front_angle_deg', 35.0)
        self.declare_parameter('z_min', -0.45)
        self.declare_parameter('z_max', 1.20)
        self.declare_parameter('min_points_stop', 4)
        self.declare_parameter('min_points_slow', 4)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('sensor_timeout_sec', 1.0)
        self.declare_parameter('max_linear_speed', 0.40)
        self.declare_parameter('max_angular_speed', 0.80)
        self.declare_parameter('slow_linear_speed', 0.12)

        self.raw_cmd_topic = self.get_parameter('raw_cmd_topic').value
        self.safe_cmd_topic = self.get_parameter('safe_cmd_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.livox_topic = self.get_parameter('livox_topic').value
        self.require_sensor = bool(self.get_parameter('require_sensor').value)

        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.slow_distance = float(self.get_parameter('slow_distance').value)
        self.front_width = float(self.get_parameter('front_width').value)
        self.front_angle = math.radians(float(self.get_parameter('front_angle_deg').value))
        self.z_min = float(self.get_parameter('z_min').value)
        self.z_max = float(self.get_parameter('z_max').value)
        self.min_points_stop = int(self.get_parameter('min_points_stop').value)
        self.min_points_slow = int(self.get_parameter('min_points_slow').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout_sec').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.slow_v = float(self.get_parameter('slow_linear_speed').value)

        self.latest_cmd = Twist()
        self.last_cmd_time = None
        self.last_scan_time = None
        self.last_livox_time = None
        self.scan_level = 0
        self.livox_level = 0
        self.last_state = 'INIT'

        self.cmd_pub = self.create_publisher(Twist, self.safe_cmd_topic, 10)
        self.create_subscription(Twist, self.raw_cmd_topic, self.cmd_cb, 20)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, 10)

        if HAS_LIVOX:
            self.create_subscription(CustomMsg, self.livox_topic, self.livox_cb, 10)
            self.get_logger().info(f'Livox CustomMsg subscribed: {self.livox_topic}')
        else:
            self.get_logger().warn('livox_ros_driver2 CustomMsg import failed; only /scan guard available')

        self.timer = self.create_timer(0.05, self.timer_cb)
        self.get_logger().info(f'obstacle_guard_yuan started: {self.raw_cmd_topic} -> {self.safe_cmd_topic}')

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd_cb(self, msg):
        self.latest_cmd = msg
        self.last_cmd_time = self.now_sec()

    def scan_cb(self, msg: LaserScan):
        self.last_scan_time = self.now_sec()
        min_front = float('inf')
        angle = msg.angle_min

        for r in msg.ranges:
            if math.isfinite(r) and abs(angle) <= self.front_angle:
                min_front = min(min_front, r)
            angle += msg.angle_increment

        if min_front < self.stop_distance:
            self.scan_level = 2
        elif min_front < self.slow_distance:
            self.scan_level = 1
        else:
            self.scan_level = 0

    def livox_cb(self, msg):
        self.last_livox_time = self.now_sec()

        stop_count = 0
        slow_count = 0
        half_w = self.front_width * 0.5

        for p in msg.points:
            x = float(p.x)
            y = float(p.y)
            z = float(p.z)

            # 默认 Livox 坐标：x 前方，y 左右，z 上下
            if x <= 0.0 or x > self.slow_distance:
                continue
            if abs(y) > half_w:
                continue
            if z < self.z_min or z > self.z_max:
                continue

            if x < self.stop_distance:
                stop_count += 1
            else:
                slow_count += 1

            if stop_count >= self.min_points_stop:
                self.livox_level = 2
                return

        if slow_count >= self.min_points_slow:
            self.livox_level = 1
        else:
            self.livox_level = 0

    def fresh(self, t):
        if t is None:
            return False
        return (self.now_sec() - t) <= self.sensor_timeout

    def timer_cb(self):
        now = self.now_sec()

        if self.last_cmd_time is None or (now - self.last_cmd_time) > self.cmd_timeout:
            self.publish_state('NO_CMD', Twist())
            return

        scan_ok = self.fresh(self.last_scan_time)
        livox_ok = self.fresh(self.last_livox_time)
        sensor_ok = scan_ok or livox_ok

        if self.require_sensor and not sensor_ok:
            self.publish_state('NO_SENSOR_STOP', Twist())
            return

        level = 0
        if scan_ok:
            level = max(level, self.scan_level)
        if livox_ok:
            level = max(level, self.livox_level)

        cmd = Twist()
        cmd.linear.x = clamp(self.latest_cmd.linear.x, -self.max_v, self.max_v)
        cmd.angular.z = clamp(self.latest_cmd.angular.z, -self.max_w, self.max_w)

        if level >= 2:
            self.publish_state('OBSTACLE_STOP', Twist())
            return
        elif level == 1:
            cmd.linear.x = clamp(cmd.linear.x, -self.slow_v, self.slow_v)
            cmd.angular.z = clamp(cmd.angular.z, -0.35, 0.35)
            self.publish_state('OBSTACLE_SLOW', cmd)
            return

        self.publish_state('CLEAR', cmd)

    def publish_state(self, state, cmd):
        self.cmd_pub.publish(cmd)
        if state != self.last_state:
            self.get_logger().warn(state)
            self.last_state = state


def main():
    rclpy.init()
    node = ObstacleGuardYuan()
    try:
        rclpy.spin(node)
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
PY

# =========================
# bringup_yuan
# =========================
mkdir -p "$SRC/bringup_yuan/bringup_yuan" "$SRC/bringup_yuan/resource" "$SRC/bringup_yuan/launch"
touch "$SRC/bringup_yuan/bringup_yuan/__init__.py"
echo bringup_yuan > "$SRC/bringup_yuan/resource/bringup_yuan"

cat > "$SRC/bringup_yuan/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>bringup_yuan</name>
  <version>0.0.1</version>
  <description>Bringup launch files for yuan outdoor patrol</description>
  <maintainer email="nvidia@example.com">nvidia</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>localization_yuan</exec_depend>
  <exec_depend>route_yuan</exec_depend>
  <exec_depend>waypoint_nav_yuan</exec_depend>
  <exec_depend>obstacle_guard_yuan</exec_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
XML

cat > "$SRC/bringup_yuan/setup.py" <<'PY'
from setuptools import setup
from glob import glob
import os

package_name = 'bringup_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='Bringup launch files for yuan outdoor patrol',
    license='MIT',
)
PY

cat > "$SRC/bringup_yuan/launch/record_yuan.launch.py" <<'PY'
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    route_file = LaunchConfiguration('route_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'route_file',
            default_value='/home/nvidia/yuan_ws/routes/test_route.yaml'
        ),
        Node(
            package='localization_yuan',
            executable='gps_imu_localization_yuan',
            name='gps_imu_localization_yuan',
            output='screen'
        ),
        Node(
            package='route_yuan',
            executable='route_recorder_yuan',
            name='route_recorder_yuan',
            output='screen',
            parameters=[{
                'route_file': route_file,
                'min_distance': 0.5,
            }]
        ),
    ])
PY

cat > "$SRC/bringup_yuan/launch/nav_yuan.launch.py" <<'PY'
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    route_file = LaunchConfiguration('route_file')
    autostart = LaunchConfiguration('autostart')

    return LaunchDescription([
        DeclareLaunchArgument(
            'route_file',
            default_value='/home/nvidia/yuan_ws/routes/test_route.yaml'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='false'
        ),
        Node(
            package='localization_yuan',
            executable='gps_imu_localization_yuan',
            name='gps_imu_localization_yuan',
            output='screen'
        ),
        Node(
            package='waypoint_nav_yuan',
            executable='waypoint_nav_yuan',
            name='waypoint_nav_yuan',
            output='screen',
            parameters=[{
                'route_file': route_file,
                'autostart': autostart,
                'loop_route': True,
                'max_linear_speed': 0.35,
                'max_angular_speed': 0.65,
                'waypoint_tolerance': 0.8,
            }]
        ),
        Node(
            package='obstacle_guard_yuan',
            executable='obstacle_guard_yuan',
            name='obstacle_guard_yuan',
            output='screen',
            parameters=[{
                'raw_cmd_topic': '/cmd_vel_raw_yuan',
                'safe_cmd_topic': '/cmd_vel',
                'livox_topic': '/livox/lidar',
                'scan_topic': '/scan',
                'require_sensor': True,
                'stop_distance': 1.0,
                'slow_distance': 2.0,
                'front_width': 1.2,
            }]
        ),
    ])
PY

# =========================
# scripts
# =========================
cat > "$SCRIPTS/kill_yuan.sh" <<'SH'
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
SH
chmod +x "$SCRIPTS/kill_yuan.sh"

cat > "$SCRIPTS/start_base_yuan.sh" <<'SH'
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
(ros2 run mins200_tcp_demo mins200_tcp_demo_node > "$LOG_DIR/mins200.log" 2>&1) &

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
SH
chmod +x "$SCRIPTS/start_base_yuan.sh"

cat > "$SCRIPTS/collect_debug_yuan.sh" <<'SH'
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
SH
chmod +x "$SCRIPTS/collect_debug_yuan.sh"

cat > "$SCRIPTS/start_record_yuan.sh" <<'SH'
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
SH
chmod +x "$SCRIPTS/start_record_yuan.sh"

cat > "$SCRIPTS/save_route_yuan.sh" <<'SH'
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
SH
chmod +x "$SCRIPTS/save_route_yuan.sh"

cat > "$SCRIPTS/start_nav_yuan.sh" <<'SH'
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

echo "[yuan] nav run dir: $RUN_DIR"
echo "[yuan] route file: $ROUTE_FILE"

/home/nvidia/yuan_ws/scripts/start_base_yuan.sh "$RUN_DIR/base" | tee "$RUN_DIR/start_base_screen.log"

sleep 3

echo "[yuan] start nav launch..."
(ros2 launch bringup_yuan nav_yuan.launch.py route_file:="$ROUTE_FILE" autostart:=false > "$RUN_DIR/nav_launch.log" 2>&1) &
echo $! > "$RUN_DIR/nav_launch.pid"

sleep 6
/home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$RUN_DIR/debug_after_start" > "$RUN_DIR/collect_debug_after_start.log" 2>&1 || true

echo ""
echo "[yuan] nav stack started but NOT enabled."
echo "[yuan] log dir: $RUN_DIR"
echo "[yuan] enable nav after safety check:"
echo "  /home/nvidia/yuan_ws/scripts/enable_nav_yuan.sh true"
echo "[yuan] disable nav:"
echo "  /home/nvidia/yuan_ws/scripts/enable_nav_yuan.sh false"
echo "[yuan] follow log:"
echo "  tail -f $RUN_DIR/nav_launch.log"
SH
chmod +x "$SCRIPTS/start_nav_yuan.sh"

cat > "$SCRIPTS/enable_nav_yuan.sh" <<'SH'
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
SH
chmod +x "$SCRIPTS/enable_nav_yuan.sh"

cat > "$SCRIPTS/status_yuan.sh" <<'SH'
#!/bin/bash
set +e

OUT_DIR="/home/nvidia/yuan_ws/logs/status_$(date +%Y%m%d_%H%M%S)"
/home/nvidia/yuan_ws/scripts/collect_debug_yuan.sh "$OUT_DIR"
echo "[yuan] status saved: $OUT_DIR"
SH
chmod +x "$SCRIPTS/status_yuan.sh"

echo "[yuan] building..."
cd "$WS"
colcon build --symlink-install --packages-select localization_yuan route_yuan waypoint_nav_yuan obstacle_guard_yuan bringup_yuan

echo ""
echo "[yuan] DONE."
echo "source /opt/ros/humble/setup.bash"
echo "source /home/nvidia/ros2_humble_main/install/setup.bash"
echo "source /home/nvidia/yuan_ws/install/setup.bash"
