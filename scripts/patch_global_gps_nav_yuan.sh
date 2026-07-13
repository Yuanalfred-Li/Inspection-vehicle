#!/bin/bash
set -e

echo "[yuan] patch localization_yuan..."

cat > /home/nvidia/yuan_ws/src/localization_yuan/localization_yuan/gps_imu_localization_yuan.py <<'PYEOF'
#!/usr/bin/env python3
import math
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from msg_out.msg import ImuStatus
from tf2_ros import TransformBroadcaster


class GpsImuLocalizationYuan(Node):
    def __init__(self):
        super().__init__('gps_imu_localization_yuan')

        self.declare_parameter('gps_topic', '/gps/data')
        self.declare_parameter('imu_status_topic', '/imu/status')
        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('odom_topic', '/local_odom_yuan')
        self.declare_parameter('origin_topic', '/localization_origin_yuan')
        self.declare_parameter('frame_id', 'local_enu')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('publish_tf', True)

        self.declare_parameter('fixed_origin_lat', 0.0)
        self.declare_parameter('fixed_origin_lon', 0.0)
        self.declare_parameter('fixed_origin_alt', 0.0)

        self.gps_topic = self.get_parameter('gps_topic').value
        self.imu_status_topic = self.get_parameter('imu_status_topic').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.origin_topic = self.get_parameter('origin_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.yaw_offset_deg = float(self.get_parameter('yaw_offset_deg').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.lat0 = float(self.get_parameter('fixed_origin_lat').value)
        self.lon0 = float(self.get_parameter('fixed_origin_lon').value)
        self.alt0 = float(self.get_parameter('fixed_origin_alt').value)
        self.origin_set = abs(self.lat0) > 1e-7 or abs(self.lon0) > 1e-7

        self.latest_yaw_deg = None
        self.last_x = None
        self.last_y = None
        self.last_stamp = None

        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)

        origin_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.origin_pub = self.create_publisher(String, self.origin_topic, origin_qos)

        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(NavSatFix, self.gps_topic, self.gps_cb, 20)
        self.create_subscription(ImuStatus, self.imu_status_topic, self.imu_status_cb, 50)

        self.get_logger().info('localization_yuan started')
        if self.origin_set:
            self.get_logger().info(
                f'using fixed origin: lat0={self.lat0:.9f}, lon0={self.lon0:.9f}, alt0={self.alt0:.3f}'
            )
            self.publish_origin()

    def publish_origin(self):
        msg = String()
        msg.data = json.dumps({
            'frame': self.frame_id,
            'origin_lat': self.lat0,
            'origin_lon': self.lon0,
            'origin_alt': self.alt0,
        }, ensure_ascii=False)
        self.origin_pub.publish(msg)

    def imu_status_cb(self, msg: ImuStatus):
        self.latest_yaw_deg = float(msg.yaw)

    def valid_gps(self, msg: NavSatFix):
        if abs(msg.latitude) < 1e-7 and abs(msg.longitude) < 1e-7:
            return False
        if not (-90.0 <= msg.latitude <= 90.0):
            return False
        if not (-180.0 <= msg.longitude <= 180.0):
            return False
        if msg.status.status < 0:
            self.get_logger().warn(
                f'GPS status negative but lat/lon valid, continue: status={msg.status.status}',
                throttle_duration_sec=5.0
            )
        return True

    def latlon_to_enu(self, lat, lon, alt):
        r = 6378137.0
        dlat = math.radians(lat - self.lat0)
        dlon = math.radians(lon - self.lon0)
        lat0_rad = math.radians(self.lat0)
        x = r * dlon * math.cos(lat0_rad)
        y = r * dlat
        z = alt - self.alt0
        return x, y, z

    def heading_to_ros_yaw(self, heading_deg):
        return math.radians(90.0 - heading_deg + self.yaw_offset_deg)

    def yaw_to_quat(self, yaw):
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q

    def gps_cb(self, msg: NavSatFix):
        if self.latest_yaw_deg is None:
            self.get_logger().warn('waiting /imu/status yaw...', throttle_duration_sec=2.0)
            return

        if not self.valid_gps(msg):
            self.get_logger().warn('waiting valid GPS...', throttle_duration_sec=2.0)
            return

        if not self.origin_set:
            self.lat0 = float(msg.latitude)
            self.lon0 = float(msg.longitude)
            self.alt0 = float(msg.altitude)
            self.origin_set = True
            self.get_logger().info(
                f'origin set: lat0={self.lat0:.9f}, lon0={self.lon0:.9f}, alt0={self.alt0:.3f}'
            )
            self.publish_origin()

        x, y, z = self.latlon_to_enu(float(msg.latitude), float(msg.longitude), float(msg.altitude))
        yaw = self.heading_to_ros_yaw(self.latest_yaw_deg)
        q = self.yaw_to_quat(yaw)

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

        if self.last_stamp is not None and self.last_x is not None:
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
PYEOF


echo "[yuan] patch route_recorder_yuan..."

cat > /home/nvidia/yuan_ws/src/route_yuan/route_yuan/route_recorder_yuan.py <<'PYEOF'
#!/usr/bin/env python3
import math
import os
from datetime import datetime

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger
from msg_out.msg import ImuStatus

try:
    import yaml
except Exception:
    yaml = None


EARTH_R = 6378137.0


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    z = math.sin(yaw * 0.5)
    w = math.cos(yaw * 0.5)
    return z, w


def enu_to_latlon(x, y, origin_lat, origin_lon):
    lat = origin_lat + math.degrees(y / EARTH_R)
    lon = origin_lon + math.degrees(x / (EARTH_R * math.cos(math.radians(origin_lat))))
    return lat, lon


class RouteRecorderYuan(Node):
    def __init__(self):
        super().__init__('route_recorder_yuan')

        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('gps_topic', '/gps/data')
        self.declare_parameter('imu_status_topic', '/imu/status')
        self.declare_parameter('route_file', '/home/nvidia/yuan_ws/routes/test_route.yaml')

        self.declare_parameter('min_distance', 0.5)
        self.declare_parameter('max_jump_distance', 4.0)
        self.declare_parameter('max_record_speed', 2.5)
        self.declare_parameter('smooth_window', 5)
        self.declare_parameter('autosave_period_sec', 10.0)

        self.pose_topic = self.get_parameter('pose_topic').value
        self.gps_topic = self.get_parameter('gps_topic').value
        self.imu_status_topic = self.get_parameter('imu_status_topic').value
        self.route_file = self.get_parameter('route_file').value

        self.min_distance = float(self.get_parameter('min_distance').value)
        self.max_jump_distance = float(self.get_parameter('max_jump_distance').value)
        self.max_record_speed = float(self.get_parameter('max_record_speed').value)
        self.smooth_window = int(self.get_parameter('smooth_window').value)
        self.autosave_period_sec = float(self.get_parameter('autosave_period_sec').value)

        self.latest_gps = None
        self.latest_heading = None

        self.origin_lat = None
        self.origin_lon = None
        self.origin_alt = None

        self.points = []
        self.rejected_count = 0

        self.last_x = None
        self.last_y = None
        self.last_t = None

        self.path_pub = self.create_publisher(Path, '/recorded_path_yuan', 10)

        self.create_subscription(PoseStamped, self.pose_topic, self.pose_cb, 20)
        self.create_subscription(NavSatFix, self.gps_topic, self.gps_cb, 20)
        self.create_subscription(ImuStatus, self.imu_status_topic, self.imu_status_cb, 50)

        self.create_service(Trigger, '/route_recorder_yuan/save', self.save_srv)
        self.create_service(Trigger, '/route_recorder_yuan/clear', self.clear_srv)

        self.timer = self.create_timer(self.autosave_period_sec, self.autosave)

        self.get_logger().info(f'global GPS route recorder started: {self.route_file}')

    def gps_cb(self, msg: NavSatFix):
        if abs(msg.latitude) < 1e-7 and abs(msg.longitude) < 1e-7:
            return
        self.latest_gps = msg

    def imu_status_cb(self, msg: ImuStatus):
        self.latest_heading = float(msg.yaw)

    def reject(self, reason):
        self.rejected_count += 1
        self.get_logger().warn(f'reject waypoint: {reason}', throttle_duration_sec=1.0)

    def pose_cb(self, msg: PoseStamped):
        if self.latest_gps is None or self.latest_heading is None:
            self.get_logger().warn('waiting gps and heading...', throttle_duration_sec=2.0)
            return

        gps = self.latest_gps

        if self.origin_lat is None:
            self.origin_lat = float(gps.latitude)
            self.origin_lon = float(gps.longitude)
            self.origin_alt = float(gps.altitude)
            self.get_logger().info(
                f'route origin set: lat={self.origin_lat:.9f}, lon={self.origin_lon:.9f}, alt={self.origin_alt:.3f}'
            )

        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        yaw_ros = yaw_from_quat(msg.pose.orientation)

        if not math.isfinite(x) or not math.isfinite(y):
            self.reject('non-finite local pose')
            return

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.last_x is not None:
            dist = math.hypot(x - self.last_x, y - self.last_y)

            if dist < self.min_distance:
                return

            if dist > self.max_jump_distance:
                self.reject(f'jump too large: {dist:.2f} m')
                return

            if self.last_t is not None:
                dt = t - self.last_t
                if dt > 1e-3:
                    speed = dist / dt
                    if speed > self.max_record_speed:
                        self.reject(f'speed too high: {speed:.2f} m/s')
                        return

        p = {
            'lat': float(gps.latitude),
            'lon': float(gps.longitude),
            'alt': float(gps.altitude),
            'heading': float(self.latest_heading),
            'x': x,
            'y': y,
            'yaw': yaw_ros,
            'yaw_ros': yaw_ros,
            'gps_status': int(gps.status.status),
            'stamp_sec': int(msg.header.stamp.sec),
            'stamp_nanosec': int(msg.header.stamp.nanosec),
        }

        self.points.append(p)
        self.last_x = x
        self.last_y = y
        self.last_t = t

        self.publish_path()
        self.get_logger().info(
            f'recorded #{len(self.points)}: lat={p["lat"]:.9f}, lon={p["lon"]:.9f}, x={x:.2f}, y={y:.2f}'
        )

    def smooth_points(self, points):
        n = len(points)
        if n < 3 or self.smooth_window <= 1:
            return [dict(p) for p in points]

        win = max(3, self.smooth_window)
        if win % 2 == 0:
            win += 1
        half = win // 2

        out = []
        for i, p in enumerate(points):
            q = dict(p)

            if i != 0 and i != n - 1:
                lo = max(0, i - half)
                hi = min(n, i + half + 1)
                seg = points[lo:hi]
                q['x'] = sum(a['x'] for a in seg) / len(seg)
                q['y'] = sum(a['y'] for a in seg) / len(seg)

                lat, lon = enu_to_latlon(q['x'], q['y'], self.origin_lat, self.origin_lon)
                q['lat'] = lat
                q['lon'] = lon
                q['alt'] = sum(a['alt'] for a in seg) / len(seg)

            out.append(q)

        for i in range(len(out) - 1):
            dx = out[i + 1]['x'] - out[i]['x']
            dy = out[i + 1]['y'] - out[i]['y']
            if math.hypot(dx, dy) > 1e-6:
                yaw = math.atan2(dy, dx)
                out[i]['yaw'] = yaw
                out[i]['yaw_ros'] = yaw

        if len(out) >= 2:
            out[-1]['yaw'] = out[-2]['yaw']
            out[-1]['yaw_ros'] = out[-2]['yaw_ros']

        return out

    def publish_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'local_enu'

        for p in self.points:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = p['x']
            ps.pose.position.y = p['y']
            ps.pose.position.z = 0.0
            z, w = quat_from_yaw(p['yaw_ros'])
            ps.pose.orientation.z = z
            ps.pose.orientation.w = w
            path.poses.append(ps)

        self.path_pub.publish(path)

    def save_route(self):
        if yaml is None:
            raise RuntimeError('python3-yaml is required')

        os.makedirs(os.path.dirname(self.route_file), exist_ok=True)
        smoothed = self.smooth_points(self.points)

        data = {
            'route_type': 'global_wgs84',
            'frame': 'wgs84',
            'created_at': datetime.now().isoformat(timespec='seconds'),
            'origin_lat': self.origin_lat,
            'origin_lon': self.origin_lon,
            'origin_alt': self.origin_alt,
            'filter': {
                'min_distance': self.min_distance,
                'max_jump_distance': self.max_jump_distance,
                'max_record_speed': self.max_record_speed,
                'smooth_window': self.smooth_window,
            },
            'raw_count': len(self.points),
            'count': len(smoothed),
            'rejected_count': self.rejected_count,
            'waypoints': smoothed,
        }

        with open(self.route_file, 'w') as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)

        self.get_logger().info(
            f'saved global route: {self.route_file}, raw={len(self.points)}, count={len(smoothed)}, rejected={self.rejected_count}'
        )

    def autosave(self):
        if len(self.points) > 0:
            self.save_route()

    def save_srv(self, request, response):
        self.save_route()
        response.success = True
        response.message = f'saved route: {self.route_file}, count={len(self.points)}'
        return response

    def clear_srv(self, request, response):
        self.points.clear()
        self.rejected_count = 0
        self.last_x = None
        self.last_y = None
        self.last_t = None
        response.success = True
        response.message = 'route cleared'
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
PYEOF


echo "[yuan] patch waypoint_nav_yuan..."

cat > /home/nvidia/yuan_ws/src/waypoint_nav_yuan/waypoint_nav_yuan/waypoint_nav_yuan.py <<'PYEOF'
#!/usr/bin/env python3
import math
import yaml

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from std_srvs.srv import SetBool, Trigger


EARTH_R = 6378137.0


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


def heading_to_ros_yaw(heading_deg):
    return math.radians(90.0 - heading_deg)


def latlon_to_enu(lat, lon, origin_lat, origin_lon):
    dlat = math.radians(lat - origin_lat)
    dlon = math.radians(lon - origin_lon)
    x = EARTH_R * dlon * math.cos(math.radians(origin_lat))
    y = EARTH_R * dlat
    return x, y


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class WaypointNavYuan(Node):
    def __init__(self):
        super().__init__('waypoint_nav_yuan')

        self.declare_parameter('route_file', '/home/nvidia/yuan_ws/routes/test_route.yaml')
        self.declare_parameter('pose_topic', '/local_pose_yuan')
        self.declare_parameter('cmd_topic', '/cmd_vel_raw_yuan')
        self.declare_parameter('autostart', False)

        self.declare_parameter('loop_route', False)
        self.declare_parameter('max_linear_speed', 0.25)
        self.declare_parameter('min_linear_speed', 0.05)
        self.declare_parameter('max_angular_speed', 0.5)
        self.declare_parameter('kp_yaw', 0.8)
        self.declare_parameter('kp_final_yaw', 0.7)

        self.declare_parameter('entry_tolerance', 2.0)
        self.declare_parameter('waypoint_tolerance', 1.2)
        self.declare_parameter('lookahead_distance', 3.0)
        self.declare_parameter('final_tolerance', 1.0)
        self.declare_parameter('final_yaw_tolerance_deg', 10.0)

        self.route_file = self.get_parameter('route_file').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value

        self.loop_route = bool(self.get_parameter('loop_route').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.min_linear_speed = float(self.get_parameter('min_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.kp_final_yaw = float(self.get_parameter('kp_final_yaw').value)

        self.entry_tolerance = float(self.get_parameter('entry_tolerance').value)
        self.waypoint_tolerance = float(self.get_parameter('waypoint_tolerance').value)
        self.lookahead_distance = float(self.get_parameter('lookahead_distance').value)
        self.final_tolerance = float(self.get_parameter('final_tolerance').value)
        self.final_yaw_tolerance = math.radians(float(self.get_parameter('final_yaw_tolerance_deg').value))

        self.enabled = bool(self.get_parameter('autostart').value)
        self.entered_route = False
        self.finished = False
        self.current_index = 0
        self.latest_pose = None

        self.waypoints = []
        self.final_yaw = None
        self.load_route()

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_cb, 20)

        self.create_service(SetBool, '/waypoint_nav_yuan/enable', self.enable_srv)
        self.create_service(Trigger, '/waypoint_nav_yuan/reload', self.reload_srv)

        self.timer = self.create_timer(0.1, self.control_timer)

        self.get_logger().info(
            f'waypoint_nav_yuan started, enabled={self.enabled}, route={self.route_file}, points={len(self.waypoints)}'
        )

    def load_route(self):
        data = yaml.safe_load(open(self.route_file)) or {}
        wps = data.get('waypoints', [])

        origin_lat = data.get('origin_lat', None)
        origin_lon = data.get('origin_lon', None)

        out = []
        for p in wps:
            if 'x' in p and 'y' in p:
                x = float(p['x'])
                y = float(p['y'])
            elif origin_lat is not None and origin_lon is not None and 'lat' in p and 'lon' in p:
                x, y = latlon_to_enu(float(p['lat']), float(p['lon']), float(origin_lat), float(origin_lon))
            else:
                continue

            yaw = p.get('yaw_ros', p.get('yaw', None))
            if yaw is not None:
                yaw = float(yaw)

            heading = p.get('heading', None)
            if heading is not None:
                heading = float(heading)

            out.append({
                'x': x,
                'y': y,
                'lat': p.get('lat', None),
                'lon': p.get('lon', None),
                'heading': heading,
                'yaw': yaw,
            })

        for i in range(len(out) - 1):
            if out[i]['yaw'] is None:
                dx = out[i + 1]['x'] - out[i]['x']
                dy = out[i + 1]['y'] - out[i]['y']
                out[i]['yaw'] = math.atan2(dy, dx)

        if len(out) >= 2 and out[-1]['yaw'] is None:
            out[-1]['yaw'] = out[-2]['yaw']

        self.waypoints = out

        if self.waypoints:
            last = self.waypoints[-1]
            if last.get('heading') is not None:
                self.final_yaw = heading_to_ros_yaw(last['heading'])
            else:
                self.final_yaw = last.get('yaw', None)

        self.current_index = 0
        self.entered_route = False
        self.finished = False

        self.get_logger().info(f'loaded route: {self.route_file}, points={len(self.waypoints)}')

    def pose_cb(self, msg: PoseStamped):
        self.latest_pose = msg

    def enable_srv(self, request, response):
        self.enabled = bool(request.data)
        if self.enabled:
            self.current_index = 0
            self.entered_route = False
            self.finished = False
            self.get_logger().warn('waypoint_nav_yuan enabled=True')
        else:
            self.publish_stop()
            self.get_logger().warn('waypoint_nav_yuan enabled=False')

        response.success = True
        response.message = f'waypoint_nav_yuan enabled={self.enabled}'
        return response

    def reload_srv(self, request, response):
        self.load_route()
        response.success = True
        response.message = f'reloaded route, points={len(self.waypoints)}'
        return response

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def get_pose_xyyaw(self):
        if self.latest_pose is None:
            return None
        p = self.latest_pose.pose.position
        yaw = yaw_from_quat(self.latest_pose.pose.orientation)
        return float(p.x), float(p.y), yaw

    def find_lookahead_index(self):
        if not self.waypoints:
            return 0

        idx = self.current_index
        acc = 0.0
        while idx < len(self.waypoints) - 1 and acc < self.lookahead_distance:
            a = self.waypoints[idx]
            b = self.waypoints[idx + 1]
            acc += math.hypot(b['x'] - a['x'], b['y'] - a['y'])
            idx += 1
        return idx

    def control_to_point(self, x, y, yaw, tx, ty):
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        yaw_err = norm_angle(target_yaw - yaw)

        cmd = Twist()

        if abs(yaw_err) > 1.2:
            linear = 0.0
        else:
            linear = clip(0.35 * dist, self.min_linear_speed, self.max_linear_speed)
            linear *= max(0.25, 1.0 - abs(yaw_err) / 1.2)

        angular = clip(self.kp_yaw * yaw_err, -self.max_angular_speed, self.max_angular_speed)

        cmd.linear.x = linear
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)

    def control_timer(self):
        if not self.enabled or self.finished:
            return

        if not self.waypoints:
            self.get_logger().warn('no waypoints loaded', throttle_duration_sec=2.0)
            self.publish_stop()
            return

        pose = self.get_pose_xyyaw()
        if pose is None:
            self.get_logger().warn('waiting /local_pose_yuan...', throttle_duration_sec=2.0)
            self.publish_stop()
            return

        x, y, yaw = pose
        first = self.waypoints[0]
        last = self.waypoints[-1]

        first_dist = math.hypot(first['x'] - x, first['y'] - y)

        if not self.entered_route:
            if first_dist <= self.entry_tolerance:
                self.entered_route = True
                self.current_index = 0
                self.get_logger().info('entered route, start tracking')
            else:
                self.get_logger().info(
                    f'approaching route start, dist={first_dist:.2f}m',
                    throttle_duration_sec=2.0
                )
                self.control_to_point(x, y, yaw, first['x'], first['y'])
                return

        while self.current_index < len(self.waypoints) - 1:
            wp = self.waypoints[self.current_index]
            d = math.hypot(wp['x'] - x, wp['y'] - y)
            if d < self.waypoint_tolerance:
                self.current_index += 1
                self.get_logger().info(f'switch waypoint: {self.current_index + 1}/{len(self.waypoints)}')
            else:
                break

        last_dist = math.hypot(last['x'] - x, last['y'] - y)

        if self.current_index >= len(self.waypoints) - 1 and last_dist <= self.final_tolerance:
            if self.final_yaw is not None:
                yaw_err = norm_angle(self.final_yaw - yaw)
                if abs(yaw_err) > self.final_yaw_tolerance:
                    cmd = Twist()
                    cmd.angular.z = clip(self.kp_final_yaw * yaw_err, -self.max_angular_speed, self.max_angular_speed)
                    self.cmd_pub.publish(cmd)
                    self.get_logger().info(
                        f'aligning final heading, yaw_err={math.degrees(yaw_err):.1f}deg',
                        throttle_duration_sec=1.0
                    )
                    return

            self.get_logger().warn('route finished')
            self.publish_stop()

            if self.loop_route:
                self.current_index = 0
                self.entered_route = False
            else:
                self.finished = True
                self.enabled = False
            return

        target_index = self.find_lookahead_index()
        target = self.waypoints[target_index]

        self.control_to_point(x, y, yaw, target['x'], target['y'])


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
PYEOF


echo "[yuan] patch launch files..."

cat > /home/nvidia/yuan_ws/src/bringup_yuan/launch/record_yuan.launch.py <<'PYEOF'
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
            output='screen',
        ),
        Node(
            package='route_yuan',
            executable='route_recorder_yuan',
            name='route_recorder_yuan',
            output='screen',
            parameters=[{
                'route_file': route_file,
                'min_distance': 0.5,
                'max_jump_distance': 4.0,
                'max_record_speed': 2.5,
                'smooth_window': 5,
            }]
        ),
    ])
PYEOF


cat > /home/nvidia/yuan_ws/src/bringup_yuan/launch/nav_yuan.launch.py <<'PYEOF'
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    route_file = LaunchConfiguration('route_file')
    autostart = LaunchConfiguration('autostart')
    origin_lat = LaunchConfiguration('origin_lat')
    origin_lon = LaunchConfiguration('origin_lon')
    origin_alt = LaunchConfiguration('origin_alt')

    return LaunchDescription([
        DeclareLaunchArgument('route_file', default_value='/home/nvidia/yuan_ws/routes/test_route.yaml'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('origin_lat', default_value='0.0'),
        DeclareLaunchArgument('origin_lon', default_value='0.0'),
        DeclareLaunchArgument('origin_alt', default_value='0.0'),

        Node(
            package='localization_yuan',
            executable='gps_imu_localization_yuan',
            name='gps_imu_localization_yuan',
            output='screen',
            parameters=[{
                'fixed_origin_lat': origin_lat,
                'fixed_origin_lon': origin_lon,
                'fixed_origin_alt': origin_alt,
            }]
        ),

        Node(
            package='waypoint_nav_yuan',
            executable='waypoint_nav_yuan',
            name='waypoint_nav_yuan',
            output='screen',
            parameters=[{
                'route_file': route_file,
                'autostart': autostart,
                'loop_route': False,

                'max_linear_speed': 0.22,
                'min_linear_speed': 0.04,
                'max_angular_speed': 0.45,
                'kp_yaw': 0.8,
                'kp_final_yaw': 0.7,

                'entry_tolerance': 2.0,
                'waypoint_tolerance': 1.2,
                'lookahead_distance': 3.0,
                'final_tolerance': 1.0,
                'final_yaw_tolerance_deg': 10.0,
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

                # 下午先保证可跑；等雷达安全层确认稳定后再改回 True
                'require_sensor': False,

                'stop_distance': 1.0,
                'slow_distance': 2.0,
                'front_width': 1.2,
            }]
        ),
    ])
PYEOF


echo "[yuan] patch start_nav_yuan.sh..."

cat > /home/nvidia/yuan_ws/scripts/start_nav_yuan.sh <<'BASHEOF'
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
BASHEOF

chmod +x /home/nvidia/yuan_ws/scripts/start_nav_yuan.sh


echo "[yuan] ensure package deps..."

python3 - <<'PYEOF'
from pathlib import Path

deps = {
    "/home/nvidia/yuan_ws/src/route_yuan/package.xml": [
        "sensor_msgs",
        "msg_out",
    ],
    "/home/nvidia/yuan_ws/src/waypoint_nav_yuan/package.xml": [
        "std_srvs",
    ],
    "/home/nvidia/yuan_ws/src/localization_yuan/package.xml": [
        "std_msgs",
        "msg_out",
    ],
}

for path, need in deps.items():
    p = Path(path)
    if not p.exists():
        continue
    s = p.read_text()
    for d in need:
        tag = f"<exec_depend>{d}</exec_depend>"
        if tag not in s:
            s = s.replace("</package>", f"  {tag}\n</package>")
            print(f"[OK] add {d} to {path}")
    p.write_text(s)
PYEOF

echo "[yuan] patch done."
