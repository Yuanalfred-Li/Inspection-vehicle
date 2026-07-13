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
