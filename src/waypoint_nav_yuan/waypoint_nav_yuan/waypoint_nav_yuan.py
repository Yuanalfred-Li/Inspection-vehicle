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
