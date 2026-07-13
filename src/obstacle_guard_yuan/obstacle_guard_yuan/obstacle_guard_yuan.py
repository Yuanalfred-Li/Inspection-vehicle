#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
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
        self.sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.create_subscription(Twist, self.raw_cmd_topic, self.cmd_cb, 20)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, self.sensor_qos)

        if HAS_LIVOX:
            self.create_subscription(CustomMsg, self.livox_topic, self.livox_cb, self.sensor_qos)
            self.get_logger().info(f'Livox CustomMsg subscribed with BEST_EFFORT QoS: {self.livox_topic}')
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
