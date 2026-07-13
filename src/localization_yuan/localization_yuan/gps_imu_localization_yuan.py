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
