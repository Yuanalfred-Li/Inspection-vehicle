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
