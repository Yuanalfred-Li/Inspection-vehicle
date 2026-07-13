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
