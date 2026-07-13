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
