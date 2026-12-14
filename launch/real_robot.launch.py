"""Real robot homing (ROS 2 Humble). Camera and motor drivers are external."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package = 'omni_return_sim'
    tuning = {
        'travel_speed': ('0.15', float),
        'camera_tolerance': ('0.03', float),
        'correction_speed': ('0.05', float),
        'max_correction_distance': ('0.30', float),
        'max_correction_move_seconds': ('8.0', float),
        'recognition_timeout': ('30.0', float),
        'max_recognition_attempts': ('3', int),
        'observation_total_timeout': ('90.0', float),
        'wait_seconds': ('2.0', float),
        'auto_return': ('false', bool),
        'settle_seconds': ('0.5', float),
        'max_goal_distance': ('0.5', float),
        'max_leg_seconds': ('10.0', float),
    }
    args = [DeclareLaunchArgument(k, default_value=v[0])
            for k, v in tuning.items()]
    args += [
        DeclareLaunchArgument('local_vision', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('estimate_topic', default_value='/florence2/estimate'),
        DeclareLaunchArgument('capture_request_topic', default_value='/florence2/capture_request'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('pillar_spacing', default_value='0.66'),
        DeclareLaunchArgument('focal_length_px', default_value='700.0'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]
    def typed(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    return LaunchDescription(args + [
        Node(
            package=package, executable='vision', output='screen',
            condition=IfCondition(LaunchConfiguration('local_vision')),
            parameters=[{
                'pillar_spacing': typed('pillar_spacing', float),
                'focal_length_px': typed('focal_length_px', float),
                'estimate_topic': typed('estimate_topic', str),
                'capture_request_topic': typed('capture_request_topic', str),
            }],
            remappings=[
                ('/camera/image_raw', LaunchConfiguration('image_topic')),
            ],
        ),
        Node(
            package=package, executable='mission', output='screen',
            parameters=[{
                'estimate_topic': typed('estimate_topic', str),
                'capture_request_topic': typed('capture_request_topic', str),
                **{k: typed(k, v[1]) for k, v in tuning.items()},
            }],
            remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', os.path.join(
                get_package_share_directory(package), 'config', 'demo.rviz')],
            remappings=[('/camera/image_raw', LaunchConfiguration('image_topic'))],
        ),
    ])
