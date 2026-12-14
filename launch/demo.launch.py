"""Simulation launch for request-driven single-capture homing."""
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
        'settle_seconds': ('0.5', float),
        'max_goal_distance': ('0.5', float),
        'max_leg_seconds': ('10.0', float),
        'wait_seconds': ('2.0', float),
        'auto_return': ('false', bool),
    }
    arguments = [DeclareLaunchArgument(key, default_value=value[0])
                 for key, value in tuning.items()]
    arguments += [
        DeclareLaunchArgument('camera_every_n_ticks', default_value='1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('local_vision', default_value='true'),
        DeclareLaunchArgument('estimate_topic', default_value='/florence2/estimate'),
        DeclareLaunchArgument('capture_request_topic', default_value='/florence2/capture_request'),
    ]
    def typed(key, kind):
        return ParameterValue(LaunchConfiguration(key), value_type=kind)
    return LaunchDescription(arguments + [
        Node(package=package, executable='plant', output='screen',
             parameters=[{'camera_every_n_ticks': typed('camera_every_n_ticks', int)}]),
        Node(package=package, executable='vision', output='screen',
             condition=IfCondition(LaunchConfiguration('local_vision')),
             parameters=[{'estimate_topic': typed('estimate_topic', str),
                          'capture_request_topic': typed('capture_request_topic', str)}]),
        Node(package=package, executable='mission', output='screen',
             parameters=[{'estimate_topic': typed('estimate_topic', str),
                          'capture_request_topic': typed('capture_request_topic', str),
                          **{key: typed(key, kind) for key, (_, kind) in tuning.items()}}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(get_package_share_directory(package), 'config', 'demo.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
