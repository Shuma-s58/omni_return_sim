from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    p='omni_return_sim'
    tuning={'goal_wait_seconds':('5.0',float),'max_goal_distance':('2.0',float),'camera_tolerance':('0.008',float),'camera_gain':('2.8',float),'camera_speed':('0.35',float),'reference_frames':('5',int),'reference_spread':('0.02',float),'travel_speed':('0.5',float),'settle_seconds':('0.15',float),'confirm_frames':('3',int),'camera_max_age':('0.5',float),'wait_seconds':('2.0',float),'auto_return':('false',bool)}
    return LaunchDescription([
        *[DeclareLaunchArgument(k,default_value=v[0]) for k,v in tuning.items()],
        DeclareLaunchArgument('camera_every_n_ticks',default_value='1'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('local_vision',default_value='true'),
        DeclareLaunchArgument('estimate_topic',default_value='/camera/estimate'),
        Node(package=p,executable='plant',parameters=[{'camera_every_n_ticks':ParameterValue(LaunchConfiguration('camera_every_n_ticks'),value_type=int)}],output='screen'),
        Node(package=p,executable='vision',condition=IfCondition(LaunchConfiguration('local_vision')),output='screen'),
        Node(package=p,executable='mission',parameters=[{'estimate_topic':LaunchConfiguration('estimate_topic'),**{k:ParameterValue(LaunchConfiguration(k),value_type=v[1]) for k,v in tuning.items()}}],output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',os.path.join(get_package_share_directory(p),'config','demo.rviz')],condition=IfCondition(LaunchConfiguration('rviz')),output='screen')])