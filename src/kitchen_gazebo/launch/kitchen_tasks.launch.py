"""Simulation + Nav2 + the robot skills server: everything the behaviour tree needs.

    ros2 launch kitchen_gazebo kitchen_tasks.launch.py              # scene variant V0
    ros2 launch kitchen_gazebo kitchen_tasks.launch.py variant:=V4  # V0..V8, see config/scene.yaml
    ros2 launch kitchen_gazebo kitchen_tasks.launch.py explain:=false   # no explanations
    ros2 run kitchen_bt kitchen_bt_runner --scenario set            # or: clean
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('kitchen_gazebo')
    variant = LaunchConfiguration('variant')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'kitchen_nav.launch.py')),
        launch_arguments={'variant': variant}.items())
    # The skills server gets the same variant: it waits only for the objects that are spawned and
    # brings about the variant's situations (scene.yaml `flags`) during the run.
    skills = Node(package='kitchen_gazebo', executable='kitchen_skills.py', output='screen',
                  parameters=[{'use_sim_time': True, 'variant': variant}])
    # The explanation events (kitchen_monitor.py); with explain:=false it is not started and the
    # behaviour tree runs the same, without explanations.
    monitor = Node(package='kitchen_gazebo', executable='kitchen_monitor.py', output='screen',
                   parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('explain')))
    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='V0',
                              description='Scene variant V0..V8 (config/scene.yaml, `variants`)'),
        DeclareLaunchArgument('explain', default_value='true',
                              description='true: start kitchen_monitor.py (explanation events); false: none'),
        navigation, monitor, TimerAction(period=18.0, actions=[skills])])
