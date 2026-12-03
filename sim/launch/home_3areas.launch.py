"""Launch the 3-area home scene (home/base, kitchen, living room).

Usage:
    ros2 launch robot_gazebo home_3areas.launch.py
    ros2 launch robot_gazebo home_3areas.launch.py nav:=true

This is a thin wrapper around the stock ``worlds.launch.py`` so the robot,
controllers and the ``ros_gz`` bridge (including ``/depth_cam/depth_cam``) all
come up exactly as they do for ``world_name:=empty``.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    robot_gazebo_path = get_package_share_directory('robot_gazebo')

    world_name = LaunchConfiguration('world_name', default='home_3areas')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    nav = LaunchConfiguration('nav', default='false')
    moveit_unite = LaunchConfiguration('moveit_unite', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('world_name', default_value='home_3areas'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('moveit_unite', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(robot_gazebo_path, 'launch', 'worlds.launch.py')),
            launch_arguments={
                'world_name': world_name,
                'use_sim_time': use_sim_time,
                'nav': nav,
                'moveit_unite': moveit_unite,
            }.items(),
        ),
    ])
