"""Launch the 3-area home scene (home/base, kitchen, living room).

Usage:
    ros2 launch robot_gazebo home_3areas.launch.py
    ros2 launch robot_gazebo home_3areas.launch.py gui:=false   # headless
    ros2 launch robot_gazebo home_3areas.launch.py nav:=true

This mirrors ``worlds.launch.py`` rather than including it, because the stock
file hardcodes ``ign_args`` to " -r <world>" and so always starts the Gazebo
GUI. Here ``gui:=false`` passes ``-s`` (server only), which is what you want on
a headless machine or when the container cannot create an OpenGL context.
Camera sensors render in the server process, so ``gui:=false`` still produces
``/depth_cam/depth_cam``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    robot_gazebo_path = get_package_share_directory('robot_gazebo')

    world_name = LaunchConfiguration('world_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav = LaunchConfiguration('nav')
    moveit_unite = LaunchConfiguration('moveit_unite')
    gui = LaunchConfiguration('gui')

    world = PathJoinSubstitution([robot_gazebo_path, 'worlds',
                                  [world_name, '.sdf']])
    ign_gazebo_launch = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_ign_gazebo'),
                     'launch', 'ign_gazebo.launch.py'))

    # "-r" starts the world running immediately; "-s" keeps the GUI out.
    ign_gazebo = IncludeLaunchDescription(
        ign_gazebo_launch,
        launch_arguments=[('ign_args', [' -r ', world])],
        condition=IfCondition(gui),
    )
    ign_gazebo_headless = IncludeLaunchDescription(
        ign_gazebo_launch,
        launch_arguments=[('ign_args', [' -s -r ', world])],
        condition=UnlessCondition(gui),
    )

    spawn_model = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_gazebo_path, 'launch', 'spawn_model.launch.py')),
        launch_arguments={
            'moveit_unite': moveit_unite,
            'world_name': world_name,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    ros_ign_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_gazebo_path, 'launch',
                         'ros_ign_bridge.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world_name', default_value='home_3areas'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('moveit_unite', default_value='false'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo GUI (false = headless server)'),
        ign_gazebo,
        ign_gazebo_headless,
        spawn_model,
        ros_ign_bridge,
    ])
