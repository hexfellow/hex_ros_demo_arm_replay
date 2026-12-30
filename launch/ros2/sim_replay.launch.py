#!/usr/bin/env python3
# -*- coding:utf-8 -*-
################################################################
# Copyright 2026 Dong Zhaorui. All rights reserved.
# Author: Dong Zhaorui 847235539@qq.com
# Date  : 2026-06-30
################################################################

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_pkg_path = FindPackageShare('hex_ros_sim_archer_y6')
    keyboard_pkg_path = FindPackageShare('hex_ros_teleop_keyboard')
    traj_pkg_path = FindPackageShare('hex_ros_demo_arm_replay')

    # args
    viewer_arg = DeclareLaunchArgument(
        name='viewer',
        default_value='true',
        choices=['true', 'false'],
        description='Flag to turn on mujoco viewer')
    model_urdf_arg = DeclareLaunchArgument(
        name='model_urdf',
        default_value='',
        description='Dynamics URDF path; empty selects hex_ros_urdf_<robot_type>')
    rviz_arg = DeclareLaunchArgument(name='rviz',
                                     default_value='true',
                                     choices=['true', 'false'],
                                     description='Flag to turn on rviz')

    # sim environment (mujoco + rviz, no built-in test ctrl)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([sim_pkg_path, "sim_archer_y6.launch.py"])),
        launch_arguments={
            'viewer': LaunchConfiguration('viewer'),
            'rviz': LaunchConfiguration('rviz'),
            'test': 'false',
        }.items(),
    )

    # keyboard teleop
    keyboard_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [keyboard_pkg_path, "teleop_keyboard.launch.py"])), )

    # arm trajectory node
    traj_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([traj_pkg_path, "arm_replay.launch.py"])),
        launch_arguments={
            'use_sim_time': 'true',
            'model_urdf': LaunchConfiguration('model_urdf'),
        }.items(),
    )

    return LaunchDescription([
        model_urdf_arg,
        viewer_arg,
        rviz_arg,
        sim_launch,
        keyboard_launch,
        traj_launch,
    ])
