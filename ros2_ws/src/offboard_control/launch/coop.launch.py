#!/usr/bin/env python3
"""
陆空协同可视化 launch。

前置(需先手动起好, 本 launch 不管):
  1) MicroXRCEAgent udp4 -p 8888
  2) cd ~/PX4-Autopilot && ROS_VERSION=2 PX4_SITL_WORLD=iris_rover_coop HEADLESS=1 \
       make px4_sitl gazebo-classic   (日志记得过滤)

本 launch 起: rover_drive(可选) + multi_follower(可选) + viz_trajectories + rviz2(可选)。

示例:
  ros2 launch offboard_control coop.launch.py
  ros2 launch offboard_control coop.launch.py rviz:=false        # 无显示器时关 RViz
  ros2 launch offboard_control coop.launch.py drive:=false follow:=false  # 只可视化
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('offboard_control')
    rviz_cfg = os.path.join(pkg, 'rviz', 'coop.rviz')

    # iris 出生点(gazebo 世界 ENU)。本 world 实测 (1.01, 0.98)。
    iris_origin_enu = [1.01, 0.98]

    args = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('follow', default_value='true'),
        DeclareLaunchArgument('px4_ns', default_value=''),       # 单机实例0 -> 空
        DeclareLaunchArgument('uav_sys_id', default_value='1'),
        DeclareLaunchArgument('follow_altitude', default_value='5.0'),
        DeclareLaunchArgument('safe_takeoff_alt', default_value='3.0'),   # P4 先爬升后跟随
        DeclareLaunchArgument('square_side', default_value='8.0'),
        DeclareLaunchArgument('rover_odom_topic',
                              default_value='/rover/ground_truth/odom'),
    ]

    rover_drive = Node(
        package='offboard_control', executable='rover_drive', name='rover_drive',
        condition=IfCondition(LaunchConfiguration('drive')),
        parameters=[{
            'square_side': LaunchConfiguration('square_side'),
        }],
        output='screen',
    )

    follower = Node(
        package='offboard_control', executable='multi_follower', name='multi_agent_follower',
        condition=IfCondition(LaunchConfiguration('follow')),
        parameters=[{
            'px4_ns': LaunchConfiguration('px4_ns'),
            'uav_sys_id': LaunchConfiguration('uav_sys_id'),
            'iris_origin_enu': iris_origin_enu,
            'follow_altitude': LaunchConfiguration('follow_altitude'),
            'safe_takeoff_alt': LaunchConfiguration('safe_takeoff_alt'),
            'rover_odom_topic': LaunchConfiguration('rover_odom_topic'),
        }],
        output='screen',
    )

    viz = Node(
        package='offboard_control', executable='viz_trajectories', name='viz_trajectories',
        parameters=[{
            'iris_origin_enu': iris_origin_enu,
            'rover_odom_topic': LaunchConfiguration('rover_odom_topic'),
        }],
        output='screen',
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_cfg],
        output='screen',
    )

    return LaunchDescription(args + [rover_drive, follower, viz, rviz])
