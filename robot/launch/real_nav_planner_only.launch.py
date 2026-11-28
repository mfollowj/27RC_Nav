#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""只起 Nav2 规划器 + nav_goal_dispatch（位置点分发），不起 controller/BT。

数据流：
    RViz 2D Goal Pose -> /goal_pose -> nav_goal_dispatch
      -> planner_server /compute_path_to_pose -> /plan
      -> /mcu_bridge/target_pose (PoseStamped, map)
      -> 机器人上的 mcu_bridge 用 TF map->odom 换到 odom 串口发 MCU

用法（本机调试）：
    ros2 launch robot/launch/real_nav_planner_only.launch.py rviz:=true
    ros2 launch ... map:=/path/to/prior_costmap.yaml
    ros2 launch ... dry_run:=true          # 只打位置点，不发给 mcu_bridge

前提：
    * 机器人上已跑一次性重定位（reloc_bridge --once）并发布 map->odom；
    * 机器人上 mcu_bridge 的 goal_topic 已改到 /mcu_bridge/target_pose。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

REAL_TEST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(REAL_TEST_DIR)
CONFIG = os.path.join(REAL_TEST_DIR, 'config')
LOG_DIR = os.path.join(REPO_ROOT, 'Log')
RVIZ_CFG = os.path.join(REAL_TEST_DIR, 'rviz', 'real_nav.rviz')


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    dispatch_params = LaunchConfiguration('dispatch_params')
    autostart = LaunchConfiguration('autostart')
    rviz = LaunchConfiguration('rviz')
    dry_run = LaunchConfiguration('dry_run')
    use_sim_time = LaunchConfiguration('use_sim_time')

    default_dispatch = os.path.join(
        get_package_share_directory('rc_nav_dispatch'), 'config',
        'nav_dispatch.yaml')

    declare = [
        DeclareLaunchArgument(
            'map', default_value=os.path.join(LOG_DIR, 'prior_costmap.yaml'),
            description='先验 2D 代价地图 yaml'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(
                CONFIG, 'nav2_planner_only.yaml')),
        DeclareLaunchArgument(
            'dispatch_params', default_value=default_dispatch),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='true = nav_goal_dispatch 只打点不发目标'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'yaml_filename': map_yaml,
                     'frame_id': 'map',
                     'topic_name': 'map'}],
    )
    lifecycle_map = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': ['map_server']}],
    )
    planner_server = Node(
        package='nav2_planner', executable='planner_server',
        name='planner_server', output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )
    lifecycle_plan = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_plan', output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': ['planner_server']}],
    )
    dispatch = Node(
        package='rc_nav_dispatch', executable='nav_goal_dispatch',
        name='nav_goal_dispatch', output='screen',
        parameters=[dispatch_params,
                    {'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                     'dry_run': ParameterValue(dry_run, value_type=bool)}],
    )
    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        condition=IfCondition(rviz),
        arguments=['-d', RVIZ_CFG],
    )

    ld = LaunchDescription()
    for a in declare:
        ld.add_action(a)
    ld.add_action(map_server)
    ld.add_action(lifecycle_map)
    # 地图加载/激活后再起 planner，避免 static_layer 在 /map 还没发布时激活
    ld.add_action(TimerAction(period=3.0, actions=[planner_server]))
    ld.add_action(TimerAction(period=4.0, actions=[lifecycle_plan]))
    # planner 起来后再起 dispatch
    ld.add_action(TimerAction(period=5.0, actions=[dispatch]))
    ld.add_action(rviz_node)
    return ld
