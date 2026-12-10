#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真机物块 4D 位姿视觉感知 Launch：
  1. 读取 robot/config/camera_mount.yaml，发布静态 TF：livox_frame -> camera_color_optical_frame；
  2. 启动 rc_tower_vision 节点，输出物块类型与 map 系 4D Pose（/vision/blocks_4d, /vision/block_poses, /vision/markers）。

常用参数覆盖：
  input_mode:=realsense|ros_topics|replay
  target_frame:=map|odom
  camera_mount:=/path/to/camera_mount.yaml
  vision_params:=/path/to/tower_vision.yaml
  publish_camera_tf:=true|false
  replay_dir:=/path/to/npz_dir
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)
import camera_mount  # noqa: E402


def generate_launch_description():
    cam_cfg = camera_mount.resolve()
    default_vision_params = os.path.join(
        get_package_share_directory('rc_tower_vision'), 'config', 'tower_vision.yaml'
    )

    vision_params = LaunchConfiguration('vision_params')
    input_mode = LaunchConfiguration('input_mode')
    target_frame = LaunchConfiguration('target_frame')
    replay_dir = LaunchConfiguration('replay_dir')
    publish_camera_tf = LaunchConfiguration('publish_camera_tf')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare = [
        DeclareLaunchArgument('vision_params', default_value=default_vision_params),
        DeclareLaunchArgument('input_mode', default_value='realsense',
                              description='realsense | ros_topics | replay'),
        DeclareLaunchArgument('target_frame', default_value='map',
                              description='输出位姿所在坐标系（默认 map，无先验图调试可改 odom）'),
        DeclareLaunchArgument('replay_dir', default_value=''),
        DeclareLaunchArgument('publish_camera_tf', default_value='true',
                              description='是否由本 launch 发布 livox_frame -> camera_color_optical_frame 静态 TF'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    cam_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_mount_static_tf',
        output='screen',
        condition=IfCondition(publish_camera_tf),
        arguments=cam_cfg['tf_args'],
    )

    vision_node = Node(
        package='rc_tower_vision',
        executable='tower_vision_node',
        name='rc_tower_vision',
        output='screen',
        parameters=[
            vision_params,
            {
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'input_mode': input_mode,
                'target_frame': target_frame,
                'optical_frame': cam_cfg['child_frame'],
                'replay_dir': replay_dir,
            },
        ],
    )

    ld = LaunchDescription()
    for a in declare:
        ld.add_action(a)
    ld.add_action(LogInfo(msg=f'[real_vision] {cam_cfg["summary"]}'))
    ld.add_action(cam_tf_node)
    ld.add_action(vision_node)
    return ld
