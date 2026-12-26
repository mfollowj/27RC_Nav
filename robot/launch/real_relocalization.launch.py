#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真机·启动一次性重定位 + FAST-LIVO2 + 可选位置环导航

数据流：
    livox 驱动 -> /livox/lidar ─┬-> fastlivo_mapping（纯 LIO，输出 odom->base_link）
                                └-> teaser_gicp_node（启动收敛一次即退出）
                                      -> /icp_result -> reloc_bridge
                                      -> 锁定固定 TF map->odom + /reloc_status

    nav2:=true 时顺带拉起位置环导航（real_nav_planner_only.launch.py）：
        map_server + planner_server + nav_goal_dispatch -> /mcu_bridge/target_pose
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 雷达安装姿态的唯一来源（robot/config/lidar_mount.yaml），见该文件头部说明。
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_mount import resolve as resolve_lidar_mount  # noqa: E402

MOUNT = resolve_lidar_mount()

REAL_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(REAL_DIR)
SCRIPTS = os.path.join(REAL_DIR, 'scripts')
CONFIG = os.path.join(REAL_DIR, 'config')
SHARED_LIVO_CONFIG = os.path.join(REPO_ROOT, 'config', 'livo_mid360.yaml')
SHARED_HIK_CONFIG = os.path.join(REPO_ROOT, 'config', 'livo_mid360_hik.yaml')
SHARED_CAMERA_CONFIG = os.path.join(REPO_ROOT, 'config', 'camera_pinhole.yaml')
SHARED_HIK_CAMERA_CONFIG = os.path.join(REPO_ROOT, 'config', 'camera_pinhole_hik.yaml')
LOG_DIR = os.path.join(REPO_ROOT, 'Log')
LAUNCH = os.path.join(REAL_DIR, 'launch')
RVIZ_CFG = os.path.join(REAL_DIR, 'rviz', 'real_reloc.rviz')


def _parse_bool(raw, name):
    v = str(raw).strip().lower()
    if v in ('1', 'true', 'yes', 'on'):
        return True
    if v in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f'无效的布尔参数 {name}={raw!r}（支持 true/false 或 1/0）')


def _build_livo_actions(context):
    img_en_int = 1 if _parse_bool(LaunchConfiguration('img_en').perform(context), 'img_en') else 0
    img_topic = LaunchConfiguration('img_topic').perform(context).strip()
    lid_topic = LaunchConfiguration('lid_topic').perform(context).strip()
    map_config = LaunchConfiguration('map_config').perform(context).strip()
    hik_config = LaunchConfiguration('hik_config').perform(context).strip() or SHARED_HIK_CONFIG
    camera_config = LaunchConfiguration('camera_config').perform(context).strip()
    if not camera_config:
        camera_config = SHARED_HIK_CAMERA_CONFIG if img_en_int else SHARED_CAMERA_CONFIG
    map_sliding_raw = LaunchConfiguration('map_sliding').perform(context).strip()
    lio_delay = float(LaunchConfiguration('lio_delay').perform(context))

    if not os.path.isfile(map_config):
        raise FileNotFoundError(f'找不到 LIO 参数文件：{map_config}')
    if not os.path.isfile(camera_config):
        raise FileNotFoundError(f'找不到相机内参文件：{camera_config}')

    params = [map_config]
    if img_en_int:
        if not os.path.isfile(hik_config):
            raise FileNotFoundError(f'img_en=1 但找不到视觉叠加配置：{hik_config}')
        params.append(hik_config)
    params.append(camera_config)

    common_override = {
        'lid_topic': lid_topic,
        'imu_topic': MOUNT['imu_topic'],
        'img_en': img_en_int,
    }
    if img_topic:
        common_override['img_topic'] = img_topic

    params.extend([
        {'locate_in_prior_map': False},
        {'common': common_override},
        {'extrin_calib': {'extrinsic_R': MOUNT['R'],
                          'extrinsic_T': MOUNT['T']}},
    ])
    if map_sliding_raw != '':
        params.append({'local_map': {'map_sliding_en': _parse_bool(map_sliding_raw, 'map_sliding')}})

    mode_str = 'LIVO(LiDAR+IMU+Camera)' if img_en_int else 'ONLY_LIO(LiDAR+IMU)'
    livo_node = Node(
        package='fast_livo', executable='fastlivo_mapping', name='laserMapping',
        output='screen',
        parameters=params,
    )
    return [
        LogInfo(msg=(
            f'[fast_livo] mode={mode_str} | img_topic={img_topic or "<yaml>"} '
            f'| camera={os.path.basename(camera_config)} '
            f'| hik_overlay={os.path.basename(hik_config) if img_en_int else "off"} '
            f'| map_sliding={map_sliding_raw or "<yaml>"}'
        )),
        TimerAction(period=lio_delay, actions=[livo_node]),
    ]


def generate_launch_description():
    livox_driver = LaunchConfiguration('livox_driver')
    rviz = LaunchConfiguration('rviz')
    nav2 = LaunchConfiguration('nav2')
    map_path = LaunchConfiguration('map_path')
    map_frame = LaunchConfiguration('map_frame')
    nav2_map = LaunchConfiguration('map')
    nav2_params = LaunchConfiguration('params_file')
    stable_count = LaunchConfiguration('stable_count')
    stable_trans = LaunchConfiguration('stable_trans')
    stable_rot = LaunchConfiguration('stable_rot')
    map_voxel = LaunchConfiguration('map_voxel')
    teaser_inlier = LaunchConfiguration('teaser_inlier')
    publish_after = LaunchConfiguration('publish_after')
    shutdown_on_success = LaunchConfiguration('shutdown_on_success')

    declare = [
        DeclareLaunchArgument('livox_driver', default_value='true',
                              description='是否由本 launch 拉起 livox_ros_driver2'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false',
                              description='是否顺带起位置环导航（planner_server + nav_goal_dispatch）'),
        DeclareLaunchArgument('map_path', default_value=os.path.join(LOG_DIR, 'all_raw_points.pcd'),
                              description='先验 3D 点云（由 ./real_map.sh 生成到 Log/）'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('map', default_value=os.path.join(LOG_DIR, 'prior_costmap.yaml'),
                              description='先验 2D 代价地图（由 ./real_map.sh 生成到 Log/）'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(CONFIG, 'nav2_planner_only.yaml')),
        DeclareLaunchArgument('lid_topic', default_value='/livox/lidar',
                              description='喂给 FAST-LIVO2 / 重定位节点的雷达话题（CustomMsg 原始数据）'),
        DeclareLaunchArgument('map_config', default_value=SHARED_LIVO_CONFIG,
                              description='real/sim 共用参数（config/livo_mid360.yaml）'),
        DeclareLaunchArgument('img_en', default_value='false',
                              description='是否启用海康视觉融合（true/1=满血 LIVO，false/0=纯 LIO）'),
        DeclareLaunchArgument('img_topic', default_value='',
                              description='视觉图像话题（留空使用 hik_config 中的 /hik_camera/image_raw）'),
        DeclareLaunchArgument('hik_config', default_value=SHARED_HIK_CONFIG,
                              description='img_en=1 时叠加的海康视觉配置（Rcl/Pcl/时偏/滑窗）'),
        DeclareLaunchArgument('camera_config', default_value='',
                              description='相机内参 YAML（留空按 img_en 自动选 camera_pinhole_hik.yaml / camera_pinhole.yaml）'),
        DeclareLaunchArgument('map_sliding', default_value='',
                              description='可选覆盖 local_map.map_sliding_en（true/false；留空沿用 YAML）'),
        DeclareLaunchArgument('lio_delay', default_value='3.0'),
        DeclareLaunchArgument('stable_count', default_value='1',
                              description='reloc_bridge：启动校准需要连续一致的帧数'),
        DeclareLaunchArgument('stable_trans', default_value='0.25'),
        DeclareLaunchArgument('stable_rot', default_value='8.0'),
        DeclareLaunchArgument('map_voxel', default_value='0.3',
                              description='重定位节点对先验图的降采样体素'),
        DeclareLaunchArgument('teaser_inlier', default_value='30',
                              description='TEASER 内点阈值（场地难匹配时可降到 10~15）'),
        DeclareLaunchArgument('publish_after', default_value='3',
                              description='GICP 连续多少帧达标后发布初始位姿'),
        DeclareLaunchArgument('shutdown_on_success', default_value='true',
                              description='true = 首次重定位发布后退出 teaser_gicp_node 释放算力'),
    ]

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH, 'real_livox_driver.launch.py')),
        condition=IfCondition(livox_driver),
    )

    # FAST-LIVO2：启动一次性重定位后运行 LIO 或满血 LIVO（img_en=1）
    livo_actions = OpaqueFunction(function=_build_livo_actions)

    imu_relay = ExecuteProcess(
        output='screen',
        cmd=['python3', os.path.join(SCRIPTS, 'imu_mount.py'),
             '--ros-args',
             '-p', 'roll_deg:=%.6f' % MOUNT['rpy_deg'][0],
             '-p', 'pitch_deg:=%.6f' % MOUNT['rpy_deg'][1],
             '-p', 'yaw_deg:=%.6f' % MOUNT['rpy_deg'][2],
             '-p', 'input_topic:=/livox/imu',
             '-p', 'output_topic:=%s' % MOUNT['imu_topic']],
    )

    # 6-DOF 启动重定位：收敛发布一次后自动退出
    teaser = Node(
        package='relocalization', executable='teaser_gicp_node', name='teaser_gicp_node',
        output='screen',
        parameters=[{'map_path': map_path,
                     'map_frame_id': map_frame,
                     'pcl_type': 'livox',
                     'shutdown_on_success': shutdown_on_success,
                     'map_voxel_leaf_size': map_voxel,
                     'cloud_voxel_leaf_size': map_voxel,
                     'teaser_inlier_threshold': teaser_inlier,
                     'publish_after_converged': publish_after}],
    )

    bridge = ExecuteProcess(
        output='screen',
        cmd=['python3', os.path.join(SCRIPTS, 'reloc_bridge.py'),
             '--map-frame', map_frame,
             '--stable-count', stable_count,
             '--stable-trans', stable_trans,
             '--stable-rot', stable_rot] + MOUNT['bridge_args'],
    )

    livox_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='livox_tf',
        output='log',
        arguments=MOUNT['tf_args'] + ['--frame-id', 'base_link',
                                      '--child-frame-id', 'livox_frame'],
        parameters=[{'use_sim_time': False}],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        condition=IfCondition(rviz), arguments=['-d', RVIZ_CFG],
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH, 'real_nav_planner_only.launch.py')),
        condition=IfCondition(nav2),
        launch_arguments={'map': nav2_map, 'params_file': nav2_params, 'rviz': 'false'}.items(),
    )

    ld = LaunchDescription()
    deps = os.environ.get('RC_DEPS_INSTALL', os.path.join(REPO_ROOT, 'third_party', 'install'))
    lib_dirs = [d for d in (os.path.join(deps, 'lib'),
                            os.path.join(deps, 'teaserpp', 'lib'),
                            os.path.join(deps, 'small_gicp', 'lib'))
                if os.path.isdir(d)]
    ld.add_action(SetEnvironmentVariable(
        'LD_LIBRARY_PATH',
        ':'.join(lib_dirs + [os.environ.get('LD_LIBRARY_PATH', '')])))
    for a in declare:
        ld.add_action(a)
    ld.add_action(LogInfo(msg='[livox] 雷达安装姿态：' + MOUNT['summary']))
    ld.add_action(driver)
    if not MOUNT['identity']:
        ld.add_action(imu_relay)
    ld.add_action(teaser)
    ld.add_action(bridge)
    ld.add_action(livox_tf)
    ld.add_action(livo_actions)
    ld.add_action(rviz_node)
    ld.add_action(TimerAction(period=6.0, actions=[nav2_launch]))
    return ld
