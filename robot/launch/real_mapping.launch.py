#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 A：真机 Mid-360 建图（采集先验地图）

一条命令拉起：
    livox_ros_driver2 -> /livox/lidar (CustomMsg, 原始全分辨率)
      -> fastlivo_mapping (FAST-LIVO2, 无视觉, 只用 LiDAR+IMU)
           -> TF odom->base_link, /aft_mapped_to_init, /cloud_registered
      -> traj_recorder.py      把轨迹写到 Log/prior_traj.txt

跑完之后 Ctrl-C 退出，FAST-LIVO2 写出 third_party/fast_livo/Log/PCD/all_raw_points.pcd；
由 real_map.sh 自动复制到仓库根目录 Log/ 并转换为 2D 代价地图。
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 雷达安装姿态的唯一来源（robot/config/lidar_mount.yaml），见该文件头部说明。
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_mount import resolve as resolve_lidar_mount  # noqa: E402

MOUNT = resolve_lidar_mount()

REAL_TEST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(REAL_TEST_DIR)
SCRIPTS = os.path.join(REAL_TEST_DIR, 'scripts')
CONFIG = os.path.join(REAL_TEST_DIR, 'config')
SHARED_LIVO_CONFIG = os.path.join(REPO_ROOT, 'config', 'livo_mid360.yaml')
SHARED_HIK_CONFIG = os.path.join(REPO_ROOT, 'config', 'livo_mid360_hik.yaml')
SHARED_CAMERA_CONFIG = os.path.join(REPO_ROOT, 'config', 'camera_pinhole.yaml')
SHARED_HIK_CAMERA_CONFIG = os.path.join(REPO_ROOT, 'config', 'camera_pinhole_hik.yaml')
LOG_DIR = os.path.join(REPO_ROOT, 'Log')
LAUNCH = os.path.join(REAL_TEST_DIR, 'launch')
RVIZ_CFG = os.path.join(REAL_TEST_DIR, 'rviz', 'real_nav.rviz')
LIO_PCD_DIR = os.path.join(REPO_ROOT, 'third_party', 'fast_livo', 'Log', 'PCD')


def _parse_bool(raw, name):
    v = str(raw).strip().lower()
    if v in ('1', 'true', 'yes', 'on'):
        return True
    if v in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f'无效的布尔参数 {name}={raw!r}（支持 true/false 或 1/0）')


def _build_livo_actions(context):
    livo_enabled = _parse_bool(LaunchConfiguration('livo').perform(context), 'livo')
    if not livo_enabled:
        return []

    img_en_int = 1 if _parse_bool(LaunchConfiguration('img_en').perform(context), 'img_en') else 0
    img_topic = LaunchConfiguration('img_topic').perform(context).strip()
    lid_topic = LaunchConfiguration('lid_topic').perform(context).strip()
    livo_config = LaunchConfiguration('livo_config').perform(context).strip()
    hik_config = LaunchConfiguration('hik_config').perform(context).strip() or SHARED_HIK_CONFIG
    camera_config = LaunchConfiguration('camera_config').perform(context).strip()
    if not camera_config:
        camera_config = SHARED_HIK_CAMERA_CONFIG if img_en_int else SHARED_CAMERA_CONFIG
    pcd_save_en = _parse_bool(LaunchConfiguration('pcd_save').perform(context), 'pcd_save')
    map_sliding_raw = LaunchConfiguration('map_sliding').perform(context).strip()
    lio_delay = float(LaunchConfiguration('lio_delay').perform(context))

    if not os.path.isfile(livo_config):
        raise FileNotFoundError(f'找不到 LIO 参数文件：{livo_config}')
    if not os.path.isfile(camera_config):
        raise FileNotFoundError(f'找不到相机内参文件：{camera_config}')

    params = [livo_config]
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
        {'pcd_save': {'pcd_save_en': pcd_save_en, 'interval': -1}},
        {'common': common_override},
        {'extrin_calib': {'extrinsic_R': MOUNT['R'],
                          'extrinsic_T': MOUNT['T']}},
    ])
    if map_sliding_raw != '':
        params.append({'local_map': {'map_sliding_en': _parse_bool(map_sliding_raw, 'map_sliding')}})

    mode_str = 'LIVO(LiDAR+IMU+Camera)' if img_en_int else 'ONLY_LIO(LiDAR+IMU)'
    actions = [
        LogInfo(msg=(
            f'[fast_livo] mode={mode_str} | img_topic={img_topic or "<yaml>"} '
            f'| camera={os.path.basename(camera_config)} '
            f'| hik_overlay={os.path.basename(hik_config) if img_en_int else "off"} '
            f'| pcd_save={pcd_save_en} '
            f'| map_sliding={map_sliding_raw or "<yaml>"}'
        )),
    ]
    if img_en_int and pcd_save_en:
        actions.append(LogInfo(msg=(
            '[warn] img_en=1 且 pcd_save=true：保存的 all_raw_points.pcd 只包含相机视场内的 RGB 点云；'
            '建全场 360° 先验图/代价地图请使用默认 img_en:=0。'
        )))

    livo_node = Node(
        package='fast_livo', executable='fastlivo_mapping', name='laserMapping',
        output='screen',
        respawn=True, respawn_delay=2.0,
        parameters=params,
    )
    actions.append(TimerAction(period=lio_delay, actions=[livo_node]))
    return actions


def generate_launch_description():
    livox_driver = LaunchConfiguration('livox_driver')
    rviz = LaunchConfiguration('rviz')
    record_traj = LaunchConfiguration('record_traj')
    traj_out = LaunchConfiguration('traj_out')
    rviz_config = LaunchConfiguration('rviz_config')
    pub_livox_tf = LaunchConfiguration('pub_livox_tf')

    declare = [
        DeclareLaunchArgument('livox_driver', default_value='false',
                              description='是否由本 launch 同时拉起 livox_ros_driver2'),
        DeclareLaunchArgument('livo', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(REAL_TEST_DIR, 'rviz', 'real_lio.rviz'),
            description='建图阶段用 Fixed Frame = odom 的那份 RViz 配置'),
        DeclareLaunchArgument('pub_livox_tf', default_value='true',
                              description='发 base_link->livox_frame 静态 TF，让 RViz 能显示雷达原始点云'),
        DeclareLaunchArgument('pcd_save', default_value='true',
                              description='是否缓存全量点云并在退出时写 pcd；日常运行传 false 防止 OOM'),
        DeclareLaunchArgument('record_traj', default_value='true',
                              description='是否记录 odom 轨迹（转 2D 图时要用）'),
        DeclareLaunchArgument('lid_topic', default_value='/livox/lidar',
                              description='喂给 FAST-LIVO2 的雷达话题（CustomMsg 原始数据）'),
        DeclareLaunchArgument('livo_config', default_value=SHARED_LIVO_CONFIG,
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
        DeclareLaunchArgument('traj_out', default_value=os.path.join(LOG_DIR, 'prior_traj.txt')),
        DeclareLaunchArgument('lio_delay', default_value='3.0',
                              description='等驱动/话题就绪后再启动 LIO 的秒数'),
    ]

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(LAUNCH, 'real_livox_driver.launch.py')),
        condition=IfCondition(livox_driver),
    )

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

    mkdir_pcd = ExecuteProcess(
        output='log',
        cmd=['bash', '-c', 'mkdir -p "%s" && echo "[pcd_save] 输出目录: %s"'
             % (LIO_PCD_DIR, LIO_PCD_DIR)],
    )

    traj = ExecuteProcess(
        output='screen',
        condition=IfCondition(record_traj),
        cmd=['python3', os.path.join(SCRIPTS, 'traj_recorder.py'),
             '-t', '/aft_mapped_to_init', '-o', traj_out],
    )

    livox_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='livox_tf',
        output='log', condition=IfCondition(pub_livox_tf),
        arguments=MOUNT['tf_args'] + ['--frame-id', 'base_link',
                                      '--child-frame-id', 'livox_frame'],
        parameters=[{'use_sim_time': False}],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        condition=IfCondition(rviz), arguments=['-d', rviz_config],
    )

    ld = LaunchDescription()
    ld.add_action(LogInfo(msg='[livox] 雷达安装姿态：' + MOUNT['summary']))
    for a in declare:
        ld.add_action(a)
    ld.add_action(driver)
    if not MOUNT['identity']:
        ld.add_action(imu_relay)
    ld.add_action(mkdir_pcd)
    ld.add_action(livo_actions)
    ld.add_action(TimerAction(period=2.0, actions=[traj]))
    ld.add_action(livox_tf)
    ld.add_action(rviz_node)
    return ld
