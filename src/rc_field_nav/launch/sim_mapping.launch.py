#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""① 仿真建图：Gazebo(physics 驱动) + FAST-LIVO2（无视觉）+ 轨迹记录 + RViz

与真机 **同构**（M3）：同一套 LIO（fast_livo）、同一套话题、同一份参数文件
（`config/livo_mid360.yaml`）。平台差异只有两处，都写在本文件里：
    1) LiDAR-IMU 外参：仿真是 [0, 0, 0.06]（urdf: imu 0.44 / livox 0.50），
       真机是 Mid-360 出厂标定值 —— 用参数覆盖，不改共用 yaml；
    2) use_sim_time = true。

流程（配合仓库根目录 sim_*.sh 使用）：
    起本 launch -> 另开终端 sim_teleop.sh 把场地走一遍
    -> **Ctrl-C 结束**（FAST-LIVO2 退出时把整张图写到
       third_party/fast_livo/Log/PCD/all_raw_points.pcd，与 getting_relocal 一致）
    -> sim_save_map.sh 存成 prior_map.pcd / prior_costmap.yaml
    -> 再起 sim_navigation.launch.py 用这张先验图导航

数据流（与真机一致，点云不抽稀）：
    /livox/lidar (CustomMsg) -> fastlivo_mapping
      -> /cloud_registered, /aft_mapped_to_init, TF odom->base_link

TF 约定：
  * odom->base_link 由 FAST-LIVO2 发布（sim.launch.py 传 publish_odom_tf:=false，
    轮速里程计改名 /odom_gz 只用于对照漂移）；
  * LIO 的 odom 原点 = 启动那一刻的 IMU 位置
    -> **建图和导航要用同一个出生点**（默认 -4.3, 1.5, yaw 0）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction,
                            SetLaunchConfiguration)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_repo_root():
    root = os.environ.get('RC_ROOT')
    if root and os.path.isdir(os.path.join(root, 'simulation', 'worlds')):
        return root
    p = os.path.abspath(os.path.dirname(__file__))
    while p != '/':
        if os.path.isdir(os.path.join(p, 'simulation', 'worlds')):
            return p
        p = os.path.dirname(p)
    return os.getcwd()


DEFAULT_FIELD_DIR = os.environ.get(
    'RC_FIELD_DIR', os.path.join(_find_repo_root(), 'simulation', 'worlds'))

REPO_ROOT = _find_repo_root()
# ★ robot / simulation 共用：LIO 参数、相机占位参数与雷达抽稀节点。
SHARED_LIVO_CONFIG = os.path.join(REPO_ROOT, 'config', 'livo_mid360.yaml')
SHARED_CAMERA_CONFIG = os.path.join(REPO_ROOT, 'config', 'camera_pinhole.yaml')
# 仿真里 LiDAR 在 IMU 系下的平移 = livox(0.50) - imu(0.44)，与 urdf 一致
SIM_EXTRAINSIC_T = [0.0, 0.0, 0.06]
# 仿真里 LiDAR 与 IMU 同向（没倒装），LiDAR->IMU 旋转是单位阵
SIM_EXTRINSIC_R = [1.0, 0.0, 0.0,
                   0.0, 1.0, 0.0,
                   0.0, 0.0, 1.0]
# FAST-LIVO2 的 pcd_save 写到 ROOT_DIR/Log/PCD/，ROOT_DIR 编译期固定为仓库内
# third_party/fast_livo/（见其 CMakeLists.txt:44）。目录不存在时会**静默写不出来**。
LIO_PCD_DIR = os.path.join(REPO_ROOT, 'third_party', 'fast_livo', 'Log', 'PCD')


def generate_launch_description():
    pkg_share = get_package_share_directory('rc_field_nav')

    try:
        get_package_share_directory('fast_livo')
    except Exception as exc:                      # noqa: BLE001
        raise RuntimeError(
            '[rc_field_nav] 找不到 fast_livo 包。请先编译 third_party 并 source 环境：\n'
            '  ./third_party/build_deps.sh fast_livo\n'
            '  source env.sh\n'
            '（原始错误：%s）' % exc)

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    # ★ sim.launch.py 的 rviz 参数要传 false（不要它自带的 2D RViz），
    #   但 ROS 2 launch 的配置是**全局共享**的，这个参数会把本文件自己的
    #   rviz 也改成 false —— 结果就是 RViz 根本不启动。
    #   所以先把用户给的值存到 rviz_self，后面就用 rviz_self 判断。
    rviz_self = LaunchConfiguration('rviz_self')

    use_sim_time = LaunchConfiguration('use_sim_time')
    field = LaunchConfiguration('field')
    world = LaunchConfiguration('world')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    livo_config = LaunchConfiguration('livo_config')
    camera_config = LaunchConfiguration('camera_config')

    lid_topic = LaunchConfiguration('lid_topic')

    record_traj = LaunchConfiguration('record_trajectory')
    traj_file = LaunchConfiguration('traj_file')
    lidar_samples = LaunchConfiguration('lidar_samples')
    lidar_downsample = LaunchConfiguration('lidar_downsample')
    map_accum = LaunchConfiguration('map_accum')

    default_traj = os.path.expanduser('~/rc_field_traj.txt')

    declare_args = [
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),

        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('field', default_value='legacy',
                              choices=['legacy', 'cn_v3_draft']),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value='0.05'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('livo_config', default_value=SHARED_LIVO_CONFIG,
                              description='robot/simulation 共用参数（config/livo_mid360.yaml）'),
        DeclareLaunchArgument('camera_config', default_value=SHARED_CAMERA_CONFIG,
                              description='FAST-LIVO2 无视觉模式也要求加载相机参数文件'),

        # 雷达点云直连 LIO（不抽稀），与真机同一条链路
        DeclareLaunchArgument('lid_topic', default_value='/livox/lidar',
                              description='喂给 FAST-LIVO2 的雷达话题（CustomMsg 原始数据）'),

        DeclareLaunchArgument('record_trajectory', default_value='true',
                              description='是否把 LIO 轨迹记下来（生成 2D 代价地图时射线投射要用）'),
        DeclareLaunchArgument('traj_file', default_value=default_traj,
                              description='轨迹输出文件'),
        DeclareLaunchArgument('lidar_samples', default_value='20000',
                              description='Livox 插件每帧消费的 CSV 行数（=一个完整扫描花样）'),
        DeclareLaunchArgument('lidar_downsample', default_value='4'),
        DeclareLaunchArgument('map_accum', default_value='false',
                              description='额外的外部累积器（老的落盘方式）：边建图边把'
                                          ' /cloud_registered 攒成 accum.pcd。默认关，'
                                          '落盘由 LIO 自己的 pcd_save 完成'),
    ]

    # ---- 1) 仿真：Livox 后端 + 关掉插件的 odom TF（交给 LIO）----
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': 'false', 'gui': gui, 'field': field, 'world': world,
                          'publish_odom_tf': 'false',        # odom->base_link 交给 FAST-LIVO2
                          'odom_topic': 'odom_gz',
                          'use_sim_time': use_sim_time,
                          'lidar_samples': lidar_samples,
                          'lidar_downsample': lidar_downsample,
                          'x': x, 'y': y, 'z': z, 'yaw': yaw}.items(),
    )

    # ---- 3) FAST-LIVO2（无视觉，建图模式）----
    #   参数来自共用 yaml；只覆盖"平台差异"（外参）和仿真时间。
    #   ★ 落盘方式与 getting_relocal 一致：由 LIO 自己的 pcd_save 攒，退出时写出
    #     all_raw_points.pcd。只在本 launch 打开（yaml 保持 false），否则导航 launch
    #     也会在退出时覆盖掉录好的图。
    livo = Node(
        package='fast_livo', executable='fastlivo_mapping', name='laserMapping',
        output='screen',
        parameters=[livo_config, camera_config,
                    {'use_sim_time': use_sim_time},
                    # 仿真外参（LiDAR 在 IMU 系下 +6 cm）
                    {'extrin_calib': {'extrinsic_T': SIM_EXTRAINSIC_T}},
                    # 共用 yaml 是按"真机倒装"写的：仿真 IMU 没翻、话题也不同，覆盖回来
                    {'extrin_calib': {'extrinsic_R': SIM_EXTRINSIC_R}},
                    {'common': {'imu_topic': '/livox/imu'}},
                    {'common': {'lid_topic': lid_topic}},
                    # ★ 字面量 bool：LaunchConfiguration 替出来是字符串，
                    #   declare_parameter<bool> 会抛类型异常。
                    {'pcd_save': {'pcd_save_en': True}},
                    {'pcd_save': {'interval': -1}},   # -1 = 退出时存成单个文件
                    {'locate_in_prior_map': False}],
    )

    # ---- 3b) 先建好 FAST-LIVO2 的输出目录（savePCD() 不会自建目录）----
    mkdir_pcd = ExecuteProcess(
        output='log',
        cmd=['bash', '-c', 'mkdir -p "%s" && echo "[pcd_save] 输出目录: %s"'
             % (LIO_PCD_DIR, LIO_PCD_DIR)],
    )

    # ---- 4) 轨迹记录：给 map3d_to_costmap.py 做射线投射（生成空闲区）----
    #   ★ 话题是 fast_livo 的 /aft_mapped_to_init（fast_lio 当年是 /Odometry）
    traj = Node(
        package='rc_field_nav',
        executable='record_trajectory.py',
        name='record_trajectory',
        output='screen',
        condition=IfCondition(record_traj),
        arguments=['-t', '/aft_mapped_to_init', '-o', traj_file],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ---- 5) 可选：额外的外部累积器（老的落盘方式，默认关）----
    #   默认由 LIO 自己攒并写盘（pcd_save）。只有在想保留旧流程时才 map_accum:=true；
    #   两层同时攒会多占一整份内存。
    accumulator = Node(
        package='rc_field_nav',
        executable='save_cloud_pcd.py',
        name='cloud_accumulator',
        output='screen',
        condition=IfCondition(map_accum),
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--topic', '/cloud_registered',
                   '-o', os.path.join(pkg_share, 'maps', 'accum.pcd'),
                   '--accumulate', '--trigger-topic', '/save_prior_map',
                   '--voxel', '0.02', '--verbose'],
    )

    # ---- 6) RViz（3D 视图）----
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',        # 输出到终端：RViz 起不来时能直接看到原因
        condition=IfCondition(rviz_self),
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'field_lio.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    ld = LaunchDescription()
    for a in declare_args:
        ld.add_action(a)
    # 在 sim 包进来之前先把用户给的 rviz 存起来
    ld.add_action(SetLaunchConfiguration('rviz_self', rviz))
    ld.add_action(sim)
    # 输出目录必须在 LIO 退出写盘之前就存在（savePCD 不会自建）
    ld.add_action(mkdir_pcd)
    # LIO 要等雷达/IMU 有数据
    ld.add_action(TimerAction(period=10.0, actions=[livo, traj, accumulator]))
    ld.add_action(rviz_node)
    return ld
