#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 A：真机 Mid-360 建图（采集先验地图）

一条命令拉起：
    livox_ros_driver2 -> /livox/lidar (CustomMsg, 原始全分辨率)
      -> fastlivo_mapping (FAST-LIVO2, 无视觉, 只用 LiDAR+IMU)
           -> TF odom->base_link, /aft_mapped_to_init, /cloud_registered, /Laser_map
      -> traj_recorder.py      把轨迹写到 maps/prior_traj.txt

★ 不再有抽稀节点：原始 CustomMsg 直连 FAST-LIVO2（与 getting_relocal 一致）。
  实测抽稀到 4000 点/帧时剧烈转动会拖影/发散，全分辨率（~8k 点/帧）稳定。
  需要降点率就改 yaml 里的 `preprocess.point_filter_num`（LIO 内部抽样，等比保留 offset_time）。

跑完之后**Ctrl-C 退出**（FAST-LIVO2 在退出时才把它自己攒的整张图写盘，
路径 third_party/fast_livo/Log/PCD/all_raw_points.pcd，和 getting_relocal 一致），
然后另开终端执行：
    ./robot/scripts/save_prior_map.sh
它会读那个 pcd、按需降采样，再存轨迹、2D 代价地图和 meta.json。

用法
----
    # 雷达驱动已经在别处跑着（推荐：驱动单独一个终端，方便看它的状态）
    ros2 launch <repo>/robot/launch/real_mapping.launch.py

    # 让本 launch 顺便把 livox 驱动也拉起来
    ros2 launch <repo>/robot/launch/real_mapping.launch.py livox_driver:=true

    # 开 RViz 看建图效果
    ros2 launch <repo>/robot/launch/real_mapping.launch.py rviz:=true

    # 想回到过去的"外部累积器 + 边跑边存"，加 map_accum:=true
    ros2 launch <repo>/robot/launch/real_mapping.launch.py map_accum:=true
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, TimerAction)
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
# ★ real / sim **共用**的 FAST-LIVO2 参数（M3：两边读同一份 yaml，改一处两边都变）
SHARED_LIVO_CONFIG = os.path.join(
    REPO_ROOT, 'config', 'livo_mid360.yaml')
# 相机参数（img_en=0 时只用于满足 FAST-LIVO2 的参数声明）同样 real/sim 共用
SHARED_CAMERA_CONFIG = os.path.join(
    REPO_ROOT, 'config', 'camera_pinhole.yaml')
MAPS = os.path.join(REAL_TEST_DIR, 'maps')
LAUNCH = os.path.join(REAL_TEST_DIR, 'launch')
RVIZ_CFG = os.path.join(REAL_TEST_DIR, 'rviz', 'real_nav.rviz')
# FAST-LIVO2 的 pcd_save 把图写到 ROOT_DIR/Log/PCD/，ROOT_DIR 编译期固定为
# third_party/fast_livo/（见 third_party/fast_livo/CMakeLists.txt:44）。
# ★ 该目录不存在时 savePCD() 会**静默写不出来**，所以必须提前 mkdir -p。
LIO_PCD_DIR = os.path.join(REPO_ROOT, 'third_party', 'fast_livo', 'Log', 'PCD')


def generate_launch_description():
    livox_driver = LaunchConfiguration('livox_driver')
    livo = LaunchConfiguration('livo')
    rviz = LaunchConfiguration('rviz')
    record_traj = LaunchConfiguration('record_traj')
    lid_topic = LaunchConfiguration('lid_topic')
    livo_config = LaunchConfiguration('livo_config')
    camera_config = LaunchConfiguration('camera_config')
    traj_out = LaunchConfiguration('traj_out')
    lio_delay = LaunchConfiguration('lio_delay')
    map_accum = LaunchConfiguration('map_accum')
    map_out = LaunchConfiguration('map_out')
    rviz_config = LaunchConfiguration('rviz_config')
    pub_livox_tf = LaunchConfiguration('pub_livox_tf')

    declare = [
        DeclareLaunchArgument('livox_driver', default_value='false',
                              description='是否由本 launch 同时拉起 livox_ros_driver2'),
        DeclareLaunchArgument('livo', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(REAL_TEST_DIR, 'rviz', 'real_lio.rviz'),
            description='建图阶段用 Fixed Frame = odom 的那份 RViz 配置'
                        '（real_nav.rviz 是给定位/导航阶段用的，Fixed Frame = map）'),
        DeclareLaunchArgument('pub_livox_tf', default_value='true',
                              description='发 base_link->livox_frame 静态 TF，'
                                          '让 RViz 能显示雷达原始点云'),
        DeclareLaunchArgument('record_traj', default_value='true',
                              description='是否记录 odom 轨迹（转 2D 图时要用）'),
        DeclareLaunchArgument('map_accum', default_value='false',
                              description='额外的外部累积器：边建图边把 /cloud_registered 攒成'
                                          'prior_map.pcd。默认关 —— 落盘改由 FAST-LIVO2 自带'
                                          'pcd_save 在退出时写（与 getting_relocal 一致），'
                                          '两层同时攒会多占一份内存'),
        DeclareLaunchArgument('map_out', default_value=os.path.join(MAPS, 'prior_map.pcd'),
                              description='仅 map_accum:=true 时有效，外部累积器的输出'),
        DeclareLaunchArgument('lid_topic', default_value='/livox/lidar',
                              description='喂给 FAST-LIVO2 的雷达话题（CustomMsg 原始数据）。'
                                          '要降点率改 yaml 的 preprocess.point_filter_num'),
        DeclareLaunchArgument('livo_config', default_value=SHARED_LIVO_CONFIG,
                              description='real/sim 共用参数（config/livo_mid360.yaml）'),
        DeclareLaunchArgument('camera_config',
                              default_value=SHARED_CAMERA_CONFIG,
                              description='FAST-LIVO2 无视觉模式也要求加载相机参数文件'),
        DeclareLaunchArgument('traj_out', default_value=os.path.join(MAPS, 'prior_traj.txt')),
        DeclareLaunchArgument('lio_delay', default_value='3.0',
                              description='等驱动/话题就绪后再启动 LIO 的秒数'),
    ]

    # ---- 1) 雷达驱动（可选，默认由用户自己起） ----
    # ★ 用自己的驱动 launch（配置里 host_net_info 必须是本机网卡 IP、
    #   lidar_configs 里必须是这台雷达的真实 IP）——厂商那份 msg_MID360_launch.py
    #   用的是别人电脑的 IP，直接照抄会连不上雷达。见 README 第 9 节。
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(LAUNCH, 'real_livox_driver.launch.py')),
        condition=IfCondition(livox_driver),
    )

    # ---- 2) 雷达点云直连 FAST-LIVO2（不再有抽稀节点）----
    # ★ 原始 CustomMsg 带着逐点 offset_time，直接给 LIO 才能做逐点去畸变。
    #   抽稀会同时砍掉点数和时间分辨率，剧烈转动时表现为拖影/发散（实测）。

    # ---- 3) FAST-LIVO2（无视觉 / LiDAR-only 紧耦合里程计 + 建图） ----
    # ★ 落盘方式与 getting_relocal 一致：由 FAST-LIVO2 自己的 pcd_save 攒，
    #   退出（Ctrl-C）时在 savePCD() 里一次性写出 all_raw_points.pcd。
    #   只在本 launch 打开，yaml 里保持 false —— 重定位 launch 用同一份 yaml，
    #   打开会让每次定位跑完都覆盖掉录好的图。
    livo_node = Node(
        package='fast_livo', executable='fastlivo_mapping', name='laserMapping',
        output='screen', condition=IfCondition(livo),
        parameters=[livo_config,
                    camera_config,
                    {'locate_in_prior_map': False},
                    # ★ 这里必须是 Python 字面量 bool：launch 的 LaunchConfiguration
                    #   替出来是字符串，declare_parameter<bool> 会抛类型异常直接崩。
                    {'pcd_save': {'pcd_save_en': True}},
                    {'pcd_save': {'interval': -1}},   # -1 = 退出时存成单个文件
                    # 话题与安装姿态由 launch 统一决定（覆盖 yaml 里的默认值）。
                    # ★ 倒装时 imu_topic 会被换成 /livox/imu_mount（见下方 imu_relay），
                    #   extrinsic_R/T 也换成"正装等效"的值，点云和 IMU 才能一起转回来。
                    {'common': {'lid_topic': lid_topic,
                                'imu_topic': MOUNT['imu_topic']}},
                    {'extrin_calib': {'extrinsic_R': MOUNT['R'],
                                      'extrinsic_T': MOUNT['T']}}],
    )

    # ---- 3a) 倒装补偿：把 IMU 转到"正装等效"（正装时不需要，直接用原始话题） ----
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

    # ---- 3b) 先建好 FAST-LIVO2 的输出目录 ----
    # ★ savePCD() 不会自建目录，目录缺失时**静默写不出来**（getting 的
    #   record_prior_map.launch.py 也是专门先 mkdir -p 一次）。
    mkdir_pcd = ExecuteProcess(
        output='log',
        cmd=['bash', '-c', 'mkdir -p "%s" && echo "[pcd_save] 输出目录: %s"'
             % (LIO_PCD_DIR, LIO_PCD_DIR)],
    )

    # ---- 4) 轨迹记录（保存地图时要靠它推地面高度 + 生成空闲区） ----
    traj = ExecuteProcess(
        output='screen',
        condition=IfCondition(record_traj),
        cmd=['python3', os.path.join(SCRIPTS, 'traj_recorder.py'),
             '-t', '/aft_mapped_to_init', '-o', traj_out],
    )

    # ---- 5) 可选：额外的外部累积器（老的落盘方式，默认关） ----
    # ★ /cloud_registered 只是"当前视野"，所以外部累积必须从一开始就攒。
    #   现在默认由 LIO 自己攒（pcd_save），只有想保留旧流程时才 map_accum:=true。
    accum = ExecuteProcess(
        output='screen', condition=IfCondition(map_accum),
        cmd=['python3', os.path.join(SCRIPTS, 'save_cloud_pcd.py'),
             '--topic', '/cloud_registered', '-o', map_out,
             '--accumulate', '--trigger-topic', '/save_prior_map',
             '--voxel', '0.05', '--verbose'],
    )

    # ---- 6) 可选的静态 TF：base_link -> livox_frame ----
    # ★ 建图阶段只有 odom->base_link（LIO 发的），雷达点云却是 livox_frame 系，
    #   没有这一段 TF，RViz 里就**看不到原始点云**（会一直丢消息）。
    #   位姿来自 robot/config/lidar_mount.yaml：倒装时这里就是 roll=180°，
    #   所以 RViz 里点云仍然"车头朝前、地面在下"。
    #   注意：只影响 RViz 显示，不参与 LIO 计算（LIO 用自己的 extrinsic 参数）。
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
    # 倒装补偿必须在 LIO 之前起来（正装时 MOUNT['identity'] 为真，不启动该节点）
    if not MOUNT['identity']:
        ld.add_action(imu_relay)
    ld.add_action(mkdir_pcd)          # 必须在 LIO 退出写盘之前就存在
    ld.add_action(TimerAction(period=lio_delay, actions=[livo_node]))
    ld.add_action(TimerAction(period=2.0, actions=[traj, accum]))
    ld.add_action(livox_tf)
    ld.add_action(rviz_node)
    return ld
