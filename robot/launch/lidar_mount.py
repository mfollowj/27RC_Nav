#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""雷达安装姿态的唯一来源：把 robot/config/lidar_mount.yaml 换算成各处要用的量。

真机 launch 都从这里取，避免 extrinsic_R / TF / reloc_bridge 各写一份角度，
改安装方式时只动一个 yaml。

约定（与 ROS 一致）：
    R = Rz(yaw) * Ry(pitch) * Rx(roll)          # 器件系 livox_frame -> 车体系 base_link

对外返回 dict：
    rpy_deg / rpy_rad   安装角
    R                   3x3，行主序展平成 9 个数的 list（FAST-LIVO2 的 extrinsic_R）
    T                   3 个数：LiDAR 原点在"正装等效"系下的平移（R * extrinsic_t_m）
    identity            是否为单位旋转（正装）
    imu_topic           非正装时给 LIO 用 /livox/imu_mount，正装时直接用 /livox/imu
    tf_args             static_transform_publisher 的参数（角度用弧度）
    bridge_args         reloc_bridge 的 --ext-* 参数（角度用度）
    summary             一行人类可读的摘要，启动时打出来

注意：extrinsic_T 必须跟着旋转。FAST-LIVO2 里 LiDAR 点先按 extrinsic_R 转到 IMU 系
再加 extrinsic_T；整只雷达转 180° 后，原来的平移方向也一起转了，不转就会偏 2*h。
"""
import math
import os

try:
    import yaml
except ImportError:                                  # 正常 ROS 环境一定有
    yaml = None

_HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(os.path.dirname(_HERE), 'config', 'lidar_mount.yaml')

# 没有配置文件时的兜底：正装 + Mid-360 出厂平移
DEFAULT_RPY = [0.0, 0.0, 0.0]
DEFAULT_T = [-0.011, -0.02329, 0.04412]


def _rpy_matrix(rpy_deg):
    """R = Rz(yaw)·Ry(pitch)·Rx(roll)，行主序 9 个数。"""
    r, p, y = [math.radians(float(v)) for v in rpy_deg]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp,     cp * sr,                cp * cr,
    ]


def _mat_vec(R, v):
    return [
        R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
        R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
        R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
    ]


def resolve(path=None):
    """读配置并算出各处要用的量；文件缺失/字段缺失都退回正装默认值。"""
    rpy_deg = list(DEFAULT_RPY)
    t_lidar_in_imu = list(DEFAULT_T)

    cfg_path = path or CONFIG_PATH
    if yaml is not None and os.path.isfile(cfg_path):
        with open(cfg_path, 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}
        if cfg.get('mount_rpy_deg') is not None:
            rpy_deg = [float(v) for v in cfg['mount_rpy_deg']]
        if cfg.get('extrinsic_t_m') is not None:
            t_lidar_in_imu = [float(v) for v in cfg['extrinsic_t_m']]

    R = _rpy_matrix(rpy_deg)
    T = _mat_vec(R, t_lidar_in_imu)
    identity = all(abs(v) < 1e-9 for v in rpy_deg)

    rpy_rad = [math.radians(v) for v in rpy_deg]
    tf_args = ['--x', '%.6f' % T[0], '--y', '%.6f' % T[1], '--z', '%.6f' % T[2],
               '--roll', '%.9f' % rpy_rad[0],
               '--pitch', '%.9f' % rpy_rad[1],
               '--yaw', '%.9f' % rpy_rad[2]]
    # reloc_bridge 的 --ext-* 用「度」（脚本内部自己转弧度）
    bridge_args = ['--ext-x', '%.6f' % T[0], '--ext-y', '%.6f' % T[1],
                   '--ext-z', '%.6f' % T[2],
                   '--ext-roll', '%.6f' % rpy_deg[0],
                   '--ext-pitch', '%.6f' % rpy_deg[1],
                   '--ext-yaw', '%.6f' % rpy_deg[2]]

    return {
        'rpy_deg': rpy_deg,
        'rpy_rad': rpy_rad,
        'R': R,
        'T': T,
        'identity': identity,
        'imu_topic': '/livox/imu' if identity else '/livox/imu_mount',
        'tf_args': tf_args,
        'bridge_args': bridge_args,
        'summary': '安装姿态 roll=%.1f° pitch=%.1f° yaw=%.1f° | T=(%.4f, %.4f, %.4f)'
                   % (rpy_deg[0], rpy_deg[1], rpy_deg[2], T[0], T[1], T[2]),
    }


if __name__ == '__main__':
    m = resolve()
    print(m['summary'])
    print('extrinsic_R =', m['R'])
    print('extrinsic_T =', m['T'])
    print('imu_topic   =', m['imu_topic'])
