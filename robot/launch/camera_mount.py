#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相机 <-> 雷达外参唯一解析器（与 lidar_mount.py 保持一致）。

从 robot/config/camera_mount.yaml 读取外参，支持两种输入模式：
  1. mode="rpy_xyz": 直接给定 parent(livox_frame) -> child(camera_color_optical_frame)
     的平移 xyz_m 与欧拉角 rpy_deg (R = Rz(yaw) * Ry(pitch) * Rx(roll))；
  2. mode="rcl_pcl": 直接粘贴 FAST-LIVO2 / 标定工具输出的 Rcl, Pcl
     (p_cam = Rcl * p_lidar + Pcl)，自动求逆得到 parent -> child 的 TF 参数。

对外返回 dict：
  parent_frame / child_frame
  xyz_m / rpy_deg / rpy_rad   # parent -> child
  R_parent_from_child         # 3x3 行主序
  Rcl / Pcl                   # FAST-LIVO2 格式（p_cam = Rcl * p_lidar + Pcl）
  tf_args                     # static_transform_publisher 参数（弧度）
  summary                     # 启动摘要
"""
from __future__ import annotations

import math
import os
import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(os.path.dirname(_HERE), 'config', 'camera_mount.yaml')


def _rpy_deg_to_matrix(rpy_deg):
    r, p, y = [math.radians(float(v)) for v in rpy_deg]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ]


def _matrix_to_rpy_rad(R):
    """由旋转矩阵 R = Rz(yaw) * Ry(pitch) * Rx(roll) 提取 (roll, pitch, yaw) 弧度。"""
    sy = -float(R[2][0])
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) > 1e-6:
        roll = math.atan2(float(R[2][1]), float(R[2][2]))
        yaw = math.atan2(float(R[1][0]), float(R[0][0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(R[0][1]), float(R[1][1]))
    return [roll, pitch, yaw]


def _transpose3(M):
    return [[M[j][i] for j in range(3)] for i in range(3)]


def _mat_vec3(M, v):
    return [
        M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
        M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
        M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
    ]


def _flatten3(M):
    return [float(M[i][j]) for i in range(3) for j in range(3)]


def resolve(path=None):
    cfg_path = path or CONFIG_PATH
    cfg = {}
    if os.path.isfile(cfg_path):
        with open(cfg_path, 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}

    parent_frame = str(cfg.get('parent_frame', 'livox_frame'))
    child_frame = str(cfg.get('child_frame', 'camera_color_optical_frame'))
    mode = str(cfg.get('mode', 'rpy_xyz')).strip().lower()

    if mode == 'rcl_pcl':
        rcl_flat = [float(v) for v in cfg.get('Rcl', [0, -1, 0, 0, 0, -1, 1, 0, 0])]
        pcl = [float(v) for v in cfg.get('Pcl', [0.0, 0.0, -0.10])]
        Rcl_m = [rcl_flat[0:3], rcl_flat[3:6], rcl_flat[6:9]]
        # p_cam = Rcl * p_lidar + Pcl  =>  p_lidar = Rcl^T * p_cam - Rcl^T * Pcl
        R_pc = _transpose3(Rcl_m)
        neg_t = _mat_vec3(R_pc, pcl)
        xyz_m = [-neg_t[0], -neg_t[1], -neg_t[2]]
        rpy_rad = _matrix_to_rpy_rad(R_pc)
        rpy_deg = [math.degrees(v) for v in rpy_rad]
    else:
        xyz_m = [float(v) for v in cfg.get('xyz_m', [0.10, 0.0, 0.0])]
        rpy_deg = [float(v) for v in cfg.get('rpy_deg', [-90.0, 0.0, -90.0])]
        rpy_rad = [math.radians(v) for v in rpy_deg]
        R_pc = _rpy_deg_to_matrix(rpy_deg)
        Rcl_m = _transpose3(R_pc)
        neg_pcl = _mat_vec3(Rcl_m, xyz_m)
        pcl = [-neg_pcl[0], -neg_pcl[1], -neg_pcl[2]]

    tf_args = [
        '--x', '%.6f' % xyz_m[0],
        '--y', '%.6f' % xyz_m[1],
        '--z', '%.6f' % xyz_m[2],
        '--roll', '%.9f' % rpy_rad[0],
        '--pitch', '%.9f' % rpy_rad[1],
        '--yaw', '%.9f' % rpy_rad[2],
        '--frame-id', parent_frame,
        '--child-frame-id', child_frame,
    ]

    return {
        'mode': mode,
        'parent_frame': parent_frame,
        'child_frame': child_frame,
        'xyz_m': xyz_m,
        'rpy_deg': rpy_deg,
        'rpy_rad': rpy_rad,
        'R_parent_from_child': _flatten3(R_pc),
        'Rcl': _flatten3(Rcl_m),
        'Pcl': pcl,
        'tf_args': tf_args,
        'summary': (
            f'相机外参({mode}) {parent_frame}->{child_frame} | '
            f'xyz=({xyz_m[0]:.4f}, {xyz_m[1]:.4f}, {xyz_m[2]:.4f})m '
            f'rpy=({rpy_deg[0]:.2f}°, {rpy_deg[1]:.2f}°, {rpy_deg[2]:.2f}°)'
        ),
    }


if __name__ == '__main__':
    m = resolve()
    print(m['summary'])
    print('Rcl =', [round(v, 5) for v in m['Rcl']])
    print('Pcl =', [round(v, 5) for v in m['Pcl']])
    print('tf_args =', ' '.join(m['tf_args']))
