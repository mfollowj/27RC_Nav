"""将 TowerPose V6.0 的 4D Pose 帧报文转换为 RViz MarkerArray 与 PoseArray。"""
from __future__ import annotations

import math
from typing import Any

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, PoseArray
from visualization_msgs.msg import Marker, MarkerArray

# 5 分类颜色 (R, G, B)
CLASS_RGB: dict[int, tuple[float, float, float]] = {
    0: (0.15, 0.45, 1.00),  # earth_blue
    1: (0.95, 0.22, 0.20),  # earth_red
    2: (0.15, 0.82, 1.00),  # sky_blue_up
    3: (1.00, 0.52, 0.15),  # sky_red_up
    4: (0.85, 0.28, 0.95),  # sky_sideways
}

STATE_SHORT: dict[str, str] = {
    'CLEAR_4D': 'CLEAR',
    'SINGLE_PLANE_4D': '1PLANE',
    'PARTIAL_4D': 'PARTIAL',
    'UNCLEAR_4D': 'UNCLEAR',
    'FAR_DETECT_ONLY': 'FAR',
    'MOTION_GATED': 'GATED',
}


def _quat_from_yaw(yaw_rad: float) -> tuple[float, float, float, float]:
    half = 0.5 * float(yaw_rad)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def build_pose_array(frame_4d: dict[str, Any], stamp) -> PoseArray:
    """仅导出 X/Y/Z 均清晰的物块 4D 位姿列表（目标坐标系，通常为 map）。"""
    pa = PoseArray()
    pa.header.stamp = stamp
    pa.header.frame_id = str(frame_4d.get('frame_id') or 'map')

    for blk in frame_4d.get('blocks_4d_pose', []):
        p4 = blk.get('pose_4d') or {}
        x, y, z = p4.get('x_m'), p4.get('y_m'), p4.get('z_m')
        if x is None or y is None or z is None:
            continue
        yaw = float(p4['yaw_rad']) if p4.get('yaw_rad') is not None else 0.0
        qx, qy, qz, qw = _quat_from_yaw(yaw)
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        pa.poses.append(pose)
    return pa


def build_marker_array(frame_4d: dict[str, Any], stamp) -> MarkerArray:
    """构造 RViz 3D 方块、类型+坐标文字标签及横向天蓝面法向箭头。"""
    ma = MarkerArray()
    frame_id = str(frame_4d.get('frame_id') or 'map')
    lifetime = Duration(sec=0, nanosec=500_000_000)

    # 先发 DELETEALL 清除上一帧残影
    clear_m = Marker()
    clear_m.header.stamp = stamp
    clear_m.header.frame_id = frame_id
    clear_m.action = Marker.DELETEALL
    ma.markers.append(clear_m)

    mid = 1
    for blk in frame_4d.get('blocks_4d_pose', []):
        p4 = blk.get('pose_4d') or {}
        x, y, z = p4.get('x_m'), p4.get('y_m'), p4.get('z_m')
        if x is None or y is None or z is None:
            continue

        cid = int(blk.get('class_id', 0))
        edge = float(blk.get('edge_m', 0.35))
        state = str(blk.get('overall_pose_state', 'UNCLEAR_4D'))
        yaw_rad = float(p4['yaw_rad']) if p4.get('yaw_rad') is not None else 0.0
        qx, qy, qz, qw = _quat_from_yaw(yaw_rad)
        r, g, b = CLASS_RGB.get(cid, (0.8, 0.8, 0.8))
        alpha = 0.78 if state == 'CLEAR_4D' else (0.45 if state == 'SINGLE_PLANE_4D' else 0.25)

        # 1. 3D 立方体
        cube = Marker()
        cube.header.stamp = stamp
        cube.header.frame_id = frame_id
        cube.ns = 'blocks_cube'
        cube.id = mid
        mid += 1
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.lifetime = lifetime
        cube.pose.position.x = float(x)
        cube.pose.position.y = float(y)
        cube.pose.position.z = float(z)
        cube.pose.orientation.x = qx
        cube.pose.orientation.y = qy
        cube.pose.orientation.z = qz
        cube.pose.orientation.w = qw
        cube.scale.x = edge
        cube.scale.y = edge
        cube.scale.z = edge
        cube.color.r = r
        cube.color.g = g
        cube.color.b = b
        cube.color.a = alpha
        ma.markers.append(cube)

        # 2. 类型 + 地图坐标文字标签
        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = frame_id
        txt.ns = 'blocks_label'
        txt.id = mid
        mid += 1
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.lifetime = lifetime
        txt.pose.position.x = float(x)
        txt.pose.position.y = float(y)
        txt.pose.position.z = float(z) + 0.5 * edge + 0.10
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.075
        txt.color.r = 1.0
        txt.color.g = 1.0
        txt.color.b = 1.0
        txt.color.a = 0.95
        yaw_str = f'{p4["yaw_deg"]:+.1f}deg' if p4.get('yaw_deg') is not None else 'N/A'
        tag = STATE_SHORT.get(state, state)
        txt.text = (
            f'{blk.get("class_name", "unknown")} [{tag}]\n'
            f'({float(x):+.2f}, {float(y):+.2f}, {float(z):+.2f}) {yaw_str}'
        )
        ma.markers.append(txt)

        # 3. 横向 Sky 蓝面外法向量箭头
        bn = blk.get('blue_face_normal_world')
        if bn is not None and len(bn) == 3:
            arrow = Marker()
            arrow.header.stamp = stamp
            arrow.header.frame_id = frame_id
            arrow.ns = 'sky_blue_normal'
            arrow.id = mid
            mid += 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.lifetime = lifetime
            arrow.scale.x = 0.025  # 箭杆直径
            arrow.scale.y = 0.050  # 箭头直径
            arrow.scale.z = 0.060  # 箭头长度
            arrow.color.r = 0.15
            arrow.color.g = 0.55
            arrow.color.b = 1.00
            arrow.color.a = 0.95
            p0 = Point(x=float(x), y=float(y), z=float(z))
            p1 = Point(
                x=float(x) + 0.25 * float(bn[0]),
                y=float(y) + 0.25 * float(bn[1]),
                z=float(z) + 0.25 * float(bn[2]),
            )
            arrow.points = [p0, p1]
            ma.markers.append(arrow)

    return ma
