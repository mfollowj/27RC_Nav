#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""reloc_bridge —— 仅在启动时做一次 6-DOF 初始位姿校准，发布固定的 map->odom TF。

流程：
  1. 订阅 /icp_result (map <- livox_frame) 与 /aft_mapped_to_init (odom <- base_link)；
  2. 用静态外参 E (base_link <- livox_frame) 换算为 P = map <- base_link；
  3. 连续 stable_count 帧一致后，锁定一次 T_map_odom = P · (odom <- base_link)^-1；
  4. 锁定后忽略后续所有 /icp_result，持续发布该固定 map->odom TF 与 /reloc_status，
     后续完全交给 FAST-LIVO2 里程计，不再做运行期重定位修正或地图重建。
"""
import argparse
import math
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def quat_to_rot(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def rot_to_quat(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2][1] - R[1][2]) / s
        y = (R[0][2] - R[2][0]) / s
        z = (R[1][0] - R[0][1]) / s
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        w = (R[2][1] - R[1][2]) / s
        x = 0.25 * s
        y = (R[0][1] + R[1][0]) / s
        z = (R[0][2] + R[2][0]) / s
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        w = (R[0][2] - R[2][0]) / s
        x = (R[0][1] + R[1][0]) / s
        y = 0.25 * s
        z = (R[1][2] + R[2][1]) / s
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        w = (R[1][0] - R[0][1]) / s
        x = (R[0][2] + R[2][0]) / s
        y = (R[1][2] + R[2][1]) / s
        z = 0.25 * s
    return w, x, y, z


def rot_diff_deg(R1, R2):
    s = sum(R1[i][j] * R2[i][j] for i in range(3) for j in range(3))
    c = max(-1.0, min(1.0, (s - 1.0) * 0.5))
    return math.degrees(math.acos(c))


def pose_to_T(pose):
    p = pose.position
    o = pose.orientation
    R = quat_to_rot((o.w, o.x, o.y, o.z))
    return [
        [R[0][0], R[0][1], R[0][2], p.x],
        [R[1][0], R[1][1], R[1][2], p.y],
        [R[2][0], R[2][1], R[2][2], p.z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def T_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def T_inv(T):
    R = [[T[0][0], T[0][1], T[0][2]],
         [T[1][0], T[1][1], T[1][2]],
         [T[2][0], T[2][1], T[2][2]]]
    t = [T[0][3], T[1][3], T[2][3]]
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    ti = [-sum(Rt[i][k] * t[k] for k in range(3)) for i in range(3)]
    return [
        [Rt[0][0], Rt[0][1], Rt[0][2], ti[0]],
        [Rt[1][0], Rt[1][1], Rt[1][2], ti[1]],
        [Rt[2][0], Rt[2][1], Rt[2][2], ti[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def T_rot(T):
    return [[T[0][0], T[0][1], T[0][2]],
            [T[1][0], T[1][1], T[1][2]],
            [T[2][0], T[2][1], T[2][2]]]


def euler_to_R(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


IDENTITY = [[1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]]


class RelocBridge(Node):
    def __init__(self, a):
        super().__init__('reloc_bridge')
        self.a = a

        R = euler_to_R(math.radians(a.ext_roll),
                       math.radians(a.ext_pitch),
                       math.radians(a.ext_yaw))
        self.T_base_lidar = [
            [R[0][0], R[0][1], R[0][2], a.ext_x],
            [R[1][0], R[1][1], R[1][2], a.ext_y],
            [R[2][0], R[2][1], R[2][2], a.ext_z],
            [0.0, 0.0, 0.0, 1.0],
        ]
        self.T_lidar_base = T_inv(self.T_base_lidar)

        self.hist = deque(maxlen=max(1, a.stable_count))
        self.map_to_odom = None
        self.odom_T = None
        self.lio_pos = None
        self.spread_t = 0.0
        self.spread_r = 0.0
        self.n_icp = 0
        self.t_locked = 0.0
        self.publish_tf_en = not a.no_tf
        self.bootstrap_tf = not a.no_bootstrap_tf

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseWithCovarianceStamped, a.icp_topic, self.on_icp, qos)
        if a.odom_topic:
            self.create_subscription(Odometry, a.odom_topic, self.on_odom, 10)

        self.pub_stat = self.create_publisher(String, a.status_topic, 10)
        self.tf_br = TransformBroadcaster(self)

        self.create_timer(1.0 / max(a.tf_rate, 1.0), self.publish_tf)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(
            'reloc_bridge（仅启动一次校准）: %s -> TF %s->%s，需连续 %d 帧一致（%.2f m / %.1f deg）'
            % (a.icp_topic, a.map_frame, a.odom_frame,
               a.stable_count, a.stable_trans, a.stable_rot))

    def on_odom(self, msg):
        self.odom_T = pose_to_T(msg.pose.pose)
        p = msg.pose.pose.position
        self.lio_pos = math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z)

    def on_icp(self, msg):
        # 启动校准锁定后，不再处理任何重定位结果
        if self.map_to_odom is not None:
            return
        self.n_icp += 1
        T_map_lidar = pose_to_T(msg.pose.pose)
        P = T_mul(T_map_lidar, self.T_lidar_base)  # map <- base_link
        self.hist.append(P)

        if len(self.hist) < self.a.stable_count:
            return

        worst_t = 0.0
        worst_r = 0.0
        for T in self.hist:
            dt = math.sqrt(sum((T[i][3] - P[i][3]) ** 2 for i in range(3)))
            dr = rot_diff_deg(T_rot(T), T_rot(P))
            worst_t = max(worst_t, dt)
            worst_r = max(worst_r, dr)
        self.spread_t, self.spread_r = worst_t, worst_r

        if worst_t > self.a.stable_trans or worst_r > self.a.stable_rot:
            return

        # T_map_odom = T_map_base * (T_odom_base)^-1
        if self.odom_T is not None:
            self.map_to_odom = T_mul(P, T_inv(self.odom_T))
        else:
            self.map_to_odom = P
        self.t_locked = time.time()
        self.get_logger().warn(
            '★ 启动初始位姿校准完成（已锁定 map->odom，后续交给 LIO）：'
            'map<-base=(%.3f, %.3f, %.3f) map->odom=(%.3f, %.3f, %.3f)'
            % (P[0][3], P[1][3], P[2][3],
               self.map_to_odom[0][3], self.map_to_odom[1][3], self.map_to_odom[2][3]))

    def publish_tf(self):
        if not self.publish_tf_en:
            return
        if self.map_to_odom is not None:
            T = self.map_to_odom
        elif self.bootstrap_tf:
            T = IDENTITY
        else:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.a.map_frame
        t.child_frame_id = self.a.odom_frame
        t.transform.translation.x = float(T[0][3])
        t.transform.translation.y = float(T[1][3])
        t.transform.translation.z = float(T[2][3])
        w, x, y, z = rot_to_quat(T_rot(T))
        t.transform.rotation.w = w
        t.transform.rotation.x = x
        t.transform.rotation.y = y
        t.transform.rotation.z = z
        self.tf_br.sendTransform(t)

    def publish_status(self):
        if self.map_to_odom is None:
            mode = 'BOOTSTRAP' if self.bootstrap_tf else 'SEARCHING'
            applied = 0
        else:
            mode = 'APPLIED' if (time.time() - self.t_locked) < 2.0 else 'TRACKING'
            applied = 1
        lio = 'lio_norm=%.2f' % self.lio_pos if self.lio_pos is not None else 'lio_norm=NA'
        self.pub_stat.publish(String(data=(
            'mode=%s icp=%d applied=%d first=%d recover=0 spread=%.2f m / %.1f deg %s'
            % (mode, self.n_icp, applied, applied, self.spread_t, self.spread_r, lio))))


def main():
    ap = argparse.ArgumentParser(description='仅启动时做一次 6-DOF 初始位姿校准并发布固定 map->odom')
    ap.add_argument('--icp-topic', default='/icp_result')
    ap.add_argument('--odom-topic', default='/aft_mapped_to_init')
    ap.add_argument('--status-topic', default='/reloc_status')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--lidar-frame', default='livox_frame')
    ap.add_argument('--ext-x', type=float, default=-0.011)
    ap.add_argument('--ext-y', type=float, default=-0.02329)
    ap.add_argument('--ext-z', type=float, default=0.04412)
    ap.add_argument('--ext-roll', type=float, default=0.0, help='度')
    ap.add_argument('--ext-pitch', type=float, default=0.0, help='度')
    ap.add_argument('--ext-yaw', type=float, default=0.0, help='度')
    ap.add_argument('--stable-count', type=int, default=1)
    ap.add_argument('--stable-trans', type=float, default=0.25)
    ap.add_argument('--stable-rot', type=float, default=8.0)
    ap.add_argument('--tf-rate', type=float, default=30.0)
    ap.add_argument('--no-tf', action='store_true')
    ap.add_argument('--no-bootstrap-tf', action='store_true')
    a, _ = ap.parse_known_args()

    rclpy.init()
    node = RelocBridge(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
