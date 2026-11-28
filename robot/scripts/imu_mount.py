#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""imu_mount —— 把 /livox/imu 按雷达安装姿态转成"正装等效"再喂给 FAST-LIVO2。

为什么需要这一层
----------------
Mid-360 的 LiDAR 与 IMU 在同一壳体里，整只雷达倒装时两者一起翻。FAST-LIVO2 的
IMU_init 用前 N 帧加速度均值定重力，且 rot_end 固定为单位阵：

    state.gravity = -mean_acc / |mean_acc| * G

正装 (0,0,+1g) -> gravity=(0,0,-G)，世界系竖直；
倒装 (0,0,-1g) -> gravity=(0,0,+G)，世界系整体倒过来（地图 z 向下、和先验图对不上，
                 初始 yaw 还会因为 180° 翻转绕哪根水平轴退化而随机）。

所以这里对 IMU 的角速度/加速度同乘 R（器件系->车体系），LIO 那边再把点云用同一个
R 转（extrin_calib.extrinsic_R），两边就等效于"雷达正装"。

角度只从 robot/config/lidar_mount.yaml 来（launch 会传进来），不要在这里写死。
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy,
                       DurabilityPolicy)
from sensor_msgs.msg import Imu


def rpy_matrix(r_deg, p_deg, y_deg):
    """R = Rz(yaw)·Ry(pitch)·Rx(roll)，行主序 9 个数。"""
    r, p, y = math.radians(r_deg), math.radians(p_deg), math.radians(y_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp,     cp * sr,                cp * cr,
    ]


class ImuMount(Node):
    def __init__(self):
        super().__init__('imu_mount')

        self.declare_parameter('roll_deg', 0.0)
        self.declare_parameter('pitch_deg', 0.0)
        self.declare_parameter('yaw_deg', 0.0)
        self.declare_parameter('input_topic', '/livox/imu')
        self.declare_parameter('output_topic', '/livox/imu_mount')
        self.declare_parameter('status_period', 5.0)

        self.R = rpy_matrix(
            float(self.get_parameter('roll_deg').value),
            float(self.get_parameter('pitch_deg').value),
            float(self.get_parameter('yaw_deg').value),
        )
        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)

        # 订阅端 BestEffort：对 reliable / best_effort 的发布者都兼容。
        sub_qos = QoSProfile(depth=2000,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST)
        # 发布端 Reliable：FAST-LIVO2 用默认(可靠)订阅。
        pub_qos = QoSProfile(depth=2000,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST)

        self.pub = self.create_publisher(Imu, out_topic, pub_qos)
        self.sub = self.create_subscription(Imu, in_topic, self.on_imu, sub_qos)

        self.n = 0
        self.acc_z_sum = 0.0
        self.t0 = self.get_clock().now()
        self.timer = self.create_timer(
            max(1.0, float(self.get_parameter('status_period').value)),
            self.report)

        self.get_logger().info(
            'imu_mount: %s -> %s | R = [%s] | 等待数据…'
            % (in_topic, out_topic, ', '.join('%.3f' % v for v in self.R)))

    def on_imu(self, msg):
        r = self.R
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z

        out = Imu()
        out.header = msg.header
        out.linear_acceleration.x = r[0] * ax + r[1] * ay + r[2] * az
        out.linear_acceleration.y = r[3] * ax + r[4] * ay + r[5] * az
        out.linear_acceleration.z = r[6] * ax + r[7] * ay + r[8] * az
        out.angular_velocity.x = r[0] * gx + r[1] * gy + r[2] * gz
        out.angular_velocity.y = r[3] * gx + r[4] * gy + r[5] * gz
        out.angular_velocity.z = r[6] * gx + r[7] * gy + r[8] * gz
        # orientation 不可用（驱动不填），但协方差要带上 -1 表示"无效"，
        # 免得下游把全 0 当成"置信"。
        out.orientation_covariance = list(msg.orientation_covariance)
        out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)
        out.angular_velocity_covariance = list(msg.angular_velocity_covariance)
        self.pub.publish(out)

        self.n += 1
        self.acc_z_sum += out.linear_acceleration.z

    def report(self):
        dt = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        if self.n == 0 or dt <= 0.0:
            self.get_logger().warn('imu_mount: 还没收到 IMU 数据（检查驱动/话题）')
            return
        rate = self.n / dt
        z = self.acc_z_sum / self.n
        self.get_logger().info(
            'imu_mount: %.1f Hz | 旋转后 acc_z 均值 %.2f g（正装应为 +1.0）'
            % (rate, z))
        if z < 0.5:
            self.get_logger().warn(
                'imu_mount: 旋转后重力仍朝 -z，安装角可能填错轴'
                '（roll/pitch 180 弄反？改 robot/config/lidar_mount.yaml）')
        self.n = 0
        self.acc_z_sum = 0.0
        self.t0 = self.get_clock().now()


def main():
    rclpy.init()
    node = ImuMount()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:                      # noqa: BLE001
        # Ctrl-C / launch 停止时 rclpy 会在 spin 里抛 RCLError（wait set 失效）。
        # 主动关停属于正常路径，不刷 traceback；其他异常照常抛出。
        if rclpy.ok():
            raise
        print('[imu_mount] 关闭：%s' % exc)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
