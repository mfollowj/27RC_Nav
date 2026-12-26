#!/usr/bin/env python3
"""IMU 递推与 LIO 主锚点协调/回退/偏差拦截/EKF 熔断单元测试。

运行方式（在 source env.sh 或 ROS 2 环境下）：
    python3 src/mcu_bridge/test/test_pose_coordination.py
"""
import math
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mcu_bridge.position_bridge_node import McuBridge, wrap_angle  # noqa: E402


class _FakeLogger:

    def __init__(self):
        self.warns = []

    def warn(self, msg):
        self.warns.append(msg)

    def info(self, _msg):
        pass

    def debug(self, _msg):
        pass


def _make_bridge(imu_odom_topic='/LIVO2/imu_propagate', tf_pose=None):
    """构造不启动 ROS 节点/串口的 McuBridge 轻量实例，直接测试真实 _current_pose() 逻辑。"""
    bridge = object.__new__(McuBridge)
    bridge.output_frame = 'odom'
    bridge.base_frame = 'base_link'
    bridge.odom_topic = '/aft_mapped_to_init'
    bridge.odom_timeout = 0.50
    bridge.imu_odom_topic = imu_odom_topic
    bridge.imu_odom_timeout = 0.15
    bridge.ekf_fuse_timeout = 0.35
    bridge.imu_max_pos_diff = 0.50
    bridge.imu_max_yaw_diff = math.radians(30.0)

    bridge.odom_pose = None
    bridge.odom_stamp = 0.0
    bridge.imu_pose = None
    bridge.imu_stamp = 0.0
    bridge.pose_source = 'none'
    bridge._last_no_tf_warn = -1e9
    bridge._last_imu_diff_warn = -1e9
    bridge._last_ekf_fuse_warn = -1e9

    fake_logger = _FakeLogger()
    bridge._fake_logger = fake_logger
    bridge.get_logger = lambda: fake_logger

    if tf_pose is None:
        bridge._lookup = lambda _target, _source: None
    else:
        tx, ty, tyaw = tf_pose
        fake_tf = SimpleNamespace(
            transform=SimpleNamespace(
                translation=SimpleNamespace(x=tx, y=ty, z=0.0),
                rotation=SimpleNamespace(
                    x=0.0, y=0.0,
                    z=math.sin(tyaw * 0.5),
                    w=math.cos(tyaw * 0.5),
                ),
            )
        )
        bridge._lookup = lambda _target, _source: fake_tf
    return bridge


def test_1_normal_coordination_uses_imu_prop():
    """场景 1：EKF 健康 + IMU 递推新鲜且偏差在门限内 -> 采用 imu_prop（含 ±pi 跨界）。"""
    b = _make_bridge()
    b.odom_pose = (1.00, 2.00, 3.10)
    b.odom_stamp = 100.00
    # 与 odom 距离 ~0.05 m，航向跨过 ±pi 实际差 ~0.08 rad (~4.6°)
    b.imu_pose = (1.03, 2.04, -3.10)
    b.imu_stamp = 100.05

    pose = b._current_pose(now=100.08)
    assert pose == b.imu_pose, pose
    assert b.pose_source == 'imu_prop', b.pose_source
    assert not b._fake_logger.warns, b._fake_logger.warns
    assert abs(wrap_angle(b.imu_pose[2] - b.odom_pose[2])) < math.radians(10.0)


def test_2_fallback_to_lio_when_imu_absent_disabled_or_stale():
    """场景 2：下游未开启 imu_rate_odom / 关闭 imu_odom_topic / IMU 超时 -> 无缝回退 lio。"""
    # 2a) 未收到任何 IMU 递推（模拟下游 uav.imu_rate_odom=false）
    b = _make_bridge()
    b.odom_pose = (0.5, -0.2, 0.3)
    b.odom_stamp = 10.00
    pose = b._current_pose(now=10.05)
    assert pose == b.odom_pose, pose
    assert b.pose_source == 'lio', b.pose_source
    assert not b._fake_logger.warns, '向后兼容回退不应刷告警: %r' % (b._fake_logger.warns,)

    # 2b) 显式留空 imu_odom_topic
    b_off = _make_bridge(imu_odom_topic='')
    b_off.odom_pose = (0.5, -0.2, 0.3)
    b_off.odom_stamp = 10.00
    b_off.imu_pose = (0.51, -0.20, 0.30)
    b_off.imu_stamp = 10.04
    assert b_off._current_pose(now=10.05) == b_off.odom_pose
    assert b_off.pose_source == 'lio'

    # 2c) IMU 递推超过 imu_odom_timeout (0.15 s)，但 LIO 仍新鲜
    b.imu_pose = (0.52, -0.20, 0.31)
    b.imu_stamp = 9.80
    pose = b._current_pose(now=10.05)   # imu_age = 0.25 >= 0.15
    assert pose == b.odom_pose, pose
    assert b.pose_source == 'lio', b.pose_source


def test_3_deviation_guard_rejects_bad_pos_or_yaw():
    """场景 3：IMU 递推平面距离或航向偏差超限 -> 拦截并限流告警，回退 lio。"""
    # 3a) 平面距离偏差 > 0.50 m
    b = _make_bridge()
    b.odom_pose = (1.0, 1.0, 0.0)
    b.odom_stamp = 20.00
    b.imu_pose = (1.60, 1.0, 0.0)       # Δpos = 0.60 m > 0.50 m
    b.imu_stamp = 20.05
    pose = b._current_pose(now=20.06)
    assert pose == b.odom_pose, pose
    assert b.pose_source == 'lio', b.pose_source
    assert len(b._fake_logger.warns) == 1, b._fake_logger.warns

    # 限流验证：短时间内再次超限不重复告警
    pose = b._current_pose(now=20.10)
    assert pose == b.odom_pose and b.pose_source == 'lio'
    assert len(b._fake_logger.warns) == 1

    # 3b) 航向偏差 > 30°
    b2 = _make_bridge()
    b2.odom_pose = (1.0, 1.0, 0.0)
    b2.odom_stamp = 30.00
    b2.imu_pose = (1.02, 1.01, math.radians(35.0))  # Δyaw = 35° > 30°
    b2.imu_stamp = 30.04
    pose = b2._current_pose(now=30.05)
    assert pose == b2.odom_pose, pose
    assert b2.pose_source == 'lio', b2.pose_source
    assert len(b2._fake_logger.warns) == 1


def test_4_ekf_circuit_breaker_forbids_blind_imu_prop():
    """场景 4：EKF 断流/超时熔断 -> 绝不采用 IMU 递推，按规则回退 LIO/TF 或停发 0x01。"""
    # 4a) 0.35 <= lio_age < 0.50：EKF 超过 ekf_fuse_timeout，禁止 IMU 递推，回退 LIO 并告警
    b = _make_bridge()
    b.odom_pose = (2.0, 3.0, 0.5)
    b.odom_stamp = 50.00
    b.imu_pose = (2.02, 3.01, 0.51)
    b.imu_stamp = 50.39
    pose = b._current_pose(now=50.40)   # lio_age = 0.40 >= 0.35, < 0.50
    assert pose == b.odom_pose, pose
    assert b.pose_source == 'lio', b.pose_source
    assert len(b._fake_logger.warns) == 1 and 'EKF 熔断' in b._fake_logger.warns[0]

    # 4b) lio_age >= 0.50 且无 TF：EKF 彻底断流，绝不采用新鲜的 IMU 递推，返回 None 停发 0x01
    b.imu_stamp = 50.59
    pose = b._current_pose(now=50.60)   # lio_age = 0.60 >= 0.50
    assert pose is None, pose
    assert b.pose_source == 'none', b.pose_source

    # 4c) 从未收到 LIO 锚点但有新鲜 IMU 递推，无 TF -> 绝不采用 IMU 递推，返回 None
    b_no_lio = _make_bridge()
    b_no_lio.imu_pose = (0.1, 0.2, 0.3)
    b_no_lio.imu_stamp = 60.00
    pose = b_no_lio._current_pose(now=60.02)
    assert pose is None, pose
    assert b_no_lio.pose_source == 'none', b_no_lio.pose_source
    assert any('EKF 熔断' in w for w in b_no_lio._fake_logger.warns)

    # 4d) LIO 断流但 TF 可用 -> 绝不采用 IMU 递推，回退 TF
    b_tf = _make_bridge(tf_pose=(4.0, 5.0, -0.4))
    b_tf.odom_pose = (2.0, 3.0, 0.5)
    b_tf.odom_stamp = 70.00
    b_tf.imu_pose = (2.02, 3.01, 0.51)
    b_tf.imu_stamp = 70.59
    pose = b_tf._current_pose(now=70.60)   # lio_age = 0.60 >= 0.50
    assert b_tf.pose_source == 'tf', b_tf.pose_source
    assert abs(pose[0] - 4.0) < 1e-6 and abs(pose[1] - 5.0) < 1e-6
    assert abs(wrap_angle(pose[2] - (-0.4))) < 1e-6


if __name__ == '__main__':
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print('PASS %s' % name)
            except Exception as exc:      # noqa: BLE001
                failed += 1
                print('FAIL %s: %s' % (name, exc))
    print('---')
    print('%s' % ('ALL PASS' if failed == 0 else '%d FAILED' % failed))
    sys.exit(1 if failed else 0)
