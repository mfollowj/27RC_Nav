#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROBOCON 2027 主赛道物块 4D 位姿 ROS 2 感知节点（封装 TowerPose V6.0）。

功能：
  1. 支持三种统一输入源（可在 tower_vision.yaml 一键切换，方便调试与更换硬件）：
     - realsense  : 直连 D435i，同时向外发 RGB 供 FAST-LIVO2 订阅，零硬件冲突；
     - ros_topics : 订阅外部 ROS 2 RGB + 对齐深度 + CameraInfo；
     - replay     : 离线循环回放 .npz 目录到 ROS 2 话题和 RViz。
  2. 通过 tf2 自动查询 target_frame(默认 map) -> camera_color_optical_frame，
     直接将 T_map_from_optical 喂给 TowerPoseV6Pipeline，一步输出物块在地图系下的
     (x, y, z, yaw) 4D 位姿、物块五分类类型、塔型结构与横向天蓝面朝向。
  3. 发布 /vision/blocks_4d (JSON)、/vision/block_poses (PoseArray)、
     /vision/markers (RViz 3D 方块+标签+法向箭头) 与可选 /vision/debug_image。
  4. 支持 ros2 param set 实时动态调参（置信度、地面高度、棱角策略、运动门控等）。
"""
from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSPresetProfiles
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener
import message_filters

from .lidar_fusion import (
    LidarFrustumFuser,
    LidarFusionConfig,
    SlidingCloudBuffer,
    parse_pointcloud2_xyz,
)
from .markers import build_marker_array, build_pose_array


def _transform_to_matrix(tf_msg) -> np.ndarray:
    """将 geometry_msgs/TransformStamped 转为 4x4 齐次矩阵 T_parent_from_child。"""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        R = np.eye(3, dtype=np.float64)
    else:
        x, y, z, w = x / n, y / n, z / n, w / n
        R = np.array(
            [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return T


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _draw_debug_overlay(
    rgb_bgr: np.ndarray,
    v6_blocks: list,
    frame_4d: dict,
    K: np.ndarray,
    draw_fn,
    lidar_debug: dict[str, Any] | None = None,
) -> np.ndarray:
    """轻量调试图：3D 立方体线框 + 雷达投影点 + 2D 框 + 类型与地图坐标文字。"""
    vis = draw_fn(rgb_bgr, v6_blocks, K, panel_w=0)

    # 叠加雷达投影点，供现场肉眼核验外参对齐与框内前景聚类
    if lidar_debug is not None:
        bg_uv = lidar_debug.get('bg_uv')
        bg_z = lidar_debug.get('bg_z')
        if bg_uv is not None and len(bg_uv) > 0 and bg_z is not None:
            for (pu, pv), pz in zip(bg_uv, bg_z):
                ix, iy = int(round(float(pu))), int(round(float(pv)))
                # 近暖远冷（0.5m 橙黄 -> 6m 浅蓝）
                t = min(1.0, max(0.0, (float(pz) - 0.5) / 5.5))
                col_pt = (int(60 + 190 * t), int(180 - 60 * t), int(230 - 190 * t))
                cv2.circle(vis, (ix, iy), 1, col_pt, -1)
        for inl in lidar_debug.get('inlier_uv') or []:
            if inl is not None and len(inl) > 0:
                for pu, pv in inl:
                    cv2.circle(vis, (int(round(float(pu))), int(round(float(pv)))), 2, (0, 255, 100), -1)

    color_map = {
        'CLEAR_4D': (0, 235, 80),
        'SINGLE_PLANE_4D': (255, 220, 0),
        'PARTIAL_4D': (0, 165, 255),
        'UNCLEAR_4D': (60, 60, 255),
        'FAR_DETECT_ONLY': (160, 160, 160),
        'MOTION_GATED': (80, 80, 220),
    }
    for b in frame_4d.get('blocks_4d_pose', []):
        box = b.get('bbox_xyxy') or []
        if len(box) != 4:
            continue
        x0, y0, x1, y1 = [int(round(v)) for v in box]
        st = str(b.get('overall_pose_state', 'UNCLEAR_4D'))
        col = color_map.get(st, (200, 200, 200))
        cv2.rectangle(vis, (x0, y0), (x1, y1), col, 2)
        p4 = b.get('pose_4d') or {}
        lf = b.get('lidar_fusion') or {}
        lf_tag = f' L{int(round(float(lf["w_lidar"]) * 100))}%' if lf.get('used') and lf.get('w_lidar') is not None else ''
        if p4.get('x_m') is not None and p4.get('y_m') is not None and p4.get('z_m') is not None:
            yaw_s = f'{p4["yaw_deg"]:+.1f}d' if p4.get('yaw_deg') is not None else 'N/A'
            label = f'{b["class_name"]} ({p4["x_m"]:+.2f},{p4["y_m"]:+.2f},{p4["z_m"]:+.2f}) {yaw_s}{lf_tag}'
        else:
            label = f'{b["class_name"]} [{st}]'
        ty = max(18, y0 - 6)
        cv2.putText(vis, label, (x0, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, label, (x0, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.50, col, 1, cv2.LINE_AA)

    lf_cnt = int(frame_4d.get('summary', {}).get('lidar_fused', 0))
    lf_hdr = f' | L-fused={lf_cnt}' if lf_cnt > 0 else ''
    hdr = (
        f'frame={frame_4d.get("frame_id")} | blocks={frame_4d["summary"]["total_blocks"]} '
        f'(clear={frame_4d["summary"]["clear_4d"]}, 1plane={frame_4d["summary"].get("single_plane_4d", 0)}){lf_hdr}'
    )
    cv2.putText(vis, hdr, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(vis, hdr, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 1, cv2.LINE_AA)
    return vis


class TowerVisionNode(Node):
    """TowerPose V6.0 ROS 2 封装节点。"""

    def __init__(self, detector_override=None) -> None:
        super().__init__('rc_tower_vision')
        self._declare_all_parameters()

        # 1. 动态加载 LH_shiJue/src 下的 tower_pose_4d
        pkg_root = Path(self.get_parameter('vision_pkg_root').value).expanduser().resolve()
        pkg_src = pkg_root / 'src'
        if pkg_src.is_dir() and str(pkg_src) not in sys.path:
            sys.path.insert(0, str(pkg_src))

        from tower_pose_4d.core import Detection, FrameInput, TowerPoseV6Pipeline, load_config
        from tower_pose_4d.core.detector import YoloFiveClassDetector
        from tower_pose_4d.core.realsense_utils import (
            ImuGravityEstimator,
            apply_d435i_depth_filters,
            build_world_tf_from_up,
            configure_d435i_depth_sensor,
            create_d435i_depth_filters,
            draw_v6_blocks,
            filter_real_depth_array,
            json_safe,
            start_d435i_imu_sensor,
            undistort_pair,
        )
        from tower_pose_4d.core.types import CLASS_NAMES
        from tower_pose_4d.pose_4d_formatter import format_frame_4d_pose, format_motion_gated_frame

        self._Detection = Detection
        self._FrameInput = FrameInput
        self._CLASS_NAMES = CLASS_NAMES
        self._draw_v6_blocks = draw_v6_blocks
        self._json_safe = json_safe
        self._undistort_pair = undistort_pair
        self._filter_real_depth_array = filter_real_depth_array
        self._build_world_tf_from_up = build_world_tf_from_up
        self._format_frame_4d_pose = format_frame_4d_pose
        self._format_motion_gated_frame = format_motion_gated_frame
        self._rs_helpers = (
            ImuGravityEstimator,
            apply_d435i_depth_filters,
            configure_d435i_depth_sensor,
            create_d435i_depth_filters,
            start_d435i_imu_sensor,
        )

        # 2. 加载 V6 配置并覆盖为 ROS 参数
        v6_cfg_str = str(self.get_parameter('v6_config_path').value).strip()
        v6_cfg_path = Path(v6_cfg_str) if v6_cfg_str else (pkg_root / 'configs' / 'd435i_4dpose.yaml')
        weights_str = str(self.get_parameter('weights_path').value).strip()
        weights_path = Path(weights_str) if weights_str else (pkg_root / 'weights' / 'best.pt')

        base_cfg = load_config(v6_cfg_path)
        self._cfg = replace(
            base_cfg,
            weights=str(weights_path),
            confidence=float(self.get_parameter('confidence').value),
            imgsz=int(self.get_parameter('imgsz').value),
            fixed_stack_z_mode=bool(self.get_parameter('fixed_stack_z_mode').value),
            known_ground_z_m=(
                float(self.get_parameter('known_ground_z_m').value)
                if bool(self.get_parameter('enable_ground_prior').value)
                else None
            ),
            temporal_fusion=bool(self.get_parameter('temporal_fusion').value),
            window_size=int(self.get_parameter('temporal_window_size').value),
            tf_tolerance_s=max(0.05, float(self.get_parameter('tf_timeout_s').value) + 0.05),
        )
        self._PipelineCls = TowerPoseV6Pipeline
        self._pipe = TowerPoseV6Pipeline(self._cfg)
        self._pipe_lock = threading.Lock()

        # 3. 初始化检测器（允许单元测试注入 mock detector）
        if detector_override is not None:
            self._detector = detector_override
        else:
            try:
                self._detector = YoloFiveClassDetector(self._cfg)
            except ImportError as exc:
                self.get_logger().error(
                    f'加载 YOLO 失败（缺少依赖: {exc}）。请先在当前 Python 环境执行: pip install ultralytics'
                )
                raise

        # 4. ROS 2 通信接口
        self._bridge = CvBridge()
        self._tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pub_json = self.create_publisher(String, str(self.get_parameter('blocks_json_topic').value), 10)
        self._pub_poses = self.create_publisher(PoseArray, str(self.get_parameter('poses_topic').value), 10)
        self._pub_markers = self.create_publisher(MarkerArray, str(self.get_parameter('markers_topic').value), 10)
        self._pub_debug = self.create_publisher(Image, str(self.get_parameter('debug_image_topic').value), 2)

        # 里程计速度监听（用于行进中运动门控）
        self._odom_lock = threading.Lock()
        self._odom_lin_vel = 0.0
        self._odom_ang_vel_dps = 0.0
        self._odom_last_t = 0.0
        odom_topic = str(self.get_parameter('odom_topic').value).strip()
        if odom_topic:
            self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        # LiDAR + RGB-D 距离加权视锥融合（自动读取 LH_shiJue 实测 D435i 噪声模型与物块边长）
        cam_noise_base = float(getattr(self._cfg, 'depth_noise_base_m', 0.0005))
        cam_noise_quad = float(getattr(self._cfg, 'depth_noise_quad_coeff', 0.00235))
        self._cloud_buf = SlidingCloudBuffer(
            window_s=float(self.get_parameter('lidar_window_s').value),
            max_frames=12,
            max_points=32000,
        )
        self._lidar_fuser = LidarFrustumFuser(
            LidarFusionConfig(
                enabled=bool(self.get_parameter('lidar_fusion_enabled').value),
                lidar_sigma_m=float(self.get_parameter('lidar_sigma_m').value),
                cam_noise_base_m=cam_noise_base,
                cam_noise_quad_coeff=cam_noise_quad,
                min_fusion_dist_m=float(self.get_parameter('lidar_min_fusion_dist_m').value),
                ramp_width_m=float(self.get_parameter('lidar_ramp_width_m').value),
                box_shrink_ratio=float(self.get_parameter('lidar_box_shrink_ratio').value),
                min_points=int(self.get_parameter('lidar_min_points').value),
                draw_debug_points=bool(self.get_parameter('lidar_draw_debug_points').value),
            )
        )
        lidar_topic = str(self.get_parameter('lidar_cloud_topic').value).strip()
        if lidar_topic:
            self.create_subscription(
                PointCloud2,
                lidar_topic,
                self._on_cloud,
                QoSPresetProfiles.SENSOR_DATA.value,
            )

        # 动态参数回调
        self.add_on_set_parameters_callback(self._on_params_changed)

        self._last_log_t = 0.0
        self._stop_event = threading.Event()
        self._rs_thread: threading.Thread | None = None
        self._replay_samples: list[Path] = []
        self._replay_idx = 0

        # 5. 根据 input_mode 启动对应输入源
        self._input_mode = str(self.get_parameter('input_mode').value).strip().lower()
        self.get_logger().info(
            f'rc_tower_vision 启动 | mode={self._input_mode} | '
            f'target_frame={self.get_parameter("target_frame").value} | '
            f'ground_z={self._cfg.known_ground_z_m} | fixed_stack_z={self._cfg.fixed_stack_z_mode}'
        )
        if self._input_mode == 'realsense':
            self._start_realsense_mode()
        elif self._input_mode == 'ros_topics':
            self._start_ros_topics_mode()
        elif self._input_mode == 'replay':
            self._start_replay_mode()
        else:
            raise ValueError(f'未知 input_mode: {self._input_mode}（仅支持 realsense / ros_topics / replay）')

    def _declare_all_parameters(self) -> None:
        defaults = {
            'vision_pkg_root': '/home/rc_kfs/ITEM/LH_shiJue',
            'v6_config_path': '',
            'weights_path': '',
            'input_mode': 'realsense',
            'rotate_180': True,
            'replay_dir': '',
            'replay_rate_hz': 2.0,
            'target_frame': 'map',
            'optical_frame': 'camera_color_optical_frame',
            'tf_timeout_s': 0.05,
            'allow_latest_tf_fallback': True,
            'fallback_to_imu': True,
            'realsense_serial': '',
            'color_width': 848,
            'color_height': 480,
            'depth_width': 848,
            'depth_height': 480,
            'fps': 15,
            'max_fps': 4.0,
            'depth_preset': 'Medium Density',
            'max_laser_power': True,
            'enable_depth_filter': True,
            'reconnect_timeout_s': 2.5,
            'reconnect_interval_s': 1.5,
            'publish_raw_rgb': True,
            'publish_raw_depth': False,
            'color_topic': '/camera/color/image_raw',
            'depth_topic': '/camera/aligned_depth_to_color/image_raw',
            'camera_info_topic': '/camera/color/camera_info',
            'depth_scale': 0.001,
            'sync_slop_s': 0.03,
            'motion_gate_enabled': True,
            'odom_topic': '/aft_mapped_to_init',
            'max_linear_vel_mps': 0.60,
            'max_angular_vel_dps': 45.0,
            'max_lin_accel_mps2': 0.60,
            'max_gyro_dps': 45.0,
            'confidence': 0.45,
            'imgsz': 960,
            'geom_half_res': True,
            'require_corner': False,
            'fixed_stack_z_mode': True,
            'known_ground_z_m': 0.0,
            'enable_ground_prior': True,
            'temporal_fusion': True,
            'temporal_window_size': 4,
            'blocks_json_topic': '/vision/blocks_4d',
            'poses_topic': '/vision/block_poses',
            'markers_topic': '/vision/markers',
            'debug_image_topic': '/vision/debug_image',
            'publish_debug_image': True,
            'log_interval_s': 1.5,
            'lidar_fusion_enabled': True,
            'lidar_cloud_topic': '/cloud_registered',
            'lidar_window_s': 0.75,
            'lidar_sigma_m': 0.020,
            'lidar_min_fusion_dist_m': 1.50,
            'lidar_ramp_width_m': 0.50,
            'lidar_box_shrink_ratio': 0.10,
            'lidar_min_points': 8,
            'lidar_draw_debug_points': True,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)

    def _on_params_changed(self, params: list[Parameter]) -> SetParametersResult:
        """支持运行期 ros2 param set 实时调参。"""
        with self._pipe_lock:
            cur = self._cfg
            enable_gp = bool(self.get_parameter('enable_ground_prior').value)
            ground_z = float(self.get_parameter('known_ground_z_m').value)
            for p in params:
                if p.name == 'confidence':
                    cur = replace(cur, confidence=float(p.value))
                elif p.name == 'fixed_stack_z_mode':
                    cur = replace(cur, fixed_stack_z_mode=bool(p.value))
                elif p.name == 'enable_ground_prior':
                    enable_gp = bool(p.value)
                elif p.name == 'known_ground_z_m':
                    ground_z = float(p.value)
                elif p.name == 'temporal_fusion':
                    cur = replace(cur, temporal_fusion=bool(p.value))
                elif p.name == 'lidar_fusion_enabled':
                    self._lidar_fuser.cfg.enabled = bool(p.value)
                elif p.name == 'lidar_sigma_m':
                    self._lidar_fuser.cfg.lidar_sigma_m = float(p.value)
                elif p.name == 'lidar_min_fusion_dist_m':
                    self._lidar_fuser.cfg.min_fusion_dist_m = float(p.value)
                elif p.name == 'lidar_draw_debug_points':
                    self._lidar_fuser.cfg.draw_debug_points = bool(p.value)
            cur = replace(cur, known_ground_z_m=(ground_z if enable_gp else None))
            self._cfg = cur
            self._pipe.cfg = cur
            if hasattr(self._detector, 'cfg'):
                self._detector.cfg = cur
        return SetParametersResult(successful=True)

    def _on_odom(self, msg: Odometry) -> None:
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        lin = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        ang_dps = math.degrees(math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z))
        with self._odom_lock:
            self._odom_lin_vel = lin
            self._odom_ang_vel_dps = ang_dps
            self._odom_last_t = time.monotonic()

    def _on_cloud(self, msg: PointCloud2) -> None:
        if not self._lidar_fuser.cfg.enabled:
            return
        pts = parse_pointcloud2_xyz(msg, max_range_m=10.0)
        if pts.shape[0] > 0:
            self._cloud_buf.push(pts, msg.header.frame_id or 'odom', time.monotonic())

    def _get_world_cloud(self, world_frame: str) -> np.ndarray:
        pts, cloud_frame = self._cloud_buf.snapshot(
            time.monotonic(), window_s=float(self.get_parameter('lidar_window_s').value)
        )
        if pts.shape[0] == 0:
            return pts
        if cloud_frame and world_frame and cloud_frame != world_frame:
            try:
                tf_msg = self._tf_buffer.lookup_transform(world_frame, cloud_frame, Time())
                T_wc = _transform_to_matrix(tf_msg)
                pts = (pts.astype(np.float64) @ T_wc[:3, :3].T + T_wc[:3, 3]).astype(np.float32)
            except TransformException:
                return np.empty((0, 3), dtype=np.float32)
        return pts

    def _lookup_world_tf(self, stamp, optical_frame: str, up_fallback: np.ndarray | None) -> tuple[np.ndarray | None, str]:
        target_frame = str(self.get_parameter('target_frame').value)
        timeout = Duration(seconds=float(self.get_parameter('tf_timeout_s').value))
        try:
            tf_msg = self._tf_buffer.lookup_transform(target_frame, optical_frame, stamp, timeout=timeout)
            return _transform_to_matrix(tf_msg), target_frame
        except TransformException:
            if bool(self.get_parameter('allow_latest_tf_fallback').value):
                try:
                    tf_msg = self._tf_buffer.lookup_transform(target_frame, optical_frame, Time())
                    return _transform_to_matrix(tf_msg), target_frame
                except TransformException:
                    pass
        if bool(self.get_parameter('fallback_to_imu').value):
            return self._build_world_tf_from_up(up_fallback, camera_height_m=0.0), 'camera_level_world'
        return None, target_frame

    def _check_motion_gate(self, imu_state: dict[str, Any]) -> tuple[bool, str | None]:
        if not bool(self.get_parameter('motion_gate_enabled').value):
            return False, None
        if bool(imu_state.get('motion_unstable', False)):
            return True, str(imu_state.get('motion_reason') or 'IMU_MOTION_UNSTABLE')
        with self._odom_lock:
            age = time.monotonic() - self._odom_last_t
            lin = self._odom_lin_vel
            ang = self._odom_ang_vel_dps
        if age < 0.5:
            if lin > float(self.get_parameter('max_linear_vel_mps').value):
                return True, 'LIN_ACCEL_SHOCK'
            if ang > float(self.get_parameter('max_angular_vel_dps').value):
                return True, 'GYRO_WHIP'
        return False, None

    def process_rgbd_frame(
        self,
        rgb_bgr: np.ndarray,
        depth_m: np.ndarray,
        K: np.ndarray,
        stamp,
        optical_frame: str,
        imu_state: dict[str, Any] | None = None,
        up_color: np.ndarray | None = None,
        preset_label: str = 'ROS2',
    ) -> dict[str, Any]:
        """核心单帧入口：YOLO -> 运动门控 -> TF 查询 -> TowerPose V6.0 -> 发布 ROS 2 话题。"""
        stamp_s = _stamp_to_sec(stamp)
        imu_st = dict(imu_state or {})

        # 先做运动门控再跑 YOLO：车高速移动/急转时直接跳过重型推理，大幅省 CPU
        gated, gate_reason = self._check_motion_gate(imu_st)
        if gated:
            imu_st['motion_unstable'] = True
            imu_st['motion_reason'] = gate_reason
            frame_4d = self._format_motion_gated_frame(stamp_s, [], imu_st, 0.0, preset_name=preset_label)
            rgb_out = (
                cv2.rotate(rgb_bgr, cv2.ROTATE_180)
                if bool(self.get_parameter('rotate_180').value)
                and bool(self.get_parameter('publish_debug_image').value)
                and self._pub_debug.get_subscription_count() > 0
                else rgb_bgr
            )
            self._publish_outputs(frame_4d, [], rgb_out, K, stamp)
            return frame_4d

        if bool(self.get_parameter('rotate_180').value):
            rgb_bgr = cv2.rotate(rgb_bgr, cv2.ROTATE_180)
            depth_m = cv2.rotate(depth_m, cv2.ROTATE_180)
            K = K.copy().astype(np.float64)
            _h_r, _w_r = rgb_bgr.shape[:2]
            K[0, 2] = (_w_r - 1.0) - K[0, 2]
            K[1, 2] = (_h_r - 1.0) - K[1, 2]
            if up_color is not None:
                up_color = np.array([-float(up_color[0]), -float(up_color[1]), float(up_color[2])], dtype=np.float64)

        t0 = time.monotonic()
        with self._pipe_lock:
            dets = self._detector(rgb_bgr, timestamp_s=stamp_s)
        yolo_ms = 1000.0 * (time.monotonic() - t0)

        # 几何分支可选缩放到宽 640 提速
        h, w = rgb_bgr.shape[:2]
        if bool(self.get_parameter('geom_half_res').value) and w > 660:
            g_w = 640
            g_h = max(1, int(round(h * (g_w / float(w)))))
            g_rgb = cv2.resize(rgb_bgr, (g_w, g_h), interpolation=cv2.INTER_AREA)
            g_depth = cv2.resize(depth_m, (g_w, g_h), interpolation=cv2.INTER_NEAREST)
            g_K = K.copy().astype(np.float64)
            g_K[0, :] *= g_w / float(w)
            g_K[1, :] *= g_h / float(h)
            sx_g, sy_g = g_w / float(w), g_h / float(h)
            g_dets = [
                self._Detection(
                    d.class_id,
                    d.confidence,
                    (d.bbox_xyxy[0] * sx_g, d.bbox_xyxy[1] * sy_g, d.bbox_xyxy[2] * sx_g, d.bbox_xyxy[3] * sy_g),
                    timestamp_s=stamp_s,
                )
                for d in dets
            ]
        else:
            g_rgb, g_depth, g_K = rgb_bgr, depth_m, K.copy().astype(np.float64)
            sx_g, sy_g = 1.0, 1.0
            g_dets = dets

        T_w_opt, world_frame = self._lookup_world_tf(stamp, optical_frame, up_color)
        frame_in = self._FrameInput(
            rgb_bgr=g_rgb,
            depth=g_depth,
            K=g_K,
            detections=g_dets,
            timestamp_s=stamp_s,
            optical_frame=optical_frame,
            world_frame=world_frame,
            T_world_from_optical=T_w_opt,
            tf_timestamp_s=stamp_s,
            world_z_up=True,
        )
        with self._pipe_lock:
            # 仅在处于全局 map/odom 系时启用地面高度先验；回退到 camera_level_world 时关闭先验
            if world_frame == 'camera_level_world' and self._pipe.cfg.known_ground_z_m is not None:
                self._pipe.cfg = replace(self._cfg, known_ground_z_m=None)
            elif world_frame != 'camera_level_world' and self._pipe.cfg.known_ground_z_m != self._cfg.known_ground_z_m:
                self._pipe.cfg = self._cfg
            v6_out = self._pipe.process_frame(frame_in, yolo_ms=yolo_ms)

        if sx_g != 1.0 or sy_g != 1.0:
            inv_x, inv_y = 1.0 / sx_g, 1.0 / sy_g
            for blk in v6_out.blocks:
                b = blk.bbox_xyxy
                blk.bbox_xyxy = [b[0] * inv_x, b[1] * inv_y, b[2] * inv_x, b[3] * inv_y]

        frame_4d = self._format_frame_4d_pose(
            v6_out,
            imu_state=imu_st,
            preset_name=preset_label,
            require_corner=bool(self.get_parameter('require_corner').value),
        )

        # LiDAR + RGB-D 距离加权视锥融合（远距补偿深度漂移，近距保持纯 D435i）
        lidar_debug = None
        if self._lidar_fuser.cfg.enabled and T_w_opt is not None and world_frame != 'camera_level_world':
            pts_world = self._get_world_cloud(world_frame)
            if pts_world.shape[0] > 0:
                lidar_debug = self._lidar_fuser.fuse_frame_4d(
                    frame_4d, pts_world, T_w_opt, K, w, h
                )

        self._publish_outputs(frame_4d, v6_out.blocks, rgb_bgr, K, stamp, lidar_debug=lidar_debug)
        return frame_4d

    def _publish_outputs(
        self,
        frame_4d: dict,
        v6_blocks: list,
        rgb_bgr: np.ndarray,
        K: np.ndarray,
        stamp,
        lidar_debug: dict[str, Any] | None = None,
    ) -> None:
        payload = self._json_safe(frame_4d)
        self._pub_json.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self._pub_poses.publish(build_pose_array(payload, stamp))
        self._pub_markers.publish(build_marker_array(payload, stamp))

        if bool(self.get_parameter('publish_debug_image').value) and self._pub_debug.get_subscription_count() > 0:
            vis = _draw_debug_overlay(rgb_bgr, v6_blocks, payload, K, self._draw_v6_blocks, lidar_debug=lidar_debug)
            img_msg = self._bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = str(self.get_parameter('optical_frame').value)
            self._pub_debug.publish(img_msg)

        now = time.monotonic()
        interval = float(self.get_parameter('log_interval_s').value)
        if interval > 0.0 and (now - self._last_log_t) >= interval:
            self._last_log_t = now
            s = payload['summary']
            t = payload['timings_ms']
            parts = []
            for b in payload['blocks_4d_pose']:
                p4 = b['pose_4d']
                if p4['x_m'] is not None:
                    parts.append(
                        f'{b["class_name"]}({p4["x_m"]:+.2f},{p4["y_m"]:+.2f},{p4["z_m"]:+.2f},'
                        f'yaw={p4["yaw_deg"]}°,{b["overall_pose_state"]})'
                    )
            self.get_logger().info(
                f'[{payload["frame_id"]}] total={s["total_blocks"]} clear={s["clear_4d"]} '
                f'1plane={s.get("single_plane_4d", 0)} | YOLO={t.get("yolo", 0):.1f}ms V6={t.get("geometry", 0):.1f}ms'
                + (f' | {"; ".join(parts)}' if parts else '')
            )

    # ------------------------------------------------------------------
    # 模式 1：ROS 2 话题订阅（通用，适合换相机 / 仿真 / rosbag）
    # ------------------------------------------------------------------
    def _start_ros_topics_mode(self) -> None:
        qos = QoSPresetProfiles.SENSOR_DATA.value
        c_topic = str(self.get_parameter('color_topic').value)
        d_topic = str(self.get_parameter('depth_topic').value)
        ci_topic = str(self.get_parameter('camera_info_topic').value)
        self._sub_color = message_filters.Subscriber(self, Image, c_topic, qos_profile=qos)
        self._sub_depth = message_filters.Subscriber(self, Image, d_topic, qos_profile=qos)
        self._sub_info = message_filters.Subscriber(self, CameraInfo, ci_topic, qos_profile=qos)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._sub_color, self._sub_depth, self._sub_info],
            queue_size=10,
            slop=float(self.get_parameter('sync_slop_s').value),
        )
        self._sync.registerCallback(self._on_synced_rgbd)
        self.get_logger().info(f'已订阅同步话题: {c_topic} + {d_topic} + {ci_topic}')

    def _on_synced_rgbd(self, color_msg: Image, depth_msg: Image, info_msg: CameraInfo) -> None:
        rgb_bgr = self._bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
        raw_depth = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        if raw_depth.dtype == np.uint16:
            depth_m = raw_depth.astype(np.float32) * float(self.get_parameter('depth_scale').value)
        else:
            depth_m = raw_depth.astype(np.float32)
        depth_m[(depth_m <= 0.2) | (depth_m >= 8.0)] = np.nan

        K = np.asarray(info_msg.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(info_msg.d, dtype=np.float64)
        if D.size > 0 and float(np.max(np.abs(D))) >= 1e-9:
            rgb_bgr, depth_m = self._undistort_pair(rgb_bgr, depth_m, K, D)

        opt_frame = color_msg.header.frame_id or str(self.get_parameter('optical_frame').value)
        self.process_rgbd_frame(rgb_bgr, depth_m, K, color_msg.header.stamp, opt_frame, preset_label='ROS_TOPICS')

    # ------------------------------------------------------------------
    # 模式 2：直连 RealSense D435i（同时对外发 RGB 给 FAST-LIVO2）
    # ------------------------------------------------------------------
    def _start_realsense_mode(self) -> None:
        self._pub_raw_rgb = (
            self.create_publisher(Image, str(self.get_parameter('color_topic').value), 5)
            if bool(self.get_parameter('publish_raw_rgb').value)
            else None
        )
        self._pub_raw_info = (
            self.create_publisher(CameraInfo, str(self.get_parameter('camera_info_topic').value), 5)
            if bool(self.get_parameter('publish_raw_rgb').value) or bool(self.get_parameter('publish_raw_depth').value)
            else None
        )
        self._pub_raw_depth = (
            self.create_publisher(Image, str(self.get_parameter('depth_topic').value), 5)
            if bool(self.get_parameter('publish_raw_depth').value)
            else None
        )
        self._rs_thread = threading.Thread(target=self._realsense_loop, daemon=True)
        self._rs_thread.start()

    def _realsense_loop(self) -> None:
        import pyrealsense2 as rs

        (
            ImuGravityEstimator,
            apply_d435i_depth_filters,
            configure_d435i_depth_sensor,
            create_d435i_depth_filters,
            start_d435i_imu_sensor,
        ) = self._rs_helpers

        cw_req = int(self.get_parameter('color_width').value)
        ch_req = int(self.get_parameter('color_height').value)
        dw_req = int(self.get_parameter('depth_width').value)
        dh_req = int(self.get_parameter('depth_height').value)
        fps_req = int(self.get_parameter('fps').value)
        serial = str(self.get_parameter('realsense_serial').value).strip()
        opt_frame = str(self.get_parameter('optical_frame').value)
        reconnect_timeout_s = max(0.0, float(self.get_parameter('reconnect_timeout_s').value))
        reconnect_interval_s = max(0.5, float(self.get_parameter('reconnect_interval_s').value))

        attempt = 0
        while not self._stop_event.is_set() and rclpy.ok():
            attempt += 1
            camera = rs.pipeline()
            profile = None
            cw, ch, dw, dh, fps = cw_req, ch_req, dw_req, dh_req, fps_req
            for cfg_try in [(cw_req, ch_req, dw_req, dh_req, fps_req), (848, 480, 848, 480, 30), (640, 480, 640, 480, 30)]:
                if self._stop_event.is_set() or not rclpy.ok():
                    return
                try:
                    rs_cfg = rs.config()
                    if serial:
                        rs_cfg.enable_device(serial)
                    rs_cfg.enable_stream(rs.stream.depth, cfg_try[2], cfg_try[3], rs.format.z16, cfg_try[4])
                    rs_cfg.enable_stream(rs.stream.color, cfg_try[0], cfg_try[1], rs.format.bgr8, cfg_try[4])
                    profile = camera.start(rs_cfg)
                    cw, ch, dw, dh, fps = cfg_try
                    break
                except RuntimeError as exc:
                    self.get_logger().warn(f'D435i 流 {cfg_try} 启动失败 ({exc})，尝试回退...')
            if profile is None:
                self.get_logger().warn(
                    f'未能启动 RealSense D435i（第 {attempt} 次），{reconnect_interval_s:.1f}s 后自动重试...'
                )
                self._stop_event.wait(reconnect_interval_s)
                continue

            if attempt > 1:
                with self._pipe_lock:
                    self._pipe = self._PipelineCls(self._cfg)
                self.get_logger().info(f'RealSense D435i 第 {attempt} 次重连成功，已重置世界模型状态')

            device = profile.get_device()
            try:
                for sensor in device.query_sensors():
                    if sensor.is_color_sensor() and sensor.supports(rs.option.auto_exposure_priority):
                        sensor.set_option(rs.option.auto_exposure_priority, 0.0)
            except Exception:
                pass

            preset = str(self.get_parameter('depth_preset').value)
            try:
                ds_cfg = configure_d435i_depth_sensor(
                    device,
                    preset_name=preset,
                    max_laser_power=bool(self.get_parameter('max_laser_power').value),
                )
                self.get_logger().info(f'D435i 已启动 {cw}x{ch}@{fps}FPS | {ds_cfg}')
            except Exception as exc:
                self.get_logger().warn(f'D435i 预设配置跳过: {exc}')

            depth_filters = create_d435i_depth_filters() if bool(self.get_parameter('enable_depth_filter').value) else None
            imu_est = ImuGravityEstimator(
                max_lin_accel_mps2=float(self.get_parameter('max_lin_accel_mps2').value),
                max_gyro_rad_s=math.radians(float(self.get_parameter('max_gyro_dps').value)),
            )
            motion_sensor = None
            try:
                motion_sensor, a_fps, g_fps = start_d435i_imu_sensor(device, profile.get_stream(rs.stream.color), imu_est)
                self.get_logger().info(f'D435i IMU 已开启 (Accel {a_fps}Hz / Gyro {g_fps}Hz)')
            except Exception as exc:
                self.get_logger().warn(f'D435i IMU 启动跳过: {exc}')
                imu_est = None

            align = rs.align(rs.stream.color)
            depth_scale = device.first_depth_sensor().get_depth_scale()
            intr = profile.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
            K = np.array([[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]], dtype=np.float64)

            cam_info_tpl = CameraInfo()
            cam_info_tpl.header.frame_id = opt_frame
            cam_info_tpl.width = int(intr.width)
            cam_info_tpl.height = int(intr.height)
            cam_info_tpl.distortion_model = 'plumb_bob'
            cam_info_tpl.d = [float(c) for c in intr.coeffs]
            cam_info_tpl.k = [float(v) for v in K.ravel()]
            cam_info_tpl.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            cam_info_tpl.p = [
                float(intr.fx), 0.0, float(intr.ppx), 0.0,
                0.0, float(intr.fy), float(intr.ppy), 0.0,
                0.0, 0.0, 1.0, 0.0,
            ]

            last_frame_mono = time.monotonic()
            last_proc_mono = 0.0
            need_reconnect = False
            try:
                while not self._stop_event.is_set() and rclpy.ok():
                    try:
                        fs = camera.wait_for_frames(timeout_ms=1000)
                    except RuntimeError as exc:
                        elapsed = time.monotonic() - last_frame_mono
                        if reconnect_timeout_s > 0.0 and elapsed >= reconnect_timeout_s:
                            self.get_logger().warn(
                                f'D435i 连续 {elapsed:.1f}s 无帧或 USB 异常 ({exc})，准备自动重连...'
                            )
                            need_reconnect = True
                            break
                        continue
                    rx_mono = time.monotonic()
                    last_frame_mono = rx_mono
                    stamp = self.get_clock().now().to_msg()

                    need_raw_rgb = self._pub_raw_rgb is not None and self._pub_raw_rgb.get_subscription_count() > 0
                    need_raw_info = self._pub_raw_info is not None and self._pub_raw_info.get_subscription_count() > 0
                    need_raw_depth = self._pub_raw_depth is not None and self._pub_raw_depth.get_subscription_count() > 0

                    # 在 align.process / 深度滤波 / YOLO 之前按 max_fps 节流，跳过多余帧
                    max_fps = float(self.get_parameter('max_fps').value)
                    if max_fps > 0.0 and (rx_mono - last_proc_mono) < (1.0 / max_fps):
                        if need_raw_rgb:
                            raw_c = fs.get_color_frame()
                            if raw_c:
                                rgb_msg = self._bridge.cv2_to_imgmsg(np.asanyarray(raw_c.get_data()), encoding='bgr8')
                                rgb_msg.header.stamp = stamp
                                rgb_msg.header.frame_id = opt_frame
                                self._pub_raw_rgb.publish(rgb_msg)
                                if need_raw_info:
                                    cam_info_tpl.header.stamp = stamp
                                    self._pub_raw_info.publish(cam_info_tpl)
                        continue
                    last_proc_mono = rx_mono

                    aligned = align.process(fs)
                    c_frame = aligned.get_color_frame()
                    d_frame = aligned.get_depth_frame()
                    if not c_frame or not d_frame:
                        continue

                    raw_rgb = np.asanyarray(c_frame.get_data()).copy()
                    # 先把原始 RGB 发给 FAST-LIVO2（仅在有订阅者时打包发布，避免白白序列化）
                    if need_raw_rgb:
                        rgb_msg = self._bridge.cv2_to_imgmsg(raw_rgb, encoding='bgr8')
                        rgb_msg.header.stamp = stamp
                        rgb_msg.header.frame_id = opt_frame
                        self._pub_raw_rgb.publish(rgb_msg)
                    if need_raw_info:
                        cam_info_tpl.header.stamp = stamp
                        self._pub_raw_info.publish(cam_info_tpl)

                    d_frame = apply_d435i_depth_filters(d_frame, depth_filters)
                    depth_u16 = np.asanyarray(d_frame.get_data()).copy()
                    if need_raw_depth:
                        d_msg = self._bridge.cv2_to_imgmsg(depth_u16, encoding='16UC1')
                        d_msg.header.stamp = stamp
                        d_msg.header.frame_id = opt_frame
                        self._pub_raw_depth.publish(d_msg)

                    depth_m = depth_u16.astype(np.float32) * float(depth_scale)
                    depth_m[(depth_m <= 0.2) | (depth_m >= 8.0)] = np.nan
                    rgb_u, depth_u = self._undistort_pair(raw_rgb, depth_m, K, intr.coeffs)

                    if imu_est is not None:
                        imu_snap = imu_est.snapshot(rx_mono)
                        up_c = imu_snap['up_color'] if imu_snap['ready'] and not imu_snap['stale'] else None
                    else:
                        imu_snap = {}
                        up_c = None

                    self.process_rgbd_frame(
                        rgb_u, depth_u, K, stamp, opt_frame, imu_state=imu_snap, up_color=up_c, preset_label=preset
                    )
            except Exception as exc:
                self.get_logger().error(f'D435i 采集循环异常 ({exc})，准备安全重连...')
                need_reconnect = True
            finally:
                if motion_sensor is not None:
                    try:
                        motion_sensor.stop()
                    except Exception:
                        pass
                    try:
                        motion_sensor.close()
                    except Exception:
                        pass
                try:
                    camera.stop()
                except Exception:
                    pass

            if not need_reconnect or self._stop_event.is_set() or not rclpy.ok():
                break
            self._stop_event.wait(reconnect_interval_s)

    # ------------------------------------------------------------------
    # 模式 3：离线 .npz 快照回放
    # ------------------------------------------------------------------
    def _start_replay_mode(self) -> None:
        rdir = Path(str(self.get_parameter('replay_dir').value)).expanduser().resolve()
        self._replay_samples = sorted(rdir.glob('*.npz'))
        if not self._replay_samples:
            raise FileNotFoundError(f'replay_dir 下未找到 .npz 文件: {rdir}')
        hz = max(0.2, float(self.get_parameter('replay_rate_hz').value))
        self._replay_timer = self.create_timer(1.0 / hz, self._on_replay_tick)
        self.get_logger().info(f'离线回放模式：共 {len(self._replay_samples)} 帧，频率 {hz:.1f}Hz')

    def _on_replay_tick(self) -> None:
        sample = self._replay_samples[self._replay_idx]
        self._replay_idx = (self._replay_idx + 1) % len(self._replay_samples)
        d = np.load(sample, allow_pickle=True)
        bgr = d['bgr'] if 'bgr' in d else d['image_bgr']
        depth_raw = (d['depth_m'] if 'depth_m' in d else d['depth']).astype(np.float32)
        depth_flt = self._filter_real_depth_array(depth_raw)
        K = (d['K'] if 'K' in d else d['k']).astype(np.float64)
        up_color = d['up_color'].astype(np.float64) if 'up_color' in d else np.array([0.0, -1.0, 0.0])
        stamp = self.get_clock().now().to_msg()
        opt_frame = str(self.get_parameter('optical_frame').value)
        self.process_rgbd_frame(bgr, depth_flt, K, stamp, opt_frame, up_color=up_color, preset_label=f'Replay:{sample.name}')

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._rs_thread is not None and self._rs_thread.is_alive():
            self._rs_thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TowerVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
