"""LiDAR + RGB-D 距离加权视锥融合模块（用于远距离 >2~3m 物块位姿补偿）。

设计原则：
  1. 不侵入修改 LH_shiJue 内部算法；直接读取其配置中的实测 D435i 噪声方程
     sigma_cam(d) = depth_noise_base_m + depth_noise_quad_coeff * d^2 以及
     物块边长 edge_m（Earth=0.35m / Sky=0.20m）。
  2. 维护最近 0.7s 的 /cloud_registered 滑窗点云（已由 FAST-LIVO2 去畸变并配准到 odom/map），
     通过当前 T_world_from_optical 与内参 K 投影至 YOLO 2D 框做前景聚类与 L-Shape/面片拟合。
  3. 采用逆方差软权重 w_lidar(d) = ramp(d) * sigma_cam(d)^2 / (sigma_cam(d)^2 + sigma_lidar^2)：
     - d < min_fusion_dist_m (1.5m)：纯 D435i，避免 29cm 相机-雷达基线的近距视差遮挡；
     - 1.5m ~ 4m+：平滑过渡至雷达主导，消除 3m 硬切换跳变；
     - 视觉远距缺失（FAR_DETECT_ONLY / UNCLEAR_4D）时由雷达直接接管输出 4D 位姿。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import threading
from typing import Any

import numpy as np


_DTYPE_MAP = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}


def wrap_yaw_90(angle: float) -> float:
    """正方体 90° 对称周期角度规范化到 [-pi/4, pi/4)。"""
    return (float(angle) + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0


def parse_pointcloud2_xyz(msg, max_range_m: float = 12.0) -> np.ndarray:
    """零拷贝快速解析 PointCloud2 中的 (x, y, z) float32 点云。"""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or not msg.data:
        return np.empty((0, 3), dtype=np.float32)

    fields = {f.name: (int(f.offset), _DTYPE_MAP.get(int(f.datatype), np.float32)) for f in msg.fields}
    if 'x' not in fields or 'y' not in fields or 'z' not in fields:
        return np.empty((0, 3), dtype=np.float32)

    ox, tx = fields['x']
    oy, ty = fields['y']
    oz, tz = fields['z']
    step = int(msg.point_step)
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [tx, ty, tz],
        'offsets': [ox, oy, oz],
        'itemsize': step,
    })
    buf = memoryview(msg.data)
    usable = min(n_pts, len(buf) // step)
    if usable <= 0:
        return np.empty((0, 3), dtype=np.float32)
    arr = np.frombuffer(buf, dtype=dtype, count=usable)
    pts = np.empty((usable, 3), dtype=np.float32)
    pts[:, 0] = arr['x']
    pts[:, 1] = arr['y']
    pts[:, 2] = arr['z']

    valid = np.isfinite(pts).all(axis=1)
    if max_range_m > 0.0:
        r2 = np.einsum('ij,ij->i', pts, pts)
        valid &= r2 <= float(max_range_m * max_range_m)
    return pts[valid]


class SlidingCloudBuffer:
    """线程安全的局部滑窗点云缓存（保留最近 window_s 秒的去畸变点云）。"""

    def __init__(self, window_s: float = 0.75, max_frames: int = 12, max_points: int = 32000) -> None:
        self._window_s = max(0.1, float(window_s))
        self._max_frames = max(1, int(max_frames))
        self._max_points = max(1000, int(max_points))
        self._lock = threading.Lock()
        self._frames: deque[tuple[float, str, np.ndarray]] = deque(maxlen=self._max_frames)

    def push(self, pts_xyz: np.ndarray, frame_id: str, now_mono: float) -> None:
        if pts_xyz.size == 0:
            return
        with self._lock:
            self._frames.append((float(now_mono), str(frame_id), pts_xyz))

    def snapshot(self, now_mono: float, window_s: float | None = None) -> tuple[np.ndarray, str]:
        win = self._window_s if window_s is None else max(0.05, float(window_s))
        cutoff = float(now_mono) - win
        with self._lock:
            while self._frames and self._frames[0][0] < cutoff:
                self._frames.popleft()
            if not self._frames:
                return np.empty((0, 3), dtype=np.float32), ''
            frame_id = self._frames[-1][1]
            chunks = [pts for _, fid, pts in self._frames if fid == frame_id]

        if not chunks:
            return np.empty((0, 3), dtype=np.float32), ''
        pts = chunks[0] if len(chunks) == 1 else np.concatenate(chunks, axis=0)
        if pts.shape[0] > self._max_points:
            stride = max(1, pts.shape[0] // self._max_points)
            pts = pts[::stride]
        return pts, frame_id


@dataclass
class LidarFusionConfig:
    enabled: bool = True
    lidar_sigma_m: float = 0.020
    cam_noise_base_m: float = 0.0005
    cam_noise_quad_coeff: float = 0.00235
    min_fusion_dist_m: float = 1.50
    ramp_width_m: float = 0.50
    box_shrink_ratio: float = 0.10
    min_points: int = 8
    min_yaw_points: int = 12
    max_mismatch_m: float = 0.90
    draw_debug_points: bool = True


@dataclass
class LidarBlockEstimate:
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float | None
    yaw_valid: bool
    distance_m: float
    num_points: int
    residual_m: float
    uv_inliers: np.ndarray  # (M, 2) float32 pixel coords of foreground points


class LidarFrustumFuser:
    """将配准到世界系的雷达点云投影至相机框内，做前景聚类、几何拟合与逆方差软融合。"""

    def __init__(self, cfg: LidarFusionConfig) -> None:
        self.cfg = cfg
        # 预计算 2° 粗搜索三角表（45 个角度，极快向量化）
        angles_coarse = np.deg2rad(np.arange(-45.0, 45.0, 2.0, dtype=np.float64))
        self._cos_c = np.cos(angles_coarse)
        self._sin_c = np.sin(angles_coarse)
        self._angles_c = angles_coarse

    def compute_lidar_weight(self, dist_m: float, cam_valid: bool) -> float:
        """按实测 D435i 噪声模型与 Mid-360 噪声做逆方差软加权。"""
        if not cam_valid:
            return 1.0
        d = max(0.0, float(dist_m))
        if d <= self.cfg.min_fusion_dist_m:
            return 0.0
        sigma_cam = max(1e-4, self.cfg.cam_noise_base_m + self.cfg.cam_noise_quad_coeff * (d * d))
        sigma_lid = max(1e-4, self.cfg.lidar_sigma_m)
        w_raw = (sigma_cam * sigma_cam) / (sigma_cam * sigma_cam + sigma_lid * sigma_lid)
        if self.cfg.ramp_width_m > 1e-6:
            ramp = min(1.0, max(0.0, (d - self.cfg.min_fusion_dist_m) / self.cfg.ramp_width_m))
        else:
            ramp = 1.0
        return float(ramp * w_raw)

    @staticmethod
    def project_points(
        pts_world: np.ndarray,
        T_world_from_optical: np.ndarray,
        K: np.ndarray,
        img_w: int,
        img_h: int,
        min_depth_m: float = 0.30,
        max_depth_m: float = 9.00,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """将世界系 3D 点云投影到相机像素平面。

        Returns:
            pts_w_vis: (K, 3) 可见点世界坐标
            u_vis: (K,) 像素列
            v_vis: (K,) 像素行
            z_opt_vis: (K,) 相机前向深度 (m)
        """
        if pts_world.shape[0] == 0:
            empty_p = np.empty((0, 3), dtype=np.float32)
            empty_1 = np.empty((0,), dtype=np.float32)
            return empty_p, empty_1, empty_1, empty_1

        R_wo = np.asarray(T_world_from_optical[:3, :3], dtype=np.float64)
        t_wo = np.asarray(T_world_from_optical[:3, 3], dtype=np.float64)
        # p_opt = R_wo^T * (p_world - t_wo)
        diff = pts_world.astype(np.float64, copy=False) - t_wo
        pts_opt = diff @ R_wo  # 等价于 (R_wo^T @ diff.T).T

        z = pts_opt[:, 2]
        mask = (z >= min_depth_m) & (z <= max_depth_m)
        if not np.any(mask):
            empty_p = np.empty((0, 3), dtype=np.float32)
            empty_1 = np.empty((0,), dtype=np.float32)
            return empty_p, empty_1, empty_1, empty_1

        pts_opt = pts_opt[mask]
        pts_w_sub = pts_world[mask]
        z = pts_opt[:, 2]
        inv_z = 1.0 / z
        fx, fy = float(K[0, 0]), float(K[1, 1])
        cx, cy = float(K[0, 2]), float(K[1, 2])
        u = fx * (pts_opt[:, 0] * inv_z) + cx
        v = fy * (pts_opt[:, 1] * inv_z) + cy

        in_img = (u >= 0.0) & (u < float(img_w)) & (v >= 0.0) & (v < float(img_h))
        if not np.any(in_img):
            empty_p = np.empty((0, 3), dtype=np.float32)
            empty_1 = np.empty((0,), dtype=np.float32)
            return empty_p, empty_1, empty_1, empty_1

        return (
            pts_w_sub[in_img].astype(np.float32, copy=False),
            u[in_img].astype(np.float32, copy=False),
            v[in_img].astype(np.float32, copy=False),
            z[in_img].astype(np.float32, copy=False),
        )

    def _fit_box_xy(
        self,
        pts_xy: np.ndarray,
        cam_xy: np.ndarray,
        edge_m: float,
    ) -> tuple[float, float, float, bool, float]:
        """对前景点云做 2D L-Shape/正面拟合，并按相机朝向补齐半边长得到立方体中心。"""
        center_init = np.median(pts_xy, axis=0)
        rel = pts_xy - center_init  # (M, 2)

        # 1. 向量化粗搜（2° 步长）
        best_angle = 0.0
        best_cost = float('inf')
        tau = 0.025
        for ang, c, s in zip(self._angles_c, self._cos_c, self._sin_c):
            a = rel[:, 0] * c + rel[:, 1] * s
            b = -rel[:, 0] * s + rel[:, 1] * c
            a_lo, a_hi = np.percentile(a, [2.0, 98.0])
            b_lo, b_hi = np.percentile(b, [2.0, 98.0])
            # 边长物理上界惩罚（防墙面/多块粘连）
            sp_a = a_hi - a_lo
            sp_b = b_hi - b_lo
            if sp_a > edge_m + 0.14 or sp_b > edge_m + 0.14:
                overflow = max(0.0, sp_a - (edge_m + 0.06)) + max(0.0, sp_b - (edge_m + 0.06))
            else:
                overflow = 0.0
            d_edge = np.minimum(
                np.minimum(np.abs(a_hi - a), np.abs(a - a_lo)),
                np.minimum(np.abs(b_hi - b), np.abs(b - b_lo)),
            )
            # Huber 损失
            huber = np.where(d_edge <= tau, 0.5 * d_edge * d_edge / tau, d_edge - 0.5 * tau)
            cost = float(np.mean(huber)) + 0.5 * overflow
            if cost < best_cost:
                best_cost = cost
                best_angle = float(ang)

        # 2. 0.2° 细搜
        fine_angles = np.linspace(best_angle - math.radians(2.0), best_angle + math.radians(2.0), 21)
        best_res = float('inf')
        best_a = None
        best_b = None
        for ang in fine_angles:
            c, s = math.cos(ang), math.sin(ang)
            a = rel[:, 0] * c + rel[:, 1] * s
            b = -rel[:, 0] * s + rel[:, 1] * c
            a_lo, a_hi = np.percentile(a, [2.0, 98.0])
            b_lo, b_hi = np.percentile(b, [2.0, 98.0])
            d_edge = np.minimum(
                np.minimum(np.abs(a_hi - a), np.abs(a - a_lo)),
                np.minimum(np.abs(b_hi - b), np.abs(b - b_lo)),
            )
            huber = np.where(d_edge <= tau, 0.5 * d_edge * d_edge / tau, d_edge - 0.5 * tau)
            cost = float(np.mean(huber))
            if cost < best_cost + 1e-9:
                best_cost = cost
                best_angle = float(ang)
                best_res = float(np.mean(d_edge))
                best_a = (float(a_lo), float(a_hi))
                best_b = (float(b_lo), float(b_hi))

        c, s = math.cos(best_angle), math.sin(best_angle)
        a_all = rel[:, 0] * c + rel[:, 1] * s
        b_all = -rel[:, 0] * s + rel[:, 1] * c
        if best_a is None or best_b is None:
            best_a = (float(np.percentile(a_all, 2.0)), float(np.percentile(a_all, 98.0)))
            best_b = (float(np.percentile(b_all, 2.0)), float(np.percentile(b_all, 98.0)))
            best_res = 0.03

        a_lo, a_hi = best_a
        b_lo, b_hi = best_b
        sp_a = a_hi - a_lo
        sp_b = b_hi - b_lo

        # 相机到物块表面的方向（指向相机）
        v_to_cam = cam_xy - center_init
        v_norm = float(np.hypot(v_to_cam[0], v_to_cam[1]))
        u_to_cam = v_to_cam / v_norm if v_norm > 1e-6 else np.array([1.0, 0.0])

        e1 = np.array([c, s], dtype=np.float64)
        e2 = np.array([-s, c], dtype=np.float64)
        dot1 = float(np.dot(u_to_cam, e1))
        dot2 = float(np.dot(u_to_cam, e2))

        def _face_anchor(vals: np.ndarray, lo: float, hi: float, span: float, dot_cam: float) -> float:
            # 用面向相机那一侧表层内点的中位数作为无偏平面位置，避免极值分位数在高斯噪声下外偏 2*sigma
            band = 0.045
            if dot_cam > 0.0:
                face_pts = vals[vals >= hi - band]
                if span < 0.45 * edge_m or face_pts.size >= max(5, int(0.22 * vals.size)):
                    face_pos = float(np.median(face_pts)) if face_pts.size >= 3 else hi
                    return face_pos - 0.5 * edge_m
                return 0.5 * (lo + hi)
            face_pts = vals[vals <= lo + band]
            if span < 0.45 * edge_m or face_pts.size >= max(5, int(0.22 * vals.size)):
                face_pos = float(np.median(face_pts)) if face_pts.size >= 3 else lo
                return face_pos + 0.5 * edge_m
            return 0.5 * (lo + hi)

        # 沿面对相机的轴，若存在真实可见表层则由内点中位数向内补 0.5*edge_m；否则取中点
        if abs(dot1) >= 0.25:
            a_center = _face_anchor(a_all, a_lo, a_hi, sp_a, dot1)
        else:
            a_center = 0.5 * (a_lo + a_hi)

        if abs(dot2) >= 0.25:
            b_center = _face_anchor(b_all, b_lo, b_hi, sp_b, dot2)
        else:
            b_center = 0.5 * (b_lo + b_hi)

        world_xy = center_init + a_center * e1 + b_center * e2
        yaw_valid = bool(
            pts_xy.shape[0] >= self.cfg.min_yaw_points
            and max(sp_a, sp_b) >= 0.45 * edge_m
            and max(sp_a, sp_b) <= edge_m + 0.14
            and best_res <= 0.045
        )
        return float(world_xy[0]), float(world_xy[1]), wrap_yaw_90(best_angle), yaw_valid, float(best_res)

    def estimate_block_from_frustum(
        self,
        bbox_xyxy: list[float] | tuple[float, ...],
        edge_m: float,
        pts_w_vis: np.ndarray,
        u_vis: np.ndarray,
        v_vis: np.ndarray,
        z_opt_vis: np.ndarray,
        cam_pos_w: np.ndarray,
    ) -> LidarBlockEstimate | None:
        """从单框视锥投影点云中聚类前景并解算物块 4D 位姿。"""
        if pts_w_vis.shape[0] < self.cfg.min_points or len(bbox_xyxy) != 4:
            return None

        x0, y0, x1, y1 = [float(v) for v in bbox_xyxy]
        bw, bh = x1 - x0, y1 - y0
        if bw <= 6.0 or bh <= 6.0:
            return None

        shrink = min(0.25, max(0.0, float(self.cfg.box_shrink_ratio)))
        sx0 = x0 + shrink * bw
        sx1 = x1 - shrink * bw
        sy0 = y0 + shrink * bh
        sy1 = y1 - shrink * bh

        in_box = (u_vis >= sx0) & (u_vis <= sx1) & (v_vis >= sy0) & (v_vis <= sy1)
        idx = np.nonzero(in_box)[0]
        if idx.size < self.cfg.min_points:
            return None

        z_box = z_opt_vis[idx]
        order = np.argsort(z_box)
        z_sorted = z_box[order]
        idx_sorted = idx[order]

        # 前景深度聚类：找最近且点数足够密集的滑动深度窗口（滤掉零星飞点与远方背景墙）
        cluster_span = max(0.28, float(edge_m) * 1.25 + 0.04)
        min_cluster_pts = max(self.cfg.min_points, int(0.22 * idx_sorted.size))
        n_b = z_sorted.size
        right = np.searchsorted(z_sorted, z_sorted + cluster_span, side='right')
        counts = right - np.arange(n_b)

        # 取第一个满足密度的最前窗口，并微调到其局部密度峰值（避开前缘单个离群点）
        cand = np.nonzero(counts >= min_cluster_pts)[0]
        if cand.size == 0:
            # 点数略分散时，退化为取最高密度窗口（且必须处于前 65% 深度范围内）
            best_i = int(np.argmax(counts))
            if counts[best_i] < self.cfg.min_points:
                return None
            start_i = best_i
        else:
            first_i = int(cand[0])
            # 在首个前景窗口前 8cm 内择最密起点，剔除孤立前飞点
            local_end = int(np.searchsorted(z_sorted, z_sorted[first_i] + 0.08, side='right'))
            start_i = first_i + int(np.argmax(counts[first_i:max(first_i + 1, local_end)]))

        end_i = int(right[start_i])
        fg_idx = idx_sorted[start_i:end_i]
        if fg_idx.size < self.cfg.min_points:
            return None

        fg_pts_w = pts_w_vis[fg_idx].astype(np.float64, copy=False)
        lx, ly, lyaw, lyaw_valid, res_m = self._fit_box_xy(fg_pts_w[:, :2], cam_pos_w[:2], float(edge_m))

        # Z 中心：取前景点云 10%~90% 竖直范围中点（天然兼容平地、高台与堆叠塔）
        z_lo, z_hi = np.percentile(fg_pts_w[:, 2], [10.0, 90.0])
        lz = float(0.5 * (z_lo + z_hi))

        dist_m = float(np.linalg.norm(np.array([lx, ly, lz]) - cam_pos_w))
        uv_fg = np.stack([u_vis[fg_idx], v_vis[fg_idx]], axis=1).astype(np.float32, copy=False)

        return LidarBlockEstimate(
            x_m=lx,
            y_m=ly,
            z_m=lz,
            yaw_rad=lyaw if lyaw_valid else None,
            yaw_valid=lyaw_valid,
            distance_m=dist_m,
            num_points=int(fg_idx.size),
            residual_m=res_m,
            uv_inliers=uv_fg,
        )

    def fuse_frame_4d(
        self,
        frame_4d: dict[str, Any],
        pts_world: np.ndarray,
        T_world_from_optical: np.ndarray | None,
        K: np.ndarray,
        img_w: int,
        img_h: int,
    ) -> dict[str, Any]:
        """就地融合 frame_4d 中的各物块位姿，并返回供调试图绘制的投影点信息。"""
        debug_info: dict[str, Any] = {
            'bg_uv': np.empty((0, 2), dtype=np.float32),
            'bg_z': np.empty((0,), dtype=np.float32),
            'inlier_uv': [],
            'fused_count': 0,
        }
        if not self.cfg.enabled or T_world_from_optical is None or pts_world.shape[0] == 0:
            return debug_info

        pts_w_vis, u_vis, v_vis, z_opt_vis = self.project_points(
            pts_world, T_world_from_optical, K, img_w, img_h
        )
        if pts_w_vis.shape[0] == 0:
            return debug_info

        # 供调试图绘制的背景雷达投影点（轻量下采样至 <=2500 点，保持画面清爽）
        if self.cfg.draw_debug_points:
            step = max(1, pts_w_vis.shape[0] // 2500)
            debug_info['bg_uv'] = np.stack([u_vis[::step], v_vis[::step]], axis=1)
            debug_info['bg_z'] = z_opt_vis[::step]

        cam_pos_w = np.asarray(T_world_from_optical[:3, 3], dtype=np.float64)
        blocks = frame_4d.get('blocks_4d_pose') or []

        for blk in blocks:
            box = blk.get('bbox_xyxy') or []
            edge_m = float(blk.get('edge_m') or 0.35)
            est = self.estimate_block_from_frustum(
                box, edge_m, pts_w_vis, u_vis, v_vis, z_opt_vis, cam_pos_w
            )
            if est is None:
                continue

            if self.cfg.draw_debug_points and est.uv_inliers.shape[0] > 0:
                debug_info['inlier_uv'].append(est.uv_inliers)

            p4 = blk.get('pose_4d') or {}
            comps = blk.get('components') or {}
            cx, cy, cz = p4.get('x_m'), p4.get('y_m'), p4.get('z_m')
            cyaw = p4.get('yaw_rad')
            cam_xy_valid = (cx is not None and cy is not None)
            cam_z_valid = (cz is not None)
            cam_yaw_valid = (cyaw is not None)

            # 一致性防误融门控：若视觉和雷达位置相差过大（例如前方柱子遮挡），跳过融合
            if cam_xy_valid:
                mismatch = math.hypot(est.x_m - float(cx), est.y_m - float(cy))
                max_allow = max(self.cfg.max_mismatch_m, 0.25 * est.distance_m)
                if mismatch > max_allow:
                    blk['lidar_fusion'] = {
                        'used': False,
                        'reason': f'mismatch_{mismatch:.2f}m',
                        'lidar_pts': est.num_points,
                        'lidar_dist_m': round(est.distance_m, 3),
                    }
                    continue

            w_lid = self.compute_lidar_weight(est.distance_m, cam_valid=cam_xy_valid)
            if w_lid <= 1e-4:
                blk['lidar_fusion'] = {
                    'used': False,
                    'reason': 'near_camera_only',
                    'w_lidar': 0.0,
                    'lidar_pts': est.num_points,
                    'lidar_dist_m': round(est.distance_m, 3),
                }
                continue
            w_cam = 1.0 - w_lid

            # 1. 融合 X / Y
            if cam_xy_valid:
                fx = w_cam * float(cx) + w_lid * est.x_m
                fy = w_cam * float(cy) + w_lid * est.y_m
            else:
                fx, fy = est.x_m, est.y_m

            # 2. 融合 Z（相机 Z 有效时软融合，无效时雷达补齐）
            if cam_z_valid:
                fz = w_cam * float(cz) + w_lid * est.z_m
            else:
                fz = est.z_m

            # 3. 融合 Yaw（在 90° 周期流形上加权，防 ±45° 跳变）
            fyaw: float | None
            if cam_yaw_valid and est.yaw_valid and est.yaw_rad is not None:
                dyaw = wrap_yaw_90(est.yaw_rad - float(cyaw))
                fyaw = wrap_yaw_90(float(cyaw) + w_lid * dyaw)
            elif (not cam_yaw_valid) and est.yaw_valid and est.yaw_rad is not None:
                fyaw = wrap_yaw_90(est.yaw_rad)
            elif cam_yaw_valid:
                fyaw = float(cyaw)
            else:
                fyaw = None

            # 回写 pose_4d 与分量状态
            p4['x_m'] = round(fx, 4)
            p4['y_m'] = round(fy, 4)
            p4['z_m'] = round(fz, 4)
            if fyaw is not None:
                p4['yaw_rad'] = round(fyaw, 5)
                p4['yaw_deg'] = round(math.degrees(fyaw), 2)
            blk['pose_4d'] = p4
            blk['distance_m'] = round(est.distance_m, 3)

            src_tag = 'LIDAR_ONLY' if w_lid >= 0.99 else 'LIDAR_CAM_FUSED'
            src_zh = '激光雷达视锥' if w_lid >= 0.99 else f'雷达相机融合({int(round(w_lid * 100))}%雷达)'
            for k_comp, val in (('x', fx), ('y', fy), ('z', fz)):
                if k_comp in comps and isinstance(comps[k_comp], dict):
                    comps[k_comp]['clear'] = True
                    comps[k_comp]['value'] = round(val, 4)
                    comps[k_comp]['source'] = src_tag
                    comps[k_comp]['source_zh'] = src_zh
                    comps[k_comp]['unclear_reason_code'] = None
                    comps[k_comp]['unclear_reason_zh'] = None
            if fyaw is not None and 'yaw' in comps and isinstance(comps['yaw'], dict):
                comps['yaw']['clear'] = True
                comps['yaw']['value'] = round(math.degrees(fyaw), 2)
                if est.yaw_valid:
                    comps['yaw']['source'] = src_tag
                    comps['yaw']['source_zh'] = src_zh
                comps['yaw']['unclear_reason_code'] = None
                comps['yaw']['unclear_reason_zh'] = None

            # 若原本是 FAR_DETECT_ONLY / UNCLEAR_4D / PARTIAL_4D，被雷达补全后升级整体状态
            old_state = str(blk.get('overall_pose_state', 'UNCLEAR_4D'))
            if old_state in ('FAR_DETECT_ONLY', 'UNCLEAR_4D', 'PARTIAL_4D'):
                if fyaw is not None:
                    blk['overall_pose_state'] = 'SINGLE_PLANE_4D'
                    blk['overall_pose_summary_zh'] = f'雷达融合4D({int(round(w_lid * 100))}%雷达)'
                    blk['clear_components'] = ['x', 'y', 'z', 'yaw']
                    blk['unclear_components'] = []
                else:
                    blk['overall_pose_state'] = 'PARTIAL_4D'
                    blk['overall_pose_summary_zh'] = '雷达3D中心(无Yaw)'
                    blk['clear_components'] = ['x', 'y', 'z']
                    blk['unclear_components'] = ['yaw']

            blk['lidar_fusion'] = {
                'used': True,
                'w_lidar': round(w_lid, 3),
                'lidar_pts': est.num_points,
                'lidar_dist_m': round(est.distance_m, 3),
                'lidar_res_mm': round(est.residual_m * 1000.0, 1),
                'lidar_xyz': [round(est.x_m, 4), round(est.y_m, 4), round(est.z_m, 4)],
                'cam_xyz': (
                    [round(float(cx), 4), round(float(cy), 4), round(float(cz), 4)]
                    if (cam_xy_valid and cam_z_valid)
                    else None
                ),
            }
            debug_info['fused_count'] += 1

        # 同步刷新 summary 统计
        summary = frame_4d.get('summary')
        if isinstance(summary, dict) and debug_info['fused_count'] > 0:
            summary['clear_4d'] = sum(1 for b in blocks if b.get('overall_pose_state') == 'CLEAR_4D')
            summary['single_plane_4d'] = sum(1 for b in blocks if b.get('overall_pose_state') == 'SINGLE_PLANE_4D')
            summary['partial_4d'] = sum(1 for b in blocks if b.get('overall_pose_state') == 'PARTIAL_4D')
            summary['unclear_4d'] = sum(1 for b in blocks if b.get('overall_pose_state') == 'UNCLEAR_4D')
            summary['far_detect_only'] = sum(1 for b in blocks if b.get('overall_pose_state') == 'FAR_DETECT_ONLY')
            summary['lidar_fused'] = debug_info['fused_count']

        return debug_info
