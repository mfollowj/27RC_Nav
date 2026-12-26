# 真机联调问题排查与优化记录（Debug Log）

本文档记录 `27RC_Nav` 真机联调（Livox Mid-360 + RealSense D435i + FAST-LIVO2 + TowerPose V6.0 + `mcu_bridge`）过程中遇到的核心问题、根因定位、修复方案与实测验证结果，供后续比赛与新人排查复用。

> 网页调试端（WebRViz / `ros2_ws_bridge` / 选框导航偏置）相关联调记录见配套仓库 `web_rviz/docs/DEBUG_LOG.md`。

---

## 一、定位与里程计（FAST-LIVO2 / Livox Mid-360）

### 1. IMU 时间戳跳变导致里程计永久停发（死锁）
- **现象**：运行中偶发 `/aft_mapped_to_init` 彻底停发，日志持续打印 `imu time stamp Jumps`。
- **根因**：原版 `third_party/fast_livo/src/LIVMapper.cpp` 在 `imu_cbk()` 检测到 `timestamp > last_timestamp_imu + 0.2` 时直接 `return`，**没有更新 `last_timestamp_imu`**，导致后续所有新 IMU 帧全部满足跳变条件而被永久丢弃，进入死锁。
- **修复**：在 `LIVMapper::imu_cbk()` 触发时间跳变分支时执行 `last_timestamp_imu = timestamp; imu_buffer.clear();`，使 LIO 队列能够重新同步恢复。

### 2. 开机连网后系统时钟硬跳变，里程计凭空甩飞 ~6 m
- **现象**：机器人静止停放，电控收到的串口 `wire cur` 凭空偏移近 6 m（实测 `odom` 漂至 `y = -5.73 m, z = -0.455 m, pitch = +14.4°`，经 `mcu_bridge` 的 `y_sign=-1` 转发为 `y = +5.73 m`）。
- **根因**：车机开机连上热点/公网后，Ubuntu 默认 `systemd-timesyncd` 在运行期两次触发 `Clock change detected`（系统墙钟先回退 `-2.84 s`，30 秒后再前跳 `+2.84 s`）。Livox Mid-360 点云与 IMU 直接使用主机墙钟打戳，导致先连续丢弃 2.84 s IMU（`imu loop back`），再遭遇 2.84 s 大 `dt` 预积分冲击，瞬间把 EKF 状态冲飞。
- **修复**：在车机永久关闭运行期自动网络校时：
  ```bash
  sudo timedatectl set-ntp false
  sudo systemctl disable --now systemd-timesyncd
  ```
- **验证**：重启后确认 `NTP service: inactive`，里程计恢复稳态，不再发生无故甩飞。

### 3. 连续运行 ~40 分钟后 `fastlivo_mapping` OOM 崩溃（`std::bad_alloc`）
- **现象**：雷达建图/定位运行约 40 分钟后进程异常退出，报 `std::bad_alloc`。
- **根因**：默认配置下 `pcd_save_en: true` 会把所有历史点云持续累加到内存 `pcl_wait_save` 中直至耗尽内存。
- **修复**：
  - `robot/launch/real_mapping.launch.py` 将 `pcd_save` 抽为 launch 参数（默认 `true`，保持 `real_map.sh` 存图功能兼容）并启用 `respawn=True, respawn_delay=2.0`。
  - 日常启动脚本 `robot/start_robot.sh` 显式传入 `pcd_save:=false`。

### 4. 长时间运行后串口位置滞后、整机 CPU 飙高（800%+）
- **现象**：运行一段时间后底盘收到的位置明显滞后于实际姿态；实测 `tower_vision_node` 占用 **805% CPU**，`rviz-web-bridge` 在 0 客户端空载时仍占 **91.5% CPU**，`fastlivo_mapping` 占 **142% CPU**，`/aft_mapped_to_init` 3 秒仅收到 4 帧。
- **根因**：
  1. `LIVMapper::publish_path()` 以 15 Hz 无条件向 `nav_msgs/Path` 追加位姿（静止也持续增长，10 分钟近万点），单线程 LIO 主循环与 Python `rclpy` 订阅端都在疯狂序列化/反序列化数 MB 轨迹消息；
  2. `LIVMapper::livox_pcl_cbk()` 每帧打印 2 条 `RCLCPP_INFO`（30 行/秒刷日志）；
  3. `tower_vision_node.py` 在运动门控检查之前就执行全量 CPU YOLO 推理，且未对 RealSense 帧率与 `align.process` 节流，PyTorch 占满 8 核触发热节流并饿死 `fastlivo_mapping` 与 `mcu_bridge`。
- **修复**：
  - `third_party/fast_livo/src/LIVMapper.cpp`：
    - `publish_path()` 增加无订阅者直接返回、`5 cm` 位移门限、`1200` 点滚动上限、静止最多 `1 Hz` 发布；
    - 每帧 `Get LiDAR` / `get point cloud` 日志由 `RCLCPP_INFO` 降为 `RCLCPP_DEBUG`。
  - `src/rc_tower_vision/rc_tower_vision/tower_vision_node.py` & `config/tower_vision.yaml`：
    - `_check_motion_gate()` 前移至 YOLO 推理之前，高速移动/急转直接跳过推理；
    - 在 `align.process(fs)` 之前增加 `max_fps: 4.0` 节流（支持 `ros2 param set` 动态调整），D435i 默认采流改为 `15 FPS`（失败自动回退 30 FPS）；
    - 原始 RGB/Depth 仅在有下游订阅者时打包发布。
  - Systemd 调度隔离（车机）：
    - `scu27rc-nav.service`：`Nice=-5`；
    - `scu27rc-vision.service`：`Nice=10`、`CPUQuota=350%`、`OMP/OPENBLAS/MKL/TORCH_NUM_THREADS=4`。
- **验证结果（BR 实测对比）**：
  - `tower_vision_node` CPU：`805% → ~357%`（受限于 `CPUQuota=350%`）；
  - `rviz-web-bridge` 实时 CPU：`91.5%（0 客户端）→ 9.8%（1 客户端在线）`；
  - 整机空闲 CPU：升至 **56.6%**；
  - `/aft_mapped_to_init`：从 3 秒 4 帧恢复至 **14.94 Hz 满频稳态**，帧龄 `min 1.1 / avg 1.8 / max 6.1 ms`；
  - `/path` 静止发包：降至 `1 Hz`、`len = 1`。

### 5. 【避坑教训】切勿在 `livox_pcl_cbk` 中直接 `pop_front` 丢弃雷达队首帧
- **现象**：曾尝试在 `livox_pcl_cbk()` 中限制 `lid_raw_data_buffer.size() <= 3`（超限 `pop_front()`），结果重启后 16 秒内 `odom` 即发散至数米甚至数百米，日志连续报 `IMU and LiDAR not synced`。
- **根因**：`LIVMapper::sync_packages()` 在 `lidar_pushed == true` 等待 IMU 覆盖当前 scan 期间，**尚未弹出 `lid_raw_data_buffer.front()`**；此时回调线程强行 `pop_front()` 会把正在等待同步的当前帧抽走，导致随后 `sync_packages()` 再多弹一帧，雷达帧与 IMU 队列彻底错位。
- **修复**：立即撤回 `livox_pcl_cbk` / `standard_pcl_cbk` 中的 `pop_front()` 队列截断逻辑，仅保留完全安全的 `/path` 限长与日志降级；实测 CPU 隔离后 LIO 处理时间远小于帧间隔，不会出现队列积压。

---

## 二、视觉感知与多传感器融合（`rc_tower_vision`）

### 6. D435i 机械倒装 180° 导致画面倒置与空间镜像
- **现象**：相机改为倒装后，调试画面上下颠倒，物块在 3D 雷达图中的左右位置与实际镜像。
- **修复**：
  - 在 `tower_vision_node.py` 与 `tower_vision.yaml` 中新增 `rotate_180: true` 参数，同步旋转 RGB/Depth 图像、翻转内参 `K` 的主点 `(cx, cy)` 与 D435i IMU 重力向量 `up_color`；
  - 配合 `camera_mount.yaml` 中与 `rotate_180=true` 正立光学系匹配的 `rcl_pcl` 无标定板实测标定外参（6 场景中位边缘重投影误差 `~1.9 px`）。
- **避坑记录**：曾尝试仅采集 4 个地面物块点反推相机外参修正，因样本数过少且共面导致过拟合（`d_yaw = +9°`、`t_y = -0.44 m`），已回退恢复原 6 场景标定结果。

### 7. D435i 远距离（>3 m）测深漂移导致位姿偏差 15–25 cm
- **现象**：双目立体视觉测距误差随距离平方放大（$\sigma_z \propto d^2$），BR 实测 D435i 在 `2.6 m` 处测距已偏远约 `+14 cm`，在 `4.47 m` 处偏远约 `+25 cm` 且 Z 轴偏低约 `9 cm`。
- **修复**：新增 [`src/rc_tower_vision/rc_tower_vision/lidar_fusion.py`](../../src/rc_tower_vision/rc_tower_vision/lidar_fusion.py)，实现 **LiDAR + RGB-D 距离加权视锥融合**：
  1. 订阅 `/cloud_registered` 维护 `0.75 s` 滑窗去畸变点云，用当前 `T_world_from_optical` 与内参 `K` 投影到收缩 10% 的 YOLO 2D 框内；
  2. 前景深度滑动窗口聚类剔除后方背景墙，做 2D L-Shape/正面拟合，并用面向相机表层内点的**中位数**向内补 `0.5 * edge_m`（自动读取 `LH_shiJue` 的 `edge_m`：Earth `0.35 m` / Sky `0.20 m`，消除极值分位数在噪声下的外偏）；
  3. 自动读取 `d435i_4dpose.yaml` 的实测 D435i 噪声模型 $\sigma_{\text{cam}}(d) = 0.0005 + 0.00235 d^2$，与 Mid-360 的 $\sigma_{\text{lidar}} = 0.020\text{ m}$ 做逆方差软加权：
     - `d <= 1.5 m`：纯用 D435i（规避 29 cm 相机-雷达基线导致的近距视差遮挡）；
     - `1.5 m ~ 2.0 m`：线性缓入无跳变；`2.88 m` 处自然达到 50/50 交叉；`4.5 m` 处雷达占 ~85%；
     - 视觉远距缺失（`FAR_DETECT_ONLY` / `UNCLEAR_4D`）时雷达 `100%` 接管补全；
     - `yaw` 在 $90^\circ$ 周期流形上加权（避免 `±45°` 接缝跳变）；
  4. 在 `/vision/debug_image` 叠加雷达投影点（亮绿色为框内前景聚类点）与 `Lxx%` 权重标签，便于现场肉眼核验对齐，并支持 `ros2 param set /rc_tower_vision lidar_fusion_enabled false` 运行期一键开关对比。
- **验证结果（BR 实测）**：
  - `4.47 m` `earth_red`：雷达命中 137 点、面拟合残差 `7.3 mm`，`w_lidar = 84.9%`，将纯相机 `(4.407, 1.898, 0.024)` 修正至 `(4.197, 1.716, 0.098)`；
  - `2.6 m` 三层堆叠塔：三层雷达拟合残差 `5.4–6.7 mm`，三层中心 X/Y 垂直对齐偏差 `< 2 cm`。

---

## 三、车机部署与运维避坑速查

1. **车机编译 C++ `fast_livo` 防 OOM**：编译前务必先停掉 `scu27rc-vision` 与 `scu27rc-nav`，使用 `JOBS=2 ./third_party/build_deps.sh fast_livo`（耗时约 35 s）；直接 `JOBS=4` 在后台进程满载时易触发 Swap 卡死。
2. **Systemd `SupplementaryGroups` 语法**：多个用户组必须用**空格**分隔（`SupplementaryGroups=video plugdev dialout`），使用逗号会导致服务启动失败。
3. **远程脚本慎用 `pkill -f`**：通过 SSH 单行命令执行 `pkill -f <关键字>` 时容易把当前 SSH 命令行自身匹配并杀掉，应优先使用 `systemctl stop/restart` 或 `fuser -k`。
4. **多车同网段识别**：热点/局域网下 IP 会随 DHCP 变化，始终通过 `ROS_DOMAIN_ID`、`ROBOT_ID`、主机名或 MAC 区分 TR / BR 与开发机，避免跨车误操作。
