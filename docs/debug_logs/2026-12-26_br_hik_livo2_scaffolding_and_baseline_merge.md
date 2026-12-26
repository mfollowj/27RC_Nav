# 2026-12-26 海康满血版 FAST-LIVO2 架子、稳定性修复与基线合并记录

- **日期**：2026-12-26
- **目标平台**：真机导航栈（Ubuntu 22.04，ROS 2 Humble，Livox Mid-360 + 海康 MV-CS016-10UC 预留 + RealSense D435i）
- **合并基线**：`origin/main` `1c77bfc`（LIO/视觉 CPU 优化 + LiDAR-RGB 视锥融合）
- **涉及模块**：`config/*hik*.yaml`、`robot/launch/real_mapping.launch.py`、`robot/launch/real_relocalization.launch.py`、`robot/start_robot.sh`、`robot/patches/README.md`、`third_party/fast_livo/`

---

## 1. 背景与目标

1. 为后续接入 **海康 MV-CS016-10UC**（1440×1080 全局快门、USB3.0）与 **STM32 硬件同步触发板** 提前完成满血版 FAST-LIVO2（LiDAR + IMU + Camera）的软件架子与源码稳定性修复；
2. 保持 **零侵入默认兼容**：不改动真机与仿真共用的 `config/livo_mid360.yaml`、`config/camera_pinhole.yaml`，也不覆盖 D435i 的 `robot/config/camera_mount.yaml`；默认 `img_en:=0` 继续稳定运行现有纯 LIO 与全部仿真；
3. 将本地未提交的海康满血版改动与远端基线 `1c77bfc`（CPU 优化 + LiDAR-RGB 视锥融合 + `2026-12-19` 排障记录）完整合流，确保双方所有稳定性与性能优化均无丢失。

---

## 2. 海康满血版软件架子与入口改造

### 2.1 新增海康专用配置（标定后直接填入）
- [`config/camera_pinhole_hik.yaml`](../../config/camera_pinhole_hik.yaml)：按 `1440×1080`、`scale: 0.5`（工作分辨率 `720×540`）建立内参/畸变模板；标定完成后直接填入原生分辨率下的 `fx/fy/cx/cy/d0..d3`（无需手动乘 `0.5`，vikit `PinholeCamera` 会自动按 `scale` 缩放）。
- [`config/livo_mid360_hik.yaml`](../../config/livo_mid360_hik.yaml)：仅在 `img_en=1` 时叠加加载的视觉层配置，包含：
  - `common.img_topic`（默认 `/hik_camera/image_raw`）与 `common.img_en: 1`；
  - `extrin_calib.Rcl / Pcl`（原始 `livox_frame` → 海康光学系；倒装雷达无需手动折算，`vio.cpp` 自动处理 `Rci = Rcl * extR^T`）；
  - `time_offset.img_time_offset` 与 `exposure_time_init`；
  - 全局快门 `vio.*` 参数；
  - 默认开启 `local_map.map_sliding_en: true`（`half_map_size: 100`、`voxel_size: 0.2 m` 对应车体周围 `±20 m` 立方体，完整覆盖 `12 m × 12 m` 比赛场地并防长时内存增长）。

### 2.2 真机启动开关接入
- [`robot/launch/real_mapping.launch.py`](../../robot/launch/real_mapping.launch.py) 与 [`robot/launch/real_relocalization.launch.py`](../../robot/launch/real_relocalization.launch.py)：
  - 通过 `OpaqueFunction` 动态装配 `fastlivo_mapping` 参数栈，新增 `img_en`（默认 `false`，兼容 `0/1` 与 `true/false` 并在内部转为 `int` 传给 C++）、`img_topic`、`hik_config`、`camera_config`（留空按 `img_en` 自动切换 `camera_pinhole_hik.yaml` 或 `camera_pinhole.yaml`）、`map_sliding`；
  - 当 `img_en=1` 且 `pcd_save=true` 时打印提示：保存的 `all_raw_points.pcd` 仅含相机视场内 RGB 点云，建全场 360° 先验图/代价地图仍应使用 `img_en:=0`。
- [`robot/start_robot.sh`](../../robot/start_robot.sh)：
  - 支持环境变量 `IMG_EN=0|1`、`IMG_TOPIC`、`HIK_CONFIG`、`CAMERA_CONFIG`、`MAP_SLIDING`；
  - `IMG_EN=1` 时在启动 `fastlivo_mapping` 前先等待 `IMG_TOPIC` 有图像数据，避免无图空跑。

---

## 3. `third_party/fast_livo` 视觉管线、跳帧与滑窗修复

同步记录在 [`robot/patches/README.md`](../../robot/patches/README.md) 第 8 节，核心改动覆盖 5 个文件：

1. **IMU 跳变后安全同步恢复**（[`IMU_Processing.h`](../../third_party/fast_livo/include/IMU_Processing.h)、[`IMU_Processing.cpp`](../../third_party/fast_livo/src/IMU_Processing.cpp)、[`LIVMapper.cpp`](../../third_party/fast_livo/src/LIVMapper.cpp)）：
   - 新增 `ImuProcess::syncAfterJump(start_timestamp, lastimu)`：重置 `last_prop_end_time`、`last_imu`、`angvel_last`，清空残留 `IMUpose` 与 `pcl_wait_proc`，同时保留已收敛的重力方向与 IMU 零偏初始化；
   - `LIVMapper::imu_cbk()` 触发 `> 0.2 s` 跳变时，一并清空 `imu_buffer`、`lid_raw_data_buffer`、`lid_header_time_buffer`、`img_buffer`、`img_time_buffer`（及 `prop_imu_buffer`），复位 `lidar_pushed`、`LidarMeasures` 与 `last_timestamp_img`，并以当前帧作为新锚点调用 `syncAfterJump()`；
   - `standard_pcl_cbk()` 与 `livox_pcl_cbk()` 在雷达时间戳回绕时同步清空 `lid_header_time_buffer` 并重置 `lidar_pushed = false`、`LidarMeasures.lio_vio_flg = WAIT`（`standard_pcl_cbk` 同时补上空点云保护）。
2. **VIO 视觉特征图同步滑窗与空图保护**（[`vio.h`](../../third_party/fast_livo/include/vio.h)、[`vio.cpp`](../../third_party/fast_livo/src/vio.cpp)、[`LIVMapper.cpp`](../../third_party/fast_livo/src/LIVMapper.cpp)）：
   - 新增 `VIOManager::mapSliding(position, half_map_m, sliding_thresh)`，在 `handleLIO()` 执行 `voxelmap_manager->mapSliding()` 且 `img_en=1` 时按相同物理立方体范围裁剪 `feat_map` 并刷新视觉子图缓存，防止长时间运行内存无界增长；
   - `VIOManager::processFrame()` 在 `cv::resize` 前增加空图直接返回保护，并统一 resize 到目标 `(width, height)`。
3. **VIO 实时里程计输出与图像回调安全修复**（[`LIVMapper.cpp`](../../third_party/fast_livo/src/LIVMapper.cpp)）：
   - `handleVIO()` 修复 `pcl_w_wait_pub` 判空顺序，并在 `vio_manager->processFrame()` 后立即更新 `euler_cur` / `geoQuat` 并调用 `publish_odometry(pubOdomAftMapped)`；
   - `getImageFromMsg()` 由 `cv_bridge::toCvShare`（存在悬空指针 use-after-free 风险）改为带 `try/catch` 的 `cv_bridge::toCvCopy(..., "bgr8")`；
   - `img_cbk()` 去掉多余的整帧 `sensor_msgs::msg::Image` 拷贝，仅在 `last_timestamp_img > 0.0` 时执行帧间隔/回绕检查，增加空图过滤与 `kMaxImgBuffer = 60` 上限（防雷达/相机失步时图像队列爆内存）；
   - `publish_frame_world()` 增加 `flushed_wait_pub` 标志，修复 `img_en=1` 且相机视场无有效点（如近距贴墙）时 `pcl_wait_pub` 无法清空的内存泄漏；
   - `publish_odometry()` 将 `static tf2_ros::TransformBroadcaster` 改为单次初始化 `if (!br)`，消除每帧重复创建广播器开销。

---

## 4. 与远端基线 `1c77bfc` 合并处理明细

本地开发起始于 `a89675e`，与远端 `origin/main`（`1c77bfc`）存在 2 个重叠文件，逐一核对合并如下：

| 重叠文件 | 双方改动内容 | 合并策略与结果 |
| --- | --- | --- |
| [`third_party/fast_livo/src/LIVMapper.cpp`](../../third_party/fast_livo/src/LIVMapper.cpp) | **远端 `1c77bfc`**：`publish_path()` 无订阅直接返回 / `5 cm` 位移门限 / `1200` 点滚动上限 / 静止 `1 Hz` 节流；`livox_pcl_cbk()` 逐帧日志降 `RCLCPP_DEBUG`；`lid_header_time_buffer.clear()`。<br>**本地海康分支**：`handleVIO()` 实时发 odom/TF、`handleLIO()` 联动 `vio_manager->mapSliding()`、`getImageFromMsg()` `toCvCopy`、`img_cbk()` 60 帧上限、`imu_cbk()` 跳变全量复位、`lidar loop back` 复位 `lidar_pushed`/`lio_vio_flg`、`publish_frame_world()` `flushed_wait_pub`、`publish_odometry()` 单例化 `br`、以及早期版 `publish_path()` 3000/1000 限长。 | **完整保留双方所有有效修复**：`standard_pcl_cbk`/`livox_pcl_cbk` 同时保留 `RCLCPP_DEBUG`、`lid_header_time_buffer.clear()` 与 `lidar_pushed`/`lio_vio_flg` 复位；`publish_path()` 采用 `1c77bfc` 更优的无订阅返回 + `5 cm` 门限 + `1200` 点上限 + `1 Hz` 节流实现；并同步更新 `robot/patches/README.md`。 |
| [`src/rc_tower_vision/rc_tower_vision/tower_vision_node.py`](../../src/rc_tower_vision/rc_tower_vision/tower_vision_node.py) | **本地工作区残留**（修改时间 `2026-12-17`）：仅包含 D435i USB 断线自动重连（`_PipelineCls`、`reconnect_timeout_s`、`reconnect_interval_s`）。<br>**远端 `1c77bfc`**：已完整包含同一套 D435i 自动重连代码，并新增 `max_fps` 推理节流、按订阅者按需发布原始图像、运动门控前置以及 `lidar_fusion.py` 视锥融合。 | 逐行 diff 验证 `1c77bfc` 为本地版本的**严格超集**，直接保留 `1c77bfc` 版本，无任何功能回退。 |

---

## 5. 编译与校验结果

1. **C++ 重编安装**：
   ```bash
   JOBS=2 ./third_party/build_deps.sh fast_livo
   ```
   - 结果：`Finished <<< fast_livo [46.0s]`，`Summary: 1 package finished [46.3s]`，退出码 `0`，产物安装至 `third_party/install`。
2. **语法与配置校验**：
   - `bash -n robot/start_robot.sh`：通过；
   - `python3 -m py_compile`（`real_mapping.launch.py`、`real_relocalization.launch.py`、`tower_vision_node.py`、`lidar_fusion.py`）：全部通过；
   - `yaml.safe_load`（`camera_pinhole_hik.yaml`、`livo_mid360_hik.yaml`、`camera_pinhole.yaml`、`livo_mid360.yaml`、`tower_vision.yaml`）：全部通过。
3. **Launch 参数装配与实跑冒烟**：
   - `LaunchContext` 装配校验覆盖 `real_mapping.launch.py` 与 `real_relocalization.launch.py` 在 `img_en:=0`、`img_en:=1` 及 `map_sliding:=false` 下的参数栈，全部通过；
   - 在 `ROS_DOMAIN_ID=98` 下对重编后的 `fastlivo_mapping` 进行 `real_mapping.launch.py` 实跑冒烟：
     - `img_en:=1 img_topic:=/test/hik_raw`：正确加载 `livo_mid360_hik.yaml` + `camera_pinhole_hik.yaml`，输出 `intrinsic: 870.000000, 870.000000, 360.000000, 270.000000`、`width: 720, height: 540, scale: 0.500000`，SIGINT 正常退出；
     - `img_en:=0`：正确加载原 `camera_pinhole.yaml`（`hik_overlay=off`），输出 `intrinsic: 646.784720, 646.657750, 313.456795, 261.399612`、`width: 640, height: 512, scale: 0.500000`，SIGINT 正常退出。

---

## 6. 标定与硬触发就绪后的上车接入步骤

1. 将海康相机原始 `1440×1080` 内参/畸变填入 [`config/camera_pinhole_hik.yaml`](../../config/camera_pinhole_hik.yaml)；
2. 将 Mid-360 → 海康光学系外参 `Rcl`/`Pcl` 及时间偏置 `img_time_offset`/`exposure_time_init` 填入 [`config/livo_mid360_hik.yaml`](../../config/livo_mid360_hik.yaml)；
3. 确认车机已关闭运行期 NTP step 校时（见 [`2026-12-19` 排障记录](2026-12-19_br_lio_vision_fusion_and_stability.md)），启动海康驱动与 STM32 硬触发（建议 `10~15 Hz`、固定曝光 `<= 5~8 ms`）；
4. 使用任一入口启动满血版 LIVO：
   ```bash
   IMG_EN=1 IMG_TOPIC=/hik_camera/image_raw ./start_robot.sh
   # 或带先验图重定位/导航：
   ./real_reloc.sh img_en:=1 img_topic:=/hik_camera/image_raw
   ./real_nav.sh img_en:=1 img_topic:=/hik_camera/image_raw
   ```
