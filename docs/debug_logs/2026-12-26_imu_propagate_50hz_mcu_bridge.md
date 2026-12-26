# 2026-12-26 FAST-LIVO2 200 Hz IMU 递推与 `mcu_bridge` 50 Hz 串口协调及熔断保护记录

- **日期**：2026-12-26
- **目标平台**：真机导航栈（Ubuntu 22.04，ROS 2 Humble，Livox Mid-360 15 Hz 点云 + 200 Hz IMU + CH340 115200 bps 串口）
- **基线提交**：`a2aa675`（海康满血版 FAST-LIVO2 架子、跳变恢复与基线合并）
- **涉及模块**：`config/livo_mid360.yaml`、`third_party/fast_livo/`、`robot/patches/README.md`、`src/mcu_bridge/`

---

## 1. 背景与问题

1. **原有链路存在 15 Hz 台阶**：`mcu_bridge` 默认已按 `publish_rate_hz: 50.0`（20 ms 周期）向单片机发送当前位姿帧 `0x01`，但其订阅的 `/aft_mapped_to_init` 仅在每帧 LiDAR EKF 更新后发布（Mid-360 15 Hz，约 66.7 ms 间隔），导致串口线上连续 3~4 帧重复同一位姿，高速平移或自旋时 MCU 位置/航向闭环出现明显台阶与滞后。
2. **上游 `imu_rate_odom` 直接开启存在安全隐患**：FAST-LIVO2 上游自带的 `/LIVO2/imu_propagate` 存在以下风险：
   - `header.frame_id` 写死为 `"world"` 且未填 `child_frame_id`，与本仓库 `/aft_mapped_to_init`（`odom` → `base_link`）不一致；
   - `handleLIO()` / `handleVIO()` 写 `latest_ekf_state`、`latest_ekf_time`、`state_update_flg` 时未加 `mtx_buffer_imu_prop` 锁，且 `latest_ekf_time` 未初始化；
   - IMU 跳变复位（`> 0.2 s`）或重定位重建体素地图后未阻断盲推；
   - 缺少 EKF 新鲜度门控与单步 `dt` 合理性检查：一旦 LiDAR 断流/卡顿，纯 IMU 二次积分会在几百毫秒内迅速漂飞；同时 `prop_imu_buffer` 在 EKF 停更时会无界增长。

---

## 2. 50 Hz 串口带宽评估与总体方案

### 2.1 串口带宽核算（115200 bps, 8N1）

| 帧类型 | 单帧长度 | 发送频率 | 字节率 | 线缆占用带宽（10 bit/B） | 单帧传输耗时 |
| --- | --- | --- | --- | --- | --- |
| 当前位姿 `0x01`（`7E 01 0C x y yaw 21`） | 16 B | 50 Hz | 800 B/s | 8,000 bps | 1.39 ms |
| 目标位姿 `0x02`（`7E 02 0C x y yaw 21`） | 16 B | 10 Hz | 160 B/s | 1,600 bps | 1.39 ms |
| **合计** | — | — | **960 B/s** | **9,600 bps（占用 8.3%）** | — |

维持 `publish_rate_hz: 50.0` 不变即可在 115200 bps 下保留 > 90% 带宽裕量、零串口排队风险，同时将下发给 MCU 的位置刷新粒度由 66.7 ms（15 Hz）细化至 20 ms（50 Hz）。

### 2.2 双端协同方案

```text
Livox Mid-360 (15 Hz LiDAR + 200 Hz IMU)
  └─ FAST-LIVO2 (uav.imu_rate_odom=true)
       ├─ /aft_mapped_to_init (15 Hz, EKF 主健康锚点, odom -> base_link)
       └─ /LIVO2/imu_propagate (200 Hz, EKF 锚定 IMU 递推, odom -> base_link)
            └─ mcu_bridge (50 Hz 协调 + 偏差拦截 + EKF 断流熔断)
                 ├─ 串口 0x01 (50 Hz 平滑当前位姿)
                 └─ /mcu_bridge/status (实时输出 src=imu_prop|lio|tf|none)
```

- **向后兼容**：若下游节点未开启 `uav.imu_rate_odom`（无 `/LIVO2/imu_propagate` 发布）或配置中将 `imu_odom_topic` 留空，则 `mcu_bridge` 自动静默回退至 `/aft_mapped_to_init`（`src=lio`），不刷告警、不破坏旧链路。

---

## 3. 改动文件明细

| 文件 | 改动要点 |
| --- | --- |
| [`config/livo_mid360.yaml`](../../config/livo_mid360.yaml) | 将 `uav.imu_rate_odom` 设为 `true`，开启 200 Hz `/LIVO2/imu_propagate`。 |
| [`third_party/fast_livo/include/LIVMapper.h`](../../third_party/fast_livo/include/LIVMapper.h) | 初始化 `latest_ekf_time = 0.0`；新增 `imu_prop_need_ekf_` 与成员化 `last_t_from_lidar_end_time_`。 |
| [`third_party/fast_livo/src/LIVMapper.cpp`](../../third_party/fast_livo/src/LIVMapper.cpp) | 加固 `imu_prop_callback()`、`imu_cbk()`、`handleLIO()`、`handleVIO()` 与 `prop_imu_once()`（详见第 4 节）。 |
| [`robot/patches/README.md`](../../robot/patches/README.md) | 新增第 9 节记录本次 FAST-LIVO2 IMU 递推加固补丁。 |
| [`src/mcu_bridge/config/mcu_bridge.yaml`](../../src/mcu_bridge/config/mcu_bridge.yaml) | 保持 `publish_rate_hz: 50.0`；新增 `imu_odom_topic`、`imu_odom_timeout`、`ekf_fuse_timeout`、`imu_max_pos_diff`、`imu_max_yaw_diff_deg` 及中文注释。 |
| [`src/mcu_bridge/mcu_bridge/position_bridge_node.py`](../../src/mcu_bridge/mcu_bridge/position_bridge_node.py) | 新增 `/LIVO2/imu_propagate` 订阅、`_current_pose()` 四态协调与熔断逻辑、`self.pose_source`（`imu_prop`/`lio`/`tf`/`none`）及 `/mcu_bridge/status` 动态 `src=<pose_source>` 输出。 |
| [`src/mcu_bridge/test/test_pose_coordination.py`](../../src/mcu_bridge/test/test_pose_coordination.py) | 新增协调/回退/偏差拦截/EKF 熔断 4 大场景单元测试。 |

---

## 4. 熔断与多层安全保护机制

### 4.1 FAST-LIVO2 发布侧（源头兜底）

1. **统一帧名**：`imu_prop_odom.header.frame_id = initial_frame`、`child_frame_id = odom_frame`（默认 `odom` → `base_link`）。
2. **跳变/重建阻断盲推**：`imu_cbk()` 触发 `> 0.2 s` 跳变复位或 `handleLIO()` 重定位归零重建地图时，在 `mtx_buffer_imu_prop` 锁内清空 `prop_imu_buffer` 并置 `imu_prop_need_ekf_ = true`、`ekf_finish_once = false`、`state_update_flg = false`、`last_t_from_lidar_end_time_ = 0.0`；直到下一次 `handleLIO()` / `handleVIO()` 完成 EKF 更新才重新放行。
3. **EKF 新鲜度门控**：`ekf_age = stamp2Sec(newest_imu.header.stamp) - latest_ekf_time` 满足 `> 0.35 s` 或 `< -0.5 s` 时，置位 `imu_prop_need_ekf_ = true` 并停止发布 `/LIVO2/imu_propagate`（2 s 节流告警）。
4. **`dt` 异常与有限值保护**：跳过 `dt <= 0.0`；若单步 `dt > 0.2 s`，标记 `imu_prop_need_ekf_ = true` 停止本帧发布并等待新 EKF 更新；对 `IMU_mean_acc_norm` 与递推后的 `pos/vel/quat` 做 `isfinite` 校验。
5. **锁安全与队列上限**：`handleLIO()`、`handleVIO()`、`imu_cbk()`、`imu_prop_callback()` 对全部共享状态统一使用 `std::lock_guard<std::mutex>(mtx_buffer_imu_prop)`，解锁后再 `publish`；限制 `prop_imu_buffer` 上限为 `400` 条（约 2 s @ 200 Hz）。

### 4.2 `mcu_bridge` 消费侧（双保险熔断）

| 参数 | 默认值 | 保护作用 |
| --- | --- | --- |
| `imu_odom_topic` | `/LIVO2/imu_propagate` | 200 Hz IMU 递推话题；留空即关闭，退回纯 `odom_topic`。 |
| `imu_odom_timeout` | `0.15 s` | IMU 递推超时即无缝回退 `/aft_mapped_to_init`（`src=lio`）。 |
| `ekf_fuse_timeout` | `0.35 s` | EKF 主锚点超过此阈值即触发熔断，**严禁继续使用 IMU 递推**（2 s 节流告警）。 |
| `odom_timeout` | `0.50 s` | 主锚点超过此阈值则退出 `lio`，仅按原逻辑尝试 TF 回退（`src=tf`）或停发 `0x01`（`src=none`）。 |
| `imu_max_pos_diff` | `0.50 m` | IMU 递推与最新 LIO 锚点平面距离超限则拦截并回退 `lio`（2 s 节流告警）。 |
| `imu_max_yaw_diff_deg` | `30.0°` | IMU 递推与最新 LIO 锚点航向差（按 `(-π, π]` 归一化）超限则拦截并回退 `lio`。 |

---

## 5. 编译与本地验证结果

1. **编译**：
   - `JOBS=2 ./third_party/build_deps.sh fast_livo`：`Finished <<< fast_livo [34.4s]`，退出码 `0`；
   - `source env.sh && colcon build --symlink-install --base-paths src --packages-select mcu_bridge`：`Finished <<< mcu_bridge [0.64s]`，退出码 `0`。
2. **YAML / 语法 / 单元测试**：
   - `yaml.safe_load`（`config/livo_mid360.yaml`、`src/mcu_bridge/config/mcu_bridge.yaml`）与 `py_compile` 全部通过；
   - `python3 src/mcu_bridge/test/test_frame.py`：9/9 `ALL PASS`；
   - `python3 src/mcu_bridge/test/test_pose_coordination.py`：4/4 场景（正常协调含 `±π` 跨界、无 IMU/关闭/超时向后兼容回退、平面距离与航向偏差超限拦截与限流、EKF 超时/断流熔断与 TF/None 回退）`ALL PASS`。
3. **ROS 2 隔离域实跑冒烟（`RC_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1`）**：
   - `real_mapping.launch.py`：`ros2 param get /laserMapping uav.imu_rate_odom` 返回 `True`，`initial_frame_id=odom`、`odom_frame_id=base_link`，`/LIVO2/imu_propagate` 发布者正常就绪；
   - `mcu_bridge.launch.py dry_run:=true`：8 项参数全部按 `mcu_bridge.yaml` 正确加载；动态注入测试数据验证 `/mcu_bridge/status` 完整经历 `src=none` → `src=lio` → `src=imu_prop` → 偏差 1.0 m 触发告警回退 `src=lio` → EKF 停更 0.36 s 触发 `EKF 熔断` 告警并在 0.50 s 后停发 `0x01`（`src=none`），`LIVE COORDINATION SMOKE: ALL PASS`。

---

## 6. TR 实机部署与实测验收

- **目标机**：TR 小电脑（`/home/rc/SCU27RC_Nav`，`ROS_DOMAIN_ID=42`，systemd 服务 `robocon-position.service`）。
- **本机配置保护与备份**：
  - 同步前先将 `robot/config/lidar_mount.yaml`、`robot/config/mid360_config.json`、`config/livo_mid360.yaml`、`src/mcu_bridge/config/mcu_bridge.yaml`、`robot/start_robot.sh`、`Nav/real/start_robot.sh` 完整备份至 `/tmp/tr_cfg_backup_20261226/`；
  - 增量同步 `third_party/fast_livo/`（`IMU_Processing.{h,cpp}`、`LIVMapper.{h,cpp}`、`vio.{h,cpp}`）、`src/mcu_bridge/`（代码、配置与单测）、`config/livo_mid360.yaml`、`config/*hik*.yaml`、`robot/launch/real_{mapping,relocalization}.launch.py` 与 `robot/patches/README.md`；
  - 严格保留 TR 本机 `robot/config/lidar_mount.yaml`（正装 `mount_rpy_deg: [0.0, 0.0, 0.0]`）、`robot/config/mid360_config.json` 与 `robot/start_robot.sh`（默认串口 `MCU_PORT=/dev/ttyUSB0`）。
- **停服编译与单测**：
  - 停止 `robocon-position.service` 并确认雷达/LIO/串口进程全部退出后执行编译：
    - `JOBS=2 ./third_party/build_deps.sh fast_livo`：`Finished <<< fast_livo [46.3s]`；
    - `colcon build --executor sequential --base-paths src --build-base build --install-base install --packages-select mcu_bridge`：`Finished <<< mcu_bridge [0.60s]`（与 TR 原有非 symlink 安装布局一致）；
  - TR 本机单测：`test_frame.py`（9/9）与 `test_pose_coordination.py`（4/4）均 `ALL PASS`。
- **重启服务与实机验收结果**（重启后顺带清理了僵死的 `ros2 daemon`，避免 `wait_topic` 误超时）：
  - **服务状态**：`systemctl is-active robocon-position.service` → `active`；
  - **`/LIVO2/imu_propagate`**：`frame_id='odom'`、`child_frame_id='base_link'`，4 s 实测 **188.2 Hz**（754 帧），静止位姿 `(-0.0007, -0.0001, -0.0054)`、`q.w=1.0000`、`yaw=-0.10°`；
  - **`/aft_mapped_to_init`**：`frame_id='odom'`、`child_frame_id='base_link'`，4 s 实测 **15.1 Hz**（60 帧），静止位姿 `(-0.0011, 0.0005, -0.0053)`、`q.w=1.0000`、`yaw=-0.08°`（重力对齐 `Gravity: 0.1187 0.0237 -9.8093`，无幽灵 yaw）；
  - **`/mcu_bridge/status`**：连续 4 秒每秒严格增加 50 帧（`frames=1400 → 1450 → 1500 → 1550`，即 50.0 Hz），`src=imu_prop`、`port_open=True`、`write_errors=0`、`open_errors=0`，`wire cur=(-0.00, -0.00, -0.0° ~ -0.1°)`，`/tmp/robot_mcu.log` 无告警或报错；
  - **资源占用**：`fastlivo_mapping` ~93.3% CPU / 205 MB RSS、`mcu_bridge_node` ~14.2% CPU / 60 MB RSS、`livox_ros_driver2` ~8.0% CPU / 36 MB RSS；
  - **配置复核**：TR 本地 `robot/config/lidar_mount.yaml` 仍为 `mount_rpy_deg: [0.0, 0.0, 0.0]`。

---

## 7. BR 白雷神实机部署与实测验收

- **目标机**：BR 白雷神（`/home/ubuntu/SCU27RC_Nav`，`ROS_DOMAIN_ID=43`，systemd 服务 `scu27rc-nav.service` + `scu27rc-vision.service`）。
- **本机配置保护与备份**：
  - 同步前将 `robot/config/lidar_mount.yaml`、`robot/config/mid360_config.json`、`robot/config/camera_mount.yaml`、`config/camera_pinhole.yaml`、`config/livo_mid360.yaml`、`robot/start_robot.sh`、`src/mcu_bridge/config/mcu_bridge.yaml` 完整备份至 `/tmp/br_cfg_backup_20261226/`；
  - 增量同步 `third_party/fast_livo/`（`IMU_Processing.{h,cpp}`、`LIVMapper.{h,cpp}`、`vio.{h,cpp}`）、`src/mcu_bridge/`（代码、配置与单测）、`config/*hik*.yaml`、`robot/launch/real_{mapping,relocalization}.launch.py`、`robot/start_robot.sh`（与 BR 原 `MCU_PORT` 一致）与 `robot/patches/README.md`；
  - 仅在 BR 本地 `config/livo_mid360.yaml` 上将 `uav.imu_rate_odom` 改为 `true`，完整保留 BR 的 `2026-12-17` D435i `Rcl/Pcl` 外参；严格保留未改动 `robot/config/lidar_mount.yaml`（`[0.0, 0.0, 0.0]`）、`robot/config/mid360_config.json`（`192.168.1.101`）、`robot/config/camera_mount.yaml` 与 `config/camera_pinhole.yaml`（与备份 `diff` 全空）。
- **停服编译与单测**：
  - 停止 `scu27rc-vision` 与 `scu27rc-nav` 并确认全部相关进程退出后编译：
    - `JOBS=2 ./third_party/build_deps.sh fast_livo`：`Finished <<< fast_livo [51.2s]`；
    - `colcon build --executor sequential --base-paths src --build-base build --install-base install --packages-select mcu_bridge`：`Finished <<< mcu_bridge [0.67s]`；
  - BR 本机单测：`test_frame.py`（9/9）与 `test_pose_coordination.py`（4/4）均 `ALL PASS`。
- **重启服务与实机验收结果（`ROS_DOMAIN_ID=43`）**：
  - **服务状态**：`scu27rc-nav` = `active`，`scu27rc-vision` = `active`；
  - **`/LIVO2/imu_propagate`**：`frame_id='odom'`、`child_frame_id='base_link'`，4 s 实测 **159.6 Hz**（639 帧，视觉节点并发运行下仍 >3 倍于 50 Hz 发送频率），静止位姿 `(0.0010, -0.0010, 0.0016)`、`q.w=0.9998`、`yaw=-0.12°`；
  - **`/aft_mapped_to_init`**：`frame_id='odom'`、`child_frame_id='base_link'`，4 s 实测 **15.0 Hz**（60 帧），静止位姿 `(0.0004, -0.0002, 0.0014)`、`q.w=0.9998`、`yaw=-0.04°`（重力对齐 `Gravity: 0.0576 -0.4210 -9.8008`，无幽灵 yaw）；
  - **`/mcu_bridge/status`**：连续 4 秒稳定输出 `src=imu_prop`、`cur=(0.00, 0.00, -0°)`、`wire cur=(0.00, -0.00, -0.1°)`、`write_errors=0`（现场未接 MCU USB 串口，`port_open=False` 属预期）；
  - **进程资源**：`fastlivo_mapping` ~195% CPU / 216 MB RSS、`tower_vision_node` ~35.7% CPU / 977 MB RSS、`mcu_bridge_node` ~23.5% CPU / 63 MB RSS、`livox_ros_driver2` ~14.3% CPU / 36 MB RSS；
  - **配置复核**：`lidar_mount.yaml`（`[0.0, 0.0, 0.0]`）、`mid360_config.json`（`192.168.1.101`）与 `config/livo_mid360.yaml` `2026-12-17` 外参均完好无损。


