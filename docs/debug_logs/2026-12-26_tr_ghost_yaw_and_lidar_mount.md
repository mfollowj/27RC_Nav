# 2026-12-26 TR「幽灵记 yaw」与雷达安装姿态排障记录

- **日期**：2026-12-08 ～ 2026-12-26
- **目标机**：TR 小电脑（`rc`，Ubuntu 22.04，ROS 2 Humble，`ROS_DOMAIN_ID=42`）
- **涉及仓库与配置**：`SCU27RC_Nav`（`robot/config/lidar_mount.yaml`、`third_party/fast_livo/src/LIVMapper.cpp`、`robocon-position.service`）

---

## 1. 问题现象

1. TR 开机运行 `robocon-position.service`（纯 `odom` 里程计模式，未启动先验地图重定位）后，静止状态下 `/mcu_bridge/status` 输出的初始 `yaw` 不为 `0°`，且不同日期/场地数值不同：
   - 2026-12-08：`wire cur = (-0.00, -0.00, -156.2°)`
   - 2026-12-21：`wire cur = (1.22, -0.16, 94.3°)`；原地两次重启分别为 `101.8°`、`99.4°`
   - 2026-12-26：`wire cur = (0.00, 0.00, -18.5°)`
2. 令人困惑的是：在**同一位置**连续重启多次（如 12 月 19 日、12 月 21 日两次重启），开机初始 `yaw` 非常接近，甚至转 90° 后重启一度出现 `5.1°` vs `4.5°` 的巧合，看起来像系统「记住了地图上的某个 yaw 基准」。
3. 同时，`/aft_mapped_to_init` 四元数呈现 `w ≈ 0`、`x² + y² ≈ 1`（例如 `(0.647, 0.763, 0.0002, 0.015)`），表明世界系 Z 轴整体倒扣约 180°。

---

## 2. 排查过程与实验证据

### 2.1 排除地图重定位与历史记忆
- 实查 TR 运行进程，`robocon-position.service` → `robot/start_robot.sh` 启动的是 `real_mapping.launch.py`（`locate_in_prior_map: False`、`pcd_save:=false`），未运行 `relocalization` 或 `reloc_bridge`，且 Mid-360 仅含 6 轴 IMU（无磁力计）。

### 2.2 实测原始 IMU 与翻转后 IMU
- 读取 TR 实时话题发现物理安装与配置相反：
  - 原始 `/livox/imu`：`linear_acceleration = (-0.027, -0.014, +1.002)`（**`z ≈ +1g`，说明 TR 雷达实际为正装**）
  - 经 `imu_mount.py` 翻转后的 `/livox/imu_mount`：`linear_acceleration = (-0.036, +0.015, -0.992)`（被误翻成 **`-1g`**）
- 检查 TR 上的 `/home/rc/SCU27RC_Nav/robot/config/lidar_mount.yaml`，发现配置仍停留在 `mount_rpy_deg: [180.0, 0.0, 0.0]`（按倒装配置）。

### 2.3 同位置对比与公式前向预测（根因实锤）
在 `mount_rpy_deg: [180.0, 0.0, 0.0]` 下采集 50 帧 `/livox/imu_mount` 均值 `(0.001275, 0.009771, -0.994983)`，直接代入 `LIVMapper::gravityAlignment()` 公式 `Eigen::Quaterniond::FromTwoVectors(gz, ez)` 提前预测重启后的四元数与 `yaw`，随后重启 `robocon-position.service` 实测对照：

| 指标 | 公式提前预测 | 实际重启实测 |
| --- | --- | --- |
| 四元数 `x` | `0.9916` | `0.9870` |
| 四元数 `y` | `-0.1294` | `-0.1605` |
| 四元数 `z` | `0.0000` | `0.0008` |
| 四元数 `w` | `0.0050` | `0.0045` |
| 初始 `yaw` | **`-14.9°`** | **`-18.5°`**（偏差 3.6° 对应 `~0.0003g` 噪声） |

---

## 3. 根因分析

定位到 [LIVMapper.cpp](../../third_party/fast_livo/src/LIVMapper.cpp) 中的重力对齐实现（`LIVMapper::gravityAlignment()`）：

```cpp
V3D ez(0, 0, -1), gz(_state.gravity);
Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
```

1. **倒装误配触发近 180° 退化翻转**：TR 实际正装（`+1g`）被 `mount_rpy_deg: [180, 0, 0]` 误翻成 `-1g` 后，`_state.gravity = (gx, gy, +g)` 与 `ez = (0, 0, -1)` 夹角接近 180°。
2. **微倾方位角被放大 2 倍变成「幽灵 yaw」**：`FromTwoVectors(gz, ez)` 会绕水平轴 `gz × ez = (-gy, gx, 0)` 翻转 180°，得到 `q ≈ (cos θ, sin θ, 0, 0)`，对应欧拉角 `yaw = 2θ`、世界系 Z 轴朝下。
3. **为什么同位置重启看起来「记住了基准」**：同一地面 + 固定车体支架微倾使 `(gx, gy)` 方位角基本恒定，故同位置重复开机都会落在相近角度（如 `101.8°` 与 `99.4°`）；但只要换地面或坡度方向改变，角度便会大跳（`-156.2°` → `+100°` → `-18.5°`）。
4. **为什么转 90° 曾出现 `5.1°` vs `4.5°` 的巧合**：当地面坡度与雷达/车架自身安装微倾大小接近时，旋转 90° 使合成水平倾角矢量在车体系内旋转约 45°，经 180° 翻转的 2 倍角公式 `2 × 45° ≈ 90°` 恰好与实际转角重合。

---

## 4. 解决措施与验证结果

### 4.1 修复
将 TR 上 `/home/rc/SCU27RC_Nav/robot/config/lidar_mount.yaml` 修改为正装配置并重启服务：

```yaml
mount_rpy_deg: [0.0, 0.0, 0.0]
```

```bash
sudo systemctl restart robocon-position.service
```

> 注：如果仓库内其他车辆（如 BR）仍为倒装，请在各自目标机按实际 `/livox/imu` 的 `linear_acceleration.z` 符号分别维护 `robot/config/lidar_mount.yaml`（`+1g` 用 `[0, 0, 0]`，`-1g` 用 `[180, 0, 0]`）。

### 4.2 修复后实测
- **刚重启后（`frames=977`）**：
  - `/mcu_bridge/status`：`wire cur=(-0.00, 0.00, 0.2°) | port_open=True write_errors=0`
  - `/aft_mapped_to_init`：`position=(-0.0016, -0.0016, -0.0050)`，`orientation=(-0.0054, -0.0011, 0.0017, 0.99998)`（Z 轴朝上）
- **静止约 2 分钟后复测（`frames=6477`）**：
  - `/mcu_bridge/status`：`wire cur=(-0.00, 0.00, 0.1°) | port_open=True write_errors=0`
  - `/aft_mapped_to_init`：`position=(-0.0020, -0.0014, -0.0054)`，`orientation=(-0.0053, -0.0012, 0.0018, 0.99998)`
- **静止残余 `0.1°~0.2°` 说明**：约 `0.6°` 的 `roll/pitch` 为重力调平反映的真实地面/车架倾角；`0.1°~0.2°` 的静态 `yaw` 属于开机前 30 帧 IMU 零偏估计残差与首帧点云体素地图配准收敛的正常本底，2 分钟内零漂移。

---

## 5. 附带排障备忘

- **`robocon-position.service` 此前未自启的原因**：并非程序崩溃，而是 2026-12-04 21:28:15 曾手动执行过 `sudo systemctl disable --now robocon-position.service`；现已恢复为 `enabled` + `active`。
- **上车/换雷达快速自检命令**：
  ```bash
  source ~/SCU27RC_Nav/env.sh
  ros2 topic echo /livox/imu --once --field linear_acceleration
  ```
  - 若 `z ≈ +1.0`：`mount_rpy_deg` 应设为 `[0.0, 0.0, 0.0]`；
  - 若 `z ≈ -1.0`：`mount_rpy_deg` 应设为 `[180.0, 0.0, 0.0]`；
  - 启动后检查 `/aft_mapped_to_init` 的 `orientation.w` 应接近 `±1.0`（绝对不能接近 `0`）。
