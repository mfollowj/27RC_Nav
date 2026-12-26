# 2026-12-26 基于 `LIV_handhold` 思路的 Livox Mid-360 与海康相机 ROS 2 硬件时间同步改造与 BR 实机验收

- **日期**：2026-12-26
- **目标平台**：BR 白雷神（`ubuntu@10.42.0.135`，Ubuntu 22.04，ROS 2 Humble，`RC_DOMAIN_ID=43`，`scu27rc-nav` + `scu27rc-vision`）
- **基线提交**：`a2eeab7`（BR 200 Hz IMU 递推与 50 Hz `mcu_bridge` 验收日志）
- **涉及模块**：
  - 本仓库：[`third_party/livox_ros_driver2/`](../../third_party/livox_ros_driver2/)、[`robot/patches/README.md`](../../robot/patches/README.md)
  - BR 相机工作区：`/home/ubuntu/hik_camera_ws/src/hik_camera_ros2_driver/`

---

## 1. 背景与工作原理

满血版 FAST-LIVO2（`img_en: 1`）要求雷达点云、IMU 与海康工业相机图像处于**同一硬件时钟域**。官方 `LIV_handhold` 采用 **STM32 输出 PPS+GPRMC（喂给 Mid-360 GPS Sync）+ 同步 PWM 脉冲（喂给海康相机 `Line0`/`Line2` 硬件外触发）** 的方案，并通过本地共享内存 `/tmp/timeshare` 把雷达驱动的同步时钟桥接给相机驱动，使两颗传感器无需依赖主机 NTP/PTP 即可在雷达时钟域下实现亚毫秒对齐：

```text
STM32 同步板
  ├─ PPS + GPRMC (RS485/TTL) ──► Mid-360 (time_type=2 GPS Sync)
  │                                └─ livox_ros_driver2 (15 Hz)
  │                                     ├─ /livox/lidar, /livox/imu
  │                                     └─ POSIX mmap + Seqlock 写 /tmp/timeshare (48 B, 0666)
  │
  └─ 10 Hz / 15 Hz PWM 上升沿 ─► 海康 MV-CS016-10UC (TriggerMode=On, Line0/Line2)
                                   └─ hik_camera_ros2_driver (惰性 mmap 读 /tmp/timeshare)
                                        ├─ 推算当前雷达时钟: est = lidar_stamp_ns + (now_mono - host_mono)
                                        ├─ snap 对齐至整触发刻度（消除 ~15 ms USB 传输抖动）
                                        └─ 发布 /hik_camera/image_raw (与 /livox/lidar 同域时间戳)
```

---

## 2. 统一共享内存契约（`/tmp/timeshare`，POSIX `mmap` + Seqlock）

读写两侧共用完全一致的 48 字节 packed ABI（零第三方依赖，`static_assert(sizeof(LivoxTimeShare) == 48)`，文件权限 `0666` 支持多用户/systemd 服务跨进程访问）：

```cpp
#pragma pack(push, 1)
struct LivoxTimeShare {
  uint32_t magic;           // 0x54534852 ("TSHR")
  uint32_t version;         // 1
  uint32_t seq;             // seqlock: 奇数=写入中，偶数=稳定快照
  uint32_t time_type;       // Livox SDK2 time_type (0=NoSync, 1=gPTP/PTP, 2=GPS)
  int64_t  lidar_stamp_ns;  // 最新扫描末点雷达时间戳 (ns，scan_start_ns + max_offset_ns)
  int64_t  scan_start_ns;   // 扫描起始时间戳 (ns，timebase / header.stamp)
  int64_t  host_mono_ns;    // 写入时的 CLOCK_MONOTONIC (ns)，用于跨帧推算与超时熔断
  int64_t  host_wall_ns;    // 写入时的 CLOCK_REALTIME (ns)，用于诊断偏移
};
#pragma pack(pop)
```

- **Seqlock 协议**：写端先原子置奇数 `seq` → `__ATOMIC_RELEASE` 屏障 → 原子写入各字段 → `__ATOMIC_RELEASE` 屏障 → 置偶数 `seq`；读端最多重试 8 次确认前后 `seq` 一致且为偶数，并校验 `magic == 0x54534852`、`version == 1`、`host_mono_ns > 0`。
- **惰性挂载与重建自愈**：相机端支持先于雷达驱动启动（惰性 `tryAttach()`）；若 `/tmp/timeshare` 被删除重建导致 inode 变化，读端在超时/失败时自动比对 `stat` inode 并重新 `mmap`。
- **整数纳秒精确 `snap`**：针对 2026 年 Unix 纳秒时间戳（约 $1.8 \times 10^{18}\text{ ns}$，超出 IEEE-754 `double` 53 bit 精度）及非整除频率（如 15 Hz，$10^9 \bmod 15 \ne 0$），采用纯 64 位整除 `floorDivInt64` + 整数秒内 PPS 对齐子刻度（$k / f_{\text{hz}}$），杜绝浮点舍入误差与 1970 纪元相位漂移。
- **单调性与超时双保护**：若抖动导致 `snapped_ns <= last_published_stamp_ns` 且差值 $\le P/2$，前推 `+period_ns` 防 FAST-LIVO2 `img_cbk` 丢帧；若超过 `timeshare_timeout_s`（默认 1.0 s），限流告警并安全回退 `this->now()`。

---

## 3. 代码改动与参数清单

### 3.1 `third_party/livox_ros_driver2`（本仓库 + BR）

| 文件 | 改动说明 |
| --- | --- |
| [`third_party/livox_ros_driver2/src/comm/timeshare_writer.h`](../../third_party/livox_ros_driver2/src/comm/timeshare_writer.h) | 新增 `LivoxTimeShare` 与 `TimeShareWriter`（`open_or_create`、`fchmod(0666)`、`ftruncate`、`mmap`、Seqlock 写入、析构 `munmap/close`）。 |
| [`third_party/livox_ros_driver2/src/comm/pub_handler.h`](../../third_party/livox_ros_driver2/src/comm/pub_handler.h) / [`.cpp`](../../third_party/livox_ros_driver2/src/comm/pub_handler.cpp) | 在 `OnLivoxLidarPointCloudCallback` 中原子记录 `data->time_type`，提供 `PubHandler::GetTimeType()`。 |
| [`third_party/livox_ros_driver2/src/lddc.h`](../../third_party/livox_ros_driver2/src/lddc.h) / [`.cpp`](../../third_party/livox_ros_driver2/src/lddc.cpp) | 新增 `InitTimeShare()` / `UpdateTimeShare()`；在 `PublishCustomPointcloud()` 与 `PublishPointcloud2()` 发布成功后写入 `scan_start_ns` 与 `lidar_stamp_ns`（`scan_start_ns + max_offset_ns`）。 |
| [`third_party/livox_ros_driver2/src/livox_ros_driver2.cpp`](../../third_party/livox_ros_driver2/src/livox_ros_driver2.cpp) | 声明 ROS 2 参数 `timeshare_enable`（默认 `true`）与 `timeshare_path`（默认 `"/tmp/timeshare"`），启动时打印 `[timeshare] enabled path=...`。 |
| [`robot/patches/README.md`](../../robot/patches/README.md) | 新增 `livox_ros_driver2` `timeshare` 补丁说明与重编命令。 |

### 3.2 BR 相机驱动 `/home/ubuntu/hik_camera_ws/src/hik_camera_ros2_driver`

改造前原文件已完整备份至 BR `/tmp/hik_driver_backup_20261226/`；原有 `config/camera_params.yaml` 与 `launch/hik_camera_launch.py` **完全未改动**，保持自由采图默认行为 100% 向后兼容。

| 文件 | 改动说明 |
| --- | --- |
| `src/timeshare_reader.h` | 新增 `LivoxTimeShare`（与写端同 ABI）、惰性 `TimeShareReader` 及 `computeTimeShareStamp()`（支持 `snap`/`direct`、曝光中点、单调保护、超时回退）。 |
| `src/hik_camera_node.cpp` | 新增外触发配置、`/tmp/timeshare` 读端、采图瞬间取 `CLOCK_MONOTONIC`（在像素转换之前）、外触发无脉冲超时保护（`MV_E_NODATA` / `MV_E_GC_TIMEOUT` 不累加 `fail_count_`、不重启流、5 s 限流提示等待脉冲），以及 `exposure_time` 动态类型兼容（同时接受 YAML 整数 `2500` 与浮点 `5000.0`）。 |
| `config/camera_params_trigger.yaml` | 新增硬触发专用配置：话题 `/hik_camera/image_raw`（对齐 `config/livo_mid360_hik.yaml`）、`trigger_mode: true`、`trigger_source: "Line0"`、`trigger_activation: "RisingEdge"`、`exposure_auto: false`、`exposure_time: 5000.0`、`timeshare_enable: true`、`timeshare_mode: "snap"`、`trigger_hz: 10.0`。 |
| `launch/hik_camera_trigger_launch.py` | 新增硬触发专用 launch，默认加载 `camera_params_trigger.yaml`，支持 CLI 参数覆写 `trigger_source`、`trigger_hz`、`exposure_time`、`camera_topic`、`timeshare_mode`、`timeshare_path`。 |
| `tools/test_timeshare_sync.cpp` | 新增独立 C++14 单测与实时 `/tmp/timeshare` 监视器（支持 `--watch [sec] [path] [hz]`）。 |

**`hik_camera_ros2_driver` 新增 ROS 2 参数表**（全部向后兼容）：

| 参数 | 类型 | 默认值（自由采图） | 硬触发配置值 | 说明 |
| --- | --- | --- | --- | --- |
| `trigger_mode` | bool | `false` | `true` | `true` 开启 `TriggerMode=1` 并关闭内部帧率限速；`false` 显式置 `TriggerMode=0`。 |
| `trigger_source` | string | `"Line0"` | `"Line0"` | 支持 `"Line0"`（`0`）、`"Line2"`（自动设 `LineSelector=2, LineMode=0(Input)` 后选 `2`）、`"Software"`（`7`）。 |
| `trigger_activation` | string | `"RisingEdge"` | `"RisingEdge"` | `"RisingEdge"`（`0`）或 `"FallingEdge"`（`1`）。 |
| `exposure_auto` | bool | `false` | `false` | `false` 关闭自动曝光并固定 `exposure_time`；`true` 开启连续自动曝光。 |
| `timeshare_enable` | bool | `false` | `true` | 是否启用 `/tmp/timeshare` 雷达时钟对齐。 |
| `timeshare_path` | string | `"/tmp/timeshare"` | `"/tmp/timeshare"` | 共享内存文件路径。 |
| `timeshare_timeout_s` | double | `1.0` | `1.0` | 快照超时熔断阈值（s），超时回退 `this->now()`。 |
| `timeshare_mode` | string | `"snap"` | `"snap"` | `"snap"`（整刻度吸附）或 `"direct"`（直接推算）。 |
| `trigger_hz` | double | `10.0` | `10.0` | STM32 触发频率（Hz），需与固件一致。 |
| `trigger_phase_s` | double | `0.0` | `0.0` | 相对 PPS 整秒的触发相位偏置（s）。 |
| `trigger_latency_s` | double | `0.0` | `0.0` | 可选触发/传输固定延迟补偿（s，支持运行时动态调参）。 |
| `stamp_exposure_midpoint` | bool | `false` | `false` | 为 `true` 时在触发时刻上加 `0.5 * exposure_time`。 |

---

## 4. 编译、单元测试与 BR 实机验收结果

### 4.1 编译与独立 C++ 单元测试

1. **本机 `livox_ros_driver2`**：`JOBS=2 ./third_party/build_deps.sh livox` → `Finished <<< livox_ros_driver2 [12.4s]`（退出码 `0`）。
2. **BR `hik_camera_ros2_driver`**：`colcon build --packages-select hik_camera_ros2_driver --symlink-install` → `Finished <<< hik_camera_ros2_driver [2.43s]`（`-Wall -Werror` 零告警，退出码 `0`）；`ros2 launch hik_camera_ros2_driver hik_camera_trigger_launch.py --show-args` 正常解析全部覆写参数。
3. **BR `livox_ros_driver2`**（先停 `scu27rc-vision` 与 `scu27rc-nav` 后编译，未改动任何 BR 本机标定文件）：`JOBS=2 ./third_party/build_deps.sh livox` → `Finished <<< livox_ros_driver2 [10.5s]`（退出码 `0`）。
4. **C++ 单元测试**（本机与 BR 均以 `-std=c++14 -Wall -Wextra -Werror -O2` 编译通过并执行）：
   - 48 字节 ABI 对齐、先读后写惰性挂载、`0666` 文件权限、Seqlock 偶数 `seq` 校验；
   - 10 Hz `snap` 在 15.0~17.4 ms USB 抖动及 2026 年 Unix 纳秒大整数下精确还原触发整刻度；
   - 15 Hz PPS 对齐 `snap` + 2.5 ms 曝光中点跨整秒边界零漂移；
   - `direct` 模式 + 15 ms 延迟补偿；
   - 同周期抖动碰撞触发单调前推 `+period_ns`；
   - 超过 `timeshare_timeout_s`（1.05 s > 1.0 s）自动熔断回退；
   - `unlink` 后重建文件自动检测 inode 变化并重新挂载。
   - 结果：**20/20 项 `ALL TIMESHARE UNIT TESTS PASSED`**。

### 4.2 BR 实机 `/tmp/timeshare` 与服务健康验收

重启 BR `scu27rc-nav` 与 `scu27rc-vision` 后实测：

- **文件与启动日志**：
  - `stat /tmp/timeshare`：`mode=666 size=48 path=/tmp/timeshare`（`-rw-rw-rw-`）；
  - `/tmp/robot_driver.log`：`[livox_lidar_publisher]: [timeshare] enabled path=/tmp/timeshare`。
- **3 秒连续实时采样**（`/tmp/test_timeshare_sync --watch 3.0 /tmp/timeshare 10.0`）：
  - `valid_samples=299`，`unique_updates=46`，`seq_range=[1984..2074]`（严格偶数递增），**刷新率 `15.00 Hz`**；
  - `magic=0x54534852`，单帧扫描跨度 `span=66.3~67.9 ms`，`time_type=0`（NoSync，STM32 尚未接入）；
  - 模拟 10 Hz 相机采样：`sim_10Hz_cam_frames=30, bumps=0`，全部精确落在 `.000000 ~ .900000` 整刻度。
- **`/livox/lidar` 与 `/tmp/timeshare` 同帧实测核对**（`RC_DOMAIN_ID=43`）：
  - 连续抽检 6 帧 `/livox/lidar`（每帧 13,248~13,536 点），`scan_start_ns` 与 `msg.header.stamp`、`lidar_stamp_ns` 与 `timebase + max(offset_time)` 全部为 **`diff_start=+0.000ms, diff_end=+0.000ms`**（逐纳秒完全一致）。
- **既有服务健康度**：
  - `systemctl is-active scu27rc-nav scu27rc-vision` → 均为 `active`；
  - `/mcu_bridge/status` → `cur=(0.01, -0.00, -0°) | src=imu_prop` 正常。
- **USB 外设排查（`lsusb`）**：
  - 初次部署时仅挂载 RTL8153 网卡、Genesys USB Hub 与 Intel 蓝牙；随后完成海康相机与同步板接入，实测结果见第 6 节。

---

## 5. 海康相机与 STM32 接入后的一键启动与 3 步验收命令（BR）

硬件接线完成后（STM32 PPS+GPRMC → Mid-360 同步线；STM32 10 Hz PWM → 海康 `Line0` 或 `Line2`；海康 USB3 → BR）：

### 一键启动硬触发海康驱动

```bash
# 终端 1：启动硬件外触发 + /tmp/timeshare 对齐的海康节点（与 scu27rc-nav 同域 RC_DOMAIN_ID=43）
export ROS_DOMAIN_ID=43
source /opt/ros/humble/setup.bash
source /home/ubuntu/hik_camera_ws/install/setup.bash
ros2 launch hik_camera_ros2_driver hik_camera_trigger_launch.py
# 如接在 Line2 或改用 15 Hz / 4 ms 曝光，可直接命令行覆写：
# ros2 launch hik_camera_ros2_driver hik_camera_trigger_launch.py trigger_source:=Line2 trigger_hz:=15.0 exposure_time:=4000.0
```

### 3 步现场验收

```bash
# 步骤 1：确认 Mid-360 已锁上 STM32 GPS Sync（time_type=2）且 /tmp/timeshare 维持 15 Hz
/tmp/test_timeshare_sync --watch 3.0 /tmp/timeshare 10.0
# 预期：magic=0x54534852、time_type=2（GPS Sync）、approx_rate≈15.00 Hz

# 步骤 2：确认海康图像话题频率与触发频率一致（10.0 Hz）且驱动日志出现 [timeshare] locked!
export ROS_DOMAIN_ID=43
source /home/ubuntu/SCU27RC_Nav/env.sh
ros2 topic hz /hik_camera/image_raw

# 步骤 3：实测图像帧与雷达帧时间戳对齐误差（确认二者同域且 |t_img - t_lidar| < 50 ms、相邻图像 dt=100.0 ms）
export ROS_DOMAIN_ID=43
source /home/ubuntu/SCU27RC_Nav/env.sh
python3 -c '
import rclpy
from sensor_msgs.msg import Image
from livox_ros_driver2.msg import CustomMsg
rclpy.init()
n = rclpy.create_node("sync_check")
last_lid, last_img, cnt = [0.0], [0.0], [0]
def on_lid(m):
    last_lid[0] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def on_img(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    dt = (t - last_img[0]) * 1e3 if last_img[0] > 0 else 0.0
    diff = (t - last_lid[0]) * 1e3 if last_lid[0] > 0 else float("nan")
    print(f"img={t:.6f}s dt={dt:.2f}ms (img-lidar_start)={diff:+.2f}ms")
    last_img[0] = t; cnt[0] += 1
n.create_subscription(CustomMsg, "/livox/lidar", on_lid, 10)
n.create_subscription(Image, "/hik_camera/image_raw", on_img, 10)
while rclpy.ok() and cnt[0] < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node(); rclpy.shutdown()
'
```

---

## 6. BR 海康实机接入联调：udev 权限、SDK 固件枚举 Bug 定位修复与硬触发实测

海康 `MV-CS016-10UC`（S/N `DB3093243`，固件 `V4.5.3 251219 1723896`）与 STM32 同步板接入 BR 后，按非侵入短时联调流程完成了以下排查、修复与实测（全程保持 `scu27rc-nav` 与 `scu27rc-vision` 运行正常，未改动任何标定文件）：

### 6.1 排查与修复的两处根因

1. **USB 设备节点无写权限（udev 缺失）**：
   - `lsusb` 已识别 `Bus 003 Device 004: ID 2bdf:0001 Hikrobot MV-CS016-10UC`，但 `/dev/bus/usb/003/004` 权限为 `root:root 0664`，导致非 root 进程 `MV_CC_EnumDevices` 报失败。
   - **修复**：在 BR 写入 `/etc/udev/rules.d/80-hikrobot-usb.rules`（`SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", MODE="0666", GROUP="plugdev"`）并重载触发 udev，设备权限立即变为 `crw-rw-rw- root plugdev`，普通用户 `ubuntu` 可读写。
2. **驱动内置 MVS SDK v3.2.1.0 与新固件 `V4.5.3` 枚举协议不兼容（`nDeviceNum=0`）**：
   - 权限修复后，连同 `sudo` 执行 `MV_CC_EnumDevices(MV_USB_DEVICE)` 仍返回 `MV_OK` 且 `nDeviceNum=0`（排查历史日志发现接相机前早期测试也出现同一死循环）。
   - 通过 `LIBUSB_DEBUG=4` 与 USB URB 控制包抓包定位根因：`hik_camera_ros2_driver` 内置的 MVS SDK `v3.2.1.0`（`libMvUsb3vTL.so`）在枚举阶段先读 `bConfigurationValue=1`，随后错误地以 **1-based 索引**发送 `GET_DESCRIPTOR(CONFIGURATION, index=1)`（`setup = 80 06 01 02 00 00 00 01`）；而 `MV-CS016-10UC` 仅有一个配置（`bNumConfigurations=1`，合法索引仅 `0x00`），新固件 `V4.5.3` 严格遵循 USB 规范对该请求回 STALL（`status=-32 / EPIPE`），导致 SDK 丢弃该设备。
   - **修复**：在 BR `hik_camera_ros2_driver` 中新增 `src/hik_u3v_compat.{h,c}`（编为 `libhik_u3v_compat.so` 并显式链接至 `hik_camera_ros2_driver_node` 与组件库），仅在 `MV_CC_EnumDevices()` 执行窗口内（原子计数门控）将 `USBDEVFS_SUBMITURB` 控制包中的 `80 06 01 02 00 00` 修正为 `80 06 00 02 00 00`。同时在 `hik_camera_node.cpp` 补充十六进制错误码日志，并在 `hik_camera_trigger_launch.py` 补齐 `trigger_mode` / `timeshare_enable` 覆写参数；若后续升级到 MVS SDK v4.x，该兼容层自动成为无操作。

### 6.2 三项实机短时实测结果（零 `LD_PRELOAD`，即插即用）

| 测试项 | 启动参数 | 实测帧数 / 帧率 | 分辨率 / 格式 | 关键结论 |
| --- | --- | --- | --- | --- |
| **测试 A（自由采图 + timeshare）** | `trigger_mode:=false timeshare_enable:=true timeshare_mode:=direct`（4 s） | **98 帧 / 24.20 Hz** | `1440x1080` / `rgb8` | 正常出图并锁定 `/tmp/timeshare`（帧率受当前 USB 2.0 480M 带宽限制，单帧传输 ~41.5 ms）。 |
| **测试 B（硬触发 `Line0`）** | `hik_camera_trigger_launch.py`（默认 `Line0` + 10 Hz `snap`，5 s / 4 s 两次复测） | **50 帧 / 10.07 Hz**；即插即用复测 **41 帧 / 10.05 Hz** | `1440x1080` / `rgb8` | **确认 STM32 10 Hz 硬触发脉冲已接通 `Line0`**；`/hik_camera/image_raw` 全部精确锁定整 0.1 s 刻度（`dt = 100.00 ms` 零跳变）。 |
| **测试 C（硬触发 `Line2`）** | `hik_camera_trigger_launch.py trigger_source:=Line2`（5 s） | **0 帧** | — | 验证触发线在 `Line0` 不在 `Line2`；同时验证无脉冲等待保护生效（5 s 限流 `Waiting for external trigger pulse ... nRet=0x80000007`，不崩溃、正常 SIGINT 退出）。 |
| **向后兼容复测** | 原版 `hik_camera_launch.py`（3 s） | 正常出图 | `camera/image` | 自由采图、`exposure_time=2500 us`、`timeshare disabled` 行为 100% 保持不变。 |

### 6.3 联调后遗留的 2 项硬件待处理项

1. **Mid-360 尚未锁上 STM32 GPS Sync（`/tmp/timeshare` 仍为 `time_type=0`）**：
   - 当前 STM32 → 海康 `Line0` 的 10 Hz 脉冲已正常触发，但 `/tmp/timeshare` 复查仍报告 `time_type=0`（NoSync，刷新率 15.00 Hz 正常）。需检查 STM32 输出给 Mid-360 的 **PPS + GPRMC（9600 bps）同步线引脚/电平/串口波特率**，直至 `/tmp/timeshare` 显示 `time_type=2`（GPS Sync）。
2. **海康相机当前协商在 USB 2.0（480M）**：
   - `lsusb -t` 显示相机挂在 `Bus 003 Port 8 (480M, bcdUSB 2.10)`，导致单帧 1440×1080 BayerRG8 传输耗时 ~41 ms（自由采图上限 24.2 Hz）。建议改插 BR 原生 **USB 3.0 蓝色接口（Bus 004 / Bus 002，5000M）** 并确认线缆为 USB 3.0 数据线，将单帧传输延迟压至 ~5–8 ms，为 `snap` 整刻度对齐留足时间裕量。
