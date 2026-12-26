# FAST-LIVO2 本地补丁与历史来源

本目录保存被修改文件的**原始备份**，以及补丁内容说明。补丁目标是让 FAST-LIVO2
在 `locate_in_prior_map` 模式下**支持大范围漂移后的重定位恢复**（LIO 发散后能被新的
重定位结果拉回来），这是上游没有的能力。

被修改的文件（位于 `/home/zx/SCURC_Nav_Sim/src/src/dependencies_and_tools/fast_livo2_relocation/src/FAST-LIVO2/`）：

上方是补丁来源的原机器路径。当前维护文件位于 [third_party/fast_livo](../../third_party/fast_livo/)，原始备份保留在本目录；后文原理与当时现象继续保留。

| 文件 | 备份 |
| --- | --- |
| `src/LIVMapper.cpp` | `LIVMapper.cpp.orig` |
| `include/LIVMapper.h` | `LIVMapper.h.orig` |

## 改了什么

### 1. 新增参数（`readParameters`）

```yaml
allow_map_reinit: true        # 是否允许用新位姿重建体素地图
map_reinit_trans_thre: 1.0    # m
map_reinit_rot_thre: 20.0     # deg
```

### 2. `initial_pose_cbk`：稳定性判据 + 触发重建

原来只是把 `/relocalization_result` 存下来。现在：

- 输入约定是 **`map ← base_link`**（由 `reloc_bridge.py` 保证）；
- 最近 5 帧彼此 ≤ 0.25 m / 8° 才算"稳定"（甩雷达时重定位输出会乱跳，不能直接用）；
- 稳定且与"已生效位姿"差 > `map_reinit_trans_thre` / `map_reinit_rot_thre` →
  置 `need_map_reinit`，下一帧重建体素地图。

### 3. `handleLIO` 初始化分支

- 条件从 `if (!lidar_map_inited)` 改为 `if (!lidar_map_inited || need_map_reinit)`；
- **把 odom 归零**（`pos_end=0`、`rot_end=I`、`vel_end=0`），让 `T_init = map←base`
  直接就是 `map→odom`。这一步必须和重建在同一帧完成：发散时速度可达数百 m/s，
  拖一帧状态就又被推走几十米；
- 重建后加**平面自检**：先验图灌进体素地图后如果一个平面都拟合不出来，明确报 ERROR
  （否则 LIO 只剩 IMU 约束，必然再次发散，且日志看起来一切正常）；
- 成功后记录 `last_applied_pose`，并等真正 Build 成功后才置 `lidar_map_inited`。

> 注意：原来在 `if (!lidar_map_inited)` 入口处就无条件 `lidar_map_inited = true`，
> 一旦下面的分支提前 `return`（先验图为空/位姿未到），之后永远不会再初始化 —— 已改为
> 初始化成功后置位。

### 4. `run()` 的等待闸门（**最关键，修段错误**）

上游写的是：

```cpp
if (locate_in_prior_map && !initial_pose_received) { ...; return; }   // 错
rclcpp::spin_some(node);
```

问题有两个：

1. `return` 会直接退出主循环，`main()` 里栈对象 `LIVMapper` 被析构，
   释放 `prior_map` 时触发 **段错误（exit code -11）**；
2. `spin_some` 在闸门之后，等待期间回调一次都不执行 → `initial_pose_cbk` 永远不会触发，
   **死锁**。

已改为：`spin_some` 放到闸门之前，闸门内 `rate.sleep(); continue;`。

### 5. 恢复时把重力转到新世界系

重置 odom 时如果只把 `rot_end` 置为单位阵、不动 `gravity`，车体一旦有 roll/pitch
（例如雷达被翻转），新世界系里的重力方向就是错的 → 重置后会**立刻再次发散**。已改为：

```cpp
_state.gravity = _state.rot_end.transpose() * _state.gravity;   // 再清零 rot/pos/vel
```

### 6. 退出汇总与退出崩溃

- 新增计数：`n_prior_seed_`（先验图播种次数）与 `n_map_reinit_`（其中漂移后重建次数），
  在 `run()` 结束时打印：
  `===== 导航结束：先验图播种 %d 次，其中重定位重建 %d 次 =====`
- `main.cpp` 改成 **堆对象且不 delete**：原先 `run()` 返回后析构 `LIVMapper`
  会在退出阶段段错误（exit code -11），现在正常退出。

## 重新编译

从仓库根目录调用第三方构建入口，产物安装到 `third_party/install`：

```bash
./third_party/build_deps.sh fast_livo
```

## 回滚

```bash
cp robot/patches/LIVMapper.cpp.orig third_party/fast_livo/src/LIVMapper.cpp
cp robot/patches/LIVMapper.h.orig third_party/fast_livo/include/LIVMapper.h
./third_party/build_deps.sh fast_livo
```

（`.orig` 备份当前在 `robot/patches/`；它们是打补丁前从
`/home/zx/SCURC_Nav_Sim/.../FAST-LIVO2` 拷出来的原始文件。）

### 7. 丢弃重复雷达帧（2026-11-20）

`livox_pcl_cbk` 里新增守卫：header 时间戳与上一帧**完全相同**的回调直接丢弃。

原因：仿真插件每帧会发两次（实测 33% 的帧 Δt=0，0.1/0.0/0.1/0.0 交替），真机在驱动
重复启动或 QoS 重投时也会出现。以前外部抽稀节点（`livox_preprocess.py`）用墙钟限频
**顺手**把它们滤掉了；抽稀节点移除后重复帧直连 LIO，Δt=0 的帧会让 IMU 预积分退化、
同一份测量被更新两次（协方差过度收紧），长时间跑容易发散（实测仿真 176 s 后崩）。

日志里会出现（5 s 节流）：

```
[laserMapping]: 丢弃重复雷达帧（header stamp 与上一帧相同，累计 N 帧）
```

### 8. 满血版 LIVO 与长时运行/跳帧稳定性修复（2026-12-26）

为接入海康 MV-CS016-10UC + STM32 硬触发同步做准备，修复了以下源码问题：

1. **`handleVIO()` 实时发布里程计与 TF**：在 `vio_manager->processFrame()` 完成后更新 `euler_cur` / `geoQuat` 并调用 `publish_odometry(pubOdomAftMapped)`（修复 `pcl_w_wait_pub` 判空顺序），底盘/Nav2 不必再等下一帧 LIO。
2. **修复 `getImageFromMsg` 悬空指针（use-after-free）与 `img_buffer` 无界增长**：`cv_bridge::toCvShare` 改为 `cv_bridge::toCvCopy`（带异常处理，兼容 `bgr8`/`rgb8`/`mono8`），去掉 `img_cbk` 内多余整帧拷贝，仅在 `last_timestamp_img > 0` 时检查时间间隔，并限制 `img_buffer` 上限为 60 帧（防时钟失步时 70 MB/s OOM）。
3. **补齐 IMU 跳变恢复与雷达回绕清理**：
   - `imu_cbk` 检测到时间戳跳变（`> 0.2 s`）时，一并清空 `imu_buffer`、`lid_raw_data_buffer`、`lid_header_time_buffer`、`img_buffer`、`img_time_buffer`（及 `prop_imu_buffer`），重置 `LidarMeasures` 与 `lidar_pushed`、`last_timestamp_img`，并调用 `ImuProcess::syncAfterJump(timestamp, msg)` 以保留重力/偏置初始化并避免空预积分或大 `dt` 爆炸；
   - 修复 `livox_pcl_cbk` / `standard_pcl_cbk` 回绕时只清 `lid_raw_data_buffer` 未清 `lid_header_time_buffer` 的队列错位 bug。
4. **长时运行内存控制**：
   - 新增 `VIOManager::mapSliding()`，在 `local_map.map_sliding_en=true` 且 `img_en=1` 时与 `VoxelMapManager::mapSliding()` 同步按物理立方体范围裁剪 `feat_map`；
   - 修复 `publish_frame_world()` 在 `img_en=1` 且相机视场内无点（如贴墙进入 `blind`）时 `pcl_wait_pub` 不清空的泄漏；
   - 修复 `publish_odometry()` 每帧重建 `tf2_ros::TransformBroadcaster` 的问题；
   - 保留 `1c77bfc` 的 `publish_path()` 优化（无订阅者直接返回、`5 cm` 位移门限、`1200` 点滚动上限、静止 `1 Hz` 节流）及 `livox_pcl_cbk()` 逐帧日志降级为 `RCLCPP_DEBUG`。
5. **`VIOManager::processFrame()` 空图保护**：在 `cv::resize` 前直接返回空图，并统一 resize 到目标 `(width, height)`。

### 9. 200 Hz IMU 递推（`/LIVO2/imu_propagate`）安全加固（2026-12-26）

为配合 `mcu_bridge` 50 Hz 串口 `0x01` 平滑位姿输出，在 `config/livo_mid360.yaml` 开启 `uav.imu_rate_odom: true`，并对 `LIVMapper` 的 IMU 递推链路进行加固：

1. **统一坐标系帧名**：`imu_prop_odom.header.frame_id` 改为 `initial_frame`（不再写死 `"world"`），并显式设置 `child_frame_id = odom_frame`，与 `/aft_mapped_to_init` 保持一致（`odom` → `base_link`）。
2. **跳变与重建后禁止盲推**：新增 `imu_prop_need_ekf_` 标志并将 `last_t_from_lidar_end_time_` 转为成员变量；`imu_cbk()` 触发 `> 0.2 s` 跳变复位或 `handleLIO()` 重定位归零重建体素地图时，在 `mtx_buffer_imu_prop` 锁保护下清空 `prop_imu_buffer` 并置位 `imu_prop_need_ekf_ = true`、`ekf_finish_once = false`、`state_update_flg = false`，直到下一次 `handleLIO()` / `handleVIO()` 完成 EKF 更新后重新放行。
3. **`imu_prop_callback()` EKF 新鲜度门控与 `dt` 保护**：
   - EKF 新鲜度门控：当 `stamp2Sec(newest_imu.header.stamp) - latest_ekf_time > 0.35` 或 `< -0.5` 时，置位 `imu_prop_need_ekf_ = true` 并停止发布 `/LIVO2/imu_propagate`（防 LIO 停更/卡顿时纯 IMU 积分漂飞）；
   - `dt` 合理性检查：跳过 `dt <= 0.0`；若单步 `dt > 0.2 s`，置位 `imu_prop_need_ekf_ = true` 等待下一次 EKF 更新而不再用大 `dt` 积分；同时对 `mean_acc_norm` 和递推结果做有限值校验；
   - 统一锁与队列上限：`handleLIO()`、`handleVIO()`、`imu_cbk()`、`imu_prop_callback()` 对 `latest_ekf_state`、`latest_ekf_time`、`state_update_flg`、`prop_imu_buffer`、`newest_imu` 等共享状态的读写统一使用 `std::lock_guard<std::mutex>(mtx_buffer_imu_prop)`，在解锁后发布消息，并限制 `prop_imu_buffer` 最大长度（`400` 条，约 `2 s @ 200 Hz`）防止 LIO 停更时内存增长。

---

## `livox_ros_driver2` 补丁：`/tmp/timeshare` 硬件时间同步共享内存（2026-12-26）

为按官方 `LIV_handhold` 思路实现 **Mid-360（STM32 PPS+GPRMC GPS Sync）与海康 MV-CS016-10UC（硬件外触发）的跨进程亚毫秒时钟对齐**，在 [third_party/livox_ros_driver2](../../third_party/livox_ros_driver2/) 增加了零第三方依赖的 POSIX `mmap` + Seqlock 共享内存写入器（默认开启，微秒级开销，100% 兼容既有纯 LIO/D435i 链路）。

### 改动清单

| 文件 | 改动说明 |
| --- | --- |
| `src/comm/timeshare_writer.h` | 新增 `LivoxTimeShare`（48 字节 packed ABI，`magic=0x54534852` / `"TSHR"`、`version=1`、Seqlock `seq`、`time_type`、`lidar_stamp_ns`、`scan_start_ns`、`host_mono_ns`、`host_wall_ns`）与 `TimeShareWriter`（`open_or_create` + `fchmod(0666)` + `ftruncate` + `mmap` + 原子 Seqlock 写） |
| `src/comm/pub_handler.h` / `.cpp` | 原子记录 Livox SDK2 最新 `data->time_type`（`0=NoSync`、`1=gPTP/PTP`、`2=GPS`），供驱动诊断同步状态 |
| `src/lddc.h` / `.cpp` | 新增 `InitTimeShare()` / `UpdateTimeShare()`；在 `PublishCustomPointcloud()` 与 `PublishPointcloud2()` 发布成功后更新 `/tmp/timeshare`（`scan_start_ns = timebase`，`lidar_stamp_ns = scan_start_ns + max_offset_ns`） |
| `src/livox_ros_driver2.cpp` | ROS 2 节点声明参数 `timeshare_enable`（bool，默认 `true`）与 `timeshare_path`（string，默认 `"/tmp/timeshare"`），启动时打印 `[timeshare] enabled path=...` |

### 重新编译

```bash
JOBS=2 ./third_party/build_deps.sh livox
```

## 配套组件

- `src/relocalization`：从
  `/home/zx/getting_relocal/FAST_LIVO2_ROS2_relocation_ultra` 拷入的 TEASER++/GICP
  重定位节点（只保留 `teaser_gicp_node` 和 `transform_publisher`）；
- `robot/scripts/reloc_bridge.py`：把 `map←livox` 换成 `map←base`，做稳定性过滤，
  发 `/relocalization_result` 和 `map→odom`；
- `robot/launch/real_relocalization.launch.py` + `real_reloc.sh`：整条链路的入口。

## 已知前提

1. 先验图必须是**同一次、走遍全场**建出来的 `prior_map.pcd`，且
   `preprocess.filter_size_map` 要明显小于 `lio.voxel_size`（本工程 0.05 vs 0.2）；
2. `map←base` 的坐标系约定：`LIO 的 odom 原点在重定位瞬间被重置为机器人位姿`，
   所以 `map→odom` 恒等于最近一次被接受的 `map←base`；
3. 恢复瞬间 `map←base` 会跳变（从错误值跳到正确值），Nav2 侧需要 abort 当前目标/暂停
   controller 1~2 s。
