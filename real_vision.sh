#!/usr/bin/env bash
# 一键启动主赛道物块 4D Pose 视觉感知节点（含 livox_frame -> camera 静态 TF）
# 用法：
#   ./real_vision.sh                                     # 默认 D435i 直连 + map 系输出
#   ./real_vision.sh target_frame:=odom                  # 无先验图时在 odom 系调试
#   ./real_vision.sh input_mode:=ros_topics              # 改为订阅外部相机话题
#   ./real_vision.sh input_mode:=replay replay_dir:=/path/to/npz
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${ROOT}/env.sh"
exec ros2 launch "${ROOT}/robot/launch/real_vision.launch.py" "$@"
