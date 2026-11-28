#!/usr/bin/env bash
# ============================================================================
#  本机调试：Nav2 只规划 + nav_goal_dispatch -> mcu_bridge（位置点）
# ============================================================================
#  前提（机器人小电脑上）：
#    1) ./real_reloc.sh rviz:=false
#       等 /reloc_status 到 mode=TRACKING applied=1（启动一次性校准，之后 map->odom 固定）
#    2) ros2 launch mcu_bridge mcu_bridge.launch.py \
#         params_file:=<goal_topic=/mcu_bridge/target_pose 的那份 yaml> dry_run:=true
#       （第一次先 dry_run，确认 /mcu_bridge/target 在动再关）
#
#  本机：
#    ./real_nav_laptop.sh                 # 打开 RViz
#    ./real_nav_laptop.sh rviz:=false     # 无界面
#    ./real_nav_laptop.sh dry_run:=true   # 只打位置点，不发给 mcu_bridge
# ============================================================================
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${ROOT}/env.sh" || exit
echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
# 默认由 launch 打开 RViz；要关就 ./real_nav_laptop.sh rviz:=false
exec ros2 launch "${ROOT}/robot/launch/real_nav_planner_only.launch.py" "$@"
