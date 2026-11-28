#!/usr/bin/env bash
# ② 仿真存图：把建图落盘结果变成先验地图三件套
#    前提：./sim_map.sh 已经 **Ctrl-C 退出**，且已经用键盘把场地走过一遍
#          （图的来源是 FAST-LIVO2 退出时写的 all_raw_points.pcd，与 getting_relocal 一致）
#
#    ./sim_save_map.sh            # -> maps/prior_map.pcd + prior_traj.txt + prior_costmap.*
#    ./sim_save_map.sh mymap      # 自定义名字
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 私有 DDS 域(42) + 私有 Gazebo 端口(11355) + 全部环境依赖，说明见 env.sh
source "${ROOT}/env.sh" || exit
echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"

exec ros2 run rc_field_nav save_prior_map.sh "$@"
