#!/usr/bin/env bash
# ============================================================================
#  真机·位置环导航：FAST-LIVO2 + 启动一次性 6-DOF 校准 + Nav2 规划器 + nav_goal_dispatch
# ============================================================================
#  前提：./real_map.sh 已在 Log/ 生成 all_raw_points.pcd + prior_costmap.yaml
#
#  用法：
#      ./real_nav.sh                          # 启动校准 + 位置环规划/派发
#      ./real_nav.sh rviz:=false              # 不开 RViz
#      ./real_nav.sh nav2:=false rviz:=true   # 只做启动校准与定位
#      ./real_nav.sh livox_driver:=false      # 驱动已在别的终端跑
# ============================================================================
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${ROOT}/env.sh" || exit
echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"
ROOT_REAL="${ROOT}/robot"

START_DRIVER="${RC_DRIVER:-true}"
for a in "$@"; do
  case "$a" in livox_driver:=*) START_DRIVER="${a#livox_driver:=}" ;; esac
done
if { [ "${START_DRIVER}" != false ] && [ "${START_DRIVER}" != 0 ] && \
     pgrep -f 'livox_ros_driver2_nod[e]' >/dev/null 2>&1; } || \
   pgrep -f 'fastlivo_mappin[g]' >/dev/null 2>&1 || \
   pgrep -f 'fastlio_mappin[g]' >/dev/null 2>&1; then
  echo "[中止] 已经有雷达驱动/LIO 在跑，先全部停掉再启动："
  pgrep -af 'livox_ros_driver2_node|fastlivo_mapping|fastlio_mapping' | sed 's/^/    /'
  exit 1
fi

echo "启动真机位置环导航（启动一次性 6-DOF 校准 + planner_server + nav_goal_dispatch）"
exec ros2 launch "${ROOT_REAL}/launch/real_relocalization.launch.py" \
     livox_driver:="${RC_DRIVER:-true}" rviz:="${RC_RVIZ:-true}" \
     nav2:=true "$@"
