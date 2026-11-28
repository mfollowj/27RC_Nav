#!/usr/bin/env bash
# ============================================================================
#  真机·启动一次性 6-DOF 初始位姿校准 + FAST-LIVO2
# ============================================================================
#  前提：先验 3D 点云 Log/all_raw_points.pcd（由 ./real_map.sh 产出）
#
#  用法：
#      ./real_reloc.sh                       # 雷达 + LIO + 启动校准（TEASER/GICP）
#      ./real_reloc.sh rviz:=true            # 顺带开 RViz（Fixed Frame = map）
#      ./real_reloc.sh livox_driver:=false   # 驱动已在别的终端跑
#      ./real_reloc.sh nav2:=true            # 顺带起位置环导航（planner + dispatch）
#      ./real_reloc.sh map_path:=/abs/x.pcd  # 换先验图
# ============================================================================
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${ROOT}/env.sh" || exit

RC_DEPS_INSTALL="${RC_DEPS_INSTALL:-${ROOT}/third_party/install}"
for d in "${RC_DEPS_INSTALL}/lib" "${RC_DEPS_INSTALL}/teaserpp/lib" \
         "${RC_DEPS_INSTALL}/small_gicp/lib"; do
    [ -d "${d}" ] && export LD_LIBRARY_PATH="${d}:${LD_LIBRARY_PATH:-}"
done

echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"

START_DRIVER="${RC_DRIVER:-true}"
for a in "$@"; do
    case "$a" in livox_driver:=*) START_DRIVER="${a#livox_driver:=}" ;; esac
done
if [ "${START_DRIVER}" != false ] && [ "${START_DRIVER}" != 0 ] && \
   pgrep -f 'livox_ros_driver2_nod[e]' >/dev/null 2>&1; then
    echo "[注意] 已检测到 livox 驱动进程："
    pgrep -af 'livox_ros_driver2_node' | sed 's/^/    /'
    echo "  如果那是你自己另起的，请加 livox_driver:=false。"
    exit 1
fi

exec ros2 launch "${ROOT}/robot/launch/real_relocalization.launch.py" \
    livox_driver:="${RC_DRIVER:-true}" rviz:="${RC_RVIZ:-false}" "$@"
