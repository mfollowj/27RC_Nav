#!/usr/bin/env bash
# 真机·建图：Livox Mid-360 驱动 + FAST-LIVO2(无视觉) + RViz
#
#   走完场地后 Ctrl-C：FAST-LIVO2 退出时写出
#       third_party/fast_livo/Log/PCD/all_raw_points.pcd
#   随后本脚本直接将其复制到项目根目录 Log/ 下，并转为 2D 代价地图：
#       Log/all_raw_points.pcd
#       Log/prior_costmap.{pgm,yaml,meta.json}
#
#   用法：
#    ./real_map.sh                         # 建图 + 退出后复制 PCD 并转代价地图
#    ./real_map.sh --no-save               # 只建图，不复制/转图
#    RC_IMU_HEIGHT=0.30 ./real_map.sh      # 指定 IMU 离地高度（默认 0.30，单位米）
#    ./real_map.sh rviz:=false             # 不开 RViz
#    ./real_map.sh livox_driver:=false     # 驱动已在别的终端跑
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${ROOT}/env.sh" || exit
echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"
ROOT_REAL="${ROOT}/robot"
LIO_PCD="${RC_LIO_PCD:-${ROOT}/third_party/fast_livo/Log/PCD/all_raw_points.pcd}"
LOG_DIR="${ROOT}/Log"
IMU_H="${RC_IMU_HEIGHT:-0.30}"

SAVE_AFTER="${RC_SAVE_AFTER:-1}"
_rc_force=0
[ "${RC_FORCE:-0}" = "1" ] && _rc_force=1
_rc_args=()
for _a in "$@"; do
    case "${_a}" in
        --force)             _rc_force=1 ;;
        --no-save|--no_save) SAVE_AFTER=0 ;;
        --save)              SAVE_AFTER=1 ;;
        *)                   _rc_args+=("${_a}") ;;
    esac
done
set -- "${_rc_args[@]}"

START_DRIVER="${RC_DRIVER:-true}"
for _a in "$@"; do
    case "${_a}" in livox_driver:=*) START_DRIVER="${_a#livox_driver:=}" ;; esac
done
PATTERN='fastlivo_mappin[g]|fastlio_mappin[g]'
if [ "${START_DRIVER}" != false ] && [ "${START_DRIVER}" != 0 ]; then
    PATTERN="livox_ros_driver2_nod[e]|${PATTERN}"
fi
PIDS=$(pgrep -f "${PATTERN}" 2>/dev/null)
if [ -n "${PIDS}" ]; then
  echo "[注意] 本机已有雷达驱动/LIO 进程在跑（按进程名判，与 ROS 域无关）："
  pgrep -af 'livox_ros_driver2_node|fastlivo_mapping|fastlio_mapping' | sed 's/^/    /'
  for pid in ${PIDS}; do
    d=$(tr '\0' '\n' < /proc/${pid}/environ 2>/dev/null | grep '^ROS_DOMAIN_ID=' | cut -d= -f2)
    echo "    -> pid ${pid} 的 ROS_DOMAIN_ID=${d:-<未设=0>}（本项目用 ${ROS_DOMAIN_ID}）"
  done
  if [ "${_rc_force}" != "1" ]; then
    echo "[中止] 未强制继续。确认无冲突可用：./real_map.sh --force"
    exit 1
  fi
  echo "  [RC_FORCE] 已忽略上面的进程，继续启动。"
fi

mkdir -p "${LOG_DIR}"
if [ "${SAVE_AFTER}" = "1" ]; then
    echo "启动真机建图：走完场地后 Ctrl-C，将自动复制 PCD 到 Log/ 并生成代价地图（--no-save 可关闭）"
else
    echo "启动真机建图：走完场地后 Ctrl-C（已用 --no-save 关闭自动转图）"
fi

_T0=$(date +%s)
_LAUNCH_PID=""
_rc_on_sig() { [ -n "${_LAUNCH_PID}" ] && kill -"${1}" "${_LAUNCH_PID}" 2>/dev/null; }
trap '_rc_on_sig INT' INT
trap '_rc_on_sig TERM' TERM
env --default-signal ros2 launch "${ROOT_REAL}/launch/real_mapping.launch.py" \
     livox_driver:="${RC_DRIVER:-true}" rviz:="${RC_RVIZ:-true}" "$@" &
_LAUNCH_PID=$!
wait "${_LAUNCH_PID}"; _RC=$?
while kill -0 "${_LAUNCH_PID}" 2>/dev/null; do wait "${_LAUNCH_PID}"; _RC=$?; done
trap - INT TERM

if [ "${SAVE_AFTER}" != "1" ]; then
    exit "${_RC}"
fi

if [ -s "${LIO_PCD}" ] && [ "$(stat -c %Y "${LIO_PCD}")" -ge "${_T0}" ]; then
    echo ""
    echo "================ 建图结束，复制到 Log/ 并生成代价地图 ================"
    cp -f "${LIO_PCD}" "${LOG_DIR}/all_raw_points.pcd"
    echo "  PCD -> ${LOG_DIR}/all_raw_points.pcd ($(du -h "${LOG_DIR}/all_raw_points.pcd" | cut -f1))"
    ARGS=(--cloud "${LOG_DIR}/all_raw_points.pcd"
          -o "${LOG_DIR}/prior_costmap"
          --imu-height "${IMU_H}" --h-min 0.15 --h-max 2.0 --resolution 0.05)
    if [ -s "${LOG_DIR}/prior_traj.txt" ] && [ "$(stat -c %Y "${LOG_DIR}/prior_traj.txt}")" -ge "${_T0}" ]; then
        ARGS+=(--trajectory "${LOG_DIR}/prior_traj.txt")
    fi
    python3 "${ROOT_REAL}/scripts/map3d_to_costmap.py" "${ARGS[@]}" \
        && python3 "${ROOT_REAL}/scripts/map_sanity_check.py" "${LOG_DIR}/prior_costmap.yaml" || true
else
    echo ""
    echo "[跳过] 没找到本次新建的 ${LIO_PCD}（可能未初始化或被强杀）"
fi
exit "${_RC}"
