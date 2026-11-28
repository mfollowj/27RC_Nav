#!/usr/bin/env bash
# ① 仿真建图（一步到位）：Gazebo(physics 驱动 + Mid-360) + FAST-LIVO2 建图 + RViz
#
#    走完场地后 **Ctrl-C**：LIO 退出时把整张图写到
#       third_party/fast_livo/Log/PCD/all_raw_points.pcd
#    然后本脚本**自动**接着加工成导航图（降采样 + 轨迹 + 2D 代价地图 + meta + 体检），
#    等价于以前手动跑的 ./sim_save_map.sh。
#
#    ./sim_map.sh                              # 建图 + 退出后自动加工
#    ./sim_map.sh --no-save                    # 只建图，不加工
#    RC_GUI=false ./sim_map.sh                 # 无界面（远程/压测）
#    ./sim_map.sh x:=-4.3 y:=1.5 yaw:=0.0      # 换出生点（★ 导航要用同一起点）
#    键盘开车：./sim_teleop.sh（另一个终端）
#
#    想事后重做加工（换名字/换高度）仍然可以：
#    ./sim_save_map.sh cn_v3_draft
set +u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 私有 DDS 域(42) + 私有 Gazebo 端口(11355) + 全部环境依赖，说明见 env.sh
source "${ROOT}/env.sh" || exit
echo "[环境] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"

LIO_PCD="${RC_LIO_PCD:-${ROOT}/third_party/fast_livo/Log/PCD/all_raw_points.pcd}"
SAVE_AFTER="${RC_SAVE_AFTER:-1}"

_rc_args=()
for _a in "$@"; do
    case "${_a}" in
        --no-save|--no_save) SAVE_AFTER=0 ;;
        --save)              SAVE_AFTER=1 ;;
        *)                   _rc_args+=("${_a}") ;;
    esac
done
set -- "${_rc_args[@]}"

echo "[1/2] 清理上一次残留的仿真进程"
ros2 run rc_field_nav kill_sim.sh >/dev/null 2>&1 || true

if [ "${SAVE_AFTER}" = "1" ]; then
    echo "[2/2] 启动仿真建图：走完场地后 Ctrl-C，会自动加工成导航图（--no-save 可关闭）"
else
    echo "[2/2] 启动仿真建图：走完场地后 Ctrl-C（已用 --no-save 关闭自动加工）"
fi

# ★ Ctrl-C 的处理：脚本接管信号并转发给 launch，子进程用 env --default-signal 复位，
#   这样既能优雅退出（LIO 退出时写盘），脚本也能活到"自动加工"那一步。
_T0=$(date +%s)
_LAUNCH_PID=""
_rc_on_sig() { [ -n "${_LAUNCH_PID}" ] && kill -"${1}" "${_LAUNCH_PID}" 2>/dev/null; }
trap '_rc_on_sig INT' INT
trap '_rc_on_sig TERM' TERM
env --default-signal ros2 launch rc_field_nav sim_mapping.launch.py \
     gui:="${RC_GUI:-true}" rviz:="${RC_RVIZ:-true}" "$@" &
_LAUNCH_PID=$!
wait "${_LAUNCH_PID}"; _RC=$?
while kill -0 "${_LAUNCH_PID}" 2>/dev/null; do wait "${_LAUNCH_PID}"; _RC=$?; done
trap - INT TERM

if [ "${SAVE_AFTER}" != "1" ]; then
    echo "[跳过] 自动加工已关闭。要补做：./sim_save_map.sh"
    exit "${_RC}"
fi

if [ -s "${LIO_PCD}" ] && [ "$(stat -c %Y "${LIO_PCD}")" -ge "${_T0}" ]; then
    echo ""
    echo "================ 建图结束，自动加工导航图 ================"
    echo "  源图: ${LIO_PCD}  ($(du -h "${LIO_PCD}" | cut -f1))"
    "${ROOT}/sim_save_map.sh" || echo "[警告] 自动加工失败，可手动重跑：./sim_save_map.sh"
else
    echo ""
    echo "[跳过] 没找到本次新建的 ${LIO_PCD}"
    echo "       手动加工：./sim_save_map.sh"
fi
exit "${_RC}"
