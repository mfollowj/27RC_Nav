#!/usr/bin/env bash
# 雷达 + FAST-LIVO2（可选海康视觉融合）+ MCU 位置桥；不启动 Nav2 或全局重定位。
# MCU_DRY_RUN=1 ./start_robot.sh：不开串口；RVIZ=1：打开 odom 系 RViz。
# IMG_EN=1 ./start_robot.sh：启用满血版 LIVO（需先启动海康驱动与 STM32 硬触发同步）。
# DOMAIN/RC_DOMAIN_ID 可换 ROS 域，MCU_PORT 可换串口；标定来自 config/。
set -e
set +u

if [ "${1:-}" = --help ] || [ "${1:-}" = -h ]; then
    echo '用法：MCU_DRY_RUN=1 RVIZ=0 RC_DOMAIN_ID=42 ./start_robot.sh'
    echo '可选：DOMAIN（兼容旧用法）、MCU_PORT（默认固定 by-id 串口）'
    echo '视觉：IMG_EN=0|1（默认 0）、IMG_TOPIC（默认 /hik_camera/image_raw）'
    echo '      HIK_CONFIG、CAMERA_CONFIG、MAP_SLIDING=0|1'
    exit 0
fi
if [ "$#" -gt 0 ]; then
    echo '未知参数；请用 --help 查看用法。串口空跑使用 MCU_DRY_RUN=1。' >&2
    exit 2
fi

SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
ROOT="$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)"
MCU_DRY_RUN="${MCU_DRY_RUN:-0}"
MCU_PORT="${MCU_PORT:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A98082114-if00}"
RVIZ="${RVIZ:-0}"
IMG_EN="${IMG_EN:-0}"
IMG_TOPIC="${IMG_TOPIC:-/hik_camera/image_raw}"
HIK_CONFIG="${HIK_CONFIG:-}"
CAMERA_CONFIG="${CAMERA_CONFIG:-}"
MAP_SLIDING="${MAP_SLIDING:-}"
export RC_DOMAIN_ID="${DOMAIN:-${RC_DOMAIN_ID:-42}}"
source "${ROOT}/env.sh"

# 该配置与仓库内支持 publish.*_frame_id 的 FAST-LIVO2 配套。
LIO_PREFIX="$(ros2 pkg prefix fast_livo)"
case "${LIO_PREFIX}" in
    "${RC_DEPS_INSTALL}"|"${RC_DEPS_INSTALL}"/*) ;;
    *) echo '[error] fast_livo 不是本仓库构建产物，请先执行 ./build.sh robot。' >&2; exit 1 ;;
esac
ros2 pkg prefix livox_ros_driver2 >/dev/null
ros2 pkg prefix mcu_bridge >/dev/null

# 原脚本全局 pkill 会终止其他 ROS 域的仿真；保留单栈要求，改为指出冲突。
if pgrep -f 'position_onl[y]|odom_serial_publishe[r]|livox_ros_driver2_nod[e]|fastlio_mappin[g]|fastlivo_mappin[g]|mcu_bridge_nod[e]' >/dev/null; then
    echo '[error] 已有雷达、LIO 或串口写者。先停止对应实例后再启动：' >&2
    pgrep -af 'position_onl[y]|odom_serial_publishe[r]|livox_ros_driver2_nod[e]|fastlio_mappin[g]|fastlivo_mappin[g]|mcu_bridge_nod[e]' >&2
    exit 1
fi
if [ "${MCU_DRY_RUN}" != 1 ] && fuser "${MCU_PORT}" >/dev/null 2>&1; then
    echo "[error] ${MCU_PORT} 已被占用，串口必须只有一个写者。" >&2
    fuser -v "${MCU_PORT}" >&2
    exit 1
fi

echo "小机器人启动 | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | MCU_DRY_RUN=${MCU_DRY_RUN}"
echo "FAST-LIVO2: ${LIO_PREFIX} | TF: odom -> base_link"

PIDS=()
_CLEANED=0
cleanup() {
    [ "${_CLEANED}" = 1 ] && return
    _CLEANED=1
    echo '[cleanup] 停止本次启动的进程组…'
    for pid in "${PIDS[@]}"; do kill -INT -- "-${pid}" 2>/dev/null || true; done
    sleep 3
    for pid in "${PIDS[@]}"; do kill -TERM -- "-${pid}" 2>/dev/null || true; done
    sleep 2
    for pid in "${PIDS[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

wait_topic() {
    local topic="$1" total="${2:-30}" waited=0
    # 发布者还没广播话题时，ros2 topic echo 会立刻以
    # "Could not determine the type for the passed topic" 退出，
    # 单次 timeout 等于瞬间失败，所以这里必须轮询。
    while [ "${waited}" -lt "${total}" ]; do
        if timeout 5 ros2 topic echo "${topic}" --once \
                --qos-reliability best_effort >/dev/null 2>&1; then
            echo "      ${topic} 已收到数据（等了 ${waited}s）"
            return 0
        fi
        sleep 2
        waited=$((waited + 2))
    done
    return 1
}

start_driver() {
    # 使用本仓库的网络配置入口，保留其按网卡选择 host IP 的行为。
    setsid ros2 launch "${ROOT}/robot/launch/real_livox_driver.launch.py" \
        > /tmp/robot_driver.log 2>&1 &
    DRIVER_PID=$!
    PIDS+=("${DRIVER_PID}")
}

echo '[1/4] Livox 驱动'
start_driver
if ! wait_topic /livox/lidar 40; then
    echo '[warn] 40秒内无雷达数据，停止本次驱动并重试一次。'
    kill -INT -- "-${DRIVER_PID}" 2>/dev/null || true
    sleep 6
    kill -TERM -- "-${DRIVER_PID}" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-${DRIVER_PID}" 2>/dev/null || true
    wait "${DRIVER_PID}" 2>/dev/null || true
    PIDS=()
    start_driver
    if ! wait_topic /livox/lidar 40; then
        tail -n 10 /tmp/robot_driver.log >&2
        echo '[error] 雷达仍无数据，检查网卡与 robot/config/mid360_config.json。' >&2
        exit 1
    fi
fi
wait_topic /livox/imu 20 || { echo '[error] /livox/imu 无数据。' >&2; exit 1; }
IMG_ENABLED=0
case "${IMG_EN,,}" in
    1|true|yes|on) IMG_ENABLED=1 ;;
    0|false|no|off) IMG_ENABLED=0 ;;
    *) echo "[error] 无效的 IMG_EN=${IMG_EN}（支持 0/1 或 true/false）。" >&2; exit 2 ;;
esac
if [ "${IMG_ENABLED}" = 1 ]; then
    wait_topic "${IMG_TOPIC}" 30 || {
        echo "[error] IMG_EN=1 但 ${IMG_TOPIC} 无数据，请先启动海康相机驱动并确认 STM32 硬触发同步。" >&2
        exit 1
    }
fi

# 安装姿态（robot/config/lidar_mount.yaml）：倒装时 launch 会起 imu_mount 补偿，
# 这里先把当前角度打出来，方便和实车核对。
MOUNT_INFO="$(python3 "${ROOT}/robot/launch/lidar_mount.py" 2>/dev/null | head -1)"
LIVO_ARGS=(
    livox_driver:=false record_traj:=false map_accum:=false pcd_save:=false
    img_en:="${IMG_ENABLED}"
    rviz:="$( [ "${RVIZ}" = 1 ] && echo true || echo false )"
)
if [ "${IMG_ENABLED}" = 1 ]; then
    LIVO_ARGS+=(img_topic:="${IMG_TOPIC}")
fi
[ -n "${HIK_CONFIG}" ] && LIVO_ARGS+=(hik_config:="${HIK_CONFIG}")
[ -n "${CAMERA_CONFIG}" ] && LIVO_ARGS+=(camera_config:="${CAMERA_CONFIG}")
[ -n "${MAP_SLIDING}" ] && LIVO_ARGS+=(map_sliding:="${MAP_SLIDING}")
echo "[2/4] FAST-LIVO2（IMG_EN=${IMG_ENABLED}）${MOUNT_INFO:+ | ${MOUNT_INFO}}"
setsid ros2 launch "${ROOT}/robot/launch/real_mapping.launch.py" \
    "${LIVO_ARGS[@]}" \
    > /tmp/robot_lio.log 2>&1 &
PIDS+=("$!")
if ! wait_topic /aft_mapped_to_init 45; then
    tail -n 20 /tmp/robot_lio.log >&2
    echo '[error] FAST-LIVO2 未输出里程计。' >&2
    exit 1
fi

echo '[3/4] MCU 位置桥'
setsid ros2 launch mcu_bridge mcu_bridge.launch.py \
    output_frame:=odom base_frame:=base_link port:="${MCU_PORT}" \
    dry_run:="$( [ "${MCU_DRY_RUN}" = 1 ] && echo true || echo false )" \
    > /tmp/robot_mcu.log 2>&1 &
PIDS+=("$!")

echo '[4/4] 状态（当前位姿不应为 NONE）'
# mcu_bridge 刚 launch 时话题还没广播，单次 echo 会立刻失败；
# 这里等它就绪，且失败只告警——不能因为一行状态把整个栈拆掉（set -e）。
if wait_topic /mcu_bridge/status 15; then
    timeout 10 ros2 topic echo /mcu_bridge/status --once --field data || true
else
    echo '[warn] /mcu_bridge/status 暂未就绪（串口未上线？），不影响其余节点。'
fi
echo '日志：/tmp/robot_driver.log /tmp/robot_lio.log /tmp/robot_mcu.log'
echo "本机可运行 ./rviz_robot.sh；Fixed Frame=odom，ROS_DOMAIN_ID=${ROS_DOMAIN_ID}。"
echo 'Ctrl-C 停止本次启动的全部进程。'

if wait -n "${PIDS[@]}"; then status=1; else status=$?; fi
echo '[error] 一个启动进程已退出，正在关闭本次其余进程；请查看对应日志。' >&2
exit "${status}"
