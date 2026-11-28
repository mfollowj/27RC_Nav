#!/usr/bin/env bash
# ============================================================================
#  存图（仿真侧）：把建图落盘结果变成"先验地图三件套"
# ============================================================================
#  前提：sim_mapping.launch.py 已经**Ctrl-C 结束**（车把场地走完之后）。
#
#  落盘方式与 getting_relocal 一致：建图时 FAST-LIVO2 用自己的 pcd_save 边跑边攒，
#  退出瞬间在 savePCD() 里一次写出
#      third_party/fast_livo/Log/PCD/all_raw_points.pcd
#  本脚本读它（超过 50 MB 先按 0.05 m 体素降采样）。**没退出就没有这个文件。**
#
#  老流程（外部累积器攒 /cloud_registered、再由本脚本发 /save_prior_map 触发）
#  保留为回退路径，只有 sim_mapping.launch.py 传 map_accum:=true 时才有累积器。
#
#  产物（默认写到包内 maps/）：
#      <名字>_map.pcd           先验 3D 点云（odom 系）
#      <名字>_traj.txt          建图轨迹
#      <名字>_costmap.pgm/.yaml Nav2 map_server 用的 2D 占据栅格
#      <名字>_costmap.meta.json ground_z / imu_height / 分辨率 + terrain 统计
#      <名字>_costmap_elev.npy  当地地面高度场（方案A 中间产物）
#      <名字>_costmap_cost.pgm  代价栅格（方案甲产物，给将来的 costmap layer 用）
#      <名字>_costmap_traversability.png  可通行性预览
#
#  环境变量：
#      RC_LIO_PCD=/abs/all_raw_points.pcd   指定 LIO 的输出文件
#      RC_DS_THRESHOLD_MB=50                超过多少 MB 先降采样
#      RC_DS_LEAF=0.05                      降采样体素
#
#  用法：
#      ros2 run rc_field_nav save_prior_map.sh              # 默认名字 prior
#      ros2 run rc_field_nav save_prior_map.sh mymap        # 自定义名字
#      RC_MAPS_DIR=/tmp/m ros2 run rc_field_nav save_prior_map.sh
#      其余参数原样透传给 map3d_to_costmap.py（如 --min-pts 2 / --max-slope 20）
# ============================================================================
set +u

NAME="prior"
if [ $# -gt 0 ] && [ "${1#-}" = "${1}" ]; then
    NAME="$1"; shift
fi
EXTRA_ARGS=("$@")

PKG_PREFIX="$(ros2 pkg prefix rc_field_nav)"
LIB="${PKG_PREFIX}/lib/rc_field_nav"
MAPS="${RC_MAPS_DIR:-${PKG_PREFIX}/share/rc_field_nav/maps}"
TRAJ_SRC="${RC_TRAJ_FILE:-$HOME/rc_field_traj.txt}"
mkdir -p "${MAPS}"

# FAST-LIVO2 的 pcd_save 写到 ROOT_DIR/Log/PCD/，ROOT_DIR 是**编译期**确定的
# third_party/fast_livo/。先从 RC_ROOT（env.sh 会设）或当前目录往上找。
LIO_PCD="${RC_LIO_PCD:-}"
DS_THRESHOLD="${RC_DS_THRESHOLD_MB:-50}"
DS_LEAF="${RC_DS_LEAF:-0.05}"

find_lio_pcd() {
    [ -n "${LIO_PCD}" ] && [ -s "${LIO_PCD}" ] && { printf '%s\n' "${LIO_PCD}"; return 0; }
    local d="${RC_ROOT:-${PWD}}"
    while [ -n "${d}" ] && [ "${d}" != "/" ]; do
        if [ -s "${d}/third_party/fast_livo/Log/PCD/all_raw_points.pcd" ]; then
            printf '%s\n' "${d}/third_party/fast_livo/Log/PCD/all_raw_points.pcd"; return 0
        fi
        d="$(dirname "${d}")"
    done
    return 1
}

echo "=============================================================="
echo "[1/4] 点云"
CLOUD_DST="${MAPS}/${NAME}_map.pcd"
CLOUD_SRC=""
if CLOUD_SRC="$(find_lio_pcd)"; then
    echo "      FAST-LIVO2 退出时写下的图 -> ${CLOUD_SRC} ($(du -h "${CLOUD_SRC}" | cut -f1))"
    _sz_mb=$(( $(stat -c %s "${CLOUD_SRC}") / 1048576 ))
    if [ "${_sz_mb}" -ge "${DS_THRESHOLD}" ] && [ -f "${LIB}/downsample_pcd.py" ]; then
        echo "      图 ${_sz_mb} MB >= ${DS_THRESHOLD} MB，按 ${DS_LEAF} m 体素降采样" \
             "（原始文件留在原处）"
        python3 "${LIB}/downsample_pcd.py" "${CLOUD_SRC}" "${CLOUD_DST}" --leaf "${DS_LEAF}" \
            || cp -f "${CLOUD_SRC}" "${CLOUD_DST}"
    else
        cp -f "${CLOUD_SRC}" "${CLOUD_DST}"
    fi
else
    # 回退：老的外部累积器（只有 map_accum:=true 才有）
    if pgrep -f 'fastlivo_mappin[g]' >/dev/null 2>&1; then
        echo "      [注意] LIO 还在跑：all_raw_points.pcd 是它【退出时】才写的。"
        echo "             先 Ctrl-C 结束建图，再跑本脚本。"
    fi
    echo "      没找到 all_raw_points.pcd，回退到外部累积器（/save_prior_map）"
    rm -f "${MAPS}/accum.pcd"
    if ros2 topic pub --once /save_prior_map std_msgs/msg/Empty {} >/dev/null 2>&1; then
        for _ in $(seq 1 30); do
            [ -s "${MAPS}/accum.pcd" ] && break
            sleep 1
        done
    fi
    if [ -s "${MAPS}/accum.pcd" ]; then
        cp "${MAPS}/accum.pcd" "${CLOUD_DST}"
        echo "      稠密点云 -> ${CLOUD_DST} ($(du -h "${CLOUD_DST}" | cut -f1))"
    else
        echo "      [警告] 没拿到累积点云 —— 这次建图没有起累积器（或 LIO 还没退出）"
        echo "             退回抓 /Laser_map 快照，密度会低很多（墙会变虚线）"
        python3 "${LIB}/save_pointcloud_pcd.py" -t /Laser_map -o "${CLOUD_DST}" --timeout 30 || exit 1
    fi
fi
[ -s "${CLOUD_DST}" ] || { echo "[错误] 目标点云为空：${CLOUD_DST}"; exit 1; }

echo "[2/4] 轨迹 -> ${MAPS}/${NAME}_traj.txt"
if [ -s "${TRAJ_SRC}" ]; then
    cp "${TRAJ_SRC}" "${MAPS}/${NAME}_traj.txt"
    echo "      已复制 ${TRAJ_SRC} ($(wc -l < "${MAPS}/${NAME}_traj.txt") 行)"
else
    echo "      [警告] 找不到轨迹文件 ${TRAJ_SRC}；将只用点云外包围盒估算地面"
fi

echo "[3/4] 点云密度自检（决定 2D 图能不能信）"
python3 - "${MAPS}/${NAME}_map.pcd" <<'PY'
import sys, numpy as np
p = sys.argv[1]
raw = open(p, 'rb').read()
hdr = raw.split(b'DATA binary\n')[0].decode('ascii', 'replace') if b'DATA binary\n' in raw else raw[:400].decode('ascii','replace')
import re
m = re.search(r'FIELDS\s+(.*)', hdr); f = (m.group(1).split() if m else [])
m2 = re.search(r'POINTS\s+(\d+)', hdr); n = int(m2.group(1)) if m2 else 0
body = raw.split(b'DATA binary\n', 1)[1] if b'DATA binary\n' in raw else b''
if not body or n == 0:
    print('      (读不了二进制体，跳过)'); sys.exit(0)
step = len(f) * 4
a = np.frombuffer(body[:n*step], dtype=np.float32).reshape(-1, len(f))
xyz = a[:, [f.index(c) for c in ('x','y','z')]] if all(c in f for c in ('x','y','z')) else a[:, :3]
res = 0.05
ix = ((xyz[:,0]-xyz[:,0].min())/res).astype(np.int64)
iy = ((xyz[:,1]-xyz[:,1].min())/res).astype(np.int64)
cnt = np.bincount(iy*(ix.max()+1)+ix)
cnt = cnt[cnt>0]
print('      点数 %d；5 cm 格子 %d 个；每格点数 中位 %d / 均值 %.1f；只有 1 个点的格 %.0f%%'
      % (n, len(cnt), int(np.median(cnt)), cnt.mean(), 100*(cnt<=1).mean()))
if np.median(cnt) < 3:
    print('      [警告] 每格中位点数 <3 —— 数据太稀，2D 图会出现"虚线墙/空地出点"；'
          '请确认这次建图用的是 ./sim_map.sh（带累积器）')
else:
    print('      [OK] 密度够做 5 cm 2D 图（墙应为实线）')
PY

echo "[4/4] 3D 点云 -> 2D 代价地图（方案A/甲）"
ARGS=(--cloud "${MAPS}/${NAME}_map.pcd" -o "${MAPS}/${NAME}_costmap"
      --imu-height "${RC_IMU_HEIGHT:-0.30}" --h-min 0.15 --h-max 2.0 --resolution 0.05)
[ -s "${MAPS}/${NAME}_traj.txt" ] && ARGS+=(--trajectory "${MAPS}/${NAME}_traj.txt")
ARGS+=("${EXTRA_ARGS[@]}")
python3 "${LIB}/map3d_to_costmap.py" "${ARGS[@]}" || exit 1

python3 "${LIB}/map_sanity_check.py" "${MAPS}/${NAME}_costmap.yaml" || true

echo "--------------------------------------------------------------"
ls -la "${MAPS}" | grep "${NAME}" || true
echo "下一步（导航）："
if [ "${NAME}" = "prior" ]; then
    echo "  ./sim_nav.sh                       # 默认就用 prior_map.pcd / prior_costmap.yaml"
else
    echo "  ./sim_nav.sh prior_map:=${MAPS}/${NAME}_map.pcd map:=${MAPS}/${NAME}_costmap.yaml"
fi
