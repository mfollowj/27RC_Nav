#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PCD 体素降采样：把 FAST-LIVO2 退出时写出的 all_raw_points.pcd 压到可用体积。

为什么需要
----------
建图落盘改成 FAST-LIVO2 自带的 pcd_save 之后（与 getting_relocal 一致），
写出来的是**未降采样**的原始累积云：真机 15 Hz × ≤4000 点/帧 ≈ 6 万点/秒，
建图 3 分钟就是 1000 万点、约 170 MB。

下游 map3d_to_costmap.py / check_prior_map.py 会把整张图读进 numpy，
point_gen 的射线投射也是按点数算的，太大时又慢又吃内存。所以这里按体素
去重一次：默认 0.05 m，与二维代价地图的栅格一致，墙不会因为降采样变成虚线。

输出格式与 robot/scripts/save_cloud_pcd.py 一致：

    FIELDS x y z intensity
    SIZE   4 4 4 4
    TYPE   F F F F
    DATA   binary

输入支持 binary / ascii；缺 intensity 字段时补 0（PCL 读取 PointXYZI 不会报错）。

用法
----
    python3 downsample_pcd.py in.pcd out.pcd --leaf 0.05
    python3 downsample_pcd.py in.pcd out.pcd --leaf 0.05 --quiet    # 只报错误
"""
import argparse
import os
import sys

import numpy as np


def read_pcd(path):
    """读 PCD，返回 (xyz[N,3] float64, intensity[N] float32 或 None)。"""
    if not os.path.isfile(path):
        raise RuntimeError('找不到点云：%s' % path)
    header = {}
    with open(path, 'rb') as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError('PCD 头不完整：%s' % path)
            txt = line.decode('ascii', 'replace').strip()
            if not txt or txt.startswith('#'):
                continue
            p = txt.split()
            header[p[0].upper()] = p[1:]
            if p[0].upper() == 'DATA':
                break

        fields = [s.lower() for s in header.get('FIELDS', [])]
        sizes = [int(s) for s in header.get('SIZE', [])]
        types = [s.upper() for s in header.get('TYPE', [])]
        npts = int(header.get('POINTS', ['0'])[0])
        kind = header['DATA'][0].lower()
        tmap = {'F': 'f', 'U': 'u', 'I': 'i'}
        dt = np.dtype([(fields[i], '<' + tmap.get(types[i], 'f') + str(sizes[i]))
                       for i in range(len(fields))])
        if kind == 'binary':
            arr = np.frombuffer(f.read(dt.itemsize * npts), dtype=dt, count=npts)
        elif kind == 'ascii':
            arr = np.loadtxt(f, dtype=dt, max_rows=npts)
        else:
            raise RuntimeError('不支持的 PCD DATA 类型：%s' % kind)

    names = arr.dtype.names or ()

    def col(w):
        hit = [n for n in names if n.lower() == w]
        if not hit:
            raise RuntimeError('点云缺字段 %s（现有 %s）' % (w, names))
        return hit[0]

    xyz = np.stack([arr[col('x')].astype(np.float64),
                    arr[col('y')].astype(np.float64),
                    arr[col('z')].astype(np.float64)], axis=1)
    ok = np.isfinite(xyz).all(axis=1)
    xyz = xyz[ok]
    inten = None
    try:
        inten = arr[col('intensity')][ok].astype(np.float32)
    except RuntimeError:
        inten = None
    return xyz, inten


def write_pcd(path, xyz, intensity=None):
    n = xyz.shape[0]
    fields = ['x', 'y', 'z'] + (['intensity'] if intensity is not None else [])
    hdr = ['# .PCD v0.7 - Point Cloud Data file format', 'VERSION 0.7',
           'FIELDS ' + ' '.join(fields),
           'SIZE ' + ' '.join(['4'] * len(fields)),
           'TYPE ' + ' '.join(['F'] * len(fields)),
           'COUNT ' + ' '.join(['1'] * len(fields)),
           'WIDTH %d' % n, 'HEIGHT 1', 'VIEWPOINT 0 0 0 1 0 0 0',
           'POINTS %d' % n, 'DATA binary']
    dt = np.dtype([(f, '<f4') for f in fields])
    arr = np.zeros(n, dtype=dt)
    arr['x'], arr['y'], arr['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if intensity is not None:
        arr['intensity'] = intensity
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, 'wb') as f:
        f.write(('\n'.join(hdr) + '\n').encode('ascii'))
        f.write(arr.tobytes())


def voxel_downsample(xyz, leaf):
    """体素去重：每个 leaf 立方体只留第一个点。leaf<=0 时原样返回。"""
    if leaf <= 0 or len(xyz) == 0:
        return np.arange(len(xyz))
    key = np.floor(xyz / leaf).astype(np.int64)
    # 先平移成非负，再压成单一 int64 键（按各轴跨度做进制），比 unique(axis=0) 快很多，
    # 且不会像移位异或那样在负坐标上产生碰撞。
    key -= key.min(axis=0)
    dims = key.max(axis=0) + 1
    key = (key[:, 0] * dims[1] + key[:, 1]) * dims[2] + key[:, 2]
    _, idx = np.unique(key, return_index=True)
    return idx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src', help='输入 PCD')
    ap.add_argument('dst', help='输出 PCD')
    ap.add_argument('--leaf', type=float, default=0.05,
                    help='体素边长 m（默认 0.05，与二维栅格一致）')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args()

    xyz, inten = read_pcd(args.src)
    n_in = len(xyz)
    idx = voxel_downsample(xyz, args.leaf)
    xyz = xyz[idx]
    if inten is not None:
        inten = inten[idx]
    write_pcd(args.dst, xyz, inten)

    if not args.quiet:
        ratio = (100.0 * len(xyz) / n_in) if n_in else 0.0
        print('降采样 %.2f m：%d -> %d 点（保留 %.1f%%）-> %s'
              % (args.leaf, n_in, len(xyz), ratio, args.dst))
    return 0


if __name__ == '__main__':
    sys.exit(main())
