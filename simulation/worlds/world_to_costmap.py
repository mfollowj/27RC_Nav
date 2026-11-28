#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直接从 Gazebo 世界文件生成二维代价地图（不跑 SLAM）。

用途
----
给仿真准备一张"真值图"：几何直接从 world / model.sdf 的**碰撞体**算出来，
不依赖 LIO 建图质量。可以用来

  * 和 SLAM 建出来的图对比，判断建图有没有拖影/漂移；
  * 直接当 Nav2 的先验图试规划（`map:=` 指过来即可）；
  * 场地改了之后一秒出新图，不用再开机走一遍。

做法
----
1. 解析 `.world`：`<include>` 的 model:// 目录（可多个）、`<model>` 内联模型；
2. 解析每个模型的 `model.sdf`：link / collision 的 `<pose>` 逐级复合；
3. 只保留**碰撞体**（视觉网格不算，否则会把纯装饰也算成障碍）；
4. 形状：
   * box     —— 按旋转后的矩形足迹栅格化，z 用中心±半高；
   * cylinder—— 圆足迹（轴线沿 z）；
   * mesh    —— 读 .obj 顶点，变换后取 AABB 足迹 + 真实 z 范围；
5. 占据判据：形状的 z 区间与 `[--z-min, --z-max]`（相对地面）相交；
6. 空闲区：地面碰撞体的足迹并集内、且没被占据的格子；
   其余是 unknown（和真实建图一致的语义）。

坐标系
------
输出默认是 **Gazebo 世界坐标**。仿真里 LIO 的 odom 原点是机器人出生点，
所以要和 SLAM 图对齐时传 `--origin <出生点 x,y,yaw>`：
此时世界点 (X,Y) 被换算到 odom 系 `R(-yaw)·(X-dx, Y-dy)`。

用法
----
    python3 world_to_costmap.py worlds/robocon_track.world -o /tmp/field
    python3 world_to_costmap.py worlds/robocon_track.world -o /tmp/field \\
        --origin -4.3,1.5,0          # 换成 odom 系（sim_map 默认出生点）
    （会写出 field.pgm / field.yaml / field_preview.png）
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

# ---------------------------------------------------------------- 位姿/几何


def parse_pose(txt):
    """'x y z roll pitch yaw' -> 4x4。缺省全 0。"""
    T = np.eye(4)
    if not txt:
        return T
    v = [float(t) for t in txt.replace(',', ' ').split()]
    while len(v) < 6:
        v.append(0.0)
    x, y, z, roll, pitch, yaw = v[:6]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def find_model_dir(name, world_dir, extra_paths=()):
    """把 model://NAME 解析成本地目录。"""
    cands = [world_dir, os.path.dirname(world_dir), os.path.join(world_dir, '..', '..')]
    cands += [p for p in extra_paths if p]
    cands += [p for p in os.environ.get('GAZEBO_MODEL_PATH', '').split(':') if p]
    for base in cands:
        d = os.path.abspath(os.path.join(base, name))
        if os.path.isdir(d):
            return d
    return None


def read_obj_vertices(path):
    """读 .obj 的顶点（v 行）。返回 Nx3；读不了就返回 None。"""
    if not os.path.isfile(path):
        return None
    vs = []
    with open(path, 'r', errors='replace') as f:
        for line in f:
            if line.startswith('v '):
                try:
                    vs.append([float(t) for t in line.split()[1:4]])
                except ValueError:
                    pass
    if not vs:
        return None
    return np.asarray(vs, dtype=np.float64)


class Shape:
    """一个碰撞体的世界系足迹 + z 区间。

    kind: 'box'（带朝向的矩形）/ 'circle' / 'poly'（AABB 近似）
    """

    def __init__(self, kind, label, zlo, zhi, cls='block', **kw):
        self.kind = kind
        self.label = label
        self.cls = cls          # 'block' = 挡路；'drive' = 可通行面（平台/坡道/台阶）
        self.zlo = zlo
        self.zhi = zhi
        self.__dict__.update(kw)

    def cells(self, xs, ys):
        """给一组候选栅格中心，返回布尔掩码（是否落在足迹内）。"""
        if self.kind == 'box':
            c, s = math.cos(-self.yaw), math.sin(-self.yaw)
            dx, dy = xs - self.cx, ys - self.cy
            lx = c * dx - s * dy
            ly = s * dx + c * dy
            return (np.abs(lx) <= self.hx) & (np.abs(ly) <= self.hy)
        if self.kind == 'circle':
            return ((xs - self.cx) ** 2 + (ys - self.cy) ** 2) <= self.r ** 2
        return (xs >= self.xmin) & (xs <= self.xmax) & (ys >= self.ymin) & (ys <= self.ymax)


# ---------------------------------------------------------------- 解析


def parse_model_dir(model_dir, T_world, shapes, grounds, tag):
    sdf = os.path.join(model_dir, 'model.sdf')
    if not os.path.isfile(sdf):
        return
    root = ET.parse(sdf).getroot()
    for model in root.iter('model'):
        T_model = T_world @ parse_pose((model.findtext('pose') or '').strip())
        for link in model.findall('link'):
            T_link = T_model @ parse_pose((link.findtext('pose') or '').strip())
            lname = link.get('name', '')
            for col in link.findall('collision'):
                T_col = T_link @ parse_pose((col.findtext('pose') or '').strip())
                geo = col.find('geometry')
                if geo is None or len(geo) == 0:
                    continue
                g = geo[0]
                add_shape(g, T_col, lname, shapes, grounds, model_dir)


BLOCK_WORDS = ('wall', 'rail', 'base', 'divider', 'obstacle')
DRIVE_WORDS = ('l1', 'l2', 'ramp', 'stairs', 'ground')


def classify(label):
    low = label.lower()
    if any(w in low for w in BLOCK_WORDS):
        return 'block'
    if any(w in low for w in DRIVE_WORDS):
        return 'drive'
    return 'block'


def add_shape(g, T, label, shapes, grounds, model_dir):
    tag = g.tag
    if tag == 'box':
        size = [float(t) for t in (g.findtext('size') or '0 0 0').split()]
        cx, cy, cz = T[:3, 3]
        yaw = math.atan2(T[1, 0], T[0, 0])
        hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
        sh = Shape('box', label, cz - hz, cz + hz, cls=classify(label),
                   cx=cx, cy=cy, yaw=yaw, hx=hx, hy=hy)
        is_ground = ('ground' in label.lower()) and ('plane' not in label.lower())
        # 场地外的兜底大地面（42x42）不算场地范围
        if is_ground and hx * hy * 4 > 300:
            is_ground = False
        (grounds if is_ground else shapes).append(sh)
    elif tag == 'cylinder':
        r = float(g.findtext('radius') or 0)
        l = float(g.findtext('length') or 0)
        cx, cy, cz = T[:3, 3]
        shapes.append(Shape('circle', label, cz - l / 2, cz + l / 2, cls=classify(label),
                            cx=cx, cy=cy, r=r))
    elif tag == 'sphere':
        r = float(g.findtext('radius') or 0)
        cx, cy, cz = T[:3, 3]
        shapes.append(Shape('circle', label, cz - r, cz + r, cls=classify(label),
                            cx=cx, cy=cy, r=r))
    elif tag == 'mesh':
        uri = (g.findtext('uri') or '').strip()
        scale_txt = (g.findtext('scale') or '1 1 1').split()
        scale = np.array([float(t) for t in scale_txt] or [1, 1, 1])
        path = uri
        if uri.startswith('model://'):
            rel = uri[len('model://'):]
            path = os.path.join(model_dir, rel)
            if not os.path.isfile(path):
                path = os.path.join(os.path.dirname(model_dir), rel)
        vs = read_obj_vertices(path)
        if vs is None:
            # 读不到网格就退化成"该碰撞体忽略"，但明确记一笔
            shapes.append(Shape('circle', label + '(mesh-unread)', 0, 0, cx=0, cy=0, r=0))
            return
        vs = vs * scale
        w = (T[:3, :3] @ vs.T).T + T[:3, 3]
        shapes.append(Shape('poly', label, float(w[:, 2].min()), float(w[:, 2].max()),
                            cls=classify(label),
                            xmin=float(w[:, 0].min()), xmax=float(w[:, 0].max()),
                            ymin=float(w[:, 1].min()), ymax=float(w[:, 1].max())))


def collect(world_path):
    world_dir = os.path.dirname(os.path.abspath(world_path))
    root = ET.parse(world_path).getroot()
    shapes, grounds = [], []
    extra = [world_dir, os.path.dirname(world_dir)]

    for inc in root.iter('include'):
        uri = (inc.findtext('uri') or '').strip()
        if not uri.startswith('model://'):
            continue
        name = uri[len('model://'):].split('/')[0]
        d = find_model_dir(name, world_dir, extra)
        if not d:
            print('  [警告] 找不到模型目录：%s' % uri)
            continue
        T = parse_pose((inc.findtext('pose') or '').strip())
        parse_model_dir(d, T, shapes, grounds, name)

    for model in root.findall('./world/model'):
        T = parse_pose((model.findtext('pose') or '').strip())
        for link in model.findall('link'):
            T_link = T @ parse_pose((link.findtext('pose') or '').strip())
            for col in link.findall('collision'):
                T_col = T_link @ parse_pose((col.findtext('pose') or '').strip())
                geo = col.find('geometry')
                if geo is not None and len(geo):
                    add_shape(geo[0], T_col, model.get('name', 'model'), shapes, grounds, world_dir)
    return shapes, grounds


# ---------------------------------------------------------------- 栅格化


def _fix_argv(argv, opts=('--origin',)):
    """把 "--origin -4.3,1.5,0" 拼成 "--origin=-4.3,1.5,0"。

    argparse 见到以 '-' 开头的 token 会当成选项名，坐标一旦是负数就会报
    "expected one argument"。
    """
    out, i = [], 0
    while i < len(argv):
        a = argv[i]
        if a in opts and i + 1 < len(argv) and argv[i + 1].startswith('-') and ',' in argv[i + 1]:
            out.append(a + '=' + argv[i + 1]); i += 2
            continue
        out.append(a); i += 1
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('-o', '--out', required=True, help='输出前缀（写 <out>.pgm/.yaml/_preview.png）')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--z-min', type=float, default=0.15,
                    help='高于地面多少米算障碍（与 map3d_to_costmap 的 --h-min 对齐）')
    ap.add_argument('--z-max', type=float, default=2.0)
    ap.add_argument('--origin', default='0,0,0',
                    help='世界系里 odom 原点的位姿 "x,y,yaw_deg"；给了就输出到 odom 系')
    ap.add_argument('--margin', type=float, default=1.0, help='地图外扩（米）')
    ap.add_argument('--profile', choices=['nav', 'raw'], default='nav',
                    help='nav=平台/坡道/台阶算可通行（默认）；raw=高度带内一律算障碍')
    args = ap.parse_args(_fix_argv(sys.argv[1:]))

    print('[1/3] 解析 %s' % args.world)
    shapes, grounds = collect(args.world)
    print('      碰撞体 %d 个（地面 %d 个）' % (len(shapes), len(grounds)))
    for s in shapes:
        if 'mesh-unread' in s.label:
            print('      [警告] 网格读不了，已跳过：%s' % s.label)

    # 场地范围：所有地面足迹的并集 AABB
    xs0, xs1, ys0, ys1 = [], [], [], []
    for s in grounds:
        if s.kind == 'box':
            c, si = math.cos(s.yaw), math.sin(s.yaw)
            for dx, dy in ((s.hx, s.hy), (s.hx, -s.hy), (-s.hx, s.hy), (-s.hx, -s.hy)):
                xs0.append(s.cx + c * dx - si * dy)
                ys0.append(s.cy + si * dx + c * dy)
        elif s.kind == 'circle':
            xs0 += [s.cx - s.r, s.cx + s.r]; ys0 += [s.cy - s.r, s.cy + s.r]
        else:
            xs0 += [s.xmin, s.xmax]; ys0 += [s.ymin, s.ymax]
    if not xs0:
        raise SystemExit('没有解析到地面碰撞体，无法确定场地范围')
    x0, x1 = min(xs0) - args.margin, max(xs0) + args.margin
    y0, y1 = min(ys0) - args.margin, max(ys0) + args.margin

    res = args.resolution
    nx, ny = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    # 格子中心（行 0 = y 最大，和 map_server 的 PGM 约定一致）
    cx = x0 + (np.arange(nx) + 0.5) * res
    cy = y1 - (np.arange(ny) + 0.5) * res
    CX, CY = np.meshgrid(cx, cy)
    print('[2/3] 栅格 %d x %d @ %.2f m，范围 x[%.2f %.2f] y[%.2f %.2f]'
          % (nx, ny, res, x0, x1, y0, y1))

    # 先算障碍，再算可通行（顺序不能反：墙就压在地面边缘上）
    occ = np.zeros((ny, nx), dtype=bool)
    free = np.zeros((ny, nx), dtype=bool)
    for s in shapes:
        if s.zhi <= args.z_min or s.zlo >= args.z_max:
            continue
        hit = s.cells(CX, CY)
        if args.profile == 'nav' and s.cls == 'drive':
            free |= hit            # 平台/坡道/台阶：车能上去，算可通行
        else:
            occ |= hit
    for s in grounds:              # 地面 = 可通行底
        free |= s.cells(CX, CY)
    free &= ~occ

    img = np.full((ny, nx), 205, dtype=np.uint8)      # unknown
    img[free] = 254                                    # free
    img[occ] = 0                                       # occupied
    print('      占据 %d 格 (%.1f%%)  空闲 %d 格 (%.1f%%)  未知 %d 格 (%.1f%%)'
          % (occ.sum(), 100 * occ.mean(), (free & ~occ).sum(), 100 * (free & ~occ).mean(),
             (~free & ~occ).sum(), 100 * (~free & ~occ).mean()))

    # 输出到 odom 系：世界点 (X,Y) -> R(-yaw)(X-dx, Y-dy)
    dx, dy, dyaw = [float(t) for t in args.origin.split(',')]
    th = math.radians(dyaw)
    # 取地图原点（左下角）的 odom 坐标做 yaml origin
    ox = math.cos(-th) * (x0 - dx) - math.sin(-th) * (y0 - dy)
    oy = math.sin(-th) * (x0 - dx) + math.cos(-th) * (y0 - dy)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)) or '.', exist_ok=True)
    pgm = args.out + '.pgm'
    Image.fromarray(img, mode='L').save(pgm)
    with open(args.out + '.yaml', 'w') as f:
        f.write('image: %s\n' % os.path.basename(pgm))
        f.write('resolution: %.4f\n' % res)
        f.write('origin: [%.4f, %.4f, %.4f]\n' % (ox, oy, -th))
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

    # 预览：白=空闲 灰=未知 黑=障碍
    prev = np.stack([img] * 3, axis=-1)
    im = Image.fromarray(prev).resize((nx * 8, ny * 8), Image.NEAREST)
    im.save(args.out + '_preview.png')
    print('[3/3] 写出 %s.pgm / .yaml / _preview.png' % args.out)


if __name__ == '__main__':
    sys.exit(main())
