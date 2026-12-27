# ファイル名 / File: missions/goals/markers.py
# 概要 / Description: ゴールの目印 (G1 は棒 1 本、G2 は 2 本、G3 は 3 本。色は --colors で選び、省略時は黒) と、ゴールを囲む塀を Gazebo に置く・消す
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Goal markers and fences for the goals mission (based on missions/three_goals/markers.py).

G1: a red disk and ONE red pole at the goal point.
G2: a blue disk and TWO blue poles, SPACING apart, centred on the goal point.
G3: a yellow disk and THREE yellow poles on an equilateral triangle (side SPACING).
With poles=False only the disk is placed (the lidar cannot see the floor, so the
robot can only use the coordinates passed to it).
The markers have only visuals (no collision); the lidar still sees the poles.
The environment variable POLE_SHAPE=l18, l25 or l30 makes each pole an L-shaped pole (angle section)
(legs 18, 25 or 30 mm, 2 mm thick) instead of a cylinder, at a random orientation, to test
whether a pole of that shape is still detected (default: round).

A fence is a ring of FENCE_SEGMENTS boxes of radius FENCE_R around a goal. It has
collisions (the robot cannot pass) and is FENCE_H high, above the lidar plane
(0.171 m on the burger), so the robot cannot see the poles inside it.
"""
import math
import os
import random
import subprocess

from i18n import tr

NAMES = {1: 'goal_g1', 2: 'goal_g2', 3: 'goal_g3'}
FENCE_NAMES = {1: 'goal_fence_g1', 2: 'goal_fence_g2', 3: 'goal_fence_g3'}
POLE_R = 0.015      # 棒の半径 [m]
POLE_H = 0.5        # 棒の高さ [m]
SPACING = 0.20      # となりの棒との間 (中心から中心) [m]
# 棒の形 (試験用): round = 円柱、l18・l25・l30 = 脚 18・25・30 mm、厚さ 2 mm の L 字の柱 (向きはランダム)。実物の目印 (goalMarker) は l18
POLE_SHAPE = os.environ.get('POLE_SHAPE', 'round').lower()
L_LEG = {'l18': 0.018, 'l25': 0.025, 'l30': 0.030}   # L 字の柱の脚の長さ [m]
if POLE_SHAPE != 'round' and POLE_SHAPE not in L_LEG:
    raise SystemExit(tr(f'POLE_SHAPE は round・l18・l25・l30 のどれかです: {POLE_SHAPE}', f'POLE_SHAPE must be round, l18, l25 or l30: {POLE_SHAPE}'))
L_T = 0.002         # L 字の柱の厚さ [m]
DISK_R = 0.15       # 床の円の半径 (審判がタッチとみなす距離と同じ) [m]
# 目印の色 (--colors で選ぶ名前): Gazebo の色 (RGB)、日本語、英語。カメラで見分ける範囲は navigator.py の color_mask
COLOR_NAMES = {
    'black': ((0.05, 0.05, 0.05), '黒い', 'black'),
    'white': ((0.95, 0.95, 0.95), '白い', 'white'),
    'red': ((0.9, 0.0, 0.0), '赤い', 'red'),
    'blue': ((0.1, 0.3, 0.9), '青い', 'blue'),
    'yellow': ((0.95, 0.8, 0.0), '黄の', 'yellow'),
    'green': ((0.1, 0.7, 0.2), '緑の', 'green'),
}
COLOR_JA = {n: v[1].rstrip('いの') for n, v in COLOR_NAMES.items()}   # 黒・白・赤・青・黄・緑
DEFAULT_COLORS = ('black', 'black', 'black')   # 実物の目印 (goalMarker) の色
GOAL_COLORS, COLORS, RGB, LABELS = {}, {}, {}, {}
# RViz2 のゴールの円の色。目印の色によらず、番号ごとに決まった色にする (黒い円は RViz2 の暗い背景で見えにくいため。3.7.0)
VIEW_RGB = {1: COLOR_NAMES['red'][0], 2: COLOR_NAMES['blue'][0], 3: COLOR_NAMES['yellow'][0]}


def set_colors(names):
    """Colour of G1, G2, G3 (names in COLOR_NAMES): the Gazebo markers, the labels in the log, and what the camera checks."""
    for k, n in zip((1, 2, 3), names):
        rgb, ja, en = COLOR_NAMES[n]
        GOAL_COLORS[k] = n
        RGB[k] = rgb
        COLORS[k] = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
        LABELS[k] = tr(f'{ja}棒 {k} 本', f'{k} {en} pole{"s" if k != 1 else ""}')


set_colors(DEFAULT_COLORS)
FENCE_R = 0.29      # 塀の中心線の、ゴールからの距離 [m] (内側 0.275 m、外側 0.305 m。ゴールと壁の間 0.35 m より内側)
FENCE_T = 0.03      # 塀の厚さ [m]
FENCE_H = 0.35      # 塀の高さ [m] (レーザーの高さ 0.171 m より高い)
FENCE_SEGMENTS = 16
FENCE_COLOR = '0.45 0.45 0.45 1'


def poles(k, centre, angle):
    """World positions of the k poles of goal Gk (k = 1, 2, 3)."""
    if k == 1:
        return [centre]
    r = SPACING / 2 if k == 2 else SPACING / math.sqrt(3)     # 中心から棒まで
    return [(centre[0] + r * math.cos(angle + 2 * math.pi * i / k),
             centre[1] + r * math.sin(angle + 2 * math.pi * i / k)) for i in range(k)]


def _visual(name, x, y, z, radius, length, color):
    return (f'<visual name="{name}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><geometry><cylinder>'
            f'<radius>{radius}</radius><length>{length}</length></cylinder></geometry><material>'
            f'<ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>')


def _vbox(name, x, y, yaw, sx, sy, sz, color):
    """A box with a visual only (the lidar sees it; the robot does not collide)."""
    return (f'<visual name="{name}"><pose>{x:.4f} {y:.4f} {sz / 2:.3f} 0 0 {yaw:.4f}</pose><geometry><box>'
            f'<size>{sx:.4f} {sy:.4f} {sz:.3f}</size></box></geometry><material>'
            f'<ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>')


def _pole(name, x, y, color, rng):
    """One pole at (x, y): a cylinder, or an L-shaped angle whose bounding square is centred on (x, y)."""
    if POLE_SHAPE == 'round':
        return [_visual(name, x, y, POLE_H / 2, POLE_R, POLE_H, color)]
    a = L_LEG[POLE_SHAPE]
    phi = rng.uniform(0, 2 * math.pi)
    c, s = math.cos(phi), math.sin(phi)
    parts = []
    for i, (lx, ly, sx, sy) in enumerate([(0.0, -a / 2 + L_T / 2, a, L_T), (-a / 2 + L_T / 2, 0.0, L_T, a)]):
        parts.append(_vbox(f'{name}_{i}', x + lx * c - ly * s, y + lx * s + ly * c, phi, sx, sy, POLE_H, color))
    return parts


def _box(name, x, y, yaw, sx, sy, sz, color):
    pose = f'<pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 {yaw:.4f}</pose>'
    geom = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    return (f'<collision name="{name}_c">{pose}{geom}</collision>'
            f'<visual name="{name}_v">{pose}{geom}<material><ambient>{color}</ambient>'
            f'<diffuse>{color}</diffuse></material></visual>')


def _spawn(name, pos, parts):
    sdf = (f'<sdf version="1.8"><model name="{name}"><static>true</static><link name="l">'
           + ''.join(parts) + '</link></model></sdf>')
    r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', name,
                        '-x', f'{pos[0]:.3f}', '-y', f'{pos[1]:.3f}', '-z', '0', '-string', sdf],
                       capture_output=True, text=True, timeout=60)
    return r.returncode == 0


def remove(name):
    subprocess.run(['gz', 'service', '-s', '/world/default/remove', '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                    '--req', f'name: "{name}", type: MODEL'],
                   capture_output=True, timeout=20)


def remove_all():
    for n in list(NAMES.values()) + list(FENCE_NAMES.values()) + ['goal_marker']:   # goal_marker: 1 つのゴールのルールの目印
        remove(n)


def spawn(goals, angles, with_poles=True):
    """goals: {k: (x, y) or None}, angles: {k: radians}. True if every present goal was placed."""
    ok = True
    for k, g in goals.items():
        if g is None:
            continue
        c = COLORS[k]
        vis = [_visual('disk', 0, 0, 0.005, DISK_R, 0.01, c)]
        if with_poles:
            rng = random.Random(f'{k} {g[0]:.3f} {g[1]:.3f}')       # L 字の向き: 配置が同じなら同じ
            for i, p in enumerate(poles(k, (0.0, 0.0), angles.get(k, 0.0))):
                vis += _pole(f'pole_{i}', p[0], p[1], c, rng)
        ok = _spawn(NAMES[k], g, vis) and ok
    return ok


def spawn_fence(k, g):
    """A closed ring of boxes around goal Gk at g (world). True if placed."""
    seg = 2 * FENCE_R * math.tan(math.pi / FENCE_SEGMENTS) + FENCE_T   # 継ぎ目にすき間ができないよう、少し長く
    parts = []
    for i in range(FENCE_SEGMENTS):
        a = 2 * math.pi * i / FENCE_SEGMENTS
        parts.append(_box(f's{i}', FENCE_R * math.cos(a), FENCE_R * math.sin(a), a + math.pi / 2,
                          seg, FENCE_T, FENCE_H, FENCE_COLOR))
    return _spawn(FENCE_NAMES[k], g, parts)
