# ファイル名 / File: missions/goals/markers.py
# 概要 / Description: ゴールの目印 (G1 赤い棒 1 本、G2 青い棒 2 本、G3 黄の棒 3 本) と、ゴールを囲む塀を Gazebo に置く・消す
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

A fence is a ring of FENCE_SEGMENTS boxes of radius FENCE_R around a goal. It has
collisions (the robot cannot pass) and is FENCE_H high, above the lidar plane
(0.171 m on the burger), so the robot cannot see the poles inside it.
"""
import math
import subprocess

from i18n import tr

NAMES = {1: 'goal_g1', 2: 'goal_g2', 3: 'goal_g3'}
FENCE_NAMES = {1: 'goal_fence_g1', 2: 'goal_fence_g2', 3: 'goal_fence_g3'}
POLE_R = 0.015      # 棒の半径 [m]
POLE_H = 0.5        # 棒の高さ [m]
SPACING = 0.20      # となりの棒との間 (中心から中心) [m]
DISK_R = 0.15       # 床の円の半径 (審判がタッチとみなす距離と同じ) [m]
COLORS = {1: '0.9 0 0 1', 2: '0.1 0.3 0.9 1', 3: '0.95 0.8 0 1'}
RGB = {1: (0.9, 0.0, 0.0), 2: (0.1, 0.3, 0.9), 3: (0.95, 0.8, 0.0)}
LABELS = {1: tr('赤い棒 1 本', '1 red pole'), 2: tr('青い棒 2 本', '2 blue poles'), 3: tr('黄の棒 3 本', '3 yellow poles')}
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
            for i, p in enumerate(poles(k, (0.0, 0.0), angles.get(k, 0.0))):
                vis.append(_visual(f'pole_{i}', p[0], p[1], POLE_H / 2, POLE_R, POLE_H, c))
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
