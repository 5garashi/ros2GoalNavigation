# ファイル名 / File: missions/three_goals/markers.py
# 概要 / Description: 3 つのゴールの目印を Gazebo に置く・消す (G1 赤い棒 1 本、G2 青い棒 2 本、G3 黄の棒 3 本)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Goal markers for the three-goal mission.

G1: a red disk and ONE red pole at the goal point.
G2: a blue disk and TWO blue poles, SPACING apart, centred on the goal point.
G3: a yellow disk and THREE yellow poles on an equilateral triangle (side SPACING)
    centred on the goal point.
The robot tells them apart with the lidar by the number of poles it sees at once.
The markers have only visuals (no collision); the lidar still sees the poles.
"""
import math
import subprocess

from i18n import tr

NAMES = {1: 'goal_g1', 2: 'goal_g2', 3: 'goal_g3'}
POLE_R = 0.015      # 棒の半径 [m]
POLE_H = 0.5        # 棒の高さ [m]
SPACING = 0.20      # となりの棒との間 (中心から中心) [m]
DISK_R = 0.15       # 床の円の半径 (審判がタッチとみなす距離と同じ) [m]
COLORS = {1: '0.9 0 0 1', 2: '0.1 0.3 0.9 1', 3: '0.95 0.8 0 1'}
RGB = {1: (0.9, 0.0, 0.0), 2: (0.1, 0.3, 0.9), 3: (0.95, 0.8, 0.0)}
LABELS = {1: tr('赤い棒 1 本', '1 red pole'), 2: tr('青い棒 2 本', '2 blue poles'), 3: tr('黄の棒 3 本', '3 yellow poles')}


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


def _spawn(name, pos, visuals):
    sdf = (f'<sdf version="1.8"><model name="{name}"><static>true</static><link name="l">'
           + ''.join(visuals) + '</link></model></sdf>')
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
    for n in list(NAMES.values()) + ['goal_marker']:    # goal_marker: 1 つのゴールのルールの目印
        remove(n)


def spawn(goals, angles):
    """goals: {k: (x, y) or None}, angles: {k: radians}. True if every present goal was placed."""
    ok = True
    for k, g in goals.items():
        if g is None:
            continue
        c = COLORS[k]
        vis = [_visual('disk', 0, 0, 0.005, DISK_R, 0.01, c)]
        for i, p in enumerate(poles(k, (0.0, 0.0), angles.get(k, 0.0))):
            vis.append(_visual(f'pole_{i}', p[0], p[1], POLE_H / 2, POLE_R, POLE_H, c))
        ok = _spawn(NAMES[k], g, vis) and ok
    return ok
