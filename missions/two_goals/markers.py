# ファイル名 / File: missions/two_goals/markers.py
# 概要 / Description: 2 つのゴールの目印を Gazebo に置く・消す (G1 は赤い棒 1 本、G2 は青い棒 2 本)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Goal markers for the two-goal mission.

G1: a red disk and ONE red pole at the goal point.
G2: a blue disk and TWO blue poles, G2_HALF from the goal point on each side.
The robot tells them apart with the lidar by the number of poles.
The markers have only visuals (no collision); the lidar still sees the poles.
"""
import math
import subprocess

G1_NAME = 'goal_g1'
G2_NAME = 'goal_g2'
POLE_R = 0.015      # 棒の半径 [m]
POLE_H = 0.5        # 棒の高さ [m]
G2_HALF = 0.10      # G2 の 2 本の棒の、中心からの距離 [m] (棒と棒の間は 0.20 m)
DISK_R = 0.15       # 床の円の半径 (審判がタッチとみなす距離と同じ) [m]

RED = '0.9 0 0 1'
BLUE = '0.1 0.3 0.9 1'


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
    for n in (G1_NAME, G2_NAME, 'goal_marker'):      # goal_marker: 1 つのゴールのルールの目印
        remove(n)


def g2_poles(g2, angle):
    """World positions of the two G2 poles."""
    dx, dy = G2_HALF * math.cos(angle), G2_HALF * math.sin(angle)
    return (g2[0] + dx, g2[1] + dy), (g2[0] - dx, g2[1] - dy)


def spawn(g1, g2, angle):
    """Place G1 (one red pole) and G2 (two blue poles at angle). True if both were placed."""
    ok1 = _spawn(G1_NAME, g1, [_visual('disk', 0, 0, 0.005, DISK_R, 0.01, RED),
                               _visual('pole', 0, 0, POLE_H / 2, POLE_R, POLE_H, RED)])
    dx, dy = G2_HALF * math.cos(angle), G2_HALF * math.sin(angle)
    ok2 = _spawn(G2_NAME, g2, [_visual('disk', 0, 0, 0.005, DISK_R, 0.01, BLUE),
                               _visual('pole_a', dx, dy, POLE_H / 2, POLE_R, POLE_H, BLUE),
                               _visual('pole_b', -dx, -dy, POLE_H / 2, POLE_R, POLE_H, BLUE)])
    return ok1 and ok2
