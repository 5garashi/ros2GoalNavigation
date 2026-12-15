# ファイル名 / File: common/goal_marker.py
# 概要 / Description: Gazebo にゴールの目印 (赤い円と棒) を置く・消す
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Goal marker in Gazebo, shared by the navigators.

The marker has only visuals (no collision), but the robot's lidar still sees
the pole, so a navigator must ignore scan points near the goal (POLE_R).
"""
import subprocess

NAME = 'goal_marker'
POLE_R = 0.015      # 棒の半径 [m] / pole radius


def remove():
    subprocess.run(['gz', 'service', '-s', '/world/default/remove', '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                    '--req', f'name: "{NAME}", type: MODEL'],
                   capture_output=True, timeout=20)


def spawn(goal, radius):
    """Place a red disk of the given radius (the goal tolerance) and a pole at goal. True if done."""
    sdf = (f'<sdf version="1.8"><model name="{NAME}"><static>true</static><link name="l">'
           f'<visual name="v"><pose>0 0 0.005 0 0 0</pose><geometry><cylinder><radius>{radius}</radius>'
           f'<length>0.01</length></cylinder></geometry><material><ambient>0.9 0 0 1</ambient>'
           f'<diffuse>0.9 0 0 1</diffuse></material></visual>'
           f'<visual name="pole"><pose>0 0 0.25 0 0 0</pose><geometry><cylinder><radius>{POLE_R}</radius>'
           f'<length>0.5</length></cylinder></geometry><material><ambient>0.9 0 0 1</ambient>'
           f'<diffuse>0.9 0 0 1</diffuse></material></visual>'
           f'</link></model></sdf>')
    r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', NAME,
                        '-x', f'{goal[0]:.3f}', '-y', f'{goal[1]:.3f}', '-z', '0', '-string', sdf],
                       capture_output=True, text=True, timeout=60)
    return r.returncode == 0
