#!/usr/bin/env python3
# ファイル名 / File: navigators/reactive/navigator.py
# 概要 / Description: 反応型のルール: ランダムなゴールへ、地図を持たずにレーザーで障害物を避けて移動し、到着したら止まって所要時間を表示する
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/reactive/navigator.py
#   python3 .../navigator.py --seed 3        # 同じゴールを再現する
#   python3 .../navigator.py --goal 1.5 1.0  # ゴールを指定する (世界の座標 [m])
# 仕様は同じフォルダーの README.md。世界の形は worlds/<名前>/world.yaml から読む。
"""Drive the TurtleBot3 to a random goal while avoiding obstacles with /scan.

No map and no memory: each step looks at the current scan only. Position
(dead reckoning from /odom and /imu), velocity output, the goal check and the
result are in common/nav_base.py.

Exit codes: 0 reached the goal, 1 gave up (time limit), 2 could not start.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'common'))
import nav_base  # noqa: E402
from i18n import tr  # noqa: E402
from nav_base import ROBOT_R, wrap  # noqa: E402

V_MAX, W_MAX = nav_base.ROBOT['max_speed'], nav_base.ROBOT['max_turn']   # 速さの上限 (ロボットの設定から) / speed limits [m/s, rad/s]
W_TURN = 1.0                # その場で回るときの速さの上限 / max turn-in-place speed [rad/s]
TURN_IN_PLACE = math.radians(10)  # これより向きがずれていたら、その場で回る
CORRIDOR = ROBOT_R + 0.10   # 通り道の半幅 / half width of the path checked [m]
LOOKAHEAD = 0.8             # 通り道を調べる長さ / length of the path checked [m]


class ReactiveNavigator(nav_base.BaseNavigator):
    def __init__(self, goal_world, spawn, time_limit):
        super().__init__(goal_world, spawn, time_limit)
        self.best = float('inf')
        self.best_t = None
        self.escape_until = None
        self.last_choice = 0.0
        self.mode = None            # ログのための今の動き: 'straight' / 'avoid' / 'narrow'

    def on_start(self, t):
        self.best_t = t

    @staticmethod
    def free_length(pts, th, limit):
        """How far the robot can go straight in direction th before the corridor hits a point."""
        c, s = math.cos(th), math.sin(th)
        best = limit
        for x, y in pts:
            d = x * c + y * s
            lat = -x * s + y * c
            if 0 < d < best and abs(lat) < CORRIDOR:
                best = d
        return best

    def log_mode(self, bearing, choice, dist):
        """Log when the robot starts or stops detouring around an obstacle (changes only)."""
        if choice is None:
            mode = 'narrow'
        elif abs(wrap(choice - bearing)) > math.radians(30):
            mode = 'avoid'
        else:
            mode = 'straight'
        if mode == self.mode:
            return
        if mode == 'narrow':
            self.log('回避', tr('どの向きも狭いため、いちばん空いている向きへその場で回ります', 'Little clearance in every direction, so turning in place toward the most open one'))
        elif mode == 'avoid':
            side = tr('左', 'left') if wrap(choice - bearing) > 0 else tr('右', 'right')
            self.log('回避', tr(f'ゴールの方向がふさがっているため、{side}へ {abs(math.degrees(wrap(choice - bearing))):.0f}° '
                         f'それて進みます (ゴールまで {dist:.2f} m)',
                         f'The way to the goal is blocked, so veering {abs(math.degrees(wrap(choice - bearing))):.0f}° '
                         f'to the {side} ({dist:.2f} m to the goal)'))
        elif self.mode is not None:
            self.log('回避', tr(f'ゴールの方向が空いたので、ゴールへ向かって進みます (ゴールまで {dist:.2f} m)', f'The way to the goal is now open, so heading for the goal ({dist:.2f} m to the goal)'))
        else:
            self.log('回避', tr(f'ゴールの方向が空いているので、ゴールへ向かって進みます (ゴールまで {dist:.2f} m)', f'The way to the goal is open, so heading for the goal ({dist:.2f} m to the goal)'))
        self.mode = mode

    def control(self, t, dist):
        x, y, yaw = self.pose
        dx, dy = self.goal_o[0] - x, self.goal_o[1] - y

        # 行き詰まり: 20 秒近づかなければ、少し下がって向きを変える
        if dist < self.best - 0.05:
            self.best, self.best_t = dist, t
        if self.escape_until is None and t - self.best_t > 20.0:
            self.escape_until = t + 3.0
            self.escape_turn = random.choice((-1, 1))
            self.best, self.best_t = dist, t + 3.0
            self.log('行き詰まり', tr(f'20 秒ゴールに近づけなかったため、少し下がって'
                         f'{"左" if self.escape_turn > 0 else "右"}へ向きを変えます (ゴールまで {dist:.2f} m)',
                         f'No progress toward the goal for 20 s, so backing up a little and turning '
                         f'{"left" if self.escape_turn > 0 else "right"} ({dist:.2f} m to the goal)'))
            self.mode = None
        if self.escape_until is not None:
            if t < self.escape_until - 1.5:
                if nav_base.rear_blocked(self):
                    self.escape_until = t + 1.5            # 後ろにものがある: 下がらず、向きだけ変える
                    self.send(0, 0)
                else:
                    self.send(-0.08, 0)
            elif t < self.escape_until:
                self.send(0, self.escape_turn * W_MAX)
            else:
                self.escape_until = None
            return

        bearing = wrap(math.atan2(dy, dx) - yaw)
        pts = self.scan_points(self.to_robot(self.goal_o))
        need = min(LOOKAHEAD, dist)
        # ゴールに近い向きから順に、通り道が空いている向きを探す (-120°〜120°)
        # 前回選んだ向きに近いものを少し優先し、左右の切り替えのちらつきを防ぐ
        cands = sorted((math.radians(d) for d in range(-120, 121, 5)),
                       key=lambda a: abs(a - bearing) + 0.3 * abs(a - self.last_choice))
        if abs(bearing) > math.radians(120):
            cands.insert(0, bearing)
        choice = None
        for th in cands:
            if self.free_length(pts, th, need) >= need - 1e-6:
                choice = th
                break
        self.last_choice = choice if choice is not None else 0.0
        self.log_mode(bearing, choice, dist)
        if choice is None:                               # どこも狭い: 一番空いている向きへ回る
            choice = max(cands, key=lambda a: self.free_length(pts, a, LOOKAHEAD))
            self.send(0, math.copysign(W_MAX * 0.6, choice))
            return
        # 進みながら大きく回ると車輪が滑り、odom の向きがずれる。
        # 向きが TURN_IN_PLACE より大きくずれているときは、その場で回ってから進む
        if abs(choice) > TURN_IN_PLACE:
            self.send(0.0, math.copysign(min(W_TURN, max(0.3, 1.5 * abs(choice))), choice))
            return
        ahead = self.free_length(pts, choice, LOOKAHEAD)
        v = V_MAX * min(1.0, ahead / LOOKAHEAD) * min(1.0, dist / 0.4)
        self.send(max(0.03, v), 1.5 * choice)            # 向きの小さな直しだけ (最大 0.26 rad/s)


if __name__ == '__main__':
    sys.exit(nav_base.run(ReactiveNavigator, tr('ランダムなゴールへ、地図を持たずに障害物を避けて移動する', 'Drive to a random goal, avoiding obstacles without a map')))
