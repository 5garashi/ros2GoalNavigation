# ファイル名 / File: missions/two_goals/referee.py
# 概要 / Description: 審判: Gazebo の本当の位置で、G1・G2 へのタッチを判定する (ロボットの判断とは別)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Referee for the two-goal mission.

It reads the robot's true pose from Gazebo (/world/default/dynamic_pose/info,
gz-transport) and judges the touches independently of the robot:
  - a touch is the robot centre within TOUCH of the goal point;
  - G1 first, then G2. A touch of G2 before G1 does not count (it is recorded);
  - the mission is complete when G2 is touched after G1.
The robot never reads anything from the referee.
"""
import math
import threading

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from i18n import tr

TOUCH = 0.15        # ロボットの中心がゴールからこの距離以内ならタッチ [m] (床の円の半径)
ROBOT = 'burger'


class Referee:
    def __init__(self, g1, g2, clock):
        """g1, g2: goal points in world coordinates. clock(): returns elapsed simulation seconds."""
        self.g1, self.g2 = g1, g2
        self.clock = clock
        self.lock = threading.Lock()
        self.pose = None              # 本当の位置 (x, y)
        self.g1_at = None             # G1 にタッチした経過秒
        self.g2_at = None             # G1 の後に G2 にタッチした経過秒
        self.g2_early = []            # G1 の前に G2 にタッチした経過秒 (数えない)
        self._in_g2 = False
        self.events = []              # 表示する出来事 (呼ぶ側が取り出す)
        self.node = Node()
        self.ok = self.node.subscribe(Pose_V, '/world/default/dynamic_pose/info', self._on_pose)

    def _on_pose(self, msg):
        for p in msg.pose:
            if p.name == ROBOT:
                with self.lock:
                    self.pose = (p.position.x, p.position.y)
                self._judge()
                return

    def _judge(self):
        with self.lock:
            x, y = self.pose
            t = self.clock()
            if t is None:
                return
            d1 = math.hypot(x - self.g1[0], y - self.g1[1])
            d2 = math.hypot(x - self.g2[0], y - self.g2[1])
            if self.g1_at is None:
                if d1 < TOUCH:
                    self.g1_at = t
                    self.events.append(tr(f'審判: G1 にタッチ ({t:.1f} 秒、本当の位置 ({x:.2f}, {y:.2f}))', f'referee: G1 touched ({t:.1f} s, true position ({x:.2f}, {y:.2f}))'))
                elif d2 < TOUCH and not self._in_g2:
                    self.g2_early.append(t)
                    self.events.append(tr(f'審判: G1 より先に G2 にタッチ ({t:.1f} 秒)。数えません', f'referee: G2 touched before G1 ({t:.1f} s). Not counted'))
            elif self.g2_at is None and d2 < TOUCH:
                self.g2_at = t
                self.events.append(tr(f'審判: G2 にタッチ ({t:.1f} 秒、本当の位置 ({x:.2f}, {y:.2f}))。完了', f'referee: G2 touched ({t:.1f} s, true position ({x:.2f}, {y:.2f})). Done'))
            self._in_g2 = d2 < TOUCH

    def take_events(self):
        with self.lock:
            ev, self.events = self.events, []
        return ev

    def true_pose(self):
        with self.lock:
            return self.pose

    @property
    def complete(self):
        return self.g1_at is not None and self.g2_at is not None
