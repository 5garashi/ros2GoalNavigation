# ファイル名 / File: missions/goals/referee.py
# 概要 / Description: 審判: Gazebo の本当の位置で、行けるゴールへのタッチを順に判定する (ロボットの判断とは別)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Referee for the goals mission (based on missions/three_goals/referee.py).

It reads the robot's true pose from Gazebo (/world/default/dynamic_pose/info,
gz-transport) and judges the touches independently of the robot:
  - a touch is the robot centre within TOUCH of the goal point;
  - the goals that count are the placed goals without a fence, in the order
    G1, G2, G3 (absent and fenced goals are skipped). Touching a later goal
    before an earlier one does not count (it is recorded);
  - the run is complete when every counted goal was touched in order. With no
    counted goal, the run is complete when the robot stops (judged by the caller).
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
    def __init__(self, goals, fenced, clock, log):
        """goals: {k: (x, y) or None} in world coordinates. fenced: goal numbers with a fence.
        clock(): elapsed sim seconds. log(tag, text)."""
        self.order = [k for k in sorted(goals) if goals[k] is not None and k not in fenced]   # 行けるゴールの順
        self.goals = goals
        self.clock = clock
        self.log = log
        self.lock = threading.Lock()
        self.pose = None              # 本当の位置 (x, y)
        self.next = 0                 # 次にタッチすべきゴール (self.order の番号)
        self.touched = {}             # k: 順に正しくタッチした経過秒
        self.early = []               # (k, 秒): 順番より先にタッチした (数えない)
        self.inside = set()           # いま中にいるゴール (同じタッチを何度も数えない)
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
            for k in self.order:
                gx, gy = self.goals[k]
                now_in = math.hypot(x - gx, y - gy) < TOUCH
                if now_in and k not in self.inside:
                    i = self.order.index(k)
                    if i == self.next:
                        self.touched[k] = t
                        self.next += 1
                        rest = tr('。すべて完了', '. All done') if self.complete else ''
                        self.log('審判', tr(f'G{k} にタッチ (経過 {t:.1f} 秒、本当の位置 ({x:.2f}, {y:.2f})){rest}', f'G{k} touched (elapsed {t:.1f} s, true position ({x:.2f}, {y:.2f})){rest}'))
                    elif i > self.next:
                        self.early.append((k, t))
                        self.log('審判', tr(f'G{k} に順番より先にタッチ (経過 {t:.1f} 秒)。数えません', f'G{k} touched before its turn (elapsed {t:.1f} s). Not counted'))
                if now_in:
                    self.inside.add(k)
                else:
                    self.inside.discard(k)

    def true_pose(self):
        with self.lock:
            return self.pose

    @property
    def complete(self):
        return self.next == len(self.order)
