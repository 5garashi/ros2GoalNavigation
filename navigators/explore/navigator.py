#!/usr/bin/env python3
# ファイル名 / File: navigators/explore/navigator.py
# 概要 / Description: 建物の配置もゴールの位置も知らずに、探しながらレーザーでゴールの棒を見分けて向かうルール
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/explore/navigator.py
#   python3 .../navigator.py --seed 3        # 同じゴールを再現する
# 仕様は同じフォルダーの README.md。
"""Find the goal without being told where it is, then drive to it.

The robot knows neither the walls nor the goal. It explores with the gridmap
occupancy grid: it drives to the nearest frontier (a known free cell next to
an unknown cell). On every scan it looks for the goal markerer's pole: a thin
object (a few beams, under 9 cm wide) standing in front of what is behind it
on both sides. A candidate is accepted after it has been seen at the same
place several times and the map around it is empty (so it is not the end of
a wall). Then the robot plans to the pole and stops when it believes it is
there. The goal position given by run() is used only for the Gazebo marker
and for the progress display; the rule never reads it.
"""
import importlib.util
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'common'))
import nav_base  # noqa: E402
from i18n import tr  # noqa: E402
from nav_base import REACHED  # noqa: E402

_spec = importlib.util.spec_from_file_location('gridmap_navigator', os.path.join(HERE, '..', 'gridmap', 'navigator.py'))
gridmap = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gridmap)
RES, N, OCC_TH = gridmap.RES, gridmap.N, gridmap.OCC_TH

# 棒の見分け方 / pole detection
POLE_MAX_BEAMS = 4          # 棒に当たる光の数の上限 (柱は 5 本以上)
POLE_MAX_WIDTH = 0.09       # 棒の見かけの幅の上限 [m] (棒は 3 cm、柱と壁の端は 30 cm)
POLE_STEP = 0.06            # となりの光との距離の差がこれ以下なら、同じ物 [m]
POLE_GAP = 0.30             # 棒の両どなりの光は、これ以上遠く (背景) [m]
POLE_RANGE = (0.15, 3.0)    # 棒を探す距離の範囲 [m]
POLE_MERGE = 0.20           # 同じ候補とみなす距離 [m]
POLE_CONFIRM = 3            # この回数見たら、棒と決める
POLE_CLEAR_R = 0.25         # 棒のまわりのこの範囲に、壁の升目がほとんどないこと [m]
POLE_CLEAR_MAX = 2          # その範囲の壁の升目の上限 (棒そのものの升目を除く)

# 探し方 / exploration
SEARCH_FROM = 'robot'       # 境目を選ぶ順: robot (ロボットから道のりの近い順) / start (出発点から近い順。3.8.0)
FRONTIER_MIN = 4            # この数より小さい境目のかたまりは無視する (柱の影など)
FRONTIER_EVERY = 1.0        # 行き先の境目を選び直す間隔 [s]
FRONTIER_NEAR = 0.30        # 境目にここまで近づいたら、次の境目を選ぶ [m]
FRONTIER_GIVEUP = 20.0 * nav_base.TIME_SCALE      # この秒数で着けない境目は、あきらめて別の境目へ [s]


class ExploreNavigator(gridmap.GridNavigator):
    KNOWS_GOAL = False
    # 見つけた棒の位置は推定なので数 cm ずれる。そのまわりは広めに、障害物にしない
    # (棒のまわり POLE_CLEAR_R に壁がないことは、棒と決めるときに確かめてある)
    MARKER_R = 0.20

    def __init__(self, goal_world, spawn, time_limit):
        super().__init__(goal_world, spawn, time_limit)
        self.cands = []             # [x, y, 見た回数] odom の座標
        self.pole = None            # 棒と決めた位置 (odom)
        self.frontier = None        # 今向かっている境目 (odom)
        self.frontier_t = -1e9      # 境目を選んだ時刻
        self.frontier_since = 0.0   # 今の境目に向かい始めた時刻
        self.failed = []            # あきらめた境目
        self.det_stamp = None
        self.found_at = None        # 棒を見つけた時刻 (経過秒)
        self.explored = False       # 境目がなくなった
        self.rejected = set()       # 壁の端と判断した候補 (ログを 1 回だけ書く)

    # ---- gridmap の差し替え / gridmap hooks -------------------------------------------
    def target_o(self):
        return self.pole if self.pole is not None else self.frontier

    def marker_o(self):
        return self.pole            # 棒と決めるまでは、棒も障害物として地図に書く

    def status(self):
        if self.pole is not None:
            return tr(f'  ゴールを見つけた ({self.found_at:.1f} 秒)。向かっています  計画 {self.plans} 回', f'  goal found ({self.found_at:.1f} s), heading there  plans {self.plans}')
        n = max((c[2] for c in self.cands), default=0)
        return tr(f'  探しています (候補 {len(self.cands)}、最多 {n} 回)  計画 {self.plans} 回', f'  searching (candidates {len(self.cands)}, highest observation count {n})  plans {self.plans}')

    # ---- 棒を見分ける / pole detection ------------------------------------------------
    def detect_pole(self):
        s = self.scan
        stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
        if stamp == self.det_stamp:
            return
        self.det_stamp = stamp
        lo, hi = s.range_min, s.range_max
        r = [v if lo < v < hi else math.inf for v in s.ranges]
        n = len(r)
        x, y, yaw = self.pose_at(self.stamp_of(s))   # レーザーを測った時刻の位置 (nav_base.pose_at)
        # スキャンの継ぎ目 (0°) をまたぐ物を 1 つにするため、物の切れ目から数え始める (3.8.0。継ぎ目の棒を見落としていた)
        start = next((q for q in range(n) if r[q] == math.inf or abs(r[q] - r[q - 1]) > POLE_STEP), None)
        if start is None:
            return
        t = 0
        while t < n:
            i = (start + t) % n
            if r[i] == math.inf:
                t += 1
                continue
            k = 1
            while t + k < n and r[(i + k) % n] != math.inf and abs(r[(i + k) % n] - r[(i + k - 1) % n]) <= POLE_STEP:
                k += 1
            run = [r[(i + q) % n] for q in range(k)]
            rm = sum(run) / k
            left, right = r[(i - 1) % n], r[(i + k) % n]
            width = rm * k * s.angle_increment
            if (k <= POLE_MAX_BEAMS and width <= POLE_MAX_WIDTH and POLE_RANGE[0] <= rm <= POLE_RANGE[1]
                    and left > rm + POLE_GAP and right > rm + POLE_GAP):
                a = s.angle_min + (i + (k - 1) / 2) * s.angle_increment
                d = rm + 0.015                              # 棒の表面から中心へ
                px = nav_base.SCAN_X + d * math.cos(a)
                py = d * math.sin(a)
                ox = x + px * math.cos(yaw) - py * math.sin(yaw)
                oy = y + px * math.sin(yaw) + py * math.cos(yaw)
                self.add_candidate(ox, oy)
            t += k

    def add_candidate(self, ox, oy):
        for c in self.cands:
            if math.hypot(c[0] - ox, c[1] - oy) < POLE_MERGE:
                c[0] += (ox - c[0]) / (c[2] + 1)
                c[1] += (oy - c[1]) / (c[2] + 1)
                c[2] += 1
                if self.pole is not None:
                    if math.hypot(c[0] - self.pole[0], c[1] - self.pole[1]) < POLE_MERGE:
                        self.pole = (c[0], c[1])        # 見るたびに、棒の位置の推定を直す
                elif c[2] >= POLE_CONFIRM:
                    if self.isolated(c):
                        self.accept(c)
                    elif id(c) not in self.rejected:
                        self.rejected.add(id(c))
                        self.log('候補', tr(f'細い物を ({self.wx(c)}) に {c[2]} 回見ましたが、まわりに壁があるため、'
                         '壁の端と判断しました (ゴールにしない)',
                         f'Saw a thin object at ({self.wx(c)}) {c[2]} times, but there is a wall next to it, '
                         'so it was classified as the end of a wall (not the goal)'))
                return
        self.cands.append([ox, oy, 1])
        if len(self.cands) == 1 or len(self.cands) % 10 == 0:
            self.log('候補', tr(f'細い物を ({ox + self.spawn[0]:.2f}, {oy + self.spawn[1]:.2f}) に見ました。'
                         f'同じ場所で {POLE_CONFIRM} 回見たら棒と決めます (候補 {len(self.cands)} 個目)',
                         f'Saw a thin object at ({ox + self.spawn[0]:.2f}, {oy + self.spawn[1]:.2f}). '
                         f'After {POLE_CONFIRM} sightings at the same place, it counts as a pole (candidate {len(self.cands)})'), echo=False)

    def wx(self, p):
        """An odom point as world-coordinate text."""
        return f'{p[0] + self.spawn[0]:.2f}, {p[1] + self.spawn[1]:.2f}'

    def isolated(self, c):
        """True if the map around c has (almost) no wall cells: a pole, not the end of a wall."""
        cy, cx = self.cell(c)
        k = int(math.ceil(POLE_CLEAR_R / RES))
        cnt = 0
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                if dx * dx + dy * dy <= 1 or (dx * dx + dy * dy) * RES * RES > POLE_CLEAR_R ** 2:
                    continue
                yy, xx = cy + dy, cx + dx
                if 0 <= yy < N and 0 <= xx < N and self.score[yy, xx] >= OCC_TH:
                    cnt += 1
        return cnt <= POLE_CLEAR_MAX

    def accept(self, c):
        self.pole = (c[0], c[1])
        self.found_at = self.now() - self.t0_sim
        self.clear_pole()
        self.path = []
        self.log('発見', tr(f'ゴールの棒を見つけました: 世界の座標で ({self.wx(self.pole)})、'
                         f'{c[2]} 回見て、まわりに壁がないことを確かめました。棒へ向かいます',
                         f'Found the goal pole at world coordinates ({self.wx(self.pole)}): '
                         f'seen {c[2]} times, with no wall around it. Heading for the pole'))
        self.plan_why = tr('棒を見つけた', 'pole found')

    def clear_pole(self):
        """Remove the pole (and nearby stray hits) from the map, so a path to it exists."""
        cy, cx = self.cell(self.pole)
        k = int(math.ceil(self.MARKER_R / RES))
        sl = (slice(max(0, cy - k), cy + k + 1), slice(max(0, cx - k), cx + k + 1))
        if (self.score[sl] >= OCC_TH).any():
            self.score[sl] = np.minimum(self.score[sl], 0)
            wall = self.score >= OCC_TH
            self.blocked = self._dilate(wall, self.inflate_k)
            self.cost = self.make_cost(wall)

    # ---- 境目を選ぶ / frontier ---------------------------------------------------------
    def forget_map(self):
        super().forget_map()
        self.failed = []                   # 地図を消したので、あきらめた境目も忘れる
        self.frontier = None

    def unexplored(self):
        """Cells still to be looked at. Here: cells the map has not seen. A subclass may add more."""
        return self.score == 0

    def pick_frontier(self):
        """The nearest reachable frontier cell (BFS over cells that are not blocked)."""
        unknown = self.unexplored()
        free = (self.score < 0) & ~self.blocked
        near_unknown = np.zeros_like(unknown)
        near_unknown[1:, :] |= unknown[:-1, :]
        near_unknown[:-1, :] |= unknown[1:, :]
        near_unknown[:, 1:] |= unknown[:, :-1]
        near_unknown[:, :-1] |= unknown[:, 1:]
        fr = free & near_unknown
        # 小さいかたまりは除く / drop small frontier clusters
        fl = fr.tolist()
        seen = set()
        big = set()
        for yy, xx in zip(*np.nonzero(fr)):
            if (yy, xx) in seen:
                continue
            comp, stack = [], [(yy, xx)]
            seen.add((yy, xx))
            while stack:
                c = stack.pop()
                comp.append(c)
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        q = (c[0] + dy, c[1] + dx)
                        if 0 <= q[0] < N and 0 <= q[1] < N and q not in seen and fl[q[0]][q[1]]:
                            seen.add(q)
                            stack.append(q)
            if len(comp) >= FRONTIER_MIN:
                big.update(comp)
        if not big:
            return None
        # 近い順に探す / breadth-first from the robot
        blocked = self.blocked.copy()
        start = self.cell(self.pose)
        k = int(gridmap.INFLATE / RES)
        blocked[max(0, start[0] - k):start[0] + k + 1, max(0, start[1] - k):start[1] + k + 1] = False
        bl = blocked.tolist()
        x, y, _ = self.pose
        origin = getattr(self, 'start_xy', None) if SEARCH_FROM == 'start' else None
        best = None
        frontier = [start]
        seen = {start}
        while frontier:
            nxt = []
            for c in frontier:
                if c in big:
                    p = self.center(c)
                    if (math.hypot(p[0] - x, p[1] - y) > FRONTIER_NEAR
                            and all(math.hypot(p[0] - f[0], p[1] - f[1]) > 0.4 for f in self.failed)):
                        if origin is None:
                            return p
                        d0 = math.hypot(p[0] - origin[0], p[1] - origin[1])   # 出発点から近い順 (行ける境目の中で)
                        if best is None or d0 < best[0]:
                            best = (d0, p)
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    q = (c[0] + dy, c[1] + dx)
                    if 0 <= q[0] < N and 0 <= q[1] < N and q not in seen and not bl[q[0]][q[1]]:
                        seen.add(q)
                        nxt.append(q)
            frontier = nxt
        return best[1] if best else None

    # ---- 走らせる / drive -------------------------------------------------------------
    def control(self, t, dist):
        # dist (本当のゴールまでの距離) は使わない / the true distance is not used
        new_scan = self.update_map()
        self.publish_map(t)
        self.detect_pole()
        x, y, _ = self.pose

        if self.pole is not None:
            self.clear_pole()
            d = math.hypot(self.pole[0] - x, self.pole[1] - y)
            if d < REACHED:
                self.send(0, 0, ramp=False)
                self.done = 'reached'
                self.log('到着', tr(f'見つけた棒まで {d:.2f} m になったので、着いたと判断して止まりました', f'Stopped {d:.2f} m from the pole found, judging that the goal was reached'))
                return
            self.drive(t, new_scan)
            return

        # 探す: 境目へ向かう / explore: go to a frontier
        if self.frontier is not None:
            near = math.hypot(self.frontier[0] - x, self.frontier[1] - y) < FRONTIER_NEAR
            if t - self.frontier_since > FRONTIER_GIVEUP:
                self.log('あきらめ', tr(f'境目 ({self.wx(self.frontier)}) に {FRONTIER_GIVEUP:.0f} 秒で着けなかったため、'
                         '別の境目へ向かいます',
                         f'Did not reach the frontier ({self.wx(self.frontier)}) in {FRONTIER_GIVEUP:.0f} s, '
                         'so heading for another frontier'))
                self.failed.append(self.frontier)
                self.frontier = None
            elif near:
                self.frontier = None
        if self.frontier is None or t - self.frontier_t >= FRONTIER_EVERY:
            self.frontier_t = t
            f = self.pick_frontier()
            if f is not None and (self.frontier is None or math.hypot(f[0] - self.frontier[0], f[1] - self.frontier[1]) > 0.3):
                self.frontier = f
                self.frontier_since = t
                self.log('境目', tr(f'まだ見ていない所との境目 ({self.wx(f)}) へ向かいます '
                         f'(ロボットから {math.hypot(f[0] - x, f[1] - y):.2f} m)',
                         f'Heading for the frontier bordering unexplored space ({self.wx(f)}) '
                         f'({math.hypot(f[0] - x, f[1] - y):.2f} m from the robot)'))
            explored = f is None and self.frontier is None
            if explored and not self.explored:
                self.log('見回し', tr('向かえる境目がありません。その場で回って見回します', 'No frontier to head for. Turning on the spot to look around'))
            elif not explored and self.explored:
                self.log('境目', tr('見回して、向かえる境目が見つかりました', 'Looked around and found a frontier to head for'))
            self.explored = explored
        if self.frontier is None:
            self.watch_progress(t)
            self.send(0.0, 0.5)            # 行き先がない: その場で回って見回す
            return
        self.drive(t, new_scan)
        if self.no_path:                   # 道がない境目は、あきらめる
            self.log('あきらめ', tr(f'境目 ({self.wx(self.frontier)}) までの道がないため、別の境目へ向かいます', f'No path to the frontier ({self.wx(self.frontier)}), so heading for another frontier'))
            self.failed.append(self.frontier)
            self.frontier = None


if __name__ == '__main__':
    sys.exit(nav_base.run(ExploreNavigator, tr('建物の配置もゴールの位置も知らずに、探してゴールの棒を見つけて向かう', 'Without knowing the building layout or the goal position, search for the goal pole and drive to it')))
