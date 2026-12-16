#!/usr/bin/env python3
# ファイル名 / File: missions/three_goals/navigator.py
# 概要 / Description: 3 つのゴールのルール: 世界もゴールも知らずに探し、置かれたゴールに G1→G2→G3 の順にタッチする
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。世界を起動し、teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/navigator.py            # ランダム
#   python3 .../navigator.py --seed 3                                  # 同じ配置を再現する
#   python3 .../navigator.py --g1 1.5 1.0 --g3 -1 -2                   # 決めて置く (書かないゴールは置かない)
#   python3 .../navigator.py --spacing 0.10                            # G2・G3 の棒の間 (0.10〜0.25 m、省略時 0.20)
#   python3 .../navigator.py --none                                    # ゴールを 1 つも置かない
# 仕様は同じフォルダーの README.md。記録は同じフォルダーの logs/ に残る。
"""Three-goal mission.

Up to three goals are placed at random; each may be absent:
  G1 one red pole, G2 two blue poles, G3 three yellow poles (triangle).
The robot knows neither the walls nor the goals. It explores like the explore
rule (frontiers on the gridmap occupancy grid), and tells the goals apart by the
largest number of poles it has seen together at one place in one scan.

It touches the goals in the order G1, G2, G3. A goal found before its turn is
remembered and kept away from. When the whole area has been explored and the
goal whose turn it is was not found, that goal is logged as missing and
skipped. With no goal at all, the robot stops after exploring everything.

Every event (goal found, kind revised, area explored, goal missing, touch,
referee) is written with the time to logs/<date>.log, and the pose is written
once a second to logs/<date>.csv.

The goal positions chosen here are used only for the Gazebo markers, RViz2
and the referee (referee.py), which judges the touches with the true pose.
"""
import argparse
import importlib.util
import math
import os
import random
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'common'))
sys.path.insert(0, HERE)
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

import markers  # noqa: E402
import nav_base  # noqa: E402
from i18n import tag as _tag, tr  # noqa: E402
import referee  # noqa: E402
import world_spec  # noqa: E402

_spec = importlib.util.spec_from_file_location('explore_navigator',
                                               os.path.join(ROOT, 'navigators', 'explore', 'navigator.py'))
explore = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(explore)
gridmap = explore.gridmap
RES, N, OCC_TH = gridmap.RES, gridmap.N, gridmap.OCC_TH

GOALS = (1, 2, 3)
P_PRESENT = 0.7             # ランダムに置くとき、それぞれのゴールを置く確率
CONFIRM = {1: 5, 2: 3, 3: 3}  # その本数で同時に見えた回数がこれ以上で、そのゴールと決める
CLUSTER_STEP = 0.15         # となりの光との距離の差がこれ以下なら、同じ物 (目印は棒が前後に並ぶので広め) [m]
PIECE_DEPTH = 0.03          # 棒 1 本の奥行きの上限 (棒は直径 3 cm。斜めに見た壁の面は奥へ長い) [m]
IN_STEP = 0.04              # 1 つの物の中で、距離がこれ以上変われば別の棒 [m]
LINK = 0.27                 # 1 回のスキャンで、この距離以内に並んだ棒は同じ目印 (棒の間の 1.35 倍) [m]
GAP = (0.13, 0.27)          # 同じ目印の棒どうしの距離の範囲 (棒の間の 0.65〜1.35 倍) [m]
SPACING_RANGE = (0.10, 0.25)  # --spacing で選べる棒の間の範囲 [m]
LONE_R = 0.35               # 目印のまわりのこの範囲に、ほかの棒がないこと [m]
MERGE = 0.20                # 別々のスキャンで見た目印を、同じ候補とみなす距離 [m]
RING = (0.20, 0.30)         # 目印の中心からこの距離の輪に、壁の升目がほとんどないこと (壁の端ではない) [m]
RING_MAX = 3
SAME_KIND_R = 0.5           # 同じ種類の候補がこの距離以内に 2 つあれば、同じゴール [m]
R_GOAL = {1: 0.20, 2: 0.28, 3: 0.30}  # 目指すゴールのまわりの、壁にしない範囲 [m]
KEEP_OUT = 0.40             # 順番がまだのゴールのまわりのこの範囲に入らない [m]
TOUCH_ROBOT = 0.06          # ロボットが「タッチした」と判断する距離 (審判の 0.15 m より内側を狙う) [m]
TOUCH_PAUSE = 1.0           # タッチしたら、この秒数止まる [s]
VIEW_DIST = 1.0             # 目印からこの距離以内で見たときだけ、見た向きを数える (遠いと細い棒を見落とす) [m]
VIEW_SPAN = math.radians(30)  # G1・G2 は、見た向きの広がりがこれ以上になってからタッチする (3 本の棒が隠れて見える向きは ±9°、60° ごと)
VIEW_START = 0.6            # 目印にこの距離まで近づいても向きが足りなければ、横へ回って見直す [m]
VIEW_STAND = 0.45           # 見直す位置の、目印からの距離 [m]
VIEW_TURN = math.radians(45)  # 見直す位置は、今の向きからこの角度だけ回った所
VIEW_TIMEOUT = 25.0 * nav_base.TIME_SCALE         # 見直す位置にこの秒数で着けなければ、反対側を試す。両方だめならそのまま進む [s]
NONE_WAIT = 2.0             # 行き先の境目がない状態が、止まったままこの秒数続いたら (スキャン約 10 回)、調べ終えたとみなす [s]
SEARCH_R = explore.POLE_RANGE[1]  # 棒を探す距離の上限。地図はこれより遠く (3.4 m) まで書くので、この距離以内で見た所を別に記録する [m]
TIME_LIMIT = 900.0          # あきらめるまでの秒数 (シミュレーション時間)
STATUS_EVERY = 2.0          # 状態をログに書く間隔 [s]
CSV_EVERY = 1.0             # 位置を CSV に書く間隔 [s]


def set_spacing(spacing):
    """Use markers spacing (centre to centre) for both the markers and the grouping of poles."""
    global LINK, GAP
    markers.SPACING = spacing
    LINK = 1.35 * spacing
    GAP = (0.65 * spacing, 1.35 * spacing)


class RunLog:
    """Write events to logs/<name>.log (and the terminal) and the pose to logs/<name>.csv."""

    def __init__(self, base):
        os.makedirs(os.path.dirname(base), exist_ok=True)
        self.path = base + '.log'
        self.csv_path = base + '.csv'
        self.f = open(self.path, 'w', encoding='utf-8')
        self.csv = open(self.csv_path, 'w', encoding='utf-8')
        self.csv.write(tr('時刻,経過秒,段階,推定x,推定y,推定向き度,本当のx,本当のy,目指す点x,目指す点y\n', 'time,elapsed_s,phase,est_x,est_y,est_yaw_deg,true_x,true_y,target_x,target_y\n'))
        self.lock = threading.Lock()
        self.clock = lambda: None

    def __call__(self, tag, text, echo=True):
        el = self.clock()
        head = time.strftime('%H:%M:%S') + (tr('  経過 {:6.1f} 秒', '  elapsed {:6.1f} s').format(el) if el is not None
                                             else tr('  経過     -    ', '  elapsed     -  '))
        line = f'{head}  [{_tag(tag)}] {text}'
        with self.lock:
            self.f.write(line + '\n')
            self.f.flush()
        if echo:
            print('  ' + line, flush=True)

    def row(self, values):
        with self.lock:
            self.csv.write(','.join(values) + '\n')
            self.csv.flush()

    def close(self):
        self.f.close()
        self.csv.close()


class Cand:
    """A place where poles were seen together: a goal candidate (odom coordinates)."""

    def __init__(self, x, y, count):
        self.x, self.y = x, y     # 中心の推定 (いちばん多い本数で見えたときの平均)
        self.m = count            # 同時に見えた本数の最大
        self.k = 1                # 中心の推定に使った回数
        self.n = {1: 0, 2: 0, 3: 0}
        self.n[count] = 1
        self.kind = None          # 決めたゴールの番号 (1〜3)
        self.views = []           # 近くで見たときの、目印から見たロボットの向き [rad]

    def add_view(self, robot):
        if robot is not None and math.hypot(robot[0] - self.x, robot[1] - self.y) <= VIEW_DIST:
            self.views.append(math.atan2(robot[1] - self.y, robot[0] - self.x))

    def span(self):
        """Angle covered by the close views (360° minus the largest gap between them)."""
        if len(self.views) < 2:
            return 0.0
        a = sorted(v % (2 * math.pi) for v in self.views)
        gaps = [b - c for c, b in zip(a, a[1:])] + [a[0] + 2 * math.pi - a[-1]]
        return 2 * math.pi - max(gaps)

    def observe(self, x, y, count):
        self.n[count] += 1
        if count > self.m:                       # もっと多い本数で見えた: 推定をやり直す
            self.m, self.k = count, 1
            self.x, self.y = x, y
        elif count == self.m:
            self.k += 1
            self.x += (x - self.x) / self.k
            self.y += (y - self.y) / self.k


class ThreeGoalNavigator(explore.ExploreNavigator):
    KNOWS_GOAL = False

    def __init__(self, goals_world, spawn, time_limit, log, true_pose):
        super().__init__(spawn, spawn, time_limit)           # 1 つのゴールのしくみは使わない
        self.goals_w = goals_world                          # 表示と審判のためだけ。ルールは使わない
        self.goals_o = {k: (g[0] - spawn[0], g[1] - spawn[1]) if g else None for k, g in goals_world.items()}
        self.log = log
        self.true_pose = true_pose                          # CSV に書くためだけ。ルールは使わない
        self.cands3 = []                                    # Cand の並び
        self.by_kind = {}                                   # 決めたゴール: 番号 -> Cand
        self._hits = []
        self.stage = 0                                      # GOALS[stage] が今の順番
        self.touched = {}                                   # 番号 -> ロボットがタッチしたと判断した経過秒
        self.missing = {}                                   # 番号 -> 無いと判断した経過秒
        self.explored_all = False                           # 全域を調べ終えた
        self.retried = False                                # あきらめた境目を、もう一度確かめた
        self.none_since = None                              # 行き先の境目がなくなった時刻
        self.searched = np.zeros((N, N), bool)              # 棒を探せる距離 (SEARCH_R) 以内で見た升目
        self.pause_until = None
        self.announced = None                               # ログに書いた「今していること」
        self.last_csv = -1e9
        self.warned = set()
        self.view_pt = None                                 # 本数を見直すために回る位置 (odom)
        self.view_side = 0                                  # 試した側の数 (0, 1, 2)
        self.view_since = None
        self.view_ok = set()                                # 本数を確かめ終えた候補 (id)

    # ---- 状態 / state -----------------------------------------------------------------
    def current(self):
        return GOALS[self.stage] if self.stage < len(GOALS) else None

    def known(self, k):
        c = self.by_kind.get(k)
        return (c.x, c.y) if c else None

    def w(self, p):
        """odom -> world, as text."""
        return f'({p[0] + self.spawn[0]:.2f}, {p[1] + self.spawn[1]:.2f})'

    def el(self):
        return self.now() - self.t0_sim if self.t0_sim else 0.0

    def phase(self):
        k = self.current()
        if k is None:
            return tr('終わり', 'finished')
        if self.view_pt is not None:
            return tr(f'G{k}の本数を確かめる', f'count G{k} poles')
        return tr(f'G{k}へ向かう', f'to G{k}') if self.known(k) else tr(f'G{k}を探す', f'find G{k}')

    # ---- gridmap の差し替え / gridmap hooks -------------------------------------------
    def target_o(self):
        if self.view_pt is not None:
            return self.view_pt
        k = self.current()
        g = self.known(k) if k else None
        return g if g is not None else self.frontier

    def marker_o(self):
        k = self.current()
        return self.known(k) if k else None

    def update_map(self):
        new = super().update_map()
        if new:
            self.mark_searched()
        return new

    def mark_searched(self):
        """Record the cells this scan saw within SEARCH_R. The map is drawn out to 3.4 m, but poles
        are looked for only within 3.0 m: a cell seen only from farther is in the map but has not
        been searched for poles."""
        s = self.scan
        x, y, yaw = self.pose_at(self.stamp_of(s))
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        valid = np.isfinite(r) & (r > s.range_min)
        reach = np.where(valid, np.minimum(r, SEARCH_R), 0.0)
        ox = x + nav_base.SCAN_X * math.cos(yaw)
        oy = y + nav_base.SCAN_X * math.sin(yaw)
        ca, sa = np.cos(a + yaw), np.sin(a + yaw)
        d = np.arange(0, SEARCH_R + RES, RES * 0.8, dtype=np.float32)[None, :]
        m = d <= reach[:, None]
        ix = ((ox + d * ca[:, None])[m] + gridmap.SIZE) / RES
        iy = ((oy + d * sa[:, None])[m] + gridmap.SIZE) / RES
        ix, iy = ix.astype(int), iy.astype(int)
        ok = (ix >= 0) & (ix < N) & (iy >= 0) & (iy < N)
        self.searched[iy[ok], ix[ok]] = True

    def unexplored(self):
        """Cells not yet seen, plus free cells seen only from beyond SEARCH_R (not yet searched for poles)."""
        return (self.score == 0) | ((self.score < 0) & ~self.searched)

    def forget_map(self):
        super().forget_map()
        self.searched[:] = False
        self.explored_all = False
        self.retried = False
        self.none_since = None
        self.log('地図', tr('見つけたゴールの位置は覚えています', 'Keeping the positions of the goals already found'))

    # ---- 棒の見分け / pole grouping -----------------------------------------------------
    def detect_pole(self):
        """Find markers as one small object, then count the poles inside it.

        explore.detect_pole needs far background on both sides of each pole. When the poles of
        one marker stand close (10 cm), the light between two poles hits the pole behind them,
        so no pole passes. Here a run of light that stays near (CLUSTER_STEP) is one object;
        if both its sides are far background and it is no wider than a marker, it is split at
        each step in range (IN_STEP) and every piece no wider than a pole is one pole.
        """
        s = self.scan
        stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
        if stamp == self.det_stamp:
            return
        self.det_stamp = stamp
        lo, hi = s.range_min, s.range_max
        r = [v if lo < v < hi else math.inf for v in s.ranges]
        n = len(r)
        da = s.angle_increment
        rx, ry, ryaw = self.pose_at(self.stamp_of(s))   # レーザーを測った時刻のロボットの位置
        span_max = 1.2 * markers.SPACING + explore.POLE_MAX_WIDTH   # 目印の幅の上限
        link = 1.35 * markers.SPACING
        # 1) 光の並びを、距離が続いている所 (CLUSTER_STEP) で物に分ける。スキャンの継ぎ目をまたぐ物は 1 つにする
        start = next((k for k in range(n) if r[k] == math.inf or abs(r[k] - r[k - 1]) > CLUSTER_STEP), None)
        if start is None:
            return                                         # 1 つの物しか見えない (目印ではない)
        runs, cur = [], None
        for t in range(n):
            k = (start + t) % n
            if r[k] == math.inf or (cur and abs(r[k] - r[(k - 1) % n]) > CLUSTER_STEP):
                if cur:
                    runs.append(cur)
                cur = None
            if r[k] != math.inf:
                cur = (cur or []) + [k]
        if cur:
            runs.append(cur)
        pt = lambda k: (r[k] * math.cos(k * da), r[k] * math.sin(k * da))
        dist = lambda k1, k2: math.hypot(pt(k1)[0] - pt(k2)[0], pt(k1)[1] - pt(k2)[1])
        near = [min(r[k] for k in run) for run in runs]
        # 2) 近くに並び、その間が奥 (背景) だけの物どうしを、1 つの目印の候補にまとめる
        groups, u = [], 0
        while u < len(runs):
            g = [u]
            v = u + 1
            while v < len(runs):
                if dist(runs[g[-1]][-1], runs[v][0]) <= link and dist(runs[u][0], runs[v][-1]) <= span_max:
                    if all(near[w] > max(near[q] for q in g + [v]) + explore.POLE_GAP for w in range(g[-1] + 1, v)):
                        g.append(v)
                        v += 1
                        continue
                if near[v] > min(near[q] for q in g) + explore.POLE_GAP and v - g[-1] <= 2:
                    v += 1                                 # 間の背景を飛ばして、次の物を見る
                    continue
                break
            groups.append(g)
            u = g[-1] + 1
        # 3) まとまりの外側が奥に抜けていて、目印より広くなければ、中を棒に分ける
        for g in groups:
            first, last = runs[g[0]][0], runs[g[-1]][-1]
            nr = min(near[q] for q in g)
            left, right = r[(first - 1) % n], r[(last + 1) % n]
            if not (explore.POLE_RANGE[0] <= nr <= explore.POLE_RANGE[1]
                    and left > nr + explore.POLE_GAP and right > nr + explore.POLE_GAP
                    and dist(first, last) <= span_max):
                continue
            pieces = []
            for q in g:
                run, a = runs[q], 0
                for t in range(len(run)):
                    if t == len(run) - 1 or abs(r[run[t + 1]] - r[run[t]]) > IN_STEP:
                        pieces.append(run[a:t + 1])
                        a = t + 1
            rms = [sum(r[k] for k in pc) / len(pc) for pc in pieces]
            if any(rm * len(pc) * da > explore.POLE_MAX_WIDTH or max(r[k] for k in pc) - min(r[k] for k in pc) > PIECE_DEPTH
                   for pc, rm in zip(pieces, rms)):
                continue
            for pc, rm in zip(pieces, rms):
                mid = pc[0] + ((pc[-1] - pc[0]) % n) / 2
                ang = s.angle_min + mid * da
                d = rm + 0.015                              # 棒の表面から中心へ
                px = nav_base.SCAN_X + d * math.cos(ang)
                py = d * math.sin(ang)
                self.add_candidate(rx + px * math.cos(ryaw) - py * math.sin(ryaw),
                                   ry + px * math.sin(ryaw) + py * math.cos(ryaw))

    def add_candidate(self, ox, oy):
        self._hits.append((ox, oy))                       # explore.detect_pole から: このスキャンで見えた棒

    def sort_hits(self):
        """Group this scan's poles: 1, 2 or 3 poles side by side are one marker."""
        hits, self._hits = self._hits, []
        groups = []
        for h in hits:
            near = [g for g in groups if any(math.hypot(h[0] - p[0], h[1] - p[1]) <= LINK for p in g)]
            merged = [h]
            for g in near:
                merged += g
                groups.remove(g)
            groups.append(merged)
        for g in groups:
            if len(g) > 3:
                continue
            if any(math.hypot(o[0] - p[0], o[1] - p[1]) < LONE_R for o in hits if o not in g for p in g):
                continue                                   # すぐ近くにほかの棒: 目印の形ではない
            if any(not GAP[0] <= math.hypot(a[0] - b[0], a[1] - b[1]) <= GAP[1]
                   for i, a in enumerate(g) for b in g[i + 1:]):
                continue
            cx = sum(p[0] for p in g) / len(g)
            cy = sum(p[1] for p in g) / len(g)
            best = min(self.cands3, key=lambda c: math.hypot(c.x - cx, c.y - cy), default=None)
            if best is not None and math.hypot(best.x - cx, best.y - cy) < MERGE:
                best.observe(cx, cy, len(g))
            else:
                best = Cand(cx, cy, len(g))
                self.cands3.append(best)
            best.add_view(self.pose)

    def ring_clear(self, c):
        """Few wall cells on a ring around c: a marker standing free, not the end of a wall."""
        cy, cx = self.cell((c.x, c.y))
        k = int(math.ceil(RING[1] / RES))
        cnt = 0
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                d = math.hypot(dx, dy) * RES
                if not RING[0] <= d <= RING[1]:
                    continue
                yy, xx = cy + dy, cx + dx
                if 0 <= yy < N and 0 <= xx < N and self.score[yy, xx] >= OCC_TH:
                    cnt += 1
        return cnt <= RING_MAX

    def classify(self):
        for c in self.cands3:
            m = c.m
            if c.kind is not None and c.kind >= m:
                continue
            if c.n[m] < CONFIRM[m] or not self.ring_clear(c):
                continue
            # 本数の多い目印のすぐそば: その目印の棒が隠れて少なく見えただけ (ゴールどうしは GOAL_MIN_DIST 以上離れる)
            # next to a marker with more poles: the same marker seen with fewer poles because one is hidden (goals are at least GOAL_MIN_DIST apart)
            big = next(((j, o) for j, o in self.by_kind.items()
                        if j > m and o is not c and math.hypot(o.x - c.x, o.y - c.y) < SAME_KIND_R), None)
            if big is not None:
                old = c.kind
                c.kind = -1
                if old is not None and old > 0 and self.by_kind.get(old) is c:
                    j, o = big
                    self.drop_kind(c, old, f'G{j} {self.w((o.x, o.y))} の棒が隠れて、少なく見えたものでした',
                                   f'was G{j} at {self.w((o.x, o.y))} seen with fewer poles because one was hidden')
                continue
            other = self.by_kind.get(m)
            if other is not None and other is not c:
                if math.hypot(other.x - c.x, other.y - c.y) < SAME_KIND_R:
                    old = c.kind
                    c.kind = -1                            # 同じゴールの別の候補: 使わない
                    if old is not None and old > 0 and self.by_kind.get(old) is c:
                        self.drop_kind(c, old,
                                       f'すでに見つけた G{m} {self.w((other.x, other.y))} と同じ目印でした ({m} 本)',
                                       f'is the same marker as G{m} already found at {self.w((other.x, other.y))} ({m} poles)')
                elif (m, id(c)) not in self.warned:
                    self.warned.add((m, id(c)))
                    self.log('注意', tr(f'G{m} らしい目印が別の場所 {self.w((c.x, c.y))} にも見えました。'
                     f'先に見つけた {self.w((other.x, other.y))} を G{m} とします',
                     f'Another possible G{m} marker was seen at {self.w((c.x, c.y))}. '
                     f'Keeping {self.w((other.x, other.y))}, found first, as G{m}'))
                continue
            old = c.kind
            if old is not None and old > 0 and self.by_kind.get(old) is c:
                del self.by_kind[old]
            c.kind = m
            self.by_kind[m] = c
            for j, o in list(self.by_kind.items()):     # 少なく見えていた同じ目印の候補を外す
                if j < m and o is not c and math.hypot(o.x - c.x, o.y - c.y) < SAME_KIND_R:
                    o.kind = -1
                    self.drop_kind(o, j, f'G{m} {self.w((c.x, c.y))} の棒が隠れて少なく見えたものでした',
                                   f'was G{m} at {self.w((c.x, c.y))} seen with fewer poles because one was hidden')
            seen = tr(f'{m} 本並んで {c.n[m]} 回見えた', f'observations as {m} pole{"s" if m != 1 else ""} side by side: {c.n[m]}')
            if old is not None and old > 0:
                self.log('見直し', tr(f'G{old} と思っていた目印は G{m} でした ({seen})。位置 {self.w((c.x, c.y))}'
                     + (f'。G{old} にはタッチ済みと判断していました' if old in self.touched else ''),
                     f'The marker taken for G{old} is G{m} ({seen}). Position {self.w((c.x, c.y))}'
                     + (f'. The robot had already recorded G{old} as touched' if old in self.touched else '')))
                if old in self.touched:
                    self.undo_touch(old)
                self.view_ok.discard(id(c))
                if self.current() == old:
                    self.end_view()
            else:
                turn = self.current()
                note = ''
                if turn is not None and m > turn:
                    note = tr('。順番がまだなので、位置を覚えて近づきません', '. Not its turn yet, so saving its position and not going near it')
                elif m in self.touched or m in self.missing or (turn is None or m < turn):
                    note = tr('。順番は過ぎています', '. Its turn has passed')
                self.log('発見', tr(f'G{m}（{markers.LABELS[m]}）を見つけました: 位置 {self.w((c.x, c.y))}、{seen}{note}', f'Found G{m} ({markers.LABELS[m]}): position {self.w((c.x, c.y))}, {seen}{note}'))

    # ---- 地図の手直し / map edits ------------------------------------------------------
    def clear_around(self, p, r):
        cy, cx = self.cell(p)
        k = int(math.ceil(r / RES))
        sl = (slice(max(0, cy - k), cy + k + 1), slice(max(0, cx - k), cx + k + 1))
        if (self.score[sl] >= OCC_TH).any():
            self.score[sl] = np.minimum(self.score[sl], 0)
            wall = self.score >= OCC_TH
            self.blocked = self._dilate(wall, self.inflate_k)
            self.cost = np.where(self._dilate(wall, self.soft_k), 1.0 + gridmap.SOFT_COST, 1.0).astype(np.float32)

    def keep_out(self, turn):
        """Goals whose turn has not come yet are no-go zones (touching them now does not count)."""
        k_out = int(math.ceil(KEEP_OUT / RES))
        yy, xx = np.ogrid[-k_out:k_out + 1, -k_out:k_out + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= KEEP_OUT ** 2
        for k, c in self.by_kind.items():
            if turn is None or k <= turn:
                continue
            cy, cx = self.cell((c.x, c.y))
            y0, x0 = cy - k_out, cx - k_out
            ys, xs = max(0, y0), max(0, x0)
            ye, xe = min(N, cy + k_out + 1), min(N, cx + k_out + 1)
            if ys < ye and xs < xe:
                self.blocked[ys:ye, xs:xe] |= disk[ys - y0:ye - y0, xs - x0:xe - x0]

    # ---- 毎回の処理 / every step --------------------------------------------------------
    def step(self):
        if self.done or self.pose is None or self.scan is None:
            return
        t = self.now()
        if t == 0.0:
            return
        if self.t0_sim is None:
            self.t0_sim, self.t0_wall = t, time.time()
            self.log('開始', tr('ロボットが動き始めました', 'The robot started moving'))
        self.publish_marker()
        el = t - self.t0_sim
        if el > self.time_limit:
            self.send(0, 0, ramp=False)
            self.done = 'timeout'
            self.log('停止', tr(f'{self.time_limit:.0f} 秒たっても終わらなかったため、止めました', f'Stopped: not finished within {self.time_limit:.0f} s'))
            return
        if t - self.last_print >= STATUS_EVERY:
            self.last_print = t
            self.log_status()
        if t - self.last_csv >= CSV_EVERY:
            self.last_csv = t
            self.write_csv(el)
        self.control(t, None)

    def log_status(self):
        x, y, _ = self.pose
        found = tr('・', ', ').join(f'G{k}' for k in sorted(self.by_kind)) or tr('なし', 'none')
        true = []
        for k in GOALS:
            g = self.goals_o[k]
            true.append(f'G{k} {math.hypot(g[0] - x, g[1] - y):.2f} m' if g else tr(f'G{k} 無し', f'G{k}: not placed'))
        self.log('状態', tr(f'{self.phase():8s}  推定位置 {self.w((x, y))}  見つけたゴール {found}  '
                           f'計画 {self.plans} 回  (ロボットは知らない) 本当の距離: {" / ".join(true)}',
                           f'{self.phase():8s}  estimated position {self.w((x, y))}  goals found {found}  '
                           f'plans {self.plans}  true distances (unknown to the robot): {" / ".join(true)}'))

    def write_csv(self, el):
        x, y, yaw = self.pose
        tp = self.true_pose()
        tg = self.target_o()
        f = lambda v: f'{v:.3f}'  # noqa: E731
        self.log.row([time.strftime('%H:%M:%S'), f'{el:.1f}', self.phase(),
                      f(x + self.spawn[0]), f(y + self.spawn[1]), f'{math.degrees(yaw):.1f}',
                      f(tp[0]) if tp else '', f(tp[1]) if tp else '',
                      f(tg[0] + self.spawn[0]) if tg else '', f(tg[1] + self.spawn[1]) if tg else ''])

    def announce(self, key, tag, text):
        if self.announced != key:
            self.announced = key
            self.log(tag, text)

    def control(self, t, dist):
        new_scan = self.update_map()
        self.publish_map(t)
        self.detect_pole()
        self.sort_hits()
        self.classify()
        x, y, _ = self.pose

        if self.pause_until is not None:                    # タッチした後、少し止まる
            if t < self.pause_until:
                self.send(0, 0, ramp=False)
                return
            self.pause_until = None
            self.path = []

        k = self.current()
        if k is None:
            self.finish()
            return
        goal = self.known(k)
        self.MARKER_R = R_GOAL[k]
        if goal is not None:
            self.clear_around(goal, self.MARKER_R)
        self.keep_out(k)

        if goal is not None:
            self.none_since = None
            self.announce(('go', k), '目標', tr(f'G{k} へ向かいます: 見つけた位置 {self.w(goal)}', f'Heading for G{k}: position found {self.w(goal)}'))
            if not self.checked(k, t):
                self.drive(t, new_scan)
                return
            if math.hypot(goal[0] - x, goal[1] - y) < TOUCH_ROBOT:
                self.touched[k] = self.el()
                self.log('タッチ', tr(f'G{k} にタッチしたと判断しました: 推定位置 {self.w((x, y))}、'
                     f'G{k} の推定位置 {self.w(goal)}',
                     f'Judged that G{k} was touched: estimated position {self.w((x, y))}, '
                     f'estimated position of G{k} {self.w(goal)}'))
                self.next_stage(t)
                return
            self.drive(t, new_scan)
            return

        # 今の順番のゴールをまだ見つけていない: 探す / explore for it
        if self.explored_all:
            self.skip(k)
            return
        self.announce(('search', k), '目標', tr(f'G{k} を探します', f'Searching for G{k}'))
        if self.frontier is not None:
            near = math.hypot(self.frontier[0] - x, self.frontier[1] - y) < explore.FRONTIER_NEAR
            if t - self.frontier_since > explore.FRONTIER_GIVEUP:
                self.log('探索', tr(f'境目 {self.w(self.frontier)} に {explore.FRONTIER_GIVEUP:.0f} 秒で着けないため、'
                     'あきらめます',
                     f'Cannot reach the frontier {self.w(self.frontier)} in {explore.FRONTIER_GIVEUP:.0f} s, '
                     'so abandoning it'), echo=False)
                self.failed.append(self.frontier)
                self.frontier = None
            elif near:
                self.frontier = None
        if self.frontier is None or t - self.frontier_t >= explore.FRONTIER_EVERY:
            self.frontier_t = t
            f = self.pick_frontier()
            if f is not None and (self.frontier is None
                                  or math.hypot(f[0] - self.frontier[0], f[1] - self.frontier[1]) > 0.3):
                self.frontier = f
                self.frontier_since = t
        if self.frontier is None:
            if self.none_since is None:
                self.none_since = t
                self.log('探索', tr(f'見ていない所の境目が見つかりません。止まって {NONE_WAIT:.0f} 秒確かめます', f'No frontier bordering unexplored space. Stopping for {NONE_WAIT:.0f} s to check'))
            if t - self.none_since < NONE_WAIT:
                self.send(0.0, 0.0)
                return
            if self.failed and not self.retried:
                self.retried = True
                self.log('探索', tr(f'着けずにあきらめた境目 {len(self.failed)} 個を、もう一度確かめます', f'Rechecking the frontiers given up as unreachable: {len(self.failed)}'))
                self.failed = []
                f = self.pick_frontier()
                if f is not None:
                    self.frontier, self.frontier_since, self.frontier_t = f, t, t
                    self.none_since = None
                    return
                self.log('探索', tr('どれも、もう境目ではありません', 'None of them is a frontier any more'))
            self.explored_all = True
            self.log('探索', tr('全域を調べ終えました（見ていない所の境目がありません）', 'Searched the whole area (no frontier bordering unexplored space left)'))
            self.skip(k)
            return
        self.none_since = None
        self.drive(t, new_scan)
        if self.no_path:
            self.log('探索', tr(f'境目 {self.w(self.frontier)} への道がないため、あきらめます', f'No path to the frontier {self.w(self.frontier)}, so abandoning it'), echo=False)
            self.failed.append(self.frontier)
            self.frontier = None

    # ---- タッチの前に本数を確かめる / check the pole count before touching ------------------
    def checked(self, k, t):
        """True when goal k may be touched. G1/G2 need close views from directions VIEW_SPAN apart:
        a G3 (or G2) seen with a pole hidden behind another looks like fewer poles from one direction."""
        c = self.by_kind[k]
        if k == max(GOALS) or id(c) in self.view_ok:
            return True
        if c.m > k and c.n[c.m] >= CONFIRM[c.m]:
            self.drop_kind(c, k, f'数えると {c.m} 本で、G{k} の本数より多い目印でした。タッチしません',
                           f'was counted as having {c.m} poles, more than G{k} has. It will not be touched')
            c.kind = None                                  # 本数で決め直す (classify)
            return False
        x, y, _ = self.pose
        if c.span() >= VIEW_SPAN:
            self.view_ok.add(id(c))
            self.log('確認', tr(f'G{k} の本数を、向きが {math.degrees(c.span()):.0f}° 違う所から確かめました: '
                     f'{c.m} 本 (近くで {len(c.views)} 回見た)',
                     f'Counted the poles of G{k} from viewing directions {math.degrees(c.span()):.0f}° apart: '
                     f'{c.m} pole{"s" if c.m != 1 else ""} (close-up observations: {len(c.views)})'))
            self.end_view()
            return True
        if self.view_pt is None:
            if math.hypot(c.x - x, c.y - y) > VIEW_START:
                return False                                   # まだ遠い: 目印へ近づく (target_o が目印)
            self.start_view(c, k, t, 1)
        if t - self.view_since > VIEW_TIMEOUT:
            if self.view_side < 2:
                self.log('確認', tr(f'見直す位置 {self.w(self.view_pt)} に着けないため、反対側を試します', f'Cannot reach the viewpoint {self.w(self.view_pt)}, so trying the other side'))
                self.start_view(c, k, t, -1)
            else:
                self.log('注意', tr(f'G{k} を別の向きから見られませんでした (広がり {math.degrees(c.span()):.0f}°)。'
                     f'{c.m} 本として進みます',
                     f'Could not see G{k} from another direction (spread {math.degrees(c.span()):.0f}°). '
                     f'Going on, assuming {c.m} pole{"s" if c.m != 1 else ""}'))
                self.view_ok.add(id(c))
                self.end_view()
                return True
        return False

    def start_view(self, c, k, t, sign):
        x, y, _ = self.pose
        if self.view_side == 0:
            self.view_base = math.atan2(y - c.y, x - c.x)   # 反対側も、最初の向きから測る
        base = self.view_base
        for s in ((sign, -sign) if self.view_side == 0 else (sign,)):
            a = base + s * VIEW_TURN
            p = (c.x + VIEW_STAND * math.cos(a), c.y + VIEW_STAND * math.sin(a))
            cy, cx = self.cell(p)
            if self.view_side > 0 or not (0 <= cy < N and 0 <= cx < N and self.blocked[cy, cx]):
                break
        self.view_pt = p
        self.view_side += 1
        self.view_since = t
        self.path = []
        if self.view_side == 1:
            self.log('確認', tr(f'G{k} らしい目印 ({c.m} 本) に近づきました。棒が重なって隠れていないか確かめるため、'
                     f'横の {self.w(p)} へ回って、別の向きから見ます',
                     f'Near a possible G{k} marker ({c.m} pole{"s" if c.m != 1 else ""}). To check that no pole is hidden behind another, '
                     f'moving sideways to {self.w(p)} to look from another direction'))

    def end_view(self):
        self.view_pt = None
        self.view_side = 0
        self.view_since = None
        self.path = []

    def drop_kind(self, c, k, ja, en):
        """The marker c taken for G{k} is not G{k}: G{k} is back to not found (and not touched)."""
        if self.by_kind.get(k) is c:
            del self.by_kind[k]
        was = k in self.touched
        self.log('見直し', tr(f'G{k} と思っていた目印 {self.w((c.x, c.y))} は、{ja}。G{k} はまだ見つけていない扱いに戻します'
                 + ('（タッチ済みと判断していたのを取り消します）' if was else ''),
                 f'The marker taken for G{k} at {self.w((c.x, c.y))} {en}. G{k} is marked as not found again'
                 + (' (the recorded touch is cancelled)' if was else '')))
        if was:
            self.undo_touch(k)
        self.view_ok.discard(id(c))
        if self.current() == k:
            self.end_view()

    def undo_touch(self, old):
        """A touched goal turned out to have more poles: that touch was not G{old}. Go back to G{old}."""
        del self.touched[old]
        back = GOALS.index(old)
        if self.stage > back:
            self.stage = back
        self.frontier = None
        self.failed = []
        self.retried = False
        self.path = []
        self.end_view()
        self.log('取り消し', tr(f'G{old} へのタッチを取り消します (その目印は G{old} ではなかった)。G{old} を探し直します', f'Removing the recorded touch of G{old} (that marker was not G{old}). Searching for G{old} again'))

    def next_stage(self, t):
        self.stage += 1
        self.pause_until = t + TOUCH_PAUSE
        self.frontier = None
        self.failed = []                                    # 探し直すので、あきらめた境目を忘れる
        self.retried = False
        self.path = []
        self.send(0, 0, ramp=False)

    def skip(self, k):
        self.missing[k] = self.el()
        self.log('欠落', tr(f'G{k} は見つかりませんでした（全域を調べ終えた）。G{k} を飛ばします', f'G{k} was not found (searched the whole area). Skipping G{k}'))
        self.stage += 1
        self.frontier = None
        self.path = []

    def finish(self):
        self.send(0, 0, ramp=False)
        if not self.touched:
            self.done = 'no_goals'
            self.log('停止', tr('ゴールが 1 つもありませんでした。ここで停止します', 'There was no goal at all. Stopping here'))
        else:
            order = ' → '.join(f'G{k}' for k in sorted(self.touched))
            miss = tr('・', ', ').join(f'G{k}' for k in sorted(self.missing))
            self.done = 'reached'
            self.log('完了', tr(f'見つけたゴールに順にタッチしました: {order}', f'Touched the goals found, in the required order: {order}') + (tr(f'（{miss} は無し）', f' (missing: {miss})') if miss else ''))

    def publish_marker(self):
        stamp = self.get_clock().now().to_msg()
        for k in GOALS:
            g = self.goals_o[k]
            mk = Marker()
            mk.header.frame_id = 'odom'
            mk.header.stamp = stamp
            mk.ns, mk.id = 'goal', k
            if g is None:
                mk.action = Marker.DELETE
                self.mpub.publish(mk)
                continue
            mk.type, mk.action = Marker.CYLINDER, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = g[0], g[1], 0.05
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 2 * referee.TOUCH
            mk.scale.z = 0.1
            r, gg, b = markers.RGB[k]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, gg, b, 0.6
            self.mpub.publish(mk)
        for k in GOALS:                                     # ロボットが見つけた位置 (球)
            c = self.by_kind.get(k)
            if c is None:
                continue
            mk = Marker()
            mk.header.frame_id = 'odom'
            mk.header.stamp = stamp
            mk.ns, mk.id, mk.type, mk.action = 'found', k, Marker.SPHERE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = c.x, c.y, 0.3
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = 0.12
            r, gg, b = markers.RGB[k]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, gg, b, 1.0
            self.mpub.publish(mk)


def pick_goals(spec, start, rng):
    """Each goal is present with probability P_PRESENT; present goals are away from the start and each other."""
    present = {k: rng.random() < P_PRESENT for k in GOALS}
    angles = {k: rng.uniform(0, 2 * math.pi) for k in GOALS}
    for _ in range(500):
        goals, ok = {}, True
        for k in GOALS:
            if not present[k]:
                goals[k] = None
                continue
            g = world_spec.random_goal(spec, start, rng, nav_base.GOAL_MARGIN, nav_base.GOAL_MIN_DIST)
            if any(o is not None and math.hypot(g[0] - o[0], g[1] - o[1]) < nav_base.GOAL_MIN_DIST
                   for o in goals.values()):
                ok = False
                break
            goals[k] = g
        if ok:
            return goals, angles
    raise RuntimeError(tr('ゴールを置ける場所が見つかりませんでした', 'Could not find a place for the goals'))


def main():
    ap = argparse.ArgumentParser(description=tr('世界もゴールも知らずに探し、置かれたゴールに G1→G2→G3 の順にタッチする', 'Search without knowing the world or the goals, and touch the placed goals in the order G1->G2->G3'))
    ap.add_argument('--seed', type=int, help=tr('乱数の種 (同じ値で同じ配置)', 'random seed (the same value gives the same layout)'))
    for k in GOALS:
        ap.add_argument(f'--g{k}', type=float, nargs=2, metavar=('X', 'Y'), help=tr(f'G{k} を置く (世界の座標 [m])', f'place G{k} at this position (world coordinates [m])'))
    ap.add_argument('--none', action='store_true', help=tr('ゴールを 1 つも置かない', 'place no goal at all'))
    ap.add_argument('--spacing', type=float, default=markers.SPACING,
                    help=tr(f'G2・G3 の棒の間 (中心から中心) [m]。{SPACING_RANGE[0]}〜{SPACING_RANGE[1]}、省略時 {markers.SPACING}', f'spacing of the G2 and G3 poles (center to center) [m], {SPACING_RANGE[0]} to {SPACING_RANGE[1]}, default {markers.SPACING}'))
    ap.add_argument('--world', choices=world_spec.names(), help=tr('世界 (省略時は、動いている世界を自動で判定)', 'world (default: detect the running world)'))
    ap.add_argument('--time-limit', type=float, default=TIME_LIMIT, help=tr('あきらめるまでの秒数 (シミュレーション時間)', 'seconds before giving up (simulation time)'))
    ap.add_argument('--log-dir', default=os.path.join(HERE, 'logs'), help=tr('記録を書くフォルダー', 'folder for the records'))
    ap.add_argument('--log-name', help=tr('記録のファイル名 (拡張子なし)。省略時は始めた日時', 'record file name without extension (default: the start date and time)'))
    args = ap.parse_args()
    if not SPACING_RANGE[0] <= args.spacing <= SPACING_RANGE[1]:
        ap.error(tr(f'--spacing は {SPACING_RANGE[0]}〜{SPACING_RANGE[1]} m にしてください', f'--spacing must be {SPACING_RANGE[0]} to {SPACING_RANGE[1]} m'))
    set_spacing(args.spacing)

    world = args.world or world_spec.detect()
    if world is None:
        print(tr('中止: Gazebo の世界を見つけられませんでした。先に世界を起動してください。', 'Aborted: no Gazebo world found. Start a world first.'))
        return 2
    spec = world_spec.load(world)
    sx, sy, syaw = world_spec.spawn(spec)
    if abs(syaw) > 1e-9:
        print(tr('中止: 出発点の向きが 0 以外の世界には、まだ対応していません。', 'Aborted: worlds with a nonzero initial heading are not supported yet.'))
        return 2
    spawn = (sx, sy)

    rclpy.init()
    probe = Node('three_goals_probe')
    got = {}
    probe.create_subscription(Odometry, nav_base.TOPICS['odom'], lambda m: got.setdefault('odom', m), 10)
    t_end = time.time() + 20
    while 'odom' not in got and time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.5)
    others = probe.count_publishers(nav_base.TOPICS['cmd_vel'])
    if 'odom' not in got:
        print(tr('中止: /odom を受け取れませんでした。ロボットのいる世界を起動してください。', 'Aborted: no messages received on /odom. Start a world with the robot in it.'))
        return 2
    if others > 0:
        print(tr(f'中止: ほかに /cmd_vel を送っているものがあります ({others} 個)。teleop_keyboard を止めてください。', f'Aborted: another publisher is sending on /cmd_vel ({others}). Stop teleop_keyboard.'))
        return 2
    p = got['odom'].pose.pose.position
    start_w = (p.x + spawn[0], p.y + spawn[1])
    probe.destroy_node()

    rng = random.Random(args.seed)
    manual = args.none or any(getattr(args, f'g{k}') for k in GOALS)
    if manual:
        goals = {k: tuple(getattr(args, f'g{k}')) if getattr(args, f'g{k}') else None for k in GOALS}
        angles = {k: rng.uniform(0, 2 * math.pi) for k in GOALS}
        how = tr('決めた配置', 'fixed layout')
    else:
        goals, angles = pick_goals(spec, start_w, rng)
        how = tr(f'ランダム (seed {args.seed})', f'random (seed {args.seed})') if args.seed is not None else tr('ランダム', 'random')

    name = args.log_name or (time.strftime('%Y%m%d-%H%M%S')
                             + (f'_seed{args.seed}' if args.seed is not None and not manual else ''))
    log = RunLog(os.path.join(args.log_dir, name))
    log('配置', tr(f'世界 {world}、{how}。ロボットには、どのゴールがあるかも位置も教えていません', f'world {world}, {how}. The robot is not told which goals exist or where they are'))
    log('配置', nav_base.speed_text())
    for k in GOALS:
        g = goals[k]
        log('配置', tr(f'G{k}（{markers.LABELS[k]}）: ', f'G{k} ({markers.LABELS[k]}): ') + (f'({g[0]:.2f}, {g[1]:.2f})' if g else tr('置かない', 'not placed')))
    log('配置', tr(f'G2・G3 の棒の間: {markers.SPACING * 100:.0f} cm (ロボットも知っている目印の形)', f'spacing of the G2 and G3 poles: {markers.SPACING * 100:.0f} cm (the robot also knows this marker shape)'))
    log('配置', tr('置かれたゴールに G1 → G2 → G3 の順にタッチします。無いゴールは、全域を調べた後に飛ばします', 'Touching the placed goals in the order G1 -> G2 -> G3. A missing goal is skipped after the whole area is searched'))
    log('記録', tr(f'このログ: {log.path}  位置の記録 (1 秒ごと): {log.csv_path}', f'This log: {log.path}  position record (every second): {log.csv_path}'))
    markers.remove_all()
    if not markers.spawn(goals, angles):
        log('注意', tr('Gazebo にゴールの目印を置けませんでした', 'Could not place the goal markers in Gazebo'))

    ref_holder = {}
    nav = ThreeGoalNavigator(goals, spawn, args.time_limit, log,
                             lambda: ref_holder['ref'].true_pose() if 'ref' in ref_holder else None)
    log.clock = lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None
    ref = referee.Referee(goals, log.clock, log)
    ref_holder['ref'] = ref
    if not ref.ok:
        log('注意', tr('審判が Gazebo の位置を受け取れません。審判の判定は出ません', 'The referee receives no positions from Gazebo. There will be no referee result'))
    try:
        while rclpy.ok() and nav.done is None:
            rclpy.spin_once(nav, timeout_sec=0.1)
    except KeyboardInterrupt:
        nav.done = 'interrupted'
        log('停止', tr('中断しました (Ctrl+C)', 'Interrupted (Ctrl+C)'))
    for _ in range(5):
        nav.send(0, 0, ramp=False)
        time.sleep(0.05)
    time.sleep(1.0)                                    # 審判が止まった位置を受け取るまで待つ

    el_sim = nav.now() - nav.t0_sim if nav.t0_sim else 0.0
    el_wall = time.time() - nav.t0_wall if nav.t0_wall else 0.0
    fmt = lambda v: '—' if v is None else tr(f'{v:.1f} 秒', f'{v:.1f} s')  # noqa: E731
    log('結果', tr(f'かかった時間: シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒、'
                     f'走った距離 {nav.path_len:.2f} m',
                     f'time taken: simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s, '
                     f'distance driven {nav.path_len:.2f} m'))
    for k in GOALS:
        g = goals[k]
        c = nav.by_kind.get(k)
        found = tr(f'見つけた位置 {nav.w((c.x, c.y))}', f'position found {nav.w((c.x, c.y))}') if c else tr('見つけていない', 'not found')
        if g and c:
            err = math.hypot(c.x + spawn[0] - g[0], c.y + spawn[1] - g[1])
            found += tr(f' (本当の位置との差 {err:.2f} m)', f' (distance from the true position: {err:.2f} m)')
        robot = (tr(f'タッチ {fmt(nav.touched[k])}', f'touched {fmt(nav.touched[k])}') if k in nav.touched
                 else tr(f'無いと判断 {fmt(nav.missing[k])}', f'judged missing {fmt(nav.missing[k])}') if k in nav.missing else '—')
        judge = (tr(f'タッチ {fmt(ref.touched[k])}', f'touched {fmt(ref.touched[k])}') if k in ref.touched
                 else (tr('置かれていない', 'not placed') if g is None else tr('タッチなし', 'not touched')))
        right = '' if (g is None) == (k in nav.missing) or k in nav.touched else tr('  ← 判断が本当の配置と違う', '  <- the judgement differs from the true layout')
        log('結果', tr(f'G{k}: 本当 {"(" + format(g[0], ".2f") + ", " + format(g[1], ".2f") + ")" if g else "無し"}、'
                     f'{found}、ロボット: {robot}、審判: {judge}{right}',
                     f'G{k}: true {"(" + format(g[0], ".2f") + ", " + format(g[1], ".2f") + ")" if g else "none"}, '
                     f'{found}, robot: {robot}, referee: {judge}{right}'))
    if ref.early:
        log('結果', tr('順番より先のタッチ (数えない): ', 'touches before their turn (not counted): ') + tr('、', ', ').join(tr(f'G{k} {t:.1f} 秒', f'G{k} {t:.1f} s') for k, t in ref.early))
    if ref.order:
        ok = ref.complete
        log('結果', tr(f'結果（審判）: {"完了" if ok else "未完了"}  置かれたゴール '
                       + ' → '.join(f'G{k}' for k in ref.order)
                       + f'、正しい順にタッチ {len(ref.touched)} / {len(ref.order)}',
                       f'Result (referee): {"done" if ok else "not done"}  placed goals '
                       + ' -> '.join(f'G{k}' for k in ref.order)
                       + f', touched in the right order {len(ref.touched)} / {len(ref.order)}'))
    else:
        ok = nav.done == 'no_goals'
        log('結果', tr(f'結果（審判）: {"完了" if ok else "未完了"}  ゴールは置かれていない。ロボットは'
                       + ('「1 つもない」と判断して停止した' if ok else '停止の判断をしなかった'),
                       f'Result (referee): {"done" if ok else "not done"}  no goal was placed. The robot '
                       + ('judged that there was none and stopped' if ok else 'did not decide to stop')))
    log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    log.close()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
