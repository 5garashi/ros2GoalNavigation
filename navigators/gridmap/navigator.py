#!/usr/bin/env python3
# ファイル名 / File: navigators/gridmap/navigator.py
# 概要 / Description: 地図を作りながら道を計画するルール: レーザーで見た壁を升目の地図に書き、A* でゴールまでの道を計画してたどる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/gridmap/navigator.py
#   python3 .../navigator.py --seed 3        # 同じゴールを再現する
#   python3 .../navigator.py --goal 1.5 1.0  # ゴールを指定する (世界の座標 [m])
# 仕様は同じフォルダーの README.md。
"""Drive to a goal by building an occupancy grid from /scan and planning with A*.

The robot does not know the walls in advance. Every scan marks the cells it
hits as occupied and the cells the beams pass through as free. Unknown cells
are treated as free (optimistic), so the first plan goes straight to the goal;
when the robot sees a wall, the wall goes into the map and the next plan goes
around it. Because the map is kept for the whole run, the robot does not walk
into the same dead end twice.

The grid is in odom coordinates (origin = spawn point). The map and the
planned path are published on /nav_map and /nav_path for RViz2.
"""
import collections
import heapq
import math
import time
import os
import sys

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'common'))
import nav_base  # noqa: E402
from i18n import tr  # noqa: E402
from nav_base import ROBOT_R, wrap  # noqa: E402

RES = 0.05                  # 升目の大きさ / cell size [m]
SIZE = 6.0                  # 地図の大きさ (出発点を中心に ±SIZE) / map half width around the spawn [m]
INFLATE = ROBOT_R + 0.08    # 壁からこの距離までは通らない / no-go distance from walls [m]
SOFT = 0.35                 # 壁からこの距離までは、なるべく通らない / keep-away distance [m]
SOFT_COST = 4.0             # SOFT の内側を通るときの追加の重み
CLOSE_COST = 30.0           # 通れない距離を INFLATE より縮めたとき、INFLATE より壁に近い升目を通るときの追加の重み (3.8.0)。
                            # 広い道があればそちらを通り、狭い道しかないときだけ狭い道を通る
HIT, MISS = 3, 1            # 当たった升目に足す値、通り抜けた升目から引く値
OCC_TH = 4                  # この値以上の升目を壁とみなす / occupied threshold
SCORE_MAX, SCORE_MIN = 20, -6
MAX_RANGE = 3.4             # これより遠い点は地図に書かない (レーザーの上限 3.5 m) [m]
REPLAN = 0.5                # 道を計画し直す間隔 (シミュレーション時間) [s]
LOOK = 0.35                 # 道の上で、この距離先の点を目指す / lookahead on the path [m]
V_MAX = nav_base.ROBOT['max_speed']   # 速さの上限 [m/s] (ロボットの設定から)
W_TURN = 1.0                # その場で回るときの速さの上限 [rad/s]
TURN_IN_PLACE = math.radians(25)  # これより向きがずれていたら、その場で回る
STOP_DIST = 0.12            # 前の通り道にこれより近い点があれば止まって計画し直す (ロボットの前端から) [m]
STUCK_TIME = 15.0           # この秒数近づけなければ、少し下がる [s]
LOST_TIME = 45.0            # この秒数で LOST_MOVE も動けなければ、地図が崩れたとみなして消す [s]
LOST_MOVE = 0.5             # [m]
MEM_T = 3.0                 # レーザーに当たった近くの点を、この秒数覚えておく (黒く細いものは時々しか当たらない) [s]
MEM_R = 1.0                 # 覚えておくのは、ロボットからこの距離までの点 [m]
SLIP_TIME = 1.0             # この秒数ごとに、進めと言った距離・角度と、実際に動いた距離・角度を比べる (3.8.0。2026-12-29 所有者の依頼: 2 秒・0.05 m/s 以上では遅く、ゆっくり寄るときや回るときに働かなかった) [s]
SLIP_RATIO = 0.35           # 実際の動きが、言った動きのこの割合に満たなければ、車輪が空回りしている (ぶつかった)
SLIP_MOVE_MAX = 0.015       # しかも、その間にこれより動かないときだけ (2026-12-29 実機の走行 bk: 0.08 m/s で進めと言って秒速 3 cm で進んでいたのを空回りとし、通れる道に低い物を書いた) [m]
SLIP_TURN_MAX = math.radians(6)   # 回るときは、この角度より回らないときだけ
SLIP_MIN_CMD = 0.04         # 前へこの距離以上進めと言ったときだけ比べる [m]
SLIP_CONT_V = 0.03          # 前へ進めの指令がこれより下がったら、比べる区間をやり直す (減速。2026-12-29 実機の走行 bl) [m/s]
SLIP_MIN_TURN = 0.35        # その場でこの角度以上回れと言ったときだけ比べる [rad]
POSE_STALE = 0.5            # 実機: 位置がこの秒数更新されなければ、空回りを調べない (位置の更新が止まっただけ。走行 cd) [s]
SLIP_SETTLE = 0.6           # 止まっていた所から前へ進み始めた後、この秒数は比べない (動き出しの遅れ。2026-12-29 実機の走行 bm: 下がった直後の 1 秒を空回りとし、通れる道に印を 3 つ書いた) [s]
AVOID_AHEAD = 0.25          # 下がったとき、道の上でロボットのこの距離先を「通れなかった所」として覚える [m]
AVOID_R = 0.15              # 通れなかった所から、この距離の升目を通る道を高くつける [m]
AVOID_COST = 40.0           # その升目を通るときの追加の重み (1 升 0.05 m の重みが 1。1 か所でおよそ 10 m 遠回りの道を選ぶ)
AVOID_MAX = 20              # 覚えておく、通れなかった所の数 (古いものから忘れる)

N = int(round(2 * SIZE / RES))


class GridNavigator(nav_base.BaseNavigator):
    MARKER_R = nav_base.MARKER_IGNORE   # marker_o() のまわりのこの範囲の点は、障害物にしない [m]

    def __init__(self, goal_world, spawn, time_limit):
        super().__init__(goal_world, spawn, time_limit)
        self.score = np.zeros((N, N), np.int16)       # [iy, ix]
        self.blocked = np.zeros((N, N), bool)          # 壁を膨らませたもの (通れない)
        self.cost = np.ones((N, N), np.float32)        # 通るときの重み
        self.path = []                                 # odom の座標の点の並び
        self.last_plan = -1e9
        self.last_scan_stamp = None
        self.best = float('inf')
        self.best_t = 0.0
        self.backup_until = None
        self.plans = 0
        self.no_path = False
        self.low = []                                  # 空回りで分かった低い物の点 (odom)。レーザーに写らないため、別に覚える
        self.slip_ref = None                           # [比べ始めた時刻, x, y, 向き, 言った距離, 言った角度, 前の時刻]
        self.slip_go = None                            # 前へ進み始めた時刻 (動き出しの間は比べない)
        self.avoid = []                                # 通れなかった所 (odom)。そこを通る道を高くつけ、別の道を先に試す (3.8.0)
        self.avoid_cost = np.zeros((N, N), np.float32)
        self.anchor = None                             # (x, y, 時刻): 動けているかを見る基準
        self.forgets = 0                               # 地図を消した回数
        self.plan_why = tr('最初の計画', 'first plan')                    # 次の計画のログに書く理由 / reason logged with the next plan
        self.last_plan_log = -1e9
        self.inflate_r = INFLATE                       # 壁から空ける距離 (set_inflate で変わる。読む所が先に要る)
        self.inflate_k = self._disk(INFLATE)
        self.soft_k = self._disk(SOFT)
        self.map_pub = self.create_publisher(OccupancyGrid, '/nav_map', 1)
        self.path_pub = self.create_publisher(Path, '/nav_path', 1)
        self.last_map_pub = -1e9

    # ---- 升目と座標 / cells ----------------------------------------------------------
    @staticmethod
    def _disk(r):
        k = int(math.ceil(r / RES))
        return [(dy, dx) for dy in range(-k, k + 1) for dx in range(-k, k + 1)
                if (dx * dx + dy * dy) * RES * RES <= r * r]

    @staticmethod
    def cell(p):
        return int((p[1] + SIZE) / RES), int((p[0] + SIZE) / RES)   # (iy, ix)

    @staticmethod
    def center(c):
        return (c[1] + 0.5) * RES - SIZE, (c[0] + 0.5) * RES - SIZE

    @staticmethod
    def _dilate(mask, offsets):
        out = np.zeros_like(mask)
        for dy, dx in offsets:
            ys, yd = (slice(0, N - dy), slice(dy, N)) if dy >= 0 else (slice(-dy, N), slice(0, N + dy))
            xs, xd = (slice(0, N - dx), slice(dx, N)) if dx >= 0 else (slice(-dx, N), slice(0, N + dx))
            out[yd, xd] |= mask[ys, xs]
        return out

    # ---- 地図を書く / mapping ---------------------------------------------------------
    def update_map(self):
        s = self.scan
        stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
        if stamp == self.last_scan_stamp:
            return False
        self.last_scan_stamp = stamp
        x, y, yaw = self.pose_at(self.stamp_of(s))   # レーザーを測った時刻の位置 (nav_base.pose_at)
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        valid = np.isfinite(r) & (r > s.range_min)
        hit = valid & (r < min(s.range_max, MAX_RANGE))
        r_free = np.where(hit, r, np.where(valid, MAX_RANGE, 0.0))   # 当たらなかった光は、上限まで空き
        ox = x + nav_base.SCAN_X * math.cos(yaw)
        oy = y + nav_base.SCAN_X * math.sin(yaw)
        ca, sa = np.cos(a + yaw), np.sin(a + yaw)
        # 通り抜けた升目 (当たった点の 1 升手前まで) / cells the beams passed through
        steps = np.arange(0, MAX_RANGE, RES * 0.8, dtype=np.float32)
        d = steps[None, :]
        m = d < (r_free[:, None] - RES)
        fx = (ox + d * ca[:, None])[m]
        fy = (oy + d * sa[:, None])[m]
        ix = ((fx + SIZE) / RES).astype(int)
        iy = ((fy + SIZE) / RES).astype(int)
        ok = (ix >= 0) & (ix < N) & (iy >= 0) & (iy < N)
        free = np.zeros((N, N), bool)
        free[iy[ok], ix[ok]] = True
        # 当たった升目。ゴールの目印の棒は除く / hit cells, except the goal markerer's pole
        hx = ox + r[hit] * ca[hit]
        hy = oy + r[hit] * sa[hit]
        mk = self.marker_o()
        if mk is not None:
            far = np.hypot(hx - mk[0], hy - mk[1]) >= self.MARKER_R
            hx, hy = hx[far], hy[far]
        jx = ((hx + SIZE) / RES).astype(int)
        jy = ((hy + SIZE) / RES).astype(int)
        ok = (jx >= 0) & (jx < N) & (jy >= 0) & (jy < N)
        occ = np.zeros((N, N), bool)
        occ[jy[ok], jx[ok]] = True
        self.remember(self.stamp_of(s), hx, hy, x, y)
        free &= ~occ
        sc = self.score.astype(np.int32)
        sc[free] -= MISS
        sc[occ] += HIT
        self.score = np.clip(sc, SCORE_MIN, SCORE_MAX).astype(np.int16)
        wall = self.with_low(self.score >= OCC_TH)
        self.blocked = self._dilate(wall, self.inflate_k)
        self.cost = self.make_cost(wall)
        return True

    # ---- 道を計画する / A* ------------------------------------------------------------
    def end_cells(self):
        """Cells where a plan may end (a set), or None to plan to the cell of target_o(). Rules override this."""
        return None

    def passable_blocked(self, ends=None):
        """The blocked cells used to plan and to check a planned path (the same for both, 3.8.0).

        Near the robot (and near the goal when plans end at its cell) only the wall cells themselves are blocked, not
        the inflated ones: the robot may stand inside the inflated zone near a wall, and the goal may stand near one."""
        blocked = self.blocked.copy()
        wall = self.with_low(self.score >= OCC_TH)
        zones = [(self.cell(self.pose), INFLATE)]
        if ends is None:
            zones.append((self.cell(self.target_o()), nav_base.REACHED))
        for c, rad in zones:
            k = int(rad / RES)
            sl = (slice(max(0, c[0] - k), c[0] + k + 1), slice(max(0, c[1] - k), c[1] + k + 1))
            blocked[sl] = wall[sl]
        for e in ends or ():                    # 道の終わりの升目は、ルールが体の入る所として選んだもの
            blocked[e] = False
        return blocked

    def make_cost(self, wall):
        """Cost of each cell: higher within SOFT of a wall, and, when the no-go distance is below INFLATE,
        much higher within INFLATE (3.8.0)."""
        cost = np.where(self._dilate(wall, self.soft_k), 1.0 + SOFT_COST, 1.0)
        if getattr(self, 'inflate_r', INFLATE) < INFLATE - 1e-9:
            if getattr(self, 'close_k', None) is None:
                self.close_k = self._disk(INFLATE)
            cost = np.where(self._dilate(wall, self.close_k), cost + CLOSE_COST, cost)
        return cost.astype(np.float32)

    @staticmethod
    def edge_free(blocked, a, b):
        """A step between neighbour cells a and b is free: both cells, and for a diagonal step both cells beside it
        (3.8.0: a diagonal step slipped between two wall cells, through a wall one cell thick)."""
        if blocked[a[0]][a[1]] or blocked[b[0]][b[1]]:
            return False
        if a[0] != b[0] and a[1] != b[1]:
            return not (blocked[a[0]][b[1]] or blocked[b[0]][a[1]])
        return True

    def plan(self):
        start = self.cell(self.pose)
        ends = self.end_cells()
        goal = self.cell(self.target_o())
        if ends is not None and not ends:
            return None
        cost = (self.cost + self.avoid_cost).tolist() if getattr(self, 'avoid', None) else self.cost.tolist()
        # ロボットの今いる所とゴールのまわりは、膨らませた壁でも通れるとする。壁そのものの升目は通れないまま (3.8.0。
        # 2026-12-28 実機の走行 as: 壁に寄ったとき、すぐ前の壁の升目を通る道を計画し、壁を押して進んだ)。
        # 道の確かめ (path_blocked) も同じ升目で行う (実機の走行 au: 計画は通れるとし、確かめはふさがったとして、同じ道を引き直し続けた)
        blocked = self.passable_blocked(ends).tolist()
        g = {start: 0.0}
        came = {}
        if ends is None:
            h = lambda c: math.hypot(c[0] - goal[0], c[1] - goal[1])  # noqa: E731
        else:
            reach = max(math.hypot(e[0] - goal[0], e[1] - goal[1]) for e in ends)
            h = lambda c: max(0.0, math.hypot(c[0] - goal[0], c[1] - goal[1]) - reach)  # noqa: E731
        end = None
        openq = [(h(start), start)]
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        done = set()
        while openq:
            _, c = heapq.heappop(openq)
            if c in done:
                continue
            if (c == goal) if ends is None else (c in ends):
                end = c
                break
            done.add(c)
            gc = g[c]
            for dy, dx, w in nbrs:
                n = (c[0] + dy, c[1] + dx)
                if not (0 <= n[0] < N and 0 <= n[1] < N) or n in done or not self.edge_free(blocked, c, n):
                    continue
                ng = gc + w * cost[n[0]][n[1]]
                if ng < g.get(n, 1e18):
                    g[n] = ng
                    came[n] = c
                    heapq.heappush(openq, (ng + h(n), n))
        if end is None:
            return None
        cells = [end]
        while cells[-1] != start:
            cells.append(came[cells[-1]])
        cells.reverse()
        return [self.center(c) for c in cells]

    def path_blocked(self):
        """The next 2 m or so of the path, from the point nearest the robot, crosses a blocked cell or a blocked
        diagonal step. Uses the same cells as plan() (3.8.0)."""
        if not self.path:
            return False
        x, y = self.pose[0], self.pose[1]
        i0 = min(range(len(self.path)), key=lambda i: (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2)
        blocked = self.passable_blocked(self.end_cells())
        cells = [self.cell(p) for p in self.path[i0:i0 + 40]]
        self.block_cell = None
        if blocked[cells[0]]:
            self.block_cell = cells[0]
            return True
        for a, b in zip(cells, cells[1:]):
            if a != b and not self.edge_free(blocked, a, b):
                self.block_cell = b if blocked[b] else a     # 斜めの一歩なら、その横の升のどちらか
                if not blocked[self.block_cell]:
                    self.block_cell = (a[0], b[1]) if blocked[a[0], b[1]] else (b[0], a[1])
                return True
        return False

    def block_sources(self, c):
        """What makes cell c blocked, nearest first: [(kind, (x, y) odom, distance)] (3.8.0, the owner's request
        2026-12-29: record why a path was taken as blocked). Rules add their own (block_sources_more)."""
        px, py = c[1] * RES - SIZE + RES / 2, c[0] * RES - SIZE + RES / 2
        r = getattr(self, 'inflate_r', INFLATE) + RES
        k = int(math.ceil(r / RES))
        out = []
        sc = self.score[max(0, c[0] - k):c[0] + k + 1, max(0, c[1] - k):c[1] + k + 1] >= OCC_TH
        ys, xs = np.nonzero(sc)
        if ys.size:
            wy = (ys + max(0, c[0] - k)) * RES - SIZE + RES / 2
            wx = (xs + max(0, c[1] - k)) * RES - SIZE + RES / 2
            d = np.hypot(wx - px, wy - py)
            i = int(np.argmin(d))
            if d[i] <= r:
                out.append((tr('レーザーの壁', 'laser wall'), (float(wx[i]), float(wy[i])), float(d[i])))
        for lx, ly in self.low:
            d = math.hypot(lx - px, ly - py)
            if d <= r:
                out.append((tr('空回りの印', 'wheel-slip mark'), (lx, ly), d))
                break
        out += self.block_sources_more(px, py, r)
        return sorted(out, key=lambda o: o[2])

    def block_sources_more(self, px, py, r):
        return []

    def note_failed_passage(self, why):
        """Remember the place on the path just ahead of the robot as a passage that did not work, and make paths
        through it cost more, so the next plan tries another way first (3.8.0; the owner's request 2026-12-29:
        "it wanders in the same place; look at the whole area". Run bm: 130 s of backing up and replanning in the
        same place). Not blocked: if it is the only way, it is still used."""
        if not self.path:
            return None
        x, y = self.pose[0], self.pose[1]
        i0 = min(range(len(self.path)), key=lambda i: (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2)
        p, acc = self.path[i0], 0.0
        for a, b in zip(self.path[i0:], self.path[i0 + 1:]):
            acc += math.hypot(b[0] - a[0], b[1] - a[1])
            p = b
            if acc >= AVOID_AHEAD:
                break
        tgt = self.target_o()
        if math.hypot(p[0] - tgt[0], p[1] - tgt[1]) < AVOID_R + 0.10:
            return None                                # 目指す点のすぐそば: どの道も通るので、高くつけても変わらない
        if not hasattr(self, 'avoid'):
            self.avoid = []
        self.avoid.append((p[0], p[1]))
        del self.avoid[:-AVOID_MAX]
        self.avoid_cost = np.zeros((N, N), np.float32)
        k = self._disk(AVOID_R)
        for ax, ay in self.avoid:
            m = np.zeros((N, N), bool)
            c = self.cell((ax, ay))
            if 0 <= c[0] < N and 0 <= c[1] < N:
                m[c] = True
                self.avoid_cost += np.where(self._dilate(m, k), AVOID_COST, 0.0).astype(np.float32)
        sp = getattr(self, 'spawn', (0.0, 0.0))
        self.log('記録', tr(f'通れなかった所 ({p[0] + sp[0]:.2f}, {p[1] + sp[1]:.2f}) を覚え、そこを通る道を後回しにします（{why}。覚えている所 {len(self.avoid)}）',
                          f'Remembering ({p[0] + sp[0]:.2f}, {p[1] + sp[1]:.2f}) as a passage that did not work; paths through it come last ({why}; places remembered: {len(self.avoid)})'))
        return p

    def path_left(self):
        """Length of the path from the point nearest the robot to its end [m], or None without a path."""
        if not self.path:
            return None
        x, y = self.pose[0], self.pose[1]
        i0 = min(range(len(self.path)), key=lambda i: (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2)
        return math.hypot(self.path[i0][0] - x, self.path[i0][1] - y) + sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.path[i0:], self.path[i0 + 1:]))

    def publish_map(self, t):
        if t - self.last_map_pub < 1.0:
            return
        self.last_map_pub = t
        g = OccupancyGrid()
        g.header.frame_id = 'odom'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = RES
        g.info.width = g.info.height = N
        g.info.origin.position.x = g.info.origin.position.y = -SIZE
        g.info.origin.orientation.w = 1.0
        data = np.full((N, N), -1, np.int8)
        data[self.score < 0] = 0
        data[self.score >= OCC_TH] = 100
        g.data = data.ravel().tolist()
        self.map_pub.publish(g)

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def status(self):
        return tr(f'  計画 {self.plans} 回', f'  plans {self.plans}') + (tr('  (道が見つからない)', '  (no path found)') if self.no_path else '')

    # ---- 目指す点 (受け継ぐルールが差し替える) / hooks for subclasses -------------------
    def target_o(self):
        """The point to plan to (odom coordinates). gridmap: the goal it was given."""
        return self.goal_o

    def marker_o(self):
        """The point whose scan hits are not obstacles (the goal markerer's pole), or None."""
        return self.goal_o

    # ---- 走らせる / drive -------------------------------------------------------------
    def control(self, t, dist):
        new_scan = self.update_map()
        self.publish_map(t)
        self.drive(t, new_scan)

    def watch_progress(self, t):
        """Forget the map when the robot has not moved LOST_MOVE in LOST_TIME.

        A map with walls in the wrong place (from a bad pose) can block every path, and the robot
        then turns and backs up for ever. Starting the map again lets it look at the walls afresh.
        """
        x, y, _ = self.pose
        if self.anchor is None or math.hypot(x - self.anchor[0], y - self.anchor[1]) > LOST_MOVE:
            self.anchor = (x, y, t)
            return
        if t - self.anchor[2] > LOST_TIME:
            self.anchor = (x, y, t)
            self.forget_map()

    def remember(self, t, hx, hy, x, y):
        """Keep the hits within MEM_R of the robot for MEM_T s (odom). A thin black object (a desk leg)
        is hit only now and then; the front check and a cleared map still know it (2026-12-27: the real
        robot drove forward into a desk leg)."""
        mem = getattr(self, 'mem', None)
        if mem is None:
            mem = self.mem = collections.deque()
        near = np.hypot(hx - x, hy - y) <= MEM_R
        mem.append((t, hx[near].copy(), hy[near].copy()))
        while mem and mem[0][0] < t - MEM_T:
            mem.popleft()

    def recent_hits(self):
        """The remembered hits (odom) as two arrays."""
        mem = getattr(self, 'mem', None)
        if not mem:
            return np.zeros(0), np.zeros(0)
        return np.concatenate([m[1] for m in mem]), np.concatenate([m[2] for m in mem])

    def with_low(self, wall):
        """wall with the cells of the low objects found by wheel slip added (3.8.0)."""
        for px, py in self.low:
            jx, jy = int((px + SIZE) / RES), int((py + SIZE) / RES)
            if 0 <= jx < N and 0 <= jy < N:
                wall[jy, jx] = True
        return wall

    def watch_slip(self, t):
        """'forward' (and the object is mapped) or 'turn' if the wheels spin: over SLIP_TIME the robot moved less than
        SLIP_RATIO of the distance (or the turn) it was told to make, so it is pushing against something the laser
        does not see (3.8.0; 2026-12-28 real robot: it pushed against a low obstacle and backed up only after 15 s;
        2026-12-29 the owner asked to judge sooner, also when going slowly or turning). The pose comes from the
        laser (rf2o) on the real robot, so it does not move while the wheels spin. False otherwise."""
        x, y, yaw = self.pose
        if self.backup_until is not None:
            self.slip_ref = None
            return False
        pw = getattr(self, 'pose_wall', None)
        if nav_base.REAL and pw is not None and time.monotonic() - pw > POSE_STALE:
            # 位置の更新が止まっている: 動かないように見えるのは空回りではない (2026-12-29 実機の走行 cd: 位置が 5.7 秒止まって
            # から 59° 跳び、障害物のない所で空回りを 10 回以上とし、通れる道に印を書いて G2 へ戻れなかった)
            if not getattr(self, 'pose_stalled', False):
                self.pose_stalled = True
                self.pose_stalls = getattr(self, 'pose_stalls', 0) + 1
                self.log('注意', tr(f'位置の更新が {time.monotonic() - pw:.1f} 秒止まっています（{self.pose_stalls} 回目）。この間は空回りを調べません',
                                  f'The position has not been updated for {time.monotonic() - pw:.1f} s (time {self.pose_stalls}). '
                                  'Wheel slip is not checked meanwhile'))
            self.slip_ref = None
            return False
        self.pose_stalled = False
        if self.v_out < SLIP_CONT_V:
            self.slip_go = None
        elif getattr(self, 'slip_go', None) is None:
            self.slip_go = t
        r = self.slip_ref
        if r is None:
            self.slip_ref = [t, x, y, yaw, 0.0, 0.0, t]
            return False
        dt = max(0.0, t - r[6])
        r[6] = t
        if self.slip_go is not None and t - self.slip_go < SLIP_SETTLE:
            self.slip_ref = [t, x, y, yaw, 0.0, 0.0, t]     # 動き出し: 車輪とレーザーの位置が追いつくまで比べない
            return False
        if r[4] > 0.0 and self.v_out < SLIP_CONT_V:         # 前へ進めと言い続けた間だけ比べる。止まりかけ (減速) は数えない
            self.slip_ref = [t, x, y, yaw, 0.0, 0.0, t]     # (2026-12-29 実機: 道がなくて減速した 1 秒を、空回りと取り違えた)
            return False
        r[4] += max(0.0, self.v_out) * dt
        r[5] += abs(getattr(self, 'w_out', 0.0)) * dt
        if t - r[0] < SLIP_TIME:
            return False
        moved = math.hypot(x - r[1], y - r[2])
        turned = abs(nav_base.wrap(yaw - r[3]))
        self.slip_last = (r[4], moved, r[5], turned)        # 位置の記録に残す (3.8.0)
        fwd = r[4] >= SLIP_MIN_CMD and moved < min(SLIP_RATIO * r[4], SLIP_MOVE_MAX)
        turn = not fwd and r[4] < SLIP_MIN_CMD and r[5] >= SLIP_MIN_TURN and turned < min(SLIP_RATIO * r[5], SLIP_TURN_MAX)
        self.slip_ref = [t, x, y, yaw, 0.0, 0.0, t]
        if turn:
            return 'turn'
        if not fwd:
            return False
        f = ROBOT_R + 0.03
        mk = self.marker_o()
        for k in range(-int(ROBOT_R / RES), int(ROBOT_R / RES) + 1):
            side = k * RES
            px, py = x + f * math.cos(yaw) - side * math.sin(yaw), y + f * math.sin(yaw) + side * math.cos(yaw)
            if mk is None or math.hypot(px - mk[0], py - mk[1]) >= getattr(self, 'BASE_R', self.MARKER_R):   # 目印の台は地図に書かない
                self.low.append((px, py))
        wall = self.with_low(self.score >= OCC_TH)
        self.blocked = self._dilate(wall, self.inflate_k)
        self.cost = self.make_cost(wall)
        return 'forward'

    def forget_map(self):
        self.forgets += 1
        self.log('地図', tr(f'{LOST_TIME:.0f} 秒で {LOST_MOVE} m も進めなかったため、地図を消して見直します ({self.forgets} 回目)', f'Moved less than {LOST_MOVE} m in {LOST_TIME:.0f} s, so clearing and rebuilding the map (reset {self.forgets})'))
        self.plan_why = tr('地図を消した後', 'after clearing the map')
        self.score[:] = 0
        hx, hy = self.recent_hits()                 # 直前に見えたものは、いまの位置で見たので残す
        jx = ((hx + SIZE) / RES).astype(int)
        jy = ((hy + SIZE) / RES).astype(int)
        ok = (jx >= 0) & (jx < N) & (jy >= 0) & (jy < N)
        self.score[jy[ok], jx[ok]] = OCC_TH
        # 空回りの印も消す。地図と同じく、間違って書いたかもしれない (3.8.0。2026-12-29 実機の走行 bs: 自分で書いた空回りの印 3 つと
        # 深さカメラの低い物で、入ってきた隅から出る道がなくなり、地図を作り直しても印が残って出られなかった)
        n_low = len(self.low)
        self.low = []
        n_more = self.forget_marks()
        if n_low or n_more:
            self.log('地図', tr(f'空回りの印 {n_low} 点・ほかの印 {n_more} 個も消します（また当たれば書き直します）',
                              f'Also clearing {n_low} wheel-slip mark points and {n_more} other marks (they are drawn again if hit again)'))
        wall = self.with_low(self.score >= OCC_TH)
        self.blocked = self._dilate(wall, self.inflate_k)
        self.cost = self.make_cost(wall)
        self.path = []
        self.last_plan = -1e9
        self.backup_until = None

    def forget_marks(self):
        """Clear the rule's own marks when the map is rebuilt; returns how many. None here."""
        return 0

    def log_block(self, t, c):
        """Log where the path was blocked and by what (at most once a second, or when the cause changes)."""
        src = self.block_sources(c)
        key = (c, src[0][0] if src else None)
        if key == getattr(self, 'last_block_key', None) and t - getattr(self, 'last_block_t', -1e9) < 5.0:
            return
        if t - getattr(self, 'last_block_t', -1e9) < 1.0:
            return
        self.last_block_key, self.last_block_t = key, t
        px, py = c[1] * RES - SIZE + RES / 2, c[0] * RES - SIZE + RES / 2
        sp = getattr(self, 'spawn', (0.0, 0.0))
        wp = lambda q: f'({q[0] + sp[0]:.2f}, {q[1] + sp[1]:.2f})'  # noqa: E731
        what = tr('・', ', ').join(f'{k} {wp(q)} {d:.2f} m' for k, q, d in src[:3]) or tr('不明', 'unknown')
        self.log('ふさがり', tr(f'道の升 {wp((px, py))} がふさがりました。近くにあるもの: {what}',
                              f'The path cell {wp((px, py))} became blocked. Nearby: {what}'))

    def log_plan(self, t, path):
        """Log a plan when there is a reason (first, new target, blocked, ...) or when a path appears or vanishes."""
        if path is None:
            if not self.no_path:
                self.log('道なし', tr('今の地図では、目指す点までの道が見つかりません。止まって、地図が新しくなるのを待ちます', 'No path to the target on the current map. Stopping and waiting for the map to update'))
            self.plan_why = None
            return
        why = self.plan_why or (tr('道が見つかった', 'path found') if self.no_path else None)
        self.plan_why = None
        if why is None or (why == tr('道がふさがった', 'path blocked') and t - self.last_plan_log < 3.0):
            return
        self.last_plan_log = t
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
        tgt = self.target_o()
        self.log('計画', tr(f'{why}: ({tgt[0] + self.spawn[0]:.2f}, {tgt[1] + self.spawn[1]:.2f}) まで '
                           f'長さ {length:.2f} m の道を計画しました ({self.plans} 回目)',
                           f'{why}: planned a path of {length:.2f} m to '
                           f'({tgt[0] + self.spawn[0]:.2f}, {tgt[1] + self.spawn[1]:.2f}) (plan {self.plans})'))

    def drive(self, t, new_scan):
        """Follow a plan to target_o(): replan, look ahead, stop for close obstacles, back up when stuck."""
        self.watch_progress(t)
        x, y, yaw = self.pose
        tgt = self.target_o()
        if tgt is None:
            # 地図を作り直すと (watch_progress)、目指していた境目が消え、向かう先がなくなることがある。止まって、次の周期で
            # 選び直す (3.8.0。2026-12-29 実機の走行 cf: 216.8 秒の作り直しの直後に、ここで None を受けて落ちた)
            self.send(0.0, 0.0)
            return
        dist = math.hypot(tgt[0] - x, tgt[1] - y)
        if getattr(self, '_last_tgt', None) is None or math.hypot(tgt[0] - self._last_tgt[0], tgt[1] - self._last_tgt[1]) > 0.3:
            if getattr(self, '_last_tgt', None) is not None and self.plan_why is None:
                self.plan_why = tr('目指す点が変わった', 'target changed')
            self._last_tgt = tgt                    # 目指す点が変わった: 行き詰まりの計り直し
            self.best, self.best_t = float('inf'), t
            self.path = []

        # 行き詰まり: STUCK_TIME 近づけなければ、少し下がって計画し直す。近づいたかは、道があれば道の残りの長さで計る
        # (3.8.0。壁を回り込む間は、目指す点までの直線の距離が増える。実機の走行 au: 2.36 m の回り込む道で、15 秒後に下がった)
        left = self.path_left()
        prog = dist if left is None else left
        if prog < self.best - 0.05:
            self.best, self.best_t = prog, t
        slip = self.watch_slip(t)
        if slip:
            self.note_failed_passage(tr('空回り', 'wheel slip'))
            self.backup_until = t + 1.5
            self.best, self.best_t = prog, t + 1.5
            cmd, moved, cturn, turned = getattr(self, 'slip_last', (0, 0, 0, 0))
            self.log('記録', tr(f'空回りの判断: {SLIP_TIME:.0f} 秒で、言った距離 {cmd * 100:.1f} cm・動いた距離 {moved * 100:.1f} cm、'
                              f'言った角度 {math.degrees(cturn):.0f}°・回った角度 {math.degrees(turned):.0f}°',
                              f'wheel-slip check: in {SLIP_TIME:.0f} s, told {cmd * 100:.1f} cm and moved {moved * 100:.1f} cm, '
                              f'told {math.degrees(cturn):.0f} deg and turned {math.degrees(turned):.0f} deg'))
            if slip == 'forward':
                sp = getattr(self, 'spawn', (0.0, 0.0))
                lx, ly = self.low[-1] if self.low else (0.0, 0.0)
                self.log('記録', tr(f'空回りの印を書いた所: ロボットの前 {ROBOT_R + 0.03:.2f} m、幅 {2 * ROBOT_R:.2f} m（端の 1 点 ({lx + sp[0]:.2f}, {ly + sp[1]:.2f})）',
                                  f'wheel-slip mark drawn {ROBOT_R + 0.03:.2f} m ahead of the robot, {2 * ROBOT_R:.2f} m wide (one end at ({lx + sp[0]:.2f}, {ly + sp[1]:.2f}))'))
                self.log('後退', tr(f'前へ進めと言った距離の {SLIP_RATIO * 100:.0f}% も {SLIP_TIME:.0f} 秒で動かないため、車輪が空回りしているとみなし、'
                                   f'すぐ前にレーザーに写らない低い物があるとして地図に書き、少し下がって計画し直します',
                                   f'Moved less than {SLIP_RATIO * 100:.0f}% of the distance told in {SLIP_TIME:.0f} s, so the wheels are taken to be '
                                   f'spinning: marking a low object the laser cannot see right in front on the map, backing up a little and planning again'))
            else:
                self.log('後退', tr(f'その場で回れと言った角度の {SLIP_RATIO * 100:.0f}% も {SLIP_TIME:.0f} 秒で回らないため、横の物に当たっているとみなし、'
                                   f'少し下がって計画し直します',
                                   f'Turned less than {SLIP_RATIO * 100:.0f}% of the turn told in {SLIP_TIME:.0f} s, so the robot is taken to be '
                                   f'touching something at its side: backing up a little and planning again'))
            self.plan_why = tr('空回りの後', 'after wheel slip')
        if self.backup_until is None and t - self.best_t > STUCK_TIME:
            self.note_failed_passage(tr(f'{STUCK_TIME:.0f} 秒近づけなかった', f'no progress for {STUCK_TIME:.0f} s'))
            self.backup_until = t + 1.5
            self.best, self.best_t = prog, t + 1.5
            self.log('後退', tr(f'{STUCK_TIME:.0f} 秒、目指す点に近づけなかったため、少し下がって計画し直します', f'No progress toward the target for {STUCK_TIME:.0f} s, so backing up a little and planning again'))
            self.plan_why = tr('下がった後', 'after backing up')
        if self.backup_until is not None:
            if t < self.backup_until and not nav_base.rear_blocked(self):
                self.send(-0.08, 0)
                return
            self.backup_until = None
            self.last_plan = -1e9

        blocked = bool(self.path) and new_scan and self.path_blocked()
        if (t - self.last_plan >= REPLAN) or blocked or not self.path:
            self.last_plan = t
            if blocked and self.plan_why is None:
                self.plan_why = tr('道がふさがった', 'path blocked')
            if blocked and getattr(self, 'block_cell', None) is not None:
                self.log_block(t, self.block_cell)
            path = self.plan()
            self.plans += 1
            self.log_plan(t, path)
            self.no_path = path is None
            self.path = path or []
            self.publish_path()
        if not self.path:
            # 道がない: 止まって、地図が新しくなるのを待つ (3.8.0)。レーザーは全周を見るので、回っても地図はほとんど増えず、
            # 回るほど壁がずれて書かれやすい。実機の走行 ag (2026-12-28): 届かない候補の前で回り続け、約 60 秒を使った。
            # 行き詰まり (STUCK_TIME で下がる)、地図の作り直し、ルールの「行けない」の判断は、これまでどおり働く
            self.send(0.0, 0.0)
            return

        # 道の上で、今の位置にいちばん近い点から LOOK 先の点を目指す
        i0 = min(range(len(self.path)), key=lambda i: (self.path[i][0] - x) ** 2 + (self.path[i][1] - y) ** 2)
        target = self.path[-1]
        acc = 0.0
        for i in range(i0, len(self.path) - 1):
            acc += math.hypot(self.path[i + 1][0] - self.path[i][0], self.path[i + 1][1] - self.path[i][1])
            if acc >= LOOK:
                target = self.path[i + 1]
                break
        bearing = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)

        # すぐ前に点があれば止まる (地図に書かれ、次の計画で避ける)
        mk = self.marker_o()
        pts = self.scan_points(self.to_robot(mk) if mk is not None else None, self.MARKER_R)
        hx, hy = self.recent_hits()                 # 少し前に見えたものも (時々しか当たらない黒く細いもの)
        if len(hx):
            dx, dy = hx - x, hy - y
            mx = dx * math.cos(yaw) + dy * math.sin(yaw)
            my = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if mk is not None:
                keep = np.hypot(hx - mk[0], hy - mk[1]) >= self.MARKER_R
                mx, my = mx[keep], my[keep]
            pts = pts + list(zip(mx.tolist(), my.tolist()))
        front = min((px for px, py in pts if px > 0 and abs(py) < nav_base.HALF_W + 0.03), default=9.0)   # 体の幅の帯 (0.3 m の間を通る)
        if abs(bearing) > TURN_IN_PLACE:
            self.send(0.0, math.copysign(min(W_TURN, max(0.3, 1.5 * abs(bearing))), bearing))
            return
        if front < ROBOT_R + STOP_DIST:
            self.send(0.0, 0.0)
            self.last_plan = -1e9
            return
        v = V_MAX * min(1.0, (front - ROBOT_R) / 0.5) * min(1.0, dist / 0.4)
        self.send(max(0.03, v), 1.5 * bearing)


if __name__ == '__main__':
    sys.exit(nav_base.run(GridNavigator, tr('地図を作りながら道を計画して、ランダムなゴールへ向かう', 'Drive to a random goal, planning a path while building a map')))
