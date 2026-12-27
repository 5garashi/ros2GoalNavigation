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
        self.anchor = None                             # (x, y, 時刻): 動けているかを見る基準
        self.forgets = 0                               # 地図を消した回数
        self.plan_why = tr('最初の計画', 'first plan')                    # 次の計画のログに書く理由 / reason logged with the next plan
        self.last_plan_log = -1e9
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
        wall = self.score >= OCC_TH
        self.blocked = self._dilate(wall, self.inflate_k)
        self.cost = np.where(self._dilate(wall, self.soft_k), 1.0 + SOFT_COST, 1.0).astype(np.float32)
        return True

    # ---- 道を計画する / A* ------------------------------------------------------------
    def plan(self):
        start = self.cell(self.pose)
        goal = self.cell(self.target_o())
        blocked = self.blocked.copy()
        cost = self.cost.tolist()
        # ロボットの今いる所とゴールのまわりは、膨らませた壁でも通れるとする
        for c, rad in ((start, INFLATE), (goal, nav_base.REACHED)):
            k = int(rad / RES)
            blocked[max(0, c[0] - k):c[0] + k + 1, max(0, c[1] - k):c[1] + k + 1] = False
        blocked = blocked.tolist()
        g = {start: 0.0}
        came = {}
        h = lambda c: math.hypot(c[0] - goal[0], c[1] - goal[1])  # noqa: E731
        openq = [(h(start), start)]
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        done = set()
        while openq:
            _, c = heapq.heappop(openq)
            if c in done:
                continue
            if c == goal:
                break
            done.add(c)
            gc = g[c]
            for dy, dx, w in nbrs:
                n = (c[0] + dy, c[1] + dx)
                if not (0 <= n[0] < N and 0 <= n[1] < N) or blocked[n[0]][n[1]] or n in done:
                    continue
                ng = gc + w * cost[n[0]][n[1]]
                if ng < g.get(n, 1e18):
                    g[n] = ng
                    came[n] = c
                    heapq.heappush(openq, (ng + h(n), n))
        if goal not in g:
            return None
        cells = [goal]
        while cells[-1] != start:
            cells.append(came[cells[-1]])
        cells.reverse()
        return [self.center(c) for c in cells]

    def path_blocked(self):
        for p in self.path[:40]:          # 先の 2 m ほど
            if self.blocked[self.cell(p)]:
                return True
        return False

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
        wall = self.score >= OCC_TH
        self.blocked = self._dilate(wall, self.inflate_k)
        self.cost = np.where(self._dilate(wall, self.soft_k), 1.0 + SOFT_COST, 1.0).astype(np.float32)
        self.path = []
        self.last_plan = -1e9
        self.backup_until = None

    def log_plan(self, t, path):
        """Log a plan when there is a reason (first, new target, blocked, ...) or when a path appears or vanishes."""
        if path is None:
            if not self.no_path:
                self.log('道なし', tr('今の地図では、目指す点までの道が見つかりません。回って周りを見ます', 'No path to the target on the current map. Turning to look around'))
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
        dist = math.hypot(tgt[0] - x, tgt[1] - y)
        if getattr(self, '_last_tgt', None) is None or math.hypot(tgt[0] - self._last_tgt[0], tgt[1] - self._last_tgt[1]) > 0.3:
            if getattr(self, '_last_tgt', None) is not None and self.plan_why is None:
                self.plan_why = tr('目指す点が変わった', 'target changed')
            self._last_tgt = tgt                    # 目指す点が変わった: 行き詰まりの計り直し
            self.best, self.best_t = float('inf'), t
            self.path = []

        # 行き詰まり: STUCK_TIME 近づけなければ、少し下がって計画し直す
        if dist < self.best - 0.05:
            self.best, self.best_t = dist, t
        if self.backup_until is None and t - self.best_t > STUCK_TIME:
            self.backup_until = t + 1.5
            self.best, self.best_t = dist, t + 1.5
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
            path = self.plan()
            self.plans += 1
            self.log_plan(t, path)
            self.no_path = path is None
            self.path = path or []
            self.publish_path()
        if not self.path:
            self.send(0.0, 0.5)            # 道がない: 回って周りを見る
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
        front = min((px for px, py in pts if px > 0 and abs(py) < ROBOT_R + 0.03), default=9.0)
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
