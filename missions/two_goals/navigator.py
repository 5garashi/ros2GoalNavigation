#!/usr/bin/env python3
# ファイル名 / File: missions/two_goals/navigator.py
# 概要 / Description: 2 つのゴールのルール: 世界もゴールも知らずに探し、G1 にタッチしてから G2 にタッチする
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。世界を起動し、teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/navigator.py
#   python3 .../navigator.py --seed 3                  # 同じゴールを再現する
#   python3 .../navigator.py --g1 1.5 1.0 --g2 -1 -2   # ゴールを決める (世界の座標 [m])
# 仕様は同じフォルダーの README.md。
"""Two-goal mission: find G1 (one pole) and touch it, then find G2 (two poles) and touch it.

The robot knows neither the walls nor the goals. It explores like the explore
rule (frontiers on the gridmap occupancy grid) and looks for thin poles with the
lidar. Two poles 0.20 m apart are G2; a single pole with no other pole near it
is G1. If G2 is found before G1 is touched, its position is remembered and the
robot keeps away from it (touching G2 first does not count); after touching G1
it goes straight to the remembered G2 without searching again.

The goal positions chosen here are used only for the Gazebo markers, RViz2
and the referee (referee.py), which judges the touches with the true pose.
"""
import argparse
import importlib.util
import itertools
import math
import os
import random
import sys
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
from i18n import tr  # noqa: E402
import referee  # noqa: E402
import world_spec  # noqa: E402
from runlog import RunLog  # noqa: E402

_spec = importlib.util.spec_from_file_location('explore_navigator',
                                               os.path.join(ROOT, 'navigators', 'explore', 'navigator.py'))
explore = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(explore)
gridmap = explore.gridmap
RES, N, OCC_TH = gridmap.RES, gridmap.N, gridmap.OCC_TH

TOUCH_ROBOT = 0.06          # ロボットが「タッチした」と判断する距離 (審判の 0.15 m より内側を狙う) [m]
TOUCH_PAUSE = 1.0           # G1 にタッチしたら、この秒数止まる [s]
G1_CONFIRM = 5              # 棒 1 本を G1 と決めるのに要る、見た回数
G2_CONFIRM = 3              # G2 の 2 本の棒それぞれに要る、見た回数
G2_GAP = (0.13, 0.27)       # G2 の 2 本の棒の間の距離 (目印は 0.20 m)
LONE_R = 0.35               # G1 の棒のまわりのこの範囲に、ほかの棒の候補がないこと [m]
KEEP_OUT = 0.40             # G1 にタッチする前は、G2 のまわりのこの範囲に入らない [m]
R_G1, R_G2 = 0.20, 0.28     # 目指すゴールのまわりの、壁にしない範囲 (G2 は棒が中心から 0.10 m) [m]
TIME_LIMIT = 600.0          # あきらめるまでの秒数 (シミュレーション時間)


class TwoGoalNavigator(explore.ExploreNavigator):
    KNOWS_GOAL = False

    def __init__(self, g1_world, g2_world, spawn, time_limit):
        super().__init__(g1_world, spawn, time_limit)
        self.g2_w = g2_world                          # 表示と審判のためだけ。ルールは使わない
        self.g2_o = (g2_world[0] - spawn[0], g2_world[1] - spawn[1])
        self.g1_c = None                              # G1 と決めた候補 [x, y, 回数]
        self.g2_c = None                              # G2 と決めた候補 [x, y, 回数, (棒, 棒)]
        self.pairs = []                               # 2 本並んで見えた所 [x, y, 回数, (棒, 棒)]
        self.singles = []                             # 1 本だけ見えた所 [x, y, 回数]
        self._hits = []
        self.g1_touched_at = None
        self.g2_touched_at = None
        self.pause_until = None

    # ---- 見つけたゴールの位置 / estimated goals ---------------------------------------
    @property
    def g1(self):
        return (self.g1_c[0], self.g1_c[1]) if self.g1_c else None

    @property
    def g2(self):
        return (self.g2_c[0], self.g2_c[1]) if self.g2_c else None

    def phase(self):
        if self.g1_touched_at is None:
            return tr('G1へ向かう', 'to G1') if self.g1 else tr('G1を探す', 'find G1')
        return tr('G2へ向かう', 'to G2') if self.g2 else tr('G2を探す', 'find G2')

    # ---- gridmap の差し替え / gridmap hooks -------------------------------------------
    def target_o(self):
        goal = self.g1 if self.g1_touched_at is None else self.g2
        return goal if goal is not None else self.frontier

    def marker_o(self):
        return self.g1 if self.g1_touched_at is None else self.g2

    # ---- 棒の候補をまとめる / candidates -------------------------------------------------
    # 1 回のスキャンの中で、同時に 2 本並んで見えた棒だけを G2 の観測にする。別々の時に見た棒の位置は、
    # 見る角度や位置の推定のずれで 10 cm 以上ずれることがあり、1 本の棒が 2 本に見えてしまう (1.0.0 の試験の種 2)。
    def add_candidate(self, ox, oy):
        self._hits.append((ox, oy))                    # detect_pole から: このスキャンで見えた棒

    @staticmethod
    def _merge(lst, x, y, r):
        for c in lst:
            if math.hypot(c[0] - x, c[1] - y) < r:
                c[0] += (x - c[0]) / (c[2] + 1)
                c[1] += (y - c[1]) / (c[2] + 1)
                c[2] += 1
                return c
        c = [x, y, 1]
        lst.append(c)
        return c

    def sort_hits(self):
        """Split this scan's poles into pairs (G2 observations) and singles (G1 observations)."""
        hits, self._hits = self._hits, []
        used = set()
        for i, j in itertools.combinations(range(len(hits)), 2):
            if i in used or j in used:
                continue
            a, b = hits[i], hits[j]
            if G2_GAP[0] <= math.hypot(a[0] - b[0], a[1] - b[1]) <= G2_GAP[1]:
                used.update((i, j))
                c = self._merge(self.pairs, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.15)
                if len(c) == 3:
                    c.append((a, b))
                else:
                    c[3] = (a, b)                      # 最後に見た 2 本
        for i, h in enumerate(hits):
            if i not in used:
                lone = all(math.hypot(h[0] - o[0], h[1] - o[1]) > LONE_R for k, o in enumerate(hits) if k != i)
                if lone:
                    self._merge(self.singles, h[0], h[1], explore.POLE_MERGE)

    def classify(self):
        if self.g2_c is None:
            for c in self.pairs:
                if c[2] >= G2_CONFIRM and self.pair_isolated(*c[3]):
                    self.g2_c = c
                    self.log('発見', tr(f'G2（棒 2 本）を見つけました: 世界の座標で ({c[0] + self.spawn[0]:.2f}, '
                              f'{c[1] + self.spawn[1]:.2f})'
                              + ('。位置を覚えておきます（G1 の前には近づかない）' if self.g1_touched_at is None else ''),
                              f'Found G2 (2 poles) at world coordinates ({c[0] + self.spawn[0]:.2f}, '
                              f'{c[1] + self.spawn[1]:.2f})'
                              + ('. Remembering its position (not going near it before G1)' if self.g1_touched_at is None else '')))
                    break
        if self.g1_c is None:
            for c in self.singles:
                if c[2] < G1_CONFIRM:
                    continue
                if any(math.hypot(p[0] - c[0], p[1] - c[1]) < LONE_R for p in self.pairs):
                    continue                           # 2 本に見えたことがある所: G2 の片方が隠れて 1 本に見えた
                if self.isolated(c):
                    self.g1_c = c
                    self.log('発見', tr(f'G1（棒 1 本）を見つけました: 世界の座標で ({c[0] + self.spawn[0]:.2f}, '
                              f'{c[1] + self.spawn[1]:.2f})',
                              f'Found G1 (1 pole) at world coordinates ({c[0] + self.spawn[0]:.2f}, '
                              f'{c[1] + self.spawn[1]:.2f})'))
                    break

    def pair_isolated(self, a, b):
        """The map around the pair's midpoint has (almost) no wall cells except the two poles."""
        mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        cy, cx = self.cell((mx, my))
        k = int(math.ceil(0.30 / RES))
        cnt = 0
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                yy, xx = cy + dy, cx + dx
                if not (0 <= yy < N and 0 <= xx < N) or self.score[yy, xx] < OCC_TH:
                    continue
                px, py = self.center((yy, xx))
                if math.hypot(px - mx, py - my) > 0.30:
                    continue
                if min(math.hypot(px - p[0], py - p[1]) for p in (a, b)) < 0.08:
                    continue                                  # 棒そのもの
                cnt += 1
        return cnt <= 3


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

    def keep_out_g2(self):
        """Before G1 is touched, the area around G2 is a no-go zone (touching G2 first does not count)."""
        cy, cx = self.cell(self.g2)
        k = int(math.ceil(KEEP_OUT / RES))
        yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= KEEP_OUT ** 2
        y0, x0 = cy - k, cx - k
        ys, xs = max(0, y0), max(0, x0)
        ye, xe = min(N, cy + k + 1), min(N, cx + k + 1)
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
            self.log('時間切れ', tr(f'{self.time_limit:.0f} 秒たっても終わらなかったため、止めました', f'Stopped: not finished within {self.time_limit:.0f} s'))
            return
        if t - self.last_print >= 2.0:
            self.last_print = t
            x, y, _ = self.pose
            d1 = math.hypot(self.goal_o[0] - x, self.goal_o[1] - y)
            d2 = math.hypot(self.g2_o[0] - x, self.g2_o[1] - y)
            print(tr(f'  経過 {el:6.1f} 秒  {self.phase():8s}  (ロボットは知らない) 本当の G1 まで {d1:4.2f} m・'
                     f'G2 まで {d2:4.2f} m  計画 {self.plans} 回',
                     f'  elapsed {el:6.1f} s  {self.phase():8s}  true distance to G1 {d1:4.2f} m, '
                     f'to G2 {d2:4.2f} m (unknown to the robot)  plans {self.plans}'), flush=True)
            self.log('状態', tr(f'{self.phase():8s}  推定位置 ({x + self.spawn[0]:.2f}, {y + self.spawn[1]:.2f})  '
                              f'(ロボットは知らない) 本当の G1 まで {d1:.2f} m・G2 まで {d2:.2f} m  計画 {self.plans} 回',
                              f'{self.phase():8s}  estimated position ({x + self.spawn[0]:.2f}, {y + self.spawn[1]:.2f})  '
                              f'true distance to G1 {d1:.2f} m, to G2 {d2:.2f} m (unknown to the robot)  plans {self.plans}'),
                     echo=False)
        self.control(t, None)

    def control(self, t, dist):
        new_scan = self.update_map()
        self.publish_map(t)
        self.detect_pole()
        self.sort_hits()
        self.classify()
        x, y, _ = self.pose

        if self.pause_until is not None:              # G1 にタッチした後、少し止まる
            if t < self.pause_until:
                self.send(0, 0, ramp=False)
                return
            self.pause_until = None
            self.path = []

        goal = self.marker_o()
        self.MARKER_R = R_G1 if self.g1_touched_at is None else R_G2
        if goal is not None:
            self.clear_around(goal, self.MARKER_R)
        if self.g1_touched_at is None and self.g2 is not None:
            self.keep_out_g2()

        if goal is not None:
            if math.hypot(goal[0] - x, goal[1] - y) < TOUCH_ROBOT:
                el = t - self.t0_sim
                if self.g1_touched_at is None:
                    self.g1_touched_at = el
                    self.log('タッチ', tr('G1 にタッチしたと判断しました。' + ('覚えておいた G2 へ向かいます' if self.g2 else 'G2 を探します'),
                              'The robot judged that it touched G1. ' + ('Heading for the saved position of G2' if self.g2 else 'Searching for G2')))
                    self.pause_until = t + TOUCH_PAUSE
                    self.frontier = None
                    self.failed = []                  # 探し直すので、あきらめた境目を忘れる
                    self.send(0, 0, ramp=False)
                else:
                    self.g2_touched_at = el
                    self.log('タッチ', tr('G2 にタッチしたと判断しました。完了', 'The robot judged that it touched G2. Done'))
                    self.send(0, 0, ramp=False)
                    self.done = 'reached'
                return
            self.drive(t, new_scan)
            return

        # 探す: 境目へ向かう (explore と同じ) / explore frontiers
        if self.frontier is not None:
            near = math.hypot(self.frontier[0] - x, self.frontier[1] - y) < explore.FRONTIER_NEAR
            if t - self.frontier_since > explore.FRONTIER_GIVEUP:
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
            self.watch_progress(t)
            self.send(0.0, 0.5)                        # 行き先がない: その場で回って見回す
            return
        self.drive(t, new_scan)
        if self.no_path:
            self.failed.append(self.frontier)
            self.frontier = None

    def publish_marker(self):
        for i, (g, rgb) in enumerate(((self.goal_o, (0.9, 0.0, 0.0)), (self.g2_o, (0.1, 0.3, 0.9)))):
            mk = Marker()
            mk.header.frame_id = 'odom'
            mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = 'goal', i, Marker.CYLINDER, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = g[0], g[1], 0.05
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 2 * referee.TOUCH
            mk.scale.z = 0.1
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgb[0], rgb[1], rgb[2], 1.0
            self.mpub.publish(mk)


def pick_goals(spec, start, rng):
    """G1 and G2: both away from the start, and away from each other."""
    for _ in range(200):
        g1 = world_spec.random_goal(spec, start, rng, nav_base.GOAL_MARGIN, nav_base.GOAL_MIN_DIST)
        g2 = world_spec.random_goal(spec, g1, rng, nav_base.GOAL_MARGIN, nav_base.GOAL_MIN_DIST)
        if math.hypot(g2[0] - start[0], g2[1] - start[1]) >= nav_base.GOAL_MIN_DIST:
            return g1, g2, rng.uniform(0, math.pi)
    raise RuntimeError(tr('ゴールを置ける場所が見つかりませんでした', 'Could not find a place for the goals'))


def main():
    ap = argparse.ArgumentParser(description=tr('世界もゴールも知らずに探し、G1 にタッチしてから G2 にタッチする', 'Search without knowing the world or the goals, and touch G1, then G2'))
    ap.add_argument('--seed', type=int, help=tr('乱数の種 (同じ値で同じゴール)', 'random seed (the same value gives the same goals)'))
    ap.add_argument('--g1', type=float, nargs=2, metavar=('X', 'Y'), help=tr('G1 (世界の座標 [m])', 'G1 (world coordinates [m])'))
    ap.add_argument('--g2', type=float, nargs=2, metavar=('X', 'Y'), help=tr('G2 (世界の座標 [m])', 'G2 (world coordinates [m])'))
    ap.add_argument('--world', choices=world_spec.names(), help=tr('世界 (省略時は、動いている世界を自動で判定)', 'world (default: detect the running world)'))
    ap.add_argument('--time-limit', type=float, default=TIME_LIMIT, help=tr('あきらめるまでの秒数 (シミュレーション時間)', 'seconds before giving up (simulation time)'))
    ap.add_argument('--log-dir', default=os.path.join(HERE, 'logs'), help=tr('ログを書くフォルダー', 'folder for the log'))
    ap.add_argument('--log-name', help=tr('ログのファイル名 (拡張子なし)。省略時は始めた日時', 'log file name without extension (default: the start date and time)'))
    args = ap.parse_args()
    if (args.g1 is None) != (args.g2 is None):
        print(tr('中止: --g1 と --g2 は両方とも指定してください。', 'Aborted: give both --g1 and --g2.'))
        return 2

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
    probe = Node('two_goals_probe')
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
    if args.g1:
        g1, g2, angle = tuple(args.g1), tuple(args.g2), rng.uniform(0, math.pi)
    else:
        g1, g2, angle = pick_goals(spec, start_w, rng)
    print(tr(f'世界: {world}  G1（赤い棒 1 本）: ({g1[0]:.2f}, {g1[1]:.2f})  G2（青い棒 2 本）: ({g2[0]:.2f}, {g2[1]:.2f})',
             f'World: {world}  G1 (1 red pole): ({g1[0]:.2f}, {g1[1]:.2f})  G2 (2 blue poles): ({g2[0]:.2f}, {g2[1]:.2f})')
          + (f'  (seed {args.seed})' if args.seed is not None else ''), flush=True)
    print(tr('  ロボットには、どちらの位置も教えていません。G1 にタッチしてから G2 にタッチすると完了です。', '  Neither position is passed to the rule. Touching G1 and then G2 completes the task.'), flush=True)
    log = RunLog(os.path.join(args.log_dir, (args.log_name or time.strftime('%Y%m%d-%H%M%S')) + '.log'))
    log('配置', tr(f'世界 {world}、G1（赤い棒 1 本）({g1[0]:.2f}, {g1[1]:.2f})、G2（青い棒 2 本）({g2[0]:.2f}, {g2[1]:.2f})'
                  + (f'、乱数の種 {args.seed}' if args.seed is not None else '')
                  + '。ゴールの座標はロボットのルールに渡していません',
                  f'world {world}, G1 (1 red pole) ({g1[0]:.2f}, {g1[1]:.2f}), G2 (2 blue poles) ({g2[0]:.2f}, {g2[1]:.2f})'
                  + (f', random seed {args.seed}' if args.seed is not None else '')
                  + '. The goal coordinates are not passed to the rule'), echo=False)
    log('配置', nav_base.speed_text())
    log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    markers.remove_all()
    if not markers.spawn(g1, g2, angle):
        log('注意', tr('Gazebo にゴールの目印を置けませんでした', 'Could not place the goal markers in Gazebo'))

    nav = TwoGoalNavigator(g1, g2, spawn, args.time_limit)
    nav.log = log
    log.clock = lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None
    ref = referee.Referee(g1, g2, lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None)
    if not ref.ok:
        log('注意', tr('審判が Gazebo の位置を受け取れません。審判の判定は出ません', 'The referee receives no positions from Gazebo. There will be no referee result'))

    def judge(e):
        log('審判', e.split(': ', 1)[1] if e.startswith(('審判: ', 'referee: ')) else e)
    try:
        while rclpy.ok() and nav.done is None:
            rclpy.spin_once(nav, timeout_sec=0.1)
            for e in ref.take_events():
                judge(e)
            if ref.complete and nav.done is None:
                pass                                   # 審判が完了と見ても、ロボットは自分の判断で止まる
    except KeyboardInterrupt:
        nav.done = 'interrupted'
        log('中断', tr('Ctrl+C で止めました', 'Stopped with Ctrl+C'), echo=False)
    for _ in range(5):
        nav.send(0, 0, ramp=False)
        time.sleep(0.05)
    time.sleep(1.0)                                    # 審判が止まった位置を受け取るまで待つ
    for e in ref.take_events():
        judge(e)

    el_sim = nav.now() - nav.t0_sim if nav.t0_sim else 0.0
    el_wall = time.time() - nav.t0_wall if nav.t0_wall else 0.0
    msg = {'reached': tr('ロボットは、G1 → G2 の順にタッチしたと判断して止まりました', 'The robot judged that it touched G1 -> G2 in order, and stopped'),
           'timeout': tr('時間切れで止めました', 'Stopped: time limit reached'), 'interrupted': tr('中断しました', 'Interrupted')}[nav.done]
    print(f'\n{msg}')
    print(tr(f'  かかった時間: シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒', f'  Time taken: simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s'))
    print(tr(f'  走った距離: {nav.path_len:.2f} m', f'  Distance driven: {nav.path_len:.2f} m'))
    fmt = lambda v: '—' if v is None else tr(f'{v:.1f} 秒', f'{v:.1f} s')  # noqa: E731
    print(tr(f'  ロボットの判断: G1 タッチ {fmt(nav.g1_touched_at)} / G2 タッチ {fmt(nav.g2_touched_at)}', f'  Robot judgement: G1 touch {fmt(nav.g1_touched_at)} / G2 touch {fmt(nav.g2_touched_at)}'))
    tp = ref.true_pose()
    print(tr(f'  審判の判定:     G1 タッチ {fmt(ref.g1_at)} / G2 タッチ {fmt(ref.g2_at)}'
             + (f' / G1 より先の G2 タッチ {len(ref.g2_early)} 回（数えない）' if ref.g2_early else '')
             + (f'  止まった本当の位置 ({tp[0]:.2f}, {tp[1]:.2f})' if tp else ''),
             f'  Referee:            G1 touch {fmt(ref.g1_at)} / G2 touch {fmt(ref.g2_at)}'
             + (f' / G2 touches before G1: {len(ref.g2_early)} (not counted)' if ref.g2_early else '')
             + (f'  true stop position ({tp[0]:.2f}, {tp[1]:.2f})' if tp else '')))
    result = tr('完了', 'done') if ref.complete else tr('未完了', 'not done')
    print(tr(f'  結果（審判）: {result}', f'  Result (referee): {result}'), flush=True)
    log('結果', tr(f'{msg}。シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒、走った距離 {nav.path_len:.2f} m', f'{msg}. Simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s, distance driven {nav.path_len:.2f} m'), echo=False)
    log('結果', tr(f'ロボットの判断: G1 タッチ {fmt(nav.g1_touched_at)} / G2 タッチ {fmt(nav.g2_touched_at)}、'
                  f'審判の判定: G1 タッチ {fmt(ref.g1_at)} / G2 タッチ {fmt(ref.g2_at)}',
                  f'robot judgement: G1 touch {fmt(nav.g1_touched_at)} / G2 touch {fmt(nav.g2_touched_at)}, '
                  f'referee: G1 touch {fmt(ref.g1_at)} / G2 touch {fmt(ref.g2_at)}'), echo=False)
    log('結果', tr(f'結果（審判）: {result}', f'Result (referee): {result}'), echo=False)
    log('終了', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    log.close()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ref.complete else 1


if __name__ == '__main__':
    sys.exit(main())
