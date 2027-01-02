#!/usr/bin/env python3
# ファイル名 / File: missions/goals/test_flow.py
# 概要 / Description: flow.py の隙間を通る段 (GapPass) を、作りものの壁とロボットで確かめる (ROS の環境で動かす。ロボットは動かさない)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-31
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Checks of flow.GapPass with a simulated robot and two thin walls leaving a 0.38 m gap (the real one is 0.38-0.39 m).

The robot follows the velocities exactly (no slip, no delay); the scan is the wall points within 3 m, in the robot
frame. Usage: python3 missions/goals/test_flow.py (prints one line per check and the totals)."""
import math
import time
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402

import flow  # noqa: E402

FAILS = []
CHECKS = [0]


def check(name, ok, info=''):
    CHECKS[0] += 1
    if not ok:
        FAILS.append(name)
        print(f'FAIL {name} {info}')
    else:
        print(f'ok   {name} {info}')


class Pub:
    def __init__(self):
        self.msg = None

    def publish(self, m):
        self.msg = m


class FakeNav:
    """Just what GapPass and send_xy use."""

    def __init__(self, pose, walls):
        self.pose = list(pose)
        self.walls = walls                                  # (n, 2) 壁の点 (このプログラムの座標)
        self.pub, self.stamped, self.v_out, self.w_out = Pub(), False, 0.0, 0.0

    def n2_active(self):
        return False

    def n2_cancel(self):
        pass

    def scan_points(self):
        x, y, th = self.pose
        d = self.walls - np.array([x, y])
        c, s = math.cos(th), math.sin(th)
        P = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]
        return [tuple(p) for p in P[np.hypot(P[:, 0], P[:, 1]) < 3.0]]

    def move(self, dt):
        m = self.pub.msg
        if m is None:
            return
        vx, vy, w = m.linear.x, m.linear.y, m.angular.z
        x, y, th = self.pose
        x += (vx * math.cos(th) - vy * math.sin(th)) * dt
        y += (vx * math.sin(th) + vy * math.cos(th)) * dt
        self.pose = [x, y, flow.wrap(th + w * dt)]


class Blocker(FakeNav):
    """A thing 12 cm beside the centre line, just inside the gap, seen while passing (once: only the first time)."""

    def __init__(self, pose, walls, once, side=0.12, late=False, far=None):
        super().__init__(pose, walls)
        self.once, self.gp, self.done, self.back_min, self.side, self.late = once, None, False, 9.0, side, late
        self.far = far                                      # 反対側 (-far) にも、同じときに物を見せる

    def scan_points(self):
        P = super().scan_points()
        st = self.gp.st if self.gp is not None else None
        if st == 'back':
            self.done = self.once
            self.back_min = min(self.back_min, self.pose[0])
        if st == 'pass' and not self.done and not (self.late and abs(self.pose[0]) > 0.08):   # late: 横に来て初めて見える
            x, y, th = self.pose
            c, s = math.cos(th), math.sin(th)
            for yy in ((self.side,) if self.far is None else (self.side, -self.far)):
                dx, dy = 0.0 - x, yy - y
                P.append((c * dx + s * dy, -s * dx + c * dy))
        return P


class Blip(FakeNav):
    """While passing, a point in the robot frame: inner (always, inside the body) or blip (only the first k scans)."""

    def __init__(self, pose, walls, pt, k=None):
        super().__init__(pose, walls)
        self.gp, self.pt, self.k, self.n = None, pt, k, 0

    def scan_points(self):
        P = super().scan_points()
        if self.gp is not None and self.gp.st == 'pass' and (self.k is None or self.n < self.k):
            self.n += 1
            P.append(self.pt)
        return P


def room_pts():
    """A 3 x 2 m room with a box and a pole, around the start (0, 0)."""
    t = np.arange(0.0, 1.0, 0.01)
    walls = [np.c_[-1.0 + 3.0 * t, np.full_like(t, -1.0)], np.c_[-1.0 + 3.0 * t, np.full_like(t, 1.0)],
             np.c_[np.full_like(t, -1.0), -1.0 + 2.0 * t], np.c_[np.full_like(t, 2.0), -1.0 + 2.0 * t],
             np.c_[0.8 + 0.3 * t, np.full_like(t, 0.4)], np.c_[np.full_like(t, 0.8), 0.4 + 0.2 * t],
             np.array([[-0.5, -0.6], [-0.49, -0.6], [-0.5, -0.59]])]
    return np.vstack(walls)


def wall_pts(gap=0.38):
    ys = np.arange(gap / 2, 1.0, 0.01)
    return np.r_[np.c_[np.zeros_like(ys), ys], np.c_[np.zeros_like(ys), -ys]]


class MapJump(FakeNav):
    """The map position jumps sideways by jump once the pass starts (the real robot: it moves a few cm while lining up),
    while the LiDAR shows the walls where they are."""

    def __init__(self, pose, walls, jump):
        super().__init__(pose, walls)
        self.true, self.jump, self.gp, self.backs = list(pose), jump, None, 0

    @property
    def pose(self):
        x, y, th = self.true
        on = self.gp is not None and self.gp.st in ('pass', 'back')
        return [x, y + (self.jump if on else 0.0), th]

    @pose.setter
    def pose(self, v):
        self.true = list(v)

    def scan_points(self):
        if self.gp is not None and self.gp.st == 'back':
            self.backs += 1
        x, y, th = self.true
        d = self.walls - np.array([x, y])
        c, s = math.cos(th), math.sin(th)
        P = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]
        return [tuple(p) for p in P[np.hypot(P[:, 0], P[:, 1]) < 3.0]]

    def move(self, dt):
        m = self.pub.msg
        if m is None:
            return
        vx, vy, w = m.linear.x, m.linear.y, m.angular.z
        x, y, th = self.true
        x += (vx * math.cos(th) - vy * math.sin(th)) * dt
        y += (vx * math.sin(th) + vy * math.cos(th)) * dt
        self.true = [x, y, flow.wrap(th + w * dt)]


class LagPose(FakeNav):
    """The map position is updated only every lag steps (the real robot: 0.5 s late at times)."""

    def __init__(self, pose, walls, lag=5):
        super().__init__(pose, walls)
        self.true, self.snap, self.lag, self.k = list(pose), list(pose), lag, 0

    @property
    def pose(self):
        return list(self.snap)

    @pose.setter
    def pose(self, v):
        self.true = list(v)

    def scan_points(self):
        x, y, th = self.true
        d = self.walls - np.array([x, y])
        c, s = math.cos(th), math.sin(th)
        P = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]
        return [tuple(p) for p in P[np.hypot(P[:, 0], P[:, 1]) < 3.0]]

    def move(self, dt):
        m = self.pub.msg
        if m is not None:
            vx, vy, w = m.linear.x, m.linear.y, m.angular.z
            x, y, th = self.true
            x += (vx * math.cos(th) - vy * math.sin(th)) * dt
            y += (vx * math.sin(th) + vy * math.cos(th)) * dt
            self.true = [x, y, flow.wrap(th + w * dt)]
        self.k += 1
        if self.k % self.lag == 0:
            self.snap = list(self.true)


def run(nav, gp, steps=1500, dt=0.1):
    """Step the gap pass until it ends. (result, closest wall to the robot centre while passing, end pose)"""
    closest = 9.0
    t = 0.0
    for _ in range(steps):
        r = gp.step(t)
        if r is not None:
            return r, closest, nav.pose
        nav.move(dt)
        P = np.asarray(nav.scan_points())
        if gp.st == 'pass' and len(P):
            closest = min(closest, float(np.hypot(P[:, 0], P[:, 1]).min()))
        t += dt
    return None, closest, nav.pose


def logger(_tag, _text):
    pass


def main():
    W = wall_pts()
    A, B = (0.0, 0.19), (0.0, -0.19)
    # 1. 外から入る: 斜めの所から始めても、手前で合わせて通り抜ける
    nav = FakeNav((-0.6, 0.10, 0.3), W)
    r, closest, end = run(nav, flow.GapPass(nav, A, B, (0.5, 0.0), 'in', logger))
    check('9-1 外から隙間を通り抜ける', r is True, f'結果 {r}、終わりの位置 ({end[0]:.2f}, {end[1]:.2f})')
    check('9-2 通る間、壁まで G_SIDE (10 cm) より近づかない', closest >= flow.G_SIDE, f'最小 {closest * 100:.1f} cm')
    check('9-3 通り抜けた所は、隙間の 0.30 m 先', r is True and end[0] >= flow.G_POST - 0.01, f'x {end[0]:.2f}')
    # 地図の位置が、通り始めに横へ 8 cm 跳んでも、LiDAR で真ん中を保ち、止まらずに通る (今回の走行: 横の壁まで 12.7〜13.7 cm
    # で 3 回止まった。隙間は 0.39 m)
    nav81 = MapJump((-0.6, 0.0, 0.0), wall_pts(0.39), 0.08)
    gp81 = flow.GapPass(nav81, (0.0, 0.195), (0.0, -0.195), (0.5, 0.0), 'in', logger)
    nav81.gp = gp81
    r81 = None
    side81 = 9.0
    for i81 in range(1500):
        r81 = gp81.step(i81 * 0.1)
        if r81 is not None:
            break
        nav81.move(0.1)
        if gp81.st == 'pass':
            Q = np.asarray(nav81.scan_points())
            Q = Q[np.abs(Q[:, 0]) <= 0.12]
            if len(Q):
                side81 = min(side81, float(np.abs(Q[:, 1]).min()))
    check('9-81 地図の位置が通り始めに横へ 8 cm 跳んでも、下がらずに通り、横の壁まで G_SIDE (10 cm) より近づかない',
          r81 is True and nav81.backs == 0 and side81 >= flow.G_SIDE, (r81, nav81.backs, round(side81, 3)))
    # 2. 中から出る (向こう側の点を外にする)
    nav2 = FakeNav((end[0], end[1], end[2]), W)
    r2, closest2, end2 = run(nav2, flow.GapPass(nav2, A, B, (-0.5, 0.0), 'out', logger))
    check('9-4 中から隙間を出る', r2 is True and end2[0] <= -flow.G_POST + 0.01, f'結果 {r2}、x {end2[0]:.2f}')
    check('9-5 出る間も、壁まで G_SIDE (10 cm) より近づかない', closest2 >= flow.G_SIDE, f'最小 {closest2 * 100:.1f} cm')
    # 3. 地図の端が 10 cm ずれていても、LiDAR で測り直して通る
    nav3 = FakeNav((-0.6, -0.05, 0.0), W)
    r3, closest3, _ = run(nav3, flow.GapPass(nav3, (0.03, 0.27), (-0.03, -0.11), (0.5, 0.0), 'shifted', logger))
    check('9-6 地図の端がずれていても通り抜ける', r3 is True and closest3 >= flow.G_SIDE, f'結果 {r3}、最小 {closest3 * 100:.1f} cm')
    # 4. 狭すぎる隙間 (0.23 m: 横 10 cm ずつ空けると、中心のずれの許しが ±1.5 cm で、合わせる精度 2 cm より小さい) は通らずにやめる
    nav4 = FakeNav((-0.6, 0.0, 0.0), wall_pts(0.23))
    r4, _, end4 = run(nav4, flow.GapPass(nav4, (0.0, 0.115), (0.0, -0.115), (0.5, 0.0), 'narrow', logger))
    check('9-7 狭すぎる隙間 (0.23 m) はやめる', r4 is False and end4[0] < 0.0, f'結果 {r4}')
    # 壁と壁の間の幅 0.30 m は、前進で通る (所有者 2027-01-01: 前進時は通れるようにすべき)。横の物まで 10 cm より近づかない
    nav101 = FakeNav((-0.6, 0.02, 0.0), wall_pts(0.30))
    gp101 = flow.GapPass(nav101, (0.0, 0.15), (0.0, -0.15), (0.5, 0.0), 'w30', logger)
    r101, side101 = None, 9.0
    for i101 in range(1500):
        r101 = gp101.step(i101 * 0.1)
        if r101 is not None:
            break
        nav101.move(0.1)
        if gp101.st == 'pass':
            Q = np.asarray(nav101.scan_points())
            Q = Q[np.abs(Q[:, 0]) <= 0.12]
            if len(Q):
                side101 = min(side101, float(np.abs(Q[:, 1]).min()))
    check('9-101 壁と壁の間の幅 0.30 m を前進で通り、横の物まで 10 cm より近づかない',
          r101 is True and side101 >= flow.G_SIDE - 0.005, (r101, round(side101, 3)))
    # 片側がゴールの棒 (決めた G1) なら、LiDAR に写らない台の縁と棒の位置の誤差 2 cm を差し引く: 0.30 m → 約 0.23 m で、通らずにやめる
    # (2027-01-01 今回の走行: G1 の棒と壁の間の 0.30 m に 31 秒かけて合わせ直した)
    nav102 = FakeNav((-0.6, 0.0, 0.0), wall_pts(0.30))
    nav102.known = lambda k: (0.0, 0.16) if k == 1 else None
    logs102 = []
    r102, _, end102 = run(nav102, flow.GapPass(nav102, (0.0, 0.15), (0.0, -0.15), (0.5, 0.0), 'pole',
                                               lambda _t, x: logs102.append(x)))
    check('9-102 片側がゴールの棒なら、台の縁と位置の誤差を差し引いた幅 (約 0.23 m) で判断し、通らずにやめる',
          r102 is False and end102[0] < 0.0 and any('差し引くと' in x and '0.226' in x for x in logs102),
          (r102, [x for x in logs102 if '台' in x or '狭すぎ' in x]))
    # 31. 狭すぎてやめた隙間は飛ばして、次の隙間を探す (所有者 2027-01-01。今回の走行: 幅 0.20 m の隙間をあきらめた後、
    #     同じ隙間の先へ 6 回向かい、約 60 秒使った。いつもの 0.40 m の隙間は使わなかった)
    import navigator as NV
    import types
    wp = np.array([(0.0, y) for y in np.arange(-1.0, 1.0, 0.025)
                   if not (0.10 < y < 0.32) and not (-0.62 < y < -0.20)])
    g0 = NV.find_gap(wp, (-0.5, 0.0), (0.5, 0.2), gmin=0.20, gmax=0.50)
    g1 = NV.find_gap(wp, (-0.5, 0.0), (0.5, 0.2), gmin=0.20, gmax=0.50, skip=[g0[0]] if g0 else [])
    check('9-103 隙間を探すと近い狭い方 (幅約 0.22 m) を選び、それを飛ばすと次の広い方 (幅約 0.42 m) を選ぶ',
          g0 is not None and g1 is not None and g0[0][1] > 0.0 and g1[0][1] < 0.0 and g1[2] > 0.35, (g0, g1))
    # 32. Nav2 で着けなかった所の近くで後回しにした見に行く所は、隙間を通ったら、また使う
    pA, pB, pC = (-0.57, 0.62), (-0.57, 1.03), (1.0, 1.0)
    out32 = []
    fl32 = types.SimpleNamespace(nav=types.SimpleNamespace(failed=[pA, pB, pC]), n2_fail_zone=[(pA, 70.0)],
                                 zone_skipped=[pB], log=lambda tag, x: out32.append(x))
    flow.Flow.zone_reset(fl32, '隙間を通った')
    check('9-104 隙間を通ったら、後回しにした見に行く所だけを戻し、着けなかった所は残す',
          fl32.nav.failed == [pA, pC] and fl32.n2_fail_zone == [] and fl32.zone_skipped == []
          and any('1 個' in x for x in out32), (fl32.nav.failed, out32))
    # 33. 位置が跳んだら止まって待つ。位置が 1 秒より古いままなら、動いては待つをくり返す (所有者 2027-01-02。今回の走行:
    #     後半ずっと 1〜2 秒古い位置で向きを合わせ、その場で回るだけで位置が 15〜20 cm 跳び、左右に回り続けて壁に当たった)
    out33 = []
    nv33 = types.SimpleNamespace(pose=[0.0, 0.0, 0.0], n2_active=lambda: False, tf_age=0.2)
    fl33 = types.SimpleNamespace(nav=nv33, gp=None, log=lambda tag, x: out33.append(x))
    j0 = flow.Flow.jump_wait(fl33, 0.0)
    nv33.pose = [0.15, 0.0, 0.0]
    j1 = flow.Flow.jump_wait(fl33, 0.1)
    j2 = flow.Flow.jump_wait(fl33, 1.0)
    j3 = flow.Flow.jump_wait(fl33, 1.7)
    check('9-105 位置が 1 歩で 15 cm 跳ぶと、1.5 秒止まって待ち、その後は動く', not j0 and j1 and j2 and not j3
          and any('跳びました' in x for x in out33), (j0, j1, j2, j3, out33))
    out34 = []
    nv34 = types.SimpleNamespace(pose=[0.0, 0.0, 0.0], n2_active=lambda: False, tf_age=1.5)
    fl34 = types.SimpleNamespace(nav=nv34, log=lambda tag, x: out34.append(x))
    hold = [flow.Flow.stale_wait(fl34, i * 0.1) for i in range(80)]
    runs, cur = [], None
    for h in hold:
        if cur is None or cur[0] != h:
            cur = [h, 0]
            runs.append(cur)
        cur[1] += 1
    check('9-106 位置が 1.5 秒古いままなら、2 秒待ち、1.5 秒動き、また 2 秒待つ', [r[0] for r in runs[:4]] == [True, False, True, False]
          and 19 <= runs[0][1] <= 21 and 14 <= runs[1][1] <= 16 and 19 <= runs[2][1] <= 21
          and any('くり返します' in x for x in out34), (runs, out34))
    nv34.tf_age = 0.7
    fl35 = types.SimpleNamespace(nav=nv34, log=lambda tag, x: None)
    hold35 = [flow.Flow.stale_wait(fl35, i * 0.1) for i in range(60)]
    check('9-107 位置が 0.7 秒古い (1 秒以内) なら、2 秒待った後は止まらずに続ける（これまでどおり）',
          all(hold35[:19]) and not any(hold35[21:]), hold35)
    # 34. タッチの後、隙間を戻るかは、次のゴールの棒そのものでなく、まわりの空いた寄り始める点へ道を尋ねて決める。ゴールを
    #     確かめたときにいた側を先にする (所有者 2027-01-02。今回の走行: G2 の後、G3 の棒へ「道がない」として隙間を戻り、
    #     また通り直して約 80 秒使った。手前の 1 点では、壁を置くと誤る)
    fl36 = types.SimpleNamespace(seen_from={3: (0.0, 0.5)}, M=types.SimpleNamespace(N2_RING_N=16, N2_RING_R=0.27))
    sd36 = flow.Flow.seen_dir(fl36, 3, (0.0, 0.0))
    check('9-108 ゴールを確かめたときにいた所が左 (90°) なら、その向きの番号 4 を返す。ないときは None',
          sd36 == 4 and flow.Flow.seen_dir(fl36, 1, (0.0, 0.0)) is None and flow.ring_dist(15, 1, 16) == 2, sd36)
    fl37 = types.SimpleNamespace(seen_from={3: (0.0, 0.5)}, M=fl36.M,
                                 nav=types.SimpleNamespace(pose=[0.6, 0.0, 0.0]),
                                 blocked=lambda p: p[1] > 0.2)                 # 左側 (90° のまわり) は壁
    fl37.seen_dir = lambda k, g: flow.Flow.seen_dir(fl37, k, g)
    pts37 = flow.Flow.ring_try(fl37, 3, (0.0, 0.0))
    check('9-109 寄り始める点は、地図で壁に重なる点を除き、近い順に 4 点まで (確かめた側が壁なら、その側は使わない)',
          len(pts37) == 4 and all(p[1] <= 0.2 for p in pts37) and abs(pts37[0][0] - 0.27) < 1e-6, pts37)
    out38, asked38 = [], []

    def plan38(p, cb, avoid=None):
        asked38.append((p, avoid))
        cb(None if len(asked38) == 1 else 0.8)
        return True
    nv38 = types.SimpleNamespace(pose=[0.0, 0.0, 0.0], current=lambda: 3, known=lambda k: (1.0, 1.0),
                                 n2_plan_len=plan38, w=lambda p: f'({p[0]:.2f}, {p[1]:.2f})', send=lambda v, w: None)
    fl38 = types.SimpleNamespace(nav=nv38, homing=False, lv_plan=None, lv_checked=False,
                                 passed=[(np.array([0.0, 0.2]), np.array([0.0, -0.2]), None)],
                                 next_target=lambda: (1.0, 1.0), ring_try=lambda k, g: [(1.2, 1.0), (1.0, 0.8), (0.8, 1.0)],
                                 log=lambda tag, x: out38.append(x))
    _sx = flow.send_xy
    flow.send_xy = lambda *a, **kw: None
    r38 = [flow.Flow.leave_check(fl38, tt) for tt in (0.0, 0.1, 0.2, 0.3)]
    flow.send_xy = _sx
    check('9-110 1 つ目の点に道がなくても 2 つ目の点に道があれば、隙間は戻らない (棒そのものは尋ねない)',
          r38[-1] is False and fl38.passed == [] and fl38.lv_checked and len(asked38) == 2
          and all(a[0] != (1.0, 1.0) for a in asked38) and any('戻りません' in x for x in out38), (r38, asked38, out38))
    # 5. 通る途中で横の物が 14 cm より近くなり、横へずれても避けられない (8 cm: 反対側に 16 cm 空かない) ときは、止まって手前まで
    #    下がり、測り直して通る (2026-12-31: やめたまま隙間の中に残り、時間切れ)。物は 1 回目の途中だけ見える
    logs = []
    nav5 = Blocker((-0.6, 0.0, 0.0), W, once=True, side=0.08)
    gp5 = flow.GapPass(nav5, A, B, (0.5, 0.0), 'blocked', lambda _t, x: logs.append(x))
    nav5.gp = gp5
    r5, _, _ = run(nav5, gp5)
    check('9-8 途中でやめたら、下がって測り直して通る', r5 is True and any('まっすぐ下がり' in x for x in logs),
          f'結果 {r5}、下がった x の最小 {nav5.back_min:.2f}')
    check('9-9 下がるのは、隙間の手前まで', nav5.back_min <= -(flow.G_PRE - 0.06), f'x {nav5.back_min:.2f}')
    # 通る間、車体の中の点 (横 6 cm) は横の物としない (2027-01-01 今回の走行: 床のふくらみの所で 6.0〜7.7 cm と出て、
    # 所有者は真ん中で当たりそうではなかったが、下がってやり直し、隙間をやめた)
    logs93 = []
    nav93 = Blip((-0.6, 0.0, 0.0), W, (0.02, 0.06))
    gp93 = flow.GapPass(nav93, A, B, (0.5, 0.0), 'inner', lambda _t, x: logs93.append(x))
    nav93.gp = gp93
    r93, _, _ = run(nav93, gp93)
    check('9-93 通る間、車体の中の点 (横 6 cm) では下がらずに通る',
          r93 is True and not any('下がり' in x or 'やめます' in x for x in logs93), (r93, logs93[-3:]))
    # 横の物 (9 cm: G_SIDE 10 cm より近い) が一瞬 (2 回) だけ見えても下がらない。続けて 3 回 (G_NEAR_N) 見えたら下がる
    for k94, back94 in ((flow.G_NEAR_N - 1, False), (None, True)):
        logs94 = []
        nav94 = Blip((-0.6, 0.0, 0.0), W, (0.05, 0.09), k94)
        gp94 = flow.GapPass(nav94, A, B, (0.5, 0.0), 'blip', lambda _t, x: logs94.append(x))
        nav94.gp = gp94
        run(nav94, gp94)
        check(f'9-94 横 9 cm の点が {"続けて見える" if k94 is None else f"{k94} 回だけ見える"}と、'
              f'{"止まって下がる" if back94 else "下がらない"}',
              any('まっすぐ下がり' in x or 'やめます' in x for x in logs94) == back94, logs94[-3:])
    # 車体の内側の点は、続けて見えた一続きを 1 行に書く (位置・回数・傾き。2027-01-01 所有者: 記録するように)
    import types as _ty
    logs95 = []
    nv95 = _ty.SimpleNamespace(imu_rp=(math.radians(3.0), math.radians(-5.0)))
    for _ in range(3):
        flow.note_inner(nv95, np.array([[0.02, 0.06], [0.5, 0.0]]), lambda _t, x: logs95.append(x), '隙間')
    flow.note_inner(nv95, np.array([[0.5, 0.0]]), lambda _t, x: logs95.append(x), 'ほか')
    check('9-95 車体の内側の点を、一続きごとに 1 行 (回数・位置・傾き) に書く',
          len(logs95) == 1 and '3 回続けて' in logs95[0] and '+6.0' in logs95[0] and '前後 5.0°' in logs95[0]
          and nv95.inner_tr is None, logs95)
    # 隙間を通る間は、まだ決めていない候補の台を避けない。タッチした台は避ける (2027-01-01 今回の走行: 隙間の手前の斜めの壁から
    # 10 cm の候補を台として避け、床のふくらみの上で横へずれ続けて、G3 への隙間を時間切れまでやり直した)
    nav97 = FakeNav((-0.3, 0.0, 0.0), W)
    nav97.touched_xy = {2: (0.0, 0.34)}
    nav97.cands3 = [_ty.SimpleNamespace(n={3: 999}, top=lambda: 3, x=-0.15, y=-0.12)]
    gp97 = flow.GapPass(nav97, A, B, (0.5, 0.0), 'wall2', logger)
    Q97 = gp97.with_bases(np.zeros((0, 2)), exact=True)[0]
    check('9-96 隙間を通る間、タッチした台は避け (点を足す)、まだ決めていない候補の台は避けない (点を足さない)',
          len(Q97) == 16 and float(Q97[:, 1].min()) > 0.2, (len(Q97), Q97[:, 1].min() if len(Q97) else None))
    # 出発の前に、止まったままジャイロを IMU_STILL 秒 (20 個以上) 読むまで待つ (2027-01-01: 届いてすぐ出発し、ずれを測れず 18° 違った)
    ok98 = (not flow.Flow.imu_ready(_ty.SimpleNamespace(imu_t=None, imu_hist=[]))
            and not flow.Flow.imu_ready(_ty.SimpleNamespace(imu_t=1.0, imu_hist=[(i / 47, 0.0) for i in range(47)]))
            and flow.Flow.imu_ready(_ty.SimpleNamespace(imu_t=1.0, imu_hist=[(i / 47, 0.0) for i in range(47 * 5)]))
            and flow.Flow.imu_ready(_ty.SimpleNamespace(imu_t=1.0)))
    check('9-97 出発の前に、ジャイロが届いて止まったまま 4 秒読むまで待つ (届かない・1 秒だけは待ち、5 秒読めば出発)', ok98)
    # 一度通った隙間は、そのとき LiDAR で測った値を、次に通るときに使う (2027-01-01 所有者: 過去のデータを参考に効率的に。
    # 今回の走行: 帰りは両端が見えず、地図で見つけた両端 (幅 35.4 cm、位置もずれた) を使い、行ったり来たりした)
    logs98 = []
    fl98 = _ty.SimpleNamespace(gap_meas=[], log=lambda _t, x: logs98.append(x))
    g_in = flow.GapPass(FakeNav((-0.6, 0.0, 0.0), W), A, B, (0.5, 0.0), 'in', logger)
    g_in.last, g_in.from_lidar = (np.array([0.0, 0.0]), np.array([1.0, 0.0]), 0.40), True
    flow.Flow.note_gap_meas(fl98, g_in)
    g_map = flow.GapPass(FakeNav((-0.6, 0.0, 0.0), W), A, B, (0.5, 0.0), 'map', logger)
    g_map.last, g_map.from_lidar = (np.array([0.03, 0.02]), np.array([1.0, 0.0]), 0.35), False
    flow.Flow.note_gap_meas(fl98, g_map)                   # 地図の両端で通ったときは覚えない
    g_out = flow.GapPass(FakeNav((0.6, 0.0, math.pi), W), (0.0, 0.25), (0.0, -0.11), (-0.5, 0.0), 'out', logger)
    flow.Flow.prime_gap(fl98, g_out)
    check('9-98 一度 LiDAR で測って通った隙間は、反対向きに通るとき、その値 (幅 0.40 m、向きは反対) を使う',
          len(fl98.gap_meas) == 1 and g_out.last is not None and abs(g_out.last[2] - 0.40) < 1e-9
          and g_out.last[1][0] < 0 and getattr(g_out, 'lidar_last', False) and len(logs98) == 1,
          (fl98.gap_meas, g_out.last, logs98))
    # 覚えた値を渡しても、反対側から (地図の両端は 6 cm ずれている) 壁に寄らずに通り抜ける
    nav99 = FakeNav((0.6, 0.0, math.pi), W)
    gp99 = flow.GapPass(nav99, (0.0, 0.25), (0.0, -0.11), (-0.5, 0.0), 'out2', logger)
    flow.Flow.prime_gap(fl98, gp99)
    r99, closest99, _ = run(nav99, gp99)
    check('9-99 覚えた値で、反対側から通り抜け、壁まで G_SIDE (10 cm) より近づかない', r99 is True and closest99 >= flow.G_SIDE,
          (r99, round(closest99, 3)))
    # 6. ずっと塞がっているときは、やめた後に隙間の中に残らない
    nav6 = Blocker((-0.6, 0.0, 0.0), W, once=False, side=0.08)
    gp6 = flow.GapPass(nav6, A, B, (0.5, 0.0), 'always', logger)
    nav6.gp = gp6
    r6, _, end6 = run(nav6, gp6)
    check('9-10 ずっと塞がっていればやめ、隙間の中に残らない', r6 is False and end6[0] <= -0.15, f'結果 {r6}、x {end6[0]:.2f}')
    # 地図の位置が 0.5 秒遅れても、手前の点に合わせる段が 15 秒で終わり、通り抜ける (今回と前回の走行: 15 秒切れが 5 回)
    logs83 = []
    nav83 = LagPose((-0.75, 0.12, 0.3), wall_pts(0.39), lag=5)
    r83, _, _ = run(nav83, flow.GapPass(nav83, (0.0, 0.195), (0.0, -0.195), (0.5, 0.0), 'lag', lambda _t, x: logs83.append(x)))
    check('9-83 地図の位置が 0.5 秒遅れても、手前の点に合わせる段は 15 秒で終わり、通り抜ける',
          r83 is True and not any('15 秒で終わらない' in x for x in logs83), (r83, [x for x in logs83 if '秒' in x][:3]))
    # 手前の点で横へ合わせるとき、車体の前 13 cm の棒 (タッチしたばかりのゴール) を横の物としない (今回の走行: 「右の物が 0.00 m」でやめた)
    logs84 = []
    W84 = np.r_[wall_pts(0.39), [[-0.27, 0.098]]]
    nav84 = FakeNav((-0.40, 0.10, 0.0), W84)
    gp84 = flow.GapPass(nav84, (0.0, 0.195), (0.0, -0.195), (0.5, 0.0), 'pole', lambda _t, x: logs84.append(x))
    st84 = set()
    for i84 in range(300):
        r84 = gp84.step(i84 * 0.1)
        st84.add(gp84.st)
        if r84 is not None or gp84.st in ('face', 'pass'):
            break
        nav84.move(0.1)
    check('9-84 手前の点で横へ合わせるとき、車体の前 13 cm の棒を横の物とせず、やめない',
          not any('の物が 0.0' in x for x in logs84) and ('face' in st84 or 'pass' in st84), (st84, logs84[-2:]))
    # 中心線へ横に寄せる向きに、車体の横 14.5 cm の物があっても、やめずに 13 cm までゆっくり寄せ、そこから続ける
    # (所有者 2027-01-01: 「合わせる途中、右の物が 0.15 m。この隙間はやめます」が 1 回の走行で 2 回出た)
    logs86 = []
    W86 = np.r_[wall_pts(0.39), [[-0.40, 0.085]]]
    nav86 = FakeNav((-0.40, -0.06, 0.0), W86)
    gp86 = flow.GapPass(nav86, (0.0, 0.195), (0.0, -0.195), (0.5, 0.0), 'side', lambda _t, x: logs86.append(x))
    st86, near86 = set(), 9.0
    for i86 in range(300):
        r86 = gp86.step(i86 * 0.1)
        st86.add(gp86.st)
        near86 = min(near86, abs(0.085 - nav86.pose[1]))
        if r86 is not None or gp86.st in ('face', 'pass'):
            break
        nav86.move(0.1)
    check('9-86 寄せる向きの横 14.5 cm の物では、やめずに 13 cm までで止め、向く段へ進む',
          not any('この隙間はやめます' in x for x in logs86) and ('face' in st86 or 'pass' in st86)
          and near86 >= flow.G_SIDE_FLOOR - 0.01 and any('ここまでにして' in x or 'ゆっくり寄せます' in x for x in logs86),
          (st86, round(near86, 3), logs86[-3:]))
    # 手前の点へ進む途中、13 cm 前に棒 (タッチしたばかりのゴール) があれば、やめずに横へずれて回り込む (今回の走行: G1 の
    # タッチの後、「合わせる途中、前の物が 0.13 m」で 3 回やめ、G2 へ向かえなかった)
    logs85 = []
    W85 = np.r_[wall_pts(0.39), [[-0.57, 0.0]]]
    nav85 = FakeNav((-0.70, 0.0, 0.0), W85)
    r85, _, _ = run(nav85, flow.GapPass(nav85, (0.0, 0.195), (0.0, -0.195), (0.5, 0.0), 'round', lambda _t, x: logs85.append(x)))
    check('9-85 手前の点へ進む途中の 13 cm 前の棒は、横へずれて回り込み、やめずに隙間を通り抜ける',
          r85 is True and any('回り込みます' in x for x in logs85) and not any('この隙間はやめます' in x for x in logs85),
          (r85, logs85[-3:]))
    # 横の物が 12 cm (反対側に 16 cm 空く): 下がらずに横へずれて避け、そのまま通る (所有者 2026-12-31: もどってやりなおすのでなく、
    # 横方向に迂回するような恰好で通過する)
    logs82 = []
    nav82 = Blocker((-0.6, 0.0, 0.0), W, once=False, side=0.12)
    gp82 = flow.GapPass(nav82, A, B, (0.5, 0.0), 'dodge', lambda _t, x: logs82.append(x))
    nav82.gp = gp82
    r82, _, end82 = run(nav82, gp82)
    check('9-82 前に見えている横 12 cm の物は、近づく前から横へずれて、下がらずに通り抜ける',
          r82 is True and nav82.back_min == 9.0, (r82, nav82.back_min, end82))
    logs82 = []
    nav82b = Blocker((-0.6, 0.0, 0.0), W, once=False, side=0.09, late=True)
    gp82b = flow.GapPass(nav82b, A, B, (0.5, 0.0), 'dodge', lambda _t, x: logs82.append(x))
    nav82b.gp = gp82b
    r82b, _, end82b = run(nav82b, gp82b)
    check('9-82-2 横に来て初めて見えた 9 cm の物も、下がらずに止まって反対側へ横にずれて避け、そのまま通り抜ける',
          r82b is True and nav82b.back_min == 9.0 and any('横にずれて避けます' in x for x in logs82), (r82b, nav82b.back_min, logs82[-3:]))
    # 反対側にゴールの台 (LiDAR は見ない) があり、横へずれる余地がなければ、台の側へは横にずれない (2026-12-31 g38: テーブルの脚を
    # 避けて横へずれ、G2 の台に当たった。所有者の報告)
    logs82c = []
    nav82c = Blocker((-0.6, 0.0, 0.0), W, once=True, side=0.12)
    nav82c.touched_xy = {2: (0.0, -0.25)}                   # G2 の台 (半径 9.3 cm) の縁は y = -0.157
    gp82c = flow.GapPass(nav82c, A, B, (0.5, 0.0), 'base', lambda _t, x: logs82c.append(x))
    nav82c.gp = gp82c
    miny = [9.0]
    _mv = nav82c.move
    def mv82c(dt, _mv=_mv, nv=nav82c):
        _mv(dt)
        if nv.gp is not None and nv.gp.st == 'pass' and abs(nv.pose[0]) < 0.12:
            miny[0] = min(miny[0], nv.pose[1])
    nav82c.move = mv82c
    run(nav82c, gp82c)
    import types
    # 隙間の中で空回りしたら、中心の手前では 1 度だけ速さを上げて押し切る。中心を越えていれば通り抜けたとする
    # (所有者 2026-12-31 g39: 隙間の床のふくらみで空回りし、ほぼ通過しているのに何回もやり直した)
    def in_pass(x0):
        nv_ = FakeNav((x0, 0.0, 0.0), W)
        g_ = flow.GapPass(nv_, A, B, (0.5, 0.0), 'bump', logger)
        nv_.gp = g_
        t_ = 0.0
        while g_.st != 'pass' and t_ < 60.0:                # 手前の点に合わせて通り始めるまで進める
            if g_.step(t_) is not None:
                break
            nv_.move(0.1)
            t_ += 0.1
        nv_.pose = [x0, 0.0, 0.0]
        return nv_, g_, t_
    nvp, gpp, tp = in_pass(-0.25)
    k1 = gpp.stuck_forward(tp)
    gpp.step(tp + 0.1)
    v1 = nvp.pub.msg.linear.x
    for i in range(flow.G_PUSH_N - 1):
        gpp.stuck_forward(tp + 2.0 * (i + 1))
    k2 = gpp.stuck_forward(tp + 2.0 * flow.G_PUSH_N)
    nvt, gpt, tq = in_pass(0.15)
    k3 = gpt.stuck_forward(tq)
    r3 = gpt.step(tq + 0.1)
    nvw, gpw, tw = in_pass(-0.05)                           # 前輪 (中心の 9 cm 前) は壁の線を越えている
    kw = [gpw.stuck_forward(tw + 2.0 * i) for i in range(flow.G_PUSH_N + 1)]
    check('9-82-4 通る途中の空回りは、中心の手前でも越えた後でも 6 度まで下がらずに 12 cm/s で押し切り、7 度目はこれまでどおり。'
          '後ろの端が壁の線を越えていれば通り抜けたとする',
          gpp.st == 'pass' and k1 == 'push' and abs(v1 - flow.G_PUSH_V) < 1e-9 and k2 is None and k3 == 'through' and r3 is True
          and kw == ['push'] * flow.G_PUSH_N + [None], (gpp.st, k1, v1, k2, k3, r3, kw))
    flow.SLIP_MEMO.clear()                                  # ほかの場面に、覚えた空回りを持ち込まない
    # 空回りしたら、その通過の残りは勢いをつけて (10 cm/s) 通り、その隙間を覚えて次の通過は始めから 10 cm/s で通る
    # (所有者 2027-01-01: 地形を知らなくても、タイヤの空回りや LiDAR からフィードバックして自動で調整してほしい)
    nvs, gps, ts = in_pass(-0.25)
    v_before = None
    gps.step(ts + 0.1)
    v_before = nvs.pub.msg.linear.x
    gps.stuck_forward(ts + 0.2)
    gps.step(ts + 0.2 + flow.G_PUSH_T + 0.1)               # 押し切りの後
    v_after = nvs.pub.msg.linear.x
    nvs2, gps2, ts2 = in_pass(-0.30)                        # 同じ隙間をもう一度
    gps2.step(ts2 + 0.1)
    v_next = nvs2.pub.msg.linear.x
    memo = [m[1] for m in flow.SLIP_MEMO]
    flow.SLIP_MEMO.clear()
    nvs3, gps3, ts3 = in_pass(-0.30)                        # 覚えていなければ、これまでの速さ
    gps3.step(ts3 + 0.1)
    v_plain = nvs3.pub.msg.linear.x
    check('9-82-14 空回りの後はその通過の残りを 10 cm/s で通り、同じ隙間の次の通過は始めから 10 cm/s。覚えていなければ下限の速さ',
          abs(v_after - flow.G_V_FAST) < 1e-9 and abs(v_next - flow.G_V_FAST) < 1e-9 and memo == [1]
          and v_plain < flow.G_V_FAST - 0.02 and v_before < flow.G_V_FAST - 0.02, (v_before, v_after, v_next, memo, v_plain))
    # 前輪が壁の線を越えた後に横の物が 9.5 cm に来ても (反対側は空いていない)、下がらずに前へ進み切る
    logs82e = []
    nav82e = Blocker((-0.6, 0.0, 0.0), W, once=False, side=0.095, late=True, far=0.15)   # 横 9.5 cm (車体の縁 8.55 cm と G_SIDE
    # 10 cm の間)。反対側 15 cm にも物: 横へずれると 16 cm 空かない
    gp82e = flow.GapPass(nav82e, A, B, (0.5, 0.0), 'commit', lambda _t, x: logs82e.append(x))
    nav82e.gp = gp82e
    r82e, _, _ = run(nav82e, gp82e)
    check('9-82-5 前輪が壁の線を越えた後、横の物が 9.5 cm に来て横へ避けられなくても、下がらずに前へ進み切る',
          r82e is True and nav82e.back_min == 9.0 and any('前へ進み切ります' in x for x in logs82e), (r82e, nav82e.back_min, logs82e[-3:]))
    # 測り直したとき、前輪がもう壁の線を越えていれば、手前の点へ戻らずに前へ進み切る (所有者 2026-12-31: 半分は通過している
    # のに戻った。今回の走行: 中心を 12 cm 越えてから測り直し、45 cm 後ろの手前の点へ戻ろうとした)
    logs82f = []
    nav82f = Blocker((0.05, 0.0, 0.0), W, once=True, side=0.12)
    gp82f = flow.GapPass(nav82f, A, B, (0.5, 0.0), 'past', lambda _t, x: logs82f.append(x))
    nav82f.gp = gp82f
    sts = []
    _st = gp82f.start
    gp82f.start = lambda st, t, _st=_st: (sts.append(st), _st(st, t))
    r82f, _, _ = run(nav82f, gp82f)
    check('9-82-6 測り直したとき前輪が壁の線を越えていれば、手前の点へ戻らず、下がらずに前へ進み切る',
          r82f is True and 'align' not in sts and 'back' not in sts and nav82f.back_min == 9.0
          and any('戻らずに、前へ進み切ります' in x for x in logs82f), (r82f, sts, logs82f[-3:]))
    # 手前で合わせる間の空回りは、隙間をやり直す回数に数えない (G_SLIP_FREE 回まで)
    nv87 = FakeNav((-0.6, 0.0, 0.0), W)
    gp87 = flow.GapPass(nv87, A, B, (0.5, 0.0), 'slip', logger)
    gp87.st = 'align'
    fl87 = types.SimpleNamespace(nav=nv87, gp=gp87, log=logger, pose_hist=[], stk_t=[])
    for i in range(flow.G_SLIP_FREE):
        gp87.st = 'align'
        flow.Flow.unstick(fl87, 100.0 + 5 * i, 'lin', np.array([0.0, 1.0]), 0.01, 3.0)
    t87 = gp87.tries
    gp87.st = 'align'
    flow.Flow.unstick(fl87, 130.0, 'lin', np.array([0.0, 1.0]), 0.01, 3.0)
    check('9-82-7 隙間の前の空回りは、何回でも下がらず・測り直さず、速さを上げて続ける (所有者 2027-01-02: 下がらない)',
          t87 == 0 and gp87.tries == 0 and gp87.st == 'align' and getattr(fl87, 'esc', None) is None and gp87.slips == 5,
          (t87, gp87.tries, gp87.st, getattr(fl87, 'esc', None)))
    # 手前の点より近くから始めたら、前後に戻らず、横へずれて中心線に乗ってから通る (所有者 2027-01-01: 戻るのではなく横に
    # 動いて隙間の中心まで移動して一発で決められないか)
    nv88 = FakeNav((-0.30, 0.05, 0.0), W)
    gp88 = flow.GapPass(nv88, A, B, (0.5, 0.0), 'side', logger)
    nv88.gp = gp88
    xmin = [9.0]
    _mv88 = nv88.move
    def mv88(dt, _mv=_mv88, nv=nv88):
        _mv(dt)
        xmin[0] = min(xmin[0], nv.pose[0])
    nv88.move = mv88
    r88, _, _ = run(nv88, gp88)
    check('9-82-8 隙間の中心から 30 cm・横 5 cm から始めたら、40 cm の点へ下がらず、横へずれてから通り抜ける',
          r88 is True and xmin[0] > -0.32, (r88, xmin[0]))
    # 中心線から 12 cm 横・30 cm 手前から: 前後には動かさず、横だけへずれて中心線に乗り、まっすぐ通る (所有者 2027-01-01:
    # 一発で隙間の中央まで横移動して通過してほしい)
    nv89 = FakeNav((-0.30, 0.12, 0.0), W)
    gp89 = flow.GapPass(nv89, A, B, (0.5, 0.0), 'slide', logger)
    nv89.gp = gp89
    vx89, y_pass = [], [None]
    _mv89 = nv89.move
    def mv89(dt, _mv=_mv89, nv=nv89, g=gp89):
        if g.st == 'align':
            vx89.append(abs(nv.pub.msg.linear.x))
        if g.st == 'pass' and y_pass[0] is None:
            y_pass[0] = nv.pose[1]
        _mv(dt)
    nv89.move = mv89
    r89, _, _ = run(nv89, gp89)
    check('9-82-9 中心線から 12 cm 横・30 cm 手前から、前後に動かずに横だけへずれ、中心線から 2 cm 以内に乗ってから通り抜ける',
          r89 is True and vx89 and max(vx89) < 1e-9 and y_pass[0] is not None and abs(y_pass[0]) < 0.02,
          (r89, max(vx89) if vx89 else None, y_pass[0]))
    # 中心線から 28 cm 横 (隙間の両端がどちらも片側に見える) からも、LiDAR で隙間の真ん中を測りながら横へずれる
    # (所有者 2027-01-01: LiDAR でセンターを測りながら横移動したらどうでしょう。前回の走行: 30 cm 横から始まった)
    nv91 = FakeNav((-0.30, 0.28, 0.0), W)
    gp91 = flow.GapPass(nv91, A, B, (0.5, 0.0), 'far', logger)
    nv91.gp = gp91
    mid91 = gp91.wall_gap_mid(np.asarray(nv91.scan_points(), float), 0.30, -0.28)
    vx91, y91 = [], [None]
    _mv91 = nv91.move
    def mv91(dt, _mv=_mv91, nv=nv91, g=gp91):
        if g.st == 'align':
            vx91.append(abs(nv.pub.msg.linear.x))
        if g.st == 'pass' and y91[0] is None:
            y91[0] = nv.pose[1]
        _mv(dt)
    nv91.move = mv91
    r91, _, _ = run(nv91, gp91)
    check('9-82-11 中心線から 28 cm 横からも、LiDAR で測った隙間の真ん中 (-28 cm) へ、前後に動かず横だけへずれて乗り、通り抜ける',
          mid91 is not None and abs(mid91 + 0.28) < 0.01 and r91 is True and vx91 and max(vx91) < 1e-9
          and y91[0] is not None and abs(y91[0]) < 0.02, (mid91, r91, max(vx91) if vx91 else None, y91[0]))
    # 前輪の前の端 (中心から 12.5 cm) が壁の線を越えていれば、横の物が近く横へ避けられなくても下がらない
    # (2027-01-01 所有者: 前輪は通過しているのに戻ることが何回かあった。地図の位置は数 cm 遅れる)
    nvc, gpc, tc = in_pass(-0.11)
    nvc.walls = np.r_[W, [[-0.11, 0.11], [-0.11, -0.15]]]
    gpc.step(tc + 0.1)
    check('9-82-12 中心の 11 cm 手前 (前輪の前の端は越えた) で横の物が 11 cm・反対側も 15 cm: 下がらずに前へ進む',
          gpc.st == 'pass' and nvc.pub.msg.linear.x > 0, (gpc.st, nvc.pub.msg.linear.x))
    # 通る間、真ん中から 2 cm より横にずれていれば、前へ進まず横だけへ直し、直ったら横の速さなしで前へ進む
    nvd, gpd, td = in_pass(-0.05)
    nvd.pose = [-0.05, 0.04, 0.0]
    gpd.step(td + 0.1)
    m1 = (nvd.pub.msg.linear.x, nvd.pub.msg.linear.y)
    nvd.pose = [-0.05, 0.005, 0.0]
    gpd.step(td + 0.2)
    m2 = (nvd.pub.msg.linear.x, nvd.pub.msg.linear.y)
    nvd.pose = [-0.05, 0.04, 0.0]
    gpd.step(td + 0.3)
    w1 = nvd.pub.msg.angular.z
    lim = gpd.w / 2 - flow.G_SIDE - flow.G_PASS_MARGIN
    nvd.pose = [-0.05, lim + 0.02, 0.0]
    gpd.step(td + 0.4)
    m3 = (nvd.pub.msg.linear.x, nvd.pub.msg.linear.y)
    check('9-82-13 通る間、真ん中から 4 cm (通れる幅 - 3 cm の内) なら前進を止めず、向きを中心線へ切る。それを超えれば横だけへ直す'
          ' (所有者 2027-01-02: ずれても前進する)',
          lim > 0.04 and m1[0] > 0 and m1[1] == 0.0 and w1 < 0 and m2[0] > 0 and m2[1] == 0.0 and m3[0] == 0.0 and m3[1] < 0,
          (round(lim, 3), m1, w1, m2, m3))
    # 9-82-14 隙間の前で、いまの距離 (中心の 16 cm 手前) のまま横へ合わせる。前は 20 cm まで下がった (所有者 2027-01-02)
    nve = FakeNav((-0.16, 0.08, 0.0), W)
    gpe = flow.GapPass(nve, A, B, (0.5, 0.0), 'near', logger)
    for i in range(40):
        if gpe.step(1.0 + 0.1 * i) is not None or gpe.st != 'measure':
            break
    pre_al = None if getattr(gpe, 'pre', None) is None else float((gpe.pre - gpe.C) @ gpe.n)
    check('9-82-14 中心の 16 cm 手前から合わせるときは、下がらずに、その距離の中心線の点に合わせる',
          pre_al is not None and abs(pre_al + 0.16) < 0.01, (gpe.st, pre_al))
    # 9-82-15 通る間、横の物が近く反対側へずれる余地もなければ、下がらずに向きを切って前へ進む (前の物のときだけ下がる)
    nvf, gpf, tf_ = in_pass(-0.20)
    nvf.walls = np.r_[W, [[-0.20, 0.09], [-0.20, -0.14]]]
    for i in range(flow.G_NEAR_N + 1):
        gpf.step(tf_ + 0.1 * (i + 1))
    check('9-82-15 隙間の手前で横の物が 9 cm・反対側 14 cm: 下がらずに、前へ進む',
          gpf.st == 'pass' and nvf.pub.msg.linear.x > 0, (gpf.st, nvf.pub.msg.linear.x))
    # 9-82-16 隙間の前で LiDAR に両端が見えないときは、地図の位置で横へ動かず、見えるまで前進する。G_SEE_T 秒で通る段へ進む
    #         (所有者 2027-01-02: LiDAR だけで横のずれを測る。今回の走行: 横へ動く間に地図の位置が 40 cm 後ろへ動き、15 秒の打ち切り)
    nvg = FakeNav((-0.25, 0.15, 0.0), np.array([[3.0, 3.0], [-3.0, -3.0]]))
    gpg = flow.GapPass(nvg, A, B, (0.5, 0.0), 'blind', logger)
    tg = 1.0
    for i in range(60):
        gpg.step(tg)
        tg += 0.1
        if gpg.st == 'align' and abs(flow.wrap(nvg.pose[2])) < 0.05:
            break
    gpg.step(tg)
    mg = (nvg.pub.msg.linear.x, nvg.pub.msg.linear.y)
    gpg.step(tg + flow.G_SEE_T + 0.5)
    check('9-82-16 両端が見えないときは横へ動かず前進し、見えないまま G_SEE_T 秒たてば通る段へ進む',
          mg[0] > 0 and mg[1] == 0.0 and gpg.st == 'face', (mg, gpg.st))
    # 9-82-17 通る段で 8 秒、中心へ 3 cm も近づけなければ、押し続けずに下がって隙間をやめる (所有者 2027-01-02: 配線の所で 30 秒押した)
    nvh, gph, th_ = in_pass(-0.20)
    for i in range(int((flow.G_NOPROG_T + 1.0) / 0.5)):
        gph.step(th_ + 0.5 * (i + 1))                      # 位置は動かない (空回り)
    check('9-82-17 通る段で進めないまま 8 秒たてば、下がる段へ移り、やめる理由を持つ',
          gph.st == 'back' and 'も近づけない' in (getattr(gph, 'give_up', '') or ''), (gph.st, getattr(gph, 'give_up', None)))
    # 9-83 隙間の外で線を越えたら、通った隙間として覚えない (所有者 2027-01-02 P1: 横 68 cm で「通り抜けました」とし、
    # タッチの後にその隙間を戻ろうとして時間切れ)
    def cross_at(lat):
        nv_, g_, t_ = in_pass(-0.20)
        nv_.pose = [flow.G_POST + 0.01, lat, 0.0]
        r_ = g_.step(t_ + 0.1)
        return r_, getattr(g_, 'outside', False)
    r83a, o83a = cross_at(0.50)
    r83b, o83b = cross_at(0.0)
    check('9-83 中心線から 50 cm の所で線を越えたら、隙間の外として通った数に入れない。中心で越えたら、これまでどおり通ったとする',
          r83a is True and o83a is True and r83b is True and o83b is False, (r83a, o83a, r83b, o83b))
    check('9-84 出る隙間を通り直すのは 1 回まで (2 回目も通れなければ Nav2 で次へ。P2)', flow.LEAVE_TRIES == 1, flow.LEAVE_TRIES)
    # タッチした台のそばで動けないとき: 横へずれたり逆へ (台の側へ) 動いたりせず、台から離れる向きへ動く
    # (2027-01-01 所有者: G2 にタッチしたあと G2 にぶつかり、少し押した)
    nv92 = FakeNav((0.0, 0.0, 0.0), W)
    nv92.touched_xy = {2: (0.20, 0.0)}                      # 前 20 cm に G2 (台の半径 9.3 cm)
    fl92 = types.SimpleNamespace(nav=nv92, gp=None, log=logger, pose_hist=[], stk_t=[99.0], esc=None)
    flow.Flow.unstick(fl92, 100.0, 'lin', np.array([-1.0, 0.0]), 0.002, 0.5)   # 2 回目 (これまでなら横へずれる)
    e92 = fl92.esc['d']
    fl93 = types.SimpleNamespace(nav=nv92, gp=None, log=logger, pose_hist=[], stk_t=[], esc=None)
    flow.Flow.unstick(fl93, 100.0, 'lin', np.array([-1.0, 0.0]), 0.002, 0.5)   # 1 回目 (これまでなら逆 = 前の台へ)
    e93 = fl93.esc['d']
    check('9-48-5 タッチした台のそばで下がれないとき、横へも前 (台の側) へも動かず、台から離れる向き (後ろ) へ動く',
          e92[0] < -0.99 and abs(e92[1]) < 0.01 and e93[0] < -0.99, (e92, e93))
    # 合わせる間の空回りでは、下がったり横へ逃げたりせず (行ったり来たり)、速さを上げて続ける
    nv90 = FakeNav((-0.30, 0.12, 0.0), W)
    gp90 = flow.GapPass(nv90, A, B, (0.5, 0.0), 'slip2', logger)
    gp90.st = 'align'
    fl90 = types.SimpleNamespace(nav=nv90, gp=gp90, log=logger, pose_hist=[], stk_t=[], esc=None)
    flow.Flow.unstick(fl90, 100.0, 'lin', np.array([0.0, 1.0]), 0.01, 3.0)
    check('9-82-10 合わせる間の空回りでは、戻る・横へ逃げる動きをせず、合わせる段のまま速さを上げる',
          fl90.esc is None and gp90.st == 'align' and gp90.by > 0 and gp90.tries == 0, (fl90.esc, gp90.st, gp90.by))
    check('9-82-3 反対側にゴールの台があって横に 16 cm 空かなければ、台の側へ横にずれて避けない (車体の横は台の縁から 2 cm 以上)',
          not any('横にずれて避けます' in x for x in logs82c) and miny[0] - flow.BODY_HY > -0.157 + 0.02, (miny[0], [x for x in logs82c if "横" in x]))
    # 7. Nav2 で走る間、車体のそばに物があれば止める (2026-12-31: Nav2 で寄る途中、G1 にぶつかった)
    import types
    # 地図での位置が古いとき、止まって待つのは 2 秒まで。その後は新しくなるまで止まらない (前回の走行: 止まっている間は
    # SLAM が位置を新しくせず、G1 の手前で 17 秒止まった)
    fl86 = types.SimpleNamespace(nav=types.SimpleNamespace(tf_age=3.0), log=logger)
    w86 = [flow.Flow.stale_wait(fl86, t_) for t_ in (10.0, 11.0, 11.9, 12.1, 13.0, 13.7)]   # 3 秒古いまま: 1.5 秒動いたら、また待つ (2027-01-02)
    fl86.nav.tf_age = 0.1
    w86b = flow.Flow.stale_wait(fl86, 16.0)
    fl86.nav.tf_age = 0.8
    w86d = flow.Flow.stale_wait(fl86, 16.5)                 # 新しかったのは 0.5 秒だけ: 待たない (行き来で止まり続けない)
    fl86.nav.tf_age = 0.1
    flow.Flow.stale_wait(fl86, 17.0)
    flow.Flow.stale_wait(fl86, 20.5)                        # 3 秒以上、続けて新しい
    fl86.nav.tf_age = 0.8
    w86c = flow.Flow.stale_wait(fl86, 21.0)
    check('9-86 地図での位置が古いときは 2 秒まで止まり、その後は止まらない（1 秒より古いままなら、1.5 秒動いてまた待つ）。3 秒続けて新しくなった後にまた古くなれば、また 2 秒まで待つ。'
          '新しいのが短ければ待たない',
          w86 == [True, True, True, False, False, True] and w86b is False and w86d is False and w86c is True, (w86, w86b, w86d, w86c))
    fl86n = types.SimpleNamespace(nav=types.SimpleNamespace(tf_age=3.0, n2_active=lambda: True), log=logger)
    check('9-86-2 Nav2 が走らせている間は、位置が古くても止めない (止めると Nav2 を取り消す。2026-12-31 g37)',
          flow.Flow.stale_wait(fl86n, 10.0) is False)
    # 9-87. 確度の高いゴールは、どの向きからも近づけなくても、すぐには外さず、向きをもう一度すべて調べ直す
    # (所有者 2026-12-31「一度確度100になったものを簡単に下げるのはよくない」)
    def ring_out(conf):
        gave = []
        c87 = object()
        nv87 = types.SimpleNamespace(pose=(0.0, 0.0, 0.0), known=lambda k: (0.6, 0.0), n2_active=lambda: False,
                                     by_kind={1: c87}, conf_on=lambda: True, conf=lambda c, k: conf,
                                     give_up=lambda k, why: gave.append(k), w=lambda p: str(p))
        M87 = types.SimpleNamespace(N2_RING_N=16, N2_RING_R=0.27, CONF_SURE=0.80)
        fl = types.SimpleNamespace(nav=nv87, M=M87, R=None, log=logger, after_goal=lambda t: None)
        fl.new_ring = lambda k, g: flow.Flow.new_ring(fl, k, g)
        fl.known_gap = lambda g, t, label=None: None
        fl.find_gap = lambda g, t, label=None: None
        flow.Flow.new_ring(fl, 1, (0.6, 0.0))
        fl.R['failed'] = set(range(16))
        out = []
        for _ in range(2):
            flow.Flow.s_approach(fl, 1.0, 1)
            out.append((list(gave), fl.R is not None and not fl.R['failed']))
            if fl.R is None:
                break
            fl.R['failed'] = set(range(16))
        return out
    r_hi, r_lo = ring_out(1.0), ring_out(0.5)
    check('9-87 確度 100% のゴールは、どの向きもだめでも 1 回はすべての向きを調べ直し、2 回目に外す。確度 50% はすぐ外す',
          r_hi == [([], True), ([1], False)] and r_lo == [([1], False)], (r_hi, r_lo))
    pole = np.array([[0.11, 0.05]])                         # 車体の前の端から 0.4 cm
    nav7 = FakeNav((0.0, 0.0, 0.0), pole)
    nav7.n2_state = 'active'
    f7 = types.SimpleNamespace(nav=nav7, log=logger)
    hit = flow.Flow.body_hit(f7)
    check('9-11 Nav2 で走る間、車体のそばの棒で止める', hit is True and nav7.n2_state == 'failed', f'{hit}、{nav7.n2_state}')
    nav8 = FakeNav((0.0, 0.0, 0.0), np.array([[0.20, 0.0], [0.0, 0.14]]))  # 前 20 cm・横 14 cm は止めない
    nav8.n2_state = 'active'
    hit8 = flow.Flow.body_hit(types.SimpleNamespace(nav=nav8, log=logger))
    check('9-12 離れた物 (前 20 cm・横 14 cm) では止めない', hit8 is False and nav8.n2_state == 'active', f'{hit8}')
    # 8. 出発点で見た景色に合わせる (所有者 2026-12-31: 位置 1 cm・向き 0.5°)
    room = room_pts()
    navq = FakeNav((0.0, 0.0, 0.0), room)
    Q = np.asarray(navq.scan_points())
    navp = FakeNav((0.04, -0.03, math.radians(3.0)), room)
    r = flow.icp(flow.thin(np.asarray(navp.scan_points())), flow.thin(Q), (0.0, 0.0, 0.0), iters=30)
    ok = r is not None and abs(r[0] - 0.04) < 0.003 and abs(r[1] + 0.03) < 0.003 and abs(math.degrees(r[2]) - 3.0) < 0.2
    check('9-13 景色の重ね合わせで、ずれ (前 4 cm・右 3 cm・3°) を測れる', ok,
          f'{r[0] * 100:+.1f} cm、{r[1] * 100:+.1f} cm、{math.degrees(r[2]):+.2f}°' if r else 'None')
    navh = FakeNav((0.05, 0.04, math.radians(-4.0)), room)
    sh = flow.ScanHome(navh, Q, (0.0, 0.0, 0.0), logger)
    t, res = 0.0, None
    for _ in range(900):
        res = sh.step(t)
        if res is not None:
            break
        navh.move(0.1)
        t += 0.1
    x, y, th = navh.pose
    check('9-14 景色に合わせて、出発点の 0.5 cm・0.5° 以内に戻る', res is True and math.hypot(x, y) <= 0.0071 and abs(math.degrees(th)) <= 0.5,
          f'{res}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒')
    navm = FakeNav((0.0, 0.0, 0.0), room + np.array([0.5, 0.3]))        # まわりの物がすべて動いた
    shm = flow.ScanHome(navm, Q, (0.0, 0.0, 0.0), logger)
    t, resm = 0.0, None
    for _ in range(100):
        resm = shm.step(t)
        if resm is not None:
            break
        t += 0.1
    check('9-15 景色が合わなければ、合わせずにやめる', resm is False, f'{resm}')
    navf = FakeNav((-0.13, -0.47, math.radians(149.0)), room)          # Nav2 で着けず、49 cm・149° 離れた所 (2026-12-31)
    shf = flow.ScanHome(navf, Q, (-0.12, -0.45, math.radians(147.0)), logger)   # 地図の見込み (少しずれている)
    t, resf = 0.0, None
    for _ in range(900):
        resf = shf.step(t)
        if resf is not None:
            break
        navf.move(0.1)
        t += 0.1
    x, y, th = navf.pose
    check('9-16 49 cm・149° 離れた所からも、景色に合わせて出発点に戻る', resf is True and math.hypot(x, y) <= 0.0071 and abs(math.degrees(th)) <= 0.5,
          f'{resf}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒')
    navg = FakeNav((0.03, -0.20, math.radians(-5.4)), room)            # 地図の位置は出発点だが、本当は右 20 cm (前回の走行)
    shg = flow.ScanHome(navg, Q, (0.0, 0.0, 0.0), logger)
    t, resg = 0.0, None
    for _ in range(900):
        resg = shg.step(t)
        if resg is not None:
            break
        navg.move(0.1)
        t += 0.1
    x, y, th = navg.pose
    check('9-16-2 地図の位置が 20 cm ずれていても、景色に合わせて出発点に戻る (前回の走行: 15 cm ずれた)',
          resg is True and math.hypot(x, y) <= 0.0071 and abs(math.degrees(th)) <= 0.5,
          f'{resg}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒')
    # 景色の点が 1 回ごとにばらつき (5 mm)、指示の 70% しか動かなくても、最後に大きく動かずに 1 cm・0.5° に合う
    # (2027-01-01 今回の走行: 最後の最後に前へ 4 cm 出て止まった。所有者が見た)
    class NoisyNav(FakeNav):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.rng = np.random.default_rng(7)
        def scan_points(self):
            P = np.asarray(super().scan_points())
            return [tuple(p) for p in P + self.rng.normal(0.0, 0.005, P.shape)]
        def move(self, dt):
            m = self.pub.msg
            if m is not None:
                m.linear.x, m.linear.y, m.angular.z = 0.7 * m.linear.x, 0.7 * m.linear.y, 0.7 * m.angular.z
            super().move(dt)
    navn = NoisyNav((0.03, 0.02, math.radians(-3.0)), room)
    shn = flow.ScanHome(navn, Q, (0.0, 0.0, 0.0), logger)
    t, resn, steps = 0.0, None, []
    for _ in range(600):
        resn = shn.step(t)
        if resn is not None:
            break
        p0 = tuple(navn.pose)
        navn.move(0.1)
        steps.append(math.hypot(navn.pose[0] - p0[0], navn.pose[1] - p0[1]))
        t += 0.1
    x, y, th = navn.pose
    big = max(sum(steps[i:i + 6]) for i in range(max(1, len(steps) - 5))) if steps else 0.0
    check('9-89 景色の点がばらつき、指示の 70% しか動かなくても、1.5 cm・0.5° 以内に合い、0.6 秒で 2.5 cm より大きくは動かない',
          resn is True and math.hypot(x, y) <= 0.015 and abs(math.degrees(th)) <= 0.6 and big <= 0.025,
          f'{resn}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒、0.6 秒の最大 {big * 100:.1f} cm')
    # 動かしても動かない (空回り) と、ずれが縮まないまま 10 秒で切り上げる (所有者 2027-01-02。前回の走行: 46 秒ほとんど動かず)
    class StuckNav(FakeNav):
        def move(self, dt):
            pass
    nvst = StuckNav((0.02, 0.03, 0.0), room)
    shs = flow.ScanHome(nvst, Q, (0.0, 0.0, 0.0), logger)
    t, ress = 0.0, None
    for _ in range(600):
        ress = shs.step(t)
        if ress is not None:
            break
        t += 0.1
    check('9-89-2 出発点の近くで動けず、ずれが縮まなければ、45 秒を待たずに切り上げる', ress is False and t <= flow.SCAN_STALL + 3.0, f'{ress}、{t:.1f} 秒')
    # 短く動くのをジャイロと LiDAR の動きで測って止める (所有者 2027-01-02。前回の走行: 0.1 秒の回る指示では動かず、
    # 係数を上げると行き過ぎた)。同じ指示を 0.3 秒続けないと動き出さない車体でも合う
    class MeterNav(FakeNav):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.imu_int, self.run = 0.0, 0
            self.pos_prev = (0.0, 0.0)
        @property
        def imu_t(self):
            return time.monotonic()
        def move(self, dt):
            m = self.pub.msg
            moving = m is not None and (m.linear.x or m.linear.y or m.angular.z)
            self.run = self.run + 1 if moving else 0
            if self.run <= 3:                               # 動き出すまで 0.3 秒かかる
                return
            x0, y0, th0 = self.pose
            super().move(dt)
            self.imu_int += flow.wrap(self.pose[2] - th0)
            self.pos_prev = (self.pos_prev[0] - (self.pose[0] - x0), self.pos_prev[1] - (self.pose[1] - y0))   # 向きが逆
    navmt = MeterNav((0.03, -0.02, math.radians(3.0)), room)
    shmt = flow.ScanHome(navmt, Q, (0.0, 0.0, 0.0), logger)
    t, resmt = 0.0, None
    for _ in range(600):
        resmt = shmt.step(t)
        if resmt is not None:
            break
        navmt.move(0.1)
        t += 0.1
    x, y, th = navmt.pose
    check('9-89-3 動き出すまで 0.3 秒かかる車体でも、ジャイロと LiDAR の動きで止めて、1.5 cm・0.5° 以内に合う',
          resmt is True and math.hypot(x, y) <= 0.015 and abs(math.degrees(th)) <= 0.6,
          f'{resmt}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒')
    check('9-89-4 出発点の近くで測る回数は 3 回', flow.SCAN_N == 3)
    # 横に動くと向きが回る車体 (前回の走行: 横に 2〜3 cm で 4〜5°): 動く間ジャイロで向きを保ち、半分ずつ、遅く (3 cm/s) 動いて合う
    class StrafeNav(FakeNav):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.imu_int, self.pos_prev, self.sent = 0.0, (0.0, 0.0), []
        @property
        def imu_t(self):
            return time.monotonic()
        def move(self, dt):
            m = self.pub.msg
            if m is None:
                return
            self.sent.append(math.hypot(m.linear.x, m.linear.y))
            x0, y0, th0 = self.pose
            super().move(dt)
            dy = abs(m.linear.y) * dt
            self.pose[2] = flow.wrap(self.pose[2] + 1.8 * math.radians(1.0) * dy * 100)   # 横 1 cm で 1.8° 回る
            self.imu_int += flow.wrap(self.pose[2] - th0)
            self.pos_prev = (self.pos_prev[0] - (self.pose[0] - x0), self.pos_prev[1] - (self.pose[1] - y0))
    navsy = StrafeNav((0.01, 0.03, math.radians(0.3)), room)
    shsy = flow.ScanHome(navsy, Q, (0.0, 0.0, 0.0), logger)
    t, ressy = 0.0, None
    for _ in range(600):
        ressy = shsy.step(t)
        if ressy is not None:
            break
        navsy.move(0.1)
        t += 0.1
    x, y, th = navsy.pose
    lin = [v for v in navsy.sent if v > 1e-4]
    check('9-89-6 横に動くと向きが回る車体でも、ジャイロで向きを保ち、3 cm/s で半分ずつ動いて 1.5 cm・1° 以内に合う',
          ressy is True and math.hypot(x, y) <= 0.015 and abs(math.degrees(th)) <= 1.0 and lin and max(lin) <= flow.SCAN_LIN + 1e-6,
          f'{ressy}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、{t:.1f} 秒、速さの最大 {max(lin) if lin else 0:.3f}')
    # Nav2 に向きの点を頼む前に、前 12 cm に物があれば先にまっすぐ下がる。後ろにも物があれば下がらない (所有者 2027-01-02)
    def band_case(pts):
        nv = FakeNav((0.0, 0.0, 0.0), np.array(pts))
        fl = types.SimpleNamespace(nav=nv, log=logger)
        R = {}
        r = flow.Flow.band_back(fl, 1.0, R)
        return r, (nv.pub.msg.linear.x if nv.pub.msg is not None else None)
    ring_far = [[1.5 * math.cos(a), 1.5 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 90, endpoint=False)]
    b_front, b_both, b_side = band_case(ring_far + [[0.12, 0.0]]), band_case(ring_far + [[0.12, 0.0], [-0.12, 0.0]]), band_case(ring_far + [[-0.12, 0.0]])
    check('9-90 前 12 cm に物: Nav2 に頼む前にまっすぐ下がる。後ろにも物があれば下がらない。物が後ろだけなら下がらない',
          b_front[0] is True and b_front[1] < 0 and b_both[0] is False and b_side[0] is False, (b_front, b_both, b_side))
    check('9-90-2 Nav2 が動かさないとみなすまでは 3 秒', flow.STALL_T == 3.0)
    # 9-90-3 「動かない」は、Nav2 の指令どおりなら進んだはずの距離と比べる (所有者 2027-01-02)
    def _stall(seq):
        nv_ = types.SimpleNamespace(pose=(0.0, 0.0, 0.0), n2_cmd_dist=0.0)
        fl_ = types.SimpleNamespace(nav=nv_, n2_prog=None)
        out = None
        for t_, x_, c_ in seq:
            nv_.pose, nv_.n2_cmd_dist = (x_, 0.0, 0.0), c_
            out = flow.Flow.stalled(fl_, t_)
        return out
    check('9-90-3 動き出し (指令どおりでも 3 秒で 2 cm): 3.5 秒では打ち切らない',
          _stall([(0.0, 0.0, 0.0), (3.5, 0.01, 0.02)]) is False)
    check('9-90-3 指令どおりなら 10 cm 進むのに 1 cm: 3.5 秒で打ち切る',
          _stall([(0.0, 0.0, 0.0), (3.5, 0.01, 0.10)]) is True)
    check('9-90-3 指令どおりなら 8 cm、実際 4 cm (5 割): 打ち切らない',
          _stall([(0.0, 0.0, 0.0), (3.5, 0.04, 0.08)]) is False)
    check('9-90-3 ほぼ 0 の指令が続いても、12 秒動かなければ打ち切る',
          _stall([(0.0, 0.0, 0.0), (11.0, 0.0, 0.01)]) is False and _stall([(0.0, 0.0, 0.0), (12.5, 0.0, 0.01)]) is True)
    _nv0 = types.SimpleNamespace(pose=(0.0, 0.0, 0.0))
    _fl0 = types.SimpleNamespace(nav=_nv0, n2_prog=None)
    flow.Flow.stalled(_fl0, 0.0)
    check('9-90-3 指令の記録がなければ、前と同じく 3 秒で打ち切る', flow.Flow.stalled(_fl0, 3.5) is True)
    def _near(dpt):
        g_ = (0.44, 0.55)
        pts_ = [(g_[0] + 0.25 * math.cos(2 * math.pi * i / 16), g_[1] + 0.25 * math.sin(2 * math.pi * i / 16)) for i in range(16)]
        nv_ = types.SimpleNamespace(pose=(pts_[13][0] + dpt, pts_[13][1], 0.0), n2_state='failed', known=lambda k: g_,
                                    n2_active=lambda: False, n2_cancel=lambda: None, w=str)
        st_ = {}
        fl_ = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.08), log=logger,
                                    R={'k': 3, 'g': g_, 'cur': 13, 'pts': pts_, 'failed': set(), 'len': {}},
                                    go=lambda s_, t_, why='': st_.setdefault('to', s_), stalled=lambda t: False,
                                    known_gap=lambda *a: None, find_gap=lambda *a: None, n2_prog=None)
        flow.Flow.s_approach(fl_, 100.0, 3)
        return st_.get('to'), sorted(fl_.R['failed'])
    _a, _b = _near(0.10), _near(0.20)
    # 9-90-5 Nav2 の遅い指令の引き上げ (navigators/nav2/cmd_lift.py。所有者 2027-01-02: 比例させる形で)
    import importlib.util as _ilu
    _sp = _ilu.spec_from_file_location('cmd_lift', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'navigators', 'nav2', 'cmd_lift.py'))
    _cl = _ilu.module_from_spec(_sp); _sp.loader.exec_module(_cl)
    _la = _cl.lift(0.002, 0.016)                            # 今回の走行で G1 のそばに出ていた指令
    _r = [_cl.lift(0.01 * i, 0.0)[0] for i in range(1, 7)]
    check('9-90-5 遅い指令は回り出す速さまで上げ、前進と回転の比を保つ。速いほど大きく (比例)、0.06 m/s 以上と 0 はそのまま',
          _la[1] >= 0.12 and abs(_la[0] / _la[1] - 0.002 / 0.016) < 1e-9 and all(b > a for a, b in zip(_r, _r[1:]))
          and _cl.lift(0.0, 0.0) == (0.0, 0.0) and _cl.lift(0.10, 0.3) == (0.10, 0.3) and abs(_cl.lift(0.06, 0.0)[0] - 0.06) < 1e-9
          and _cl.lift(-0.02, 0.0)[0] < -0.03 and _cl.lift(0.0005, 0.0) == (0.0, 0.0), (_la, _r))
    check('9-90-4 Nav2 が向きの点の 10 cm 手前で止まれば着いたとして寄る。20 cm 手前ならその向きをやめる',
          _a == ('close', []) and _b[0] is None and 13 in _b[1], (_a, _b))
    # 回ると指示の 1.6 倍回る (小さく回れない) 車体: 向きの行き来をくり返さず、位置を先に合わせ、向きは最後に 1 回だけ回る
    # (所有者 2027-01-02。今回の走行: 1 回に 1.0〜1.5° 回り、±1° を行き来して位置に手を付けないまま 10 秒で切り上げた)
    class OverTurnNav(FakeNav):
        def move(self, dt):
            m = self.pub.msg
            w0 = m.angular.z if m is not None else 0.0
            if m is not None:
                m.angular.z = 1.6 * w0                      # 指示の 1.6 倍回る (同じ指示を重ねて掛けない)
            super().move(dt)
            if m is not None:
                m.angular.z = w0
    turns = []
    navot = OverTurnNav((0.015, 0.02, math.radians(1.2)), room)
    shot = flow.ScanHome(navot, Q, (0.0, 0.0, 0.0), lambda a, b: turns.append(b) if '回る（' in b else None)
    t, resot = 0.0, None
    for _ in range(600):
        resot = shot.step(t)
        if resot is not None:
            break
        navot.move(0.1)
        t += 0.1
    x, y, th = navot.pose
    check('9-89-5 小さく回れない車体でも、向き 2° 以内では位置を先に合わせ、向きの行き来をくり返さずに終える (回り過ぎて 2° を超えたときだけ回り直す)',
          resot is True and math.hypot(x, y) <= 0.015 and len(turns) <= 2 and t < 15.0,
          f'{resot}、{x * 100:+.1f} cm・{y * 100:+.1f} cm・{math.degrees(th):+.2f}°、回った回数 {len(turns)}、{t:.1f} 秒')
    # 地図の位置がずれていても、向かうゴールの棒へは LiDAR の距離で止まる (2026-12-31 今回の走行: G1 にぶつかった)
    pole_pts = np.array([[0.25 + 0.01 * math.cos(a), 0.01 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
    nv37 = FakeNav((0.0, 0.0, 0.0), pole_pts)
    st37 = {}
    fl37 = types.SimpleNamespace(nav=nv37, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.05), log=logger,
                                 go=lambda s_, t_, why='': st37.setdefault('to', s_))
    g37 = (0.37, 0.0)                                        # ゴールの推定 (本当の棒は 0.25 m: 地図が 12 cm ずれた)
    R37 = {'pts': [(0.16, 0.0)] * 16, 'cur': 8, 'walk': True, 'walk_t': 0.0, 'failed': set()}
    t37, dmin = 0.0, 9.0
    for _ in range(200):
        flow.Flow.walk(fl37, t37, 1, g37, R37)
        dmin = min(dmin, math.hypot(0.25 - nv37.pose[0], nv37.pose[1]))
        if 'to' in st37 or R37['cur'] is None:
            break
        nv37.move(0.1)
        t37 += 0.1
    check('9-73 地図では向きの点の手前でも、棒が LiDAR で 0.22 m に来たら止まって棒へ寄る (ぶつからない)',
          st37.get('to') == 'close' and dmin >= 0.20, (st37.get('to'), round(dmin, 3)))
    nv38 = FakeNav((0.0, 0.0, 0.0), pole_pts)
    st38 = {}
    fl38 = types.SimpleNamespace(nav=nv38, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.05), log=logger,
                                 go=lambda s_, t_, why='': st38.setdefault('to', s_))
    R38 = {'pts': [(0.16, 0.0)] * 16, 'cur': 8, 'walk': True, 'walk_t': 0.0, 'failed': set()}
    t38, dmin38 = 0.0, 9.0
    for _ in range(200):
        flow.Flow.walk(fl38, t38, 1, (0.80, 0.30), R38)      # ゴールの推定が 60 cm ずれた (棒の点を G1 と認められない)
        dmin38 = min(dmin38, math.hypot(0.25 - nv38.pose[0], nv38.pose[1]))
        if 'to' in st38 or R38['cur'] is None:
            break
        nv38.move(0.1)
        t38 += 0.1
    check('9-73-2 推定から離れた前の細い物は、ゴールの棒とはせず、0.22 m で止まってこの向きをやめる (所有者 2027-01-02: 段ボールの端を G1 とした)',
          st38.get('to') is None and R38['cur'] is None and 8 in R38['failed'] and 'walk_pole' not in R38 and dmin38 >= 0.20,
          (st38.get('to'), R38['cur'], round(dmin38, 3)))
    # 9-73-4 タッチしたばかりの棒の方を向いたまま、後ろの向きの点へ寄り始める: 棒で止まらず、回ってから進む
    # (所有者 2027-01-02 今回の走行: G2 の棒を見て止まり、G3 まで 47 秒)
    nv39 = FakeNav((0.0, 0.0, 0.0), pole_pts - np.array([0.04, 0.0]))   # 棒は前 0.21 m (今回の走行: 0.22 m)
    st39 = {}
    fl39 = types.SimpleNamespace(nav=nv39, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.05), log=logger,
                                 go=lambda s_, t_, why='': st39.setdefault('to', s_))
    R39 = {'pts': [(-0.40, 0.0)] * 16, 'cur': 8, 'walk': True, 'walk_t': 0.0, 'failed': set()}
    t39 = 0.0
    for _ in range(300):
        flow.Flow.walk(fl39, t39, 3, (-0.70, 0.0), R39)
        if 'to' in st39 or R39['cur'] is None:
            break
        nv39.move(0.1)
        t39 += 0.1
    check('9-73-4 タッチしたばかりの棒の方を向いたままでも、後ろの向きの点へは回って寄る (前の棒で止まらない)',
          st39.get('to') == 'close' and R39['cur'] == 8, (st39.get('to'), R39['cur'], nv39.pose))
    # 9-73-5 進む幅を物の形で分ける (所有者 2027-01-02 今回の走行: 段ボールの壁の端 (前 12 cm・右 15 cm) で、G1 へ寄るのをやめた)
    _wall = np.array([[0.12 + 0.01 * i * 0.6, -0.15 - 0.01 * i * 0.8] for i in range(30)])   # 右前から斜めに続く壁
    _pole = np.array([[0.15 + 0.01 * math.cos(a), 0.14 + 0.01 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
    _mid = np.array([[0.18, 0.05]])
    check('9-73-5 進む幅: 右 15 cm の壁の端では止まらない、左 14 cm の細い物 (台があり得る) と正面の物では止まる',
          flow.lane_blocked(_wall) is False and flow.lane_blocked(_pole) is True and flow.lane_blocked(_mid) is True,
          (flow.lane_blocked(_wall), flow.lane_blocked(_pole), flow.lane_blocked(_mid)))
    # 9-73-6 寄り始める点へは、車体を棒へ向けたまま進む (所有者 2027-01-02 今回の走行: 着くと G1 が 35° ずれ、回って当たりそうになった)
    _g6 = (0.40, 0.30)
    _pp6 = np.array([[_g6[0] + 0.01 * math.cos(a), _g6[1] + 0.01 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
    nv40 = FakeNav((0.0, 0.0, math.radians(10.0)), _pp6)
    st40 = {}
    fl40 = types.SimpleNamespace(nav=nv40, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.05), log=logger,
                                 go=lambda s_, t_, why='': st40.setdefault('to', s_))
    _u = math.atan2(-_g6[1], -_g6[0])
    R40 = {'pts': [(_g6[0] + 0.30 * math.cos(_u + 0.7), _g6[1] + 0.30 * math.sin(_u + 0.7))] * 16, 'cur': 9, 'walk': True, 'walk_t': 0.0, 'failed': set()}
    t40 = 0.0
    for _ in range(400):
        flow.Flow.walk(fl40, t40, 1, _g6, R40)
        if 'to' in st40 or R40['cur'] is None:
            break
        nv40.move(0.1)
        t40 += 0.1
    _e40 = abs(flow.wrap(math.atan2(_g6[1] - nv40.pose[1], _g6[0] - nv40.pose[0]) - nv40.pose[2]))
    check('9-73-6 棒が斜め前 (27°) でも、寄り始める点に着いたときには棒の方を向いている (10° 以内)',
          st40.get('to') == 'close' and _e40 < math.radians(10.0), (st40.get('to'), R40['cur'], math.degrees(_e40), nv40.pose))
    check('9-73-3 前の細い物: 0.25 m の棒は見つける、0.18 m の壁は棒としない',
          flow.front_pole(FakeNav((0, 0, 0), pole_pts), 0.3) is not None
          and flow.front_pole(FakeNav((0, 0, 0), np.array([[0.18, yy] for yy in np.linspace(-0.4, 0.4, 161)])), 0.3) is None
          and flow.front_pole(FakeNav((0, 0, 0), np.array([[0.20, yy] for yy in np.linspace(0.0, 0.4, 81)])), 0.3) is None)
    check('9-73-4 隙間の紙の壁の端は棒としない (今回の走行: 壁の端を G1 と取り違えて止まった)',
          flow.front_pole(FakeNav((0, 0, 0), np.array([[0.20, yy] for yy in np.linspace(0.03, 0.5, 95)])), 0.3) is None
          and not flow.turn_blocked(FakeNav((0, 0, 0), np.array([[0.20, yy] for yy in np.linspace(0.03, 0.5, 95)]))))
    check('9-74-2 LiDAR の点が 1 つもない (見えない) ときは、その場で回らない (Codex のレビュー)',
          flow.turn_blocked(FakeNav((0, 0, 0), np.zeros((0, 2)))))
    gp76 = flow.GapPass(FakeNav((0, 0, 0), np.zeros((0, 2))), (0.3, -0.2), (0.3, 0.2), (0.8, 0.0), 'test', logger)
    gp76.redo = 2
    gp76.start('align', 1.0)
    gp76.start('face', 2.0)
    check('9-76 隙間の手前のやり直しの回数は、段が替わっても 0 に戻らない (2 回までの決まりが効く。Codex のレビュー)',
          gp76.redo == 2, gp76.redo)
    thin_pole = np.array([[0.18 + 0.008 * math.cos(a), 0.008 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 6, endpoint=False)])
    wall74 = np.array([[0.18, yy] for yy in np.linspace(-0.4, 0.4, 161)])
    check('9-74 その場で回る前の確かめ: 0.18 m の細い棒 (土台がある) では回らない、0.18 m の壁では回る、0.12 m の物では回らない',
          flow.turn_blocked(FakeNav((0, 0, 0), thin_pole)) and not flow.turn_blocked(FakeNav((0, 0, 0), wall74))
          and flow.turn_blocked(FakeNav((0, 0, 0), np.array([[0.12, 0.0]]))))
    # 9. 2 本以上のゴールは、本数がはっきり多ければ色によらず決める (所有者 2026-12-31: 暗い所で白い G2 が黄土色に写った)
    class C_:
        def __init__(self, x, y, n, looks=0, black=0):
            self.x, self.y, self.n, self.looks, self.seen_col, self.kind = x, y, n, looks, {'black': black}, None
    M = types.SimpleNamespace(SAME_KIND_R=0.25, COLOR_LOOKS=3, COLOR_OK=0.5,
                              markers=types.SimpleNamespace(GOAL_COLORS={1: 'white', 2: 'white', 3: 'black'}))
    def dom(cands, k=2, touched=None):
        nv_ = types.SimpleNamespace(cands3=cands, touched_xy=touched or {}, out_of_area=lambda c: False)
        return flow.Flow.dominant(types.SimpleNamespace(nav=nv_, M=M), k)
    g2 = C_(0.13, -0.47, {1: 345, 2: 1892}); leg = C_(0.35, -0.69, {1: 397, 2: 1064})
    check('9-17 2 本に 1892 回の候補は、次 (1064 回) の 1.7 倍以上で、色によらず G2', dom([g2, leg]) is g2)
    check('9-18 差が小さければ (1.7 倍未満)、本数だけでは決めない', dom([C_(0, 0, {2: 900}), C_(1, 1, {2: 700})]) is None)
    check('9-19 見えた回数が少なければ (500 回未満)、決めない', dom([C_(0, 0, {2: 400})]) is None)
    nv77 = types.SimpleNamespace(cands3=[g2, leg], touched_xy={}, out_of_area=lambda c: False, rejected={id(g2)})
    check('9-77 行けないと外した候補は、本数がはっきり多くても選び直さない (今回の走行: 外した G3 を 100 秒選び直した)',
          flow.Flow.dominant(types.SimpleNamespace(nav=nv77, M=M), 2) is not g2)
    check('9-20 はっきり黒い物は、白い G2 にしない', dom([C_(0, 0, {2: 1500}, looks=10, black=9)]) is None)
    check('9-21 G1 (1 本) には使わない', dom([C_(0, 0, {1: 3000})], k=1) is None)
    check('9-22 タッチした目印のそばの物は使わない', dom([g2, leg], touched={1: (0.13, -0.47)}) is leg)
    # 10. 隙間の手前の点に合わせる段は、許されるずれの半分以内で通り始める (所有者 2026-12-31: 30 秒の打ち切りが 3 回)
    gq = types.SimpleNamespace(w=0.34)
    a1 = flow.GapPass.lat_allow(gq)
    gq.w = 0.45
    a2 = flow.GapPass.lat_allow(gq)
    gq.w = 0.25
    a3 = flow.GapPass.lat_allow(gq)
    check('9-23 合わせる横のずれの許し (横 10 cm): 幅 34 cm で 3.5 cm、45 cm で 4 cm まで、狭くても 2 cm', abs(a1 - 0.035) < 1e-6 and a2 == 0.04 and a3 == flow.G_LAT, (a1, a2, a3))
    # 11. タッチの後、通ってきた隙間を通らない道が次の行き先へあれば、隙間を戻らない (所有者 2026-12-31: G2 の後に 57 秒戻った)
    def lv(length):
        asked = []
        def plan(p, cb, avoid=None):
            asked.append((p, avoid))
            cb(length)
            return True
        nv_ = types.SimpleNamespace(n2_plan_len=plan, w=lambda q: f'({q[0]:.2f}, {q[1]:.2f})', current=lambda: 3,
                                    known=lambda k: (-0.9, 0.0), send=lambda *a, **k: None)
        A, B = np.array([-0.45, 0.10]), np.array([-0.45, 0.46])
        fl = types.SimpleNamespace(nav=nv_, homing=False, passed=[(A, B, None)], lv_plan=None, lv_checked=False, log=logger)
        fl.next_target = lambda: flow.Flow.next_target(fl)
        fl.ring_try = lambda k, g: [(g[0] + 0.27, g[1])]   # 棒そのものでなく、寄り始める点を尋ねる (2027-01-02)
        orig = flow.send_xy
        flow.send_xy = lambda *a, **k: None
        try:
            w1 = flow.Flow.leave_check(fl, 1.0)
            w2 = flow.Flow.leave_check(fl, 1.1)
        finally:
            flow.send_xy = orig
        return w1, w2, fl.passed, asked
    w1, w2, passed, asked = lv(1.2)
    check('9-24 隙間を通らない道があれば、隙間を戻らない', w1 is True and w2 is False and passed == []
          and asked and abs(asked[0][0][0] + 0.63) < 1e-9 and len(asked[0][1]) == 1, (w1, w2, len(passed), asked))
    w1, w2, passed, asked = lv(None)
    check('9-25 ほかに道がなければ、通ってきた隙間を戻る', w2 is False and len(passed) == 1, (w1, w2, len(passed)))
    # 12. 90 秒探しても決まらないとき、確かでない候補へは向かわない (2026-12-31: 14 回しか見えていない白い壁の端を G1 にした)
    def fall(n1, q, k=1):
        nv_ = types.SimpleNamespace(color_score=lambda c, kk: q)
        fl = types.SimpleNamespace(nav=nv_, M=M)
        return flow.Flow.fall_ok(fl, types.SimpleNamespace(n={k: n1}), k)
    check('9-26 見えた回数 14 回・白 0.78 の候補へは向かわない', fall(14, 0.78) is False)
    check('9-27 白 0.25 の候補へは向かわない', fall(80, 0.25) is False)
    check('9-28 色を測っていない候補へは向かわない', fall(300, None) is False)
    check('9-29 80 回・白 0.81 なら向かう', fall(80, 0.81) is True)
    check('9-30 黒のゴールは、色によらず回数で向かう', fall(60, None, k=3) is True)
    # 13. 車体のそばの物で何度も止まったら、その物から反対へ離れる (2026-12-31: G1 のそばで動けなくなった)
    nav9 = FakeNav((0.0, 0.0, 0.0), np.array([[0.11, 0.05]]))
    nav9.n2_state = 'active'
    f9 = types.SimpleNamespace(nav=nav9, log=logger, esc=None)
    for i in range(3):
        flow.Flow.body_hit(f9, 1.0 + 0.2 * i)
    started = f9.esc is not None
    moved = 0
    t9 = 2.0
    while f9.esc is not None and moved < 40:
        if not flow.Flow.escape(f9, t9):
            break
        nav9.move(0.1)
        t9 += 0.1
        moved += 1
    x9, y9, _ = nav9.pose
    d9 = math.hypot(0.11 - x9, 0.05 - y9) - math.hypot(0.11, 0.05)   # 斜めには送らないため、まっすぐ下がって離れることもある
    check('9-31 3 回止まったら、そばの物から反対へ離れる (5 cm 以上)', started and x9 < -0.05 and y9 <= 0.0 and d9 > 0.05,
          f'{started}、({x9:.3f}, {y9:.3f})、離れた {d9 * 100:.1f} cm')
    check('9-32 1 回だけなら離れない', (lambda f: (flow.Flow.body_hit(f, 1.0), f.esc)[1] is None)(
        types.SimpleNamespace(nav=FakeNav((0.0, 0.0, 0.0), np.array([[0.11, 0.05]])), log=logger, esc=None)))
    # 14. タッチの後は、その場で回っても車体が棒の土台に当たらない最小の距離だけ下がる (所有者 2026-12-31)
    def bneed(goal, walls, k=1):
        nv_ = FakeNav((0.0, 0.0, 0.0), np.array(walls, float).reshape(-1, 2))
        return flow.Flow.back_need(types.SimpleNamespace(nav=nv_, touch_goal=goal, touch_k=k))
    R = max(math.hypot(flow.BODY_HX, flow.BODY_HY) + flow.TURN_MARGIN, flow.BASE_FOOT) + flow.BASE_R[1]
    b1 = bneed((0.18, 0.0), [[0.17, 0.0]])
    b2 = bneed((0.30, 0.0), [[0.29, 0.0]])
    b3 = bneed((0.05, 0.0), [[0.04, 0.0]])
    check('9-33 棒の中心が前 18 cm: 回っても台に当たらず、Nav2 の車体の形も台に重ならない所まで (5.4 cm) 下がる', abs(b1 - (R - 0.18)) < 1e-6, f'{b1 * 100:.1f} cm')
    check('9-34 前 30 cm なら下がらない', b2 == 0.0, b2)
    check('9-35 下がるのは 15 cm まで', b3 == flow.LEAVE_BACK, b3)
    b4 = bneed((0.18, 0.0), [[0.17, 0.0]], k=2)
    check('9-36 G2 の土台 (中心から 92.9 mm) は、G1 より多く下がる', abs(b4 - (R - flow.BASE_R[1] + flow.BASE_R[2] - 0.18)) < 1e-6 and b4 > b1, f'{b4 * 100:.1f} cm')
    # 15. 回ると車体の角が土台に当たる所では、回らない (goalMarker: 台は直径 128 mm で LiDAR に写らない)
    class Cd:
        def __init__(self, x, y, n):
            self.x, self.y, self.n = x, y, {1: n, 2: 0, 3: 0}

        def top(self):
            return 1
    nvb = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    nvb.known = lambda k: None
    nvb.color_score = lambda c, k: getattr(c, 'q', None)
    wall_end = Cd(0.20, 0.0, 100)                           # 1 本に見えるが白でない (壁の端)
    nvb.cands3 = [wall_end]
    wall = flow.base_block(nvb)
    white = Cd(0.20, 0.0, 100)
    white.q = 0.8
    nvb.cands3 = [white]
    blk = flow.base_block(nvb)
    far = Cd(0.25, 0.0, 100)
    far.q = 0.8
    nvb.cands3 = [far]
    free = flow.base_block(nvb)
    few = Cd(0.20, 0.0, 5)
    few.q = 0.8
    nvb.cands3 = [few]
    fewb = flow.base_block(nvb)
    check('9-37 白い 1 本の候補が 20 cm にあれば、回ると土台に当たる (25 cm・見えた回数が少ないものは当たらない)', blk is not None and free is None and fewb is None, (blk, free, fewb))
    check('9-38 白でない 1 本 (壁の端など) は、土台とみなさない', wall is None, wall)
    # 16. Nav2 の地図へ渡す台: タッチしたゴールと、向かっているゴール (所有者 2026-12-31)
    tb = flow.nav2_bases_of({1: (-0.38, 0.75)}, (2, types.SimpleNamespace(x=0.10, y=-0.45)))
    check('9-39 Nav2 へ渡す台は、タッチした G1 (半径 64 mm) と向かっている G2 (92.9 mm)',
          tb == [(-0.38, 0.75, 0.064), (0.10, -0.45, 0.093)], tb)
    tb2 = flow.nav2_bases_of({1: (-0.38, 0.75)}, (1, types.SimpleNamespace(x=-0.38, y=0.76)))
    check('9-40 同じ所の台は重ねない', len(tb2) == 1, tb2)
    # 17. タッチの前に確度が 70% 未満に下がった候補には、タッチしない (2026-12-31: 95% の白い紙の壁の端が 37% になってもタッチした)
    nvl = types.SimpleNamespace(conf_on=lambda: True, conf=lambda c, k: c.cf)
    c41 = types.SimpleNamespace(cf=0.37)
    fl_ = types.SimpleNamespace(nav=nvl, peak={(1, id(c41)): 0.95})
    c41b = types.SimpleNamespace(cf=0.60, n={1: 300})
    c41.n = {1: 500}
    nvl.cands3, nvl.rejected = [c41, c41b], set()
    check('9-41 95% から 37% に下がり、ほかに 60% の候補がある候補にはタッチしない', flow.Flow.low_at_touch(fl_, c41, 1) is True)
    c41b.cf = 0.30
    check('9-41-2 下がっても一番高いままなら、タッチする (所有者 2027-01-02: G2 が 70% に下がり、選び直して約 70 秒を失った)',
          flow.Flow.low_at_touch(fl_, c41, 1) is False)
    c41b.cf = 0.60
    nvl.rejected = {id(c41b)}
    check('9-41-3 違うと分かった候補は数えない', flow.Flow.low_at_touch(fl_, c41, 1) is False)
    nvl.rejected = set()
    check('9-42 確度 95% ならタッチする', flow.Flow.low_at_touch(fl_, types.SimpleNamespace(cf=0.95), 1) is False)
    c42 = types.SimpleNamespace(cf=0.42)
    fl_.peak[(2, id(c42))] = 0.48
    check('9-42-2 見えた回数で決めた 42% の候補 (最高 48%) には、そのままタッチする (2026-12-31 g38: G2 を決めたのにタッチせず時間切れ)',
          flow.Flow.low_at_touch(fl_, c42, 2) is False)
    # 18. 隙間の前で回る前に、車体の角の円に物があれば、その物から離れてから回る (2026-12-31: 15〜16 cm の物で 3 回やめた)
    wallL = np.c_[np.linspace(-0.4, 0.4, 81), np.full(81, 0.14)]   # 左 14 cm に壁
    nvs = FakeNav((0.0, 0.0, 0.0), wallL)
    gps = flow.GapPass(nvs, np.array([1.0, 0.2]), np.array([1.0, -0.2]), (1.5, 0.0), 'slide', logger)
    res = 'move'
    tt = 0.0
    while res == 'move' and tt < 5.0:
        P = np.asarray(nvs.scan_points(), float).reshape(-1, 2)
        res = gps.clear_turn(P, np.hypot(P[:, 0], P[:, 1]), tt)
        nvs.move(0.1)
        tt += 0.1
    y_s = nvs.pose[1]
    check('9-43 左 14 cm の壁から右へ離れて、回れるようになる', res is None and -0.05 <= y_s < -0.0 and 0.14 - y_s >= flow.G_TURN_R - 1e-3,
          f'{res}、右へ {-y_s * 100:.1f} cm')
    both = np.r_[wallL, np.c_[np.linspace(-0.4, 0.4, 81), np.full(81, -0.13)]]
    nvb2 = FakeNav((0.0, 0.0, 0.0), both)
    gpb = flow.GapPass(nvb2, np.array([1.0, 0.2]), np.array([1.0, -0.2]), (1.5, 0.0), 'both', logger)
    rb, tt = 'move', 0.0
    while rb == 'move' and tt < 6.0:
        P = np.asarray(nvb2.scan_points(), float).reshape(-1, 2)
        rb = gpb.clear_turn(P, np.hypot(P[:, 0], P[:, 1]), tt)
        nvb2.move(0.1)
        tt += 0.1
    check('9-44 両側が近く (27 cm)、離れても回れなければやめる', isinstance(rb, str) and rb != 'move'
          and nvb2.pose[1] < 0.14 - flow.BODY_HY - 0.01, f'{rb}、左へ {nvb2.pose[1] * 100:.1f} cm')
    # 21. 動けない (タイヤの空回り) を見つけて、動きを変える (所有者 2026-12-31: 戻るときサンダルに引っかかって動けなくなった)
    import collections

    def stall(cmd, frozen, walls=np.zeros((0, 2)), T=3.6, clock=0.0):
        nv_ = FakeNav((0.0, 0.0, 0.0), walls)
        nv_.cmd_hist, tt = collections.deque(maxlen=600), [0.0]
        nv_.el = lambda: tt[0]                              # 走り始めからの秒。stuck には時計の時刻 (clock + 秒) を渡す
        fl = types.SimpleNamespace(nav=nv_, pose_hist=collections.deque(maxlen=600), log=logger, gp=None, esc=None)
        r = None
        while tt[0] < T and r is None:
            flow.send_xy(nv_, *cmd)
            if not frozen:
                nv_.move(0.1)
            r = flow.Flow.stuck(fl, clock + tt[0])
            tt[0] += 0.1
        return fl, r, tt[0]
    fl, r, tt = stall((0.08, 0.0, 0.0), True, np.array([[0.0, 0.25], [0.05, 0.25]]))
    ok1 = r is not None and r[0] == 'lin' and abs(r[1][0] - 1.0) < 1e-6
    if ok1:
        flow.Flow.unstick(fl, tt, *r)
        e1 = fl.esc['d'].copy()
        flow.Flow.unstick(fl, tt + 2.0, *r)
        e2 = fl.esc['d'].copy()
    check('9-45 前へ送っても 3 秒動かなければ、逆へ下がり、次は広い側 (右) へずれる',
          ok1 and np.allclose(e1, [-1.0, 0.0]) and np.allclose(e2, [0.0, -1.0]), (r and r[0], ok1 and (e1, e2)))
    fl, r, _ = stall((0.08, 0.0, 0.0), False)
    check('9-46 動けていれば、何もしない', r is None, r)
    fl, r, tt = stall((0.0, 0.6, 0.0), True)
    ok3 = r is not None and r[0] == 'rot'
    if ok3:
        flow.Flow.unstick(fl, tt, *r)
    check('9-47 回るよう送っても回らなければ、逆へ回る', ok3 and fl.esc.get('w', 0) < 0, (r and r[0], fl.esc))
    fl, r, _ = stall((0.03, 0.0, 0.0), True)
    check('9-48 0.03 m/s を頼んでも下限 0.06 m/s で送るため、それで動かなければ動けないとみなす',
          r is not None and r[0] == 'lin', r and r[0])
    # 実機では、送った速さは走り始めからの秒、stuck に渡す時刻は時計の時刻 (2026-12-31 今回の走行: 一度も見つけなかった)
    fl, r, _ = stall((0.08, 0.0, 0.0), True, clock=1.7e9)
    fl2, r2, _ = stall((0.08, 0.0, 0.0), False, clock=1.7e9)
    check('9-48-2 時計の時刻で呼ばれても、3 秒動かなければ動けないとみなす。動けていれば何もしない',
          r is not None and r[0] == 'lin' and r2 is None, (r and r[0], r2))
    nvs = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    nvs.cmd_hist, nvs.tf_age, ts = collections.deque(maxlen=600), 1.2, [0.0]
    nvs.el = lambda: ts[0]
    fls = types.SimpleNamespace(nav=nvs, pose_hist=collections.deque(maxlen=600), log=logger, gp=None, esc=None)
    rs = None
    while ts[0] < 4.0 and rs is None:
        flow.send_xy(nvs, 0.08, 0.0)
        rs = flow.Flow.stuck(fls, ts[0])
        ts[0] += 0.1
    check('9-48-4 地図での位置が古い (1.2 秒) 間は、動けないとみなさない (2026-12-31 g38: 下がっているのに動きを変えた)', rs is None, rs)
    # 斜めに送らない (2026-12-31 今回の走行: 前 0.05・横 0.04 を送り、対角の 2 輪だけが回って床のふくらみで空回りした)
    nvd = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    out = []
    for v_, vy_ in ((0.05, 0.04), (0.03, -0.05), (0.06, 0.01)):
        flow.send_xy(nvd, v_, 0.0, vy_)
        out.append((round(nvd.pub.msg.linear.x, 3), round(nvd.pub.msg.linear.y, 3)))
    check('9-48-3 前と横が同じくらいなら大きい方だけを送る。横が小さければ (2 割弱) そのまま一緒に送る',
          out[0][1] == 0.0 and out[0][0] >= flow.LIN_MIN - 1e-9 and out[1][0] == 0.0 and out[1][1] < 0
          and out[2][0] > 0 and out[2][1] > 0, out)
    # 22. 同じ名前の設定を 2 度書かない (2026-12-31: 新しい SLIP_T を STALL_T と名付け、前からある STALL_T = 8.0 に上書きされた)
    import re as _re
    dup = {}
    for fn in ('flow.py', 'navigator.py'):
        names = _re.findall(r'^([A-Z][A-Z0-9_]*) *=', open(os.path.join(os.path.dirname(os.path.abspath(__file__)), fn),
                                                         encoding='utf-8').read(), _re.M)
        dup[fn] = sorted({n for n in names if names.count(n) > 1})
    check('9-49 flow.py・navigator.py に、同じ名前の設定が 2 つない', not any(dup.values()), dup)
    # 23. 遅すぎる速さは下限まで上げる (2026-12-31: 0.04 m/s では動かず、隙間の前で合わせきれなかった)
    nv23 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    flow.send_xy(nv23, 0.02, 0.0, 0.02)
    m23 = nv23.pub.msg
    flow.send_xy(nv23, 0.0, 0.3)
    m24 = nv23.pub.msg
    check('9-50 遅い斜め (前 0.02・横 0.02) は、前だけを 0.06 m/s へ上げて送る (斜めは送らない)。回るだけなら前後は 0 のまま',
          abs(m23.linear.x - flow.LIN_MIN) < 1e-9 and m23.linear.y == 0.0
          and m24.linear.x == 0.0 and m24.linear.y == 0.0, (m23.linear.x, m23.linear.y))
    # 24. 色は見通しのある所から測る (所有者 2026-12-31: 紙の壁 255 mm はカメラより高く、壁の向こうの G1 は測れない)
    class _Cell:
        RES, SIZE, OCC_TH = 0.025, 3.0, 4
        N = int(round(2 * 3.0 / 0.025))

        class GridNavigator:
            @staticmethod
            def cell(p):
                return int((p[1] + 3.0) / 0.025), int((p[0] + 3.0) / 0.025)
    sc = np.zeros((_Cell.N, _Cell.N), int)

    def wall(a, b):
        for f in np.linspace(0.0, 1.0, 200):
            sc[_Cell.GridNavigator.cell((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))] = 9
    wall((-0.5, 0.5), (0.5, 0.5))                           # 袋: 下 (y=0.5) の壁、両横の壁。上 (y=1.4) が開いている
    wall((-0.5, 0.5), (-0.5, 1.4))
    wall((0.5, 0.5), (0.5, 1.4))
    cand = types.SimpleNamespace(x=0.0, y=0.9, n={1: 100})
    nv24 = types.SimpleNamespace(pose=(0.0, 0.0, 0.0), score=sc, cam_on=True, cands3=[cand], conf_on=lambda: True,
                                 conf=lambda c, k: 0.5, color_score=lambda c, k: None, failed=[])
    M24 = types.SimpleNamespace(gridmap=_Cell, markers=types.SimpleNamespace(GOAL_COLORS={1: 'white', 3: 'black'}))
    fl24 = types.SimpleNamespace(nav=nv24, M=M24)
    fl24.blocked = lambda p: flow.Flow.blocked(fl24, p)
    fl24.sight_ok = lambda p, q: flow.Flow.sight_ok(fl24, p, q)
    check('9-51 壁の向こうの候補は見通しがない。壁のこちらの候補は見通しがある',
          not fl24.sight_ok((0.0, 0.0), (0.0, 0.9)) and fl24.sight_ok((0.0, 0.0), (0.3, 0.3)))
    v24 = flow.Flow.view_for(fl24, 1)
    ok24 = v24 is not None and v24[1] is cand and fl24.sight_ok(v24[0], (cand.x, cand.y))
    check('9-52 見通しのない候補には、壁から 15 cm 以上離れ、候補が見える所を選ぶ',
          ok24 and not any(fl24.blocked((v24[0][0] + dx, v24[0][1] + dy)) for dx in (-0.14, 0, 0.14) for dy in (-0.14, 0, 0.14)),
          v24 and v24[0])
    check('9-53 黒のゴールは色を測らないため、見に行かない', flow.Flow.view_for(fl24, 3) is None)
    nv24.pose = (0.0, 1.6, 0.0)
    check('9-54 いまの所から見えていれば、見に行かない', flow.Flow.view_for(fl24, 1) is None)
    nv24.pose = (0.0, -0.5, 0.0)
    check('9-54-2 1.4 m 離れた候補は、見に行かない', flow.Flow.view_for(fl24, 1) is None)
    nv24.pose, cand.n = (0.0, 0.0, 0.0), {1: 10}
    check('9-54-3 10 回しか見えていない候補は、見に行かない', flow.Flow.view_for(fl24, 1) is None)
    # 29. 隙間の前で回る前に、近いゴールの土台からも離れてから回る (2026-12-31: 「回ると土台に当たる」で隙間をやめ、
    # G1 の袋へ入るのに 150 秒かかった)
    nvb3 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    gpb3 = flow.GapPass(nvb3, np.array([1.0, 0.2]), np.array([1.0, -0.2]), (1.5, 0.0), 'base', logger)
    orig_b = flow.bases
    flow.bases = lambda nav, cands=True: [(0.0, 0.18, 0.064)]           # 左 18 cm に G3 の土台 (半径 64 mm)
    try:
        rb3, tt = 'move', 0.0
        while rb3 == 'move' and tt < 5.0:
            P = np.asarray(nvb3.scan_points(), float).reshape(-1, 2)
            rb3 = gpb3.clear_turn(*gpb3.with_bases(P), tt)
            nvb3.move(0.1)
            tt += 0.1
        bb3 = flow.base_block(nvb3)
    finally:
        flow.bases = orig_b
    check('9-62 左 18 cm の土台から右へ離れ、回っても角が土台に当たらなくなる', rb3 is None and bb3 is None,
          f'{rb3}、右へ {-nvb3.pose[1] * 100:.1f} cm')
    # 30. 一度確度が閾値を超えた候補は、少し下がってもそのゴールと決めたまま (所有者 2026-12-31: G3 が 100% から 70% に下がった。
    # 閾値を超えたら最短でタッチしてほしい)
    def keep(f_now):
        c = types.SimpleNamespace(n={3: 860})
        nv_ = types.SimpleNamespace(by_kind={3: c}, cands3=[c], conf_on=lambda: True, conf=lambda cc, k: f_now,
                                    color_state=lambda cc, k: None, cam_on=True, rejected=set())
        fl = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={3: 'black'})),
                                   dominant=lambda k: None, log=logger, sure={3: c})
        return flow.Flow.decided(fl, 3) is c
    check('9-63 一度 100% になった G3 は、50% に下がっても決めたまま。30% まで下がれば決めない', keep(0.50) and not keep(0.30))
    # 残りのゴールが 1 つなら、色を測れていなくても、確度 60% 以上・300 回以上・ほかの 1.7 倍以上で決める
    # (所有者 2027-01-01 了承。今回の走行: G3 は 70%・490 回で決めきれず、反対側を 90 秒探した)
    def last(n3, f3, touched, n_other=5):
        c = types.SimpleNamespace(n={3: n3}, x=-0.9, y=0.0, looks=0, seen_col={}, kind=None)
        o = types.SimpleNamespace(n={3: n_other}, x=0.6, y=0.0, looks=0, seen_col={}, kind=None)
        nv_ = types.SimpleNamespace(by_kind={}, cands3=[c, o], conf_on=lambda: True, conf=lambda cc, k: f3 if cc is c else 0.05,
                                    color_state=lambda cc, k: None, cam_on=True, rejected=set(), touched=touched,
                                    out_of_area=lambda cc: False, touched_xy={}, w=lambda p: str(p))
        M_ = types.SimpleNamespace(GOALS=(1, 2, 3), SAME_KIND_R=0.5, COLOR_LOOKS=3, COLOR_OK=0.5,
                                   markers=types.SimpleNamespace(GOAL_COLORS={1: 'white', 2: 'white', 3: 'black'}))
        fl = types.SimpleNamespace(nav=nv_, M=M_, log=logger, sure={})
        fl.dominant = lambda k, n_min=None: flow.Flow.dominant(fl, k, n_min)
        return flow.Flow.decided(fl, 3) is c
    check('9-90 G1・G2 をタッチした後、G3 の候補が 65%・490 回なら決める',
          last(490, 0.65, {1: 1.0, 2: 2.0}))
    check('9-90-2 まだ G2 が残っていれば決めない。50%・250 回でも決めない',
          not last(490, 0.65, {1: 1.0}) and not last(250, 0.65, {1: 1.0, 2: 2.0}) and not last(490, 0.50, {1: 1.0, 2: 2.0}))
    # 車体の内側の LiDAR の点 (LiDAR より低いケーブル・テーブルの脚) では、Nav2 を止めない (今回の走行: 戻れずに止まった)
    nvi = FakeNav((0.0, 0.0, 0.0), np.array([[-0.08, 0.08], [-0.08, -0.08], [0.6, 0.0]]))
    nvi.n2_state = 'active'
    nvi.n2_cancel = lambda: None
    hiti = flow.Flow.body_hit(types.SimpleNamespace(nav=nvi, log=logger))
    nvo = FakeNav((0.0, 0.0, 0.0), np.array([[-0.115, 0.0], [0.6, 0.0]]))
    nvo.n2_state = 'active'
    hito = flow.Flow.body_hit(types.SimpleNamespace(nav=nvo, log=logger))
    check('9-91 車体の内側 (後ろの角) の点では止めず、車体のすぐ外 (後ろ 1 cm) の点では止める', hiti is False and hito is True,
          (hiti, hito))
    # 近い物から離れるのを 4 秒に 3 回くり返したら、一番空いている向きへ離れる
    nva = FakeNav((0.0, 0.0, 0.0), np.array([[-0.15, 0.0], [0.0, 0.15], [0.0, -0.15]]))   # 後ろと左右がふさがり、前が空き
    out_a = []
    fla = types.SimpleNamespace(nav=nva, log=lambda tag, x: out_a.append(x))
    for ta in (1.0, 1.5, 2.0):
        flow.Flow.away_from_near(fla, ta)
    check('9-92 近い物から離れるのを 4 秒に 3 回くり返したら、一番空いている向き (前) へ長めに離れる',
          any('一番空いている向き' in x for x in out_a) and fla.esc['d'][0] > 0.9 and fla.esc['T'] > flow.UNSTICK_T,
          (out_a[-1:], fla.esc))

    # 31. 向かい始めに、向きの点へまっすぐ行けるなら、隙間を探さずに寄る (所有者 2026-12-31: G2 へ 40 秒寄り道した)
    nv31 = types.SimpleNamespace(pose=(0.0, 0.0, 0.0), known=lambda k: (0.6, 0.0), n2_active=lambda: False,
                                 line_clear=lambda p, half=0.1: p[0] < 0.5, w=lambda p: str(p))
    M31 = types.SimpleNamespace(N2_RING_N=16, N2_RING_R=0.27)
    fl31 = types.SimpleNamespace(nav=nv31, M=M31, R=None, log=logger)
    fl31.new_ring = lambda k, g: flow.Flow.new_ring(fl31, k, g)
    fl31.find_gap = lambda g, t, label=None: (_ for _ in ()).throw(AssertionError('gap searched'))
    fl31.seg_clear = lambda p, q, g=None, r=0: True
    fl31.try_direct = lambda t, k, g, R: flow.Flow.try_direct(fl31, t, k, g, R)
    fl31.seg_gap = lambda p, q: None                # 地図に隙間なし
    flow.Flow.s_approach(fl31, 1.0, 2)
    check('9-64 0.33 m 先の向きの点へ間に物がなければ、隙間を探さずに、まっすぐ寄る',
          fl31.R['walk'] is True and fl31.R['cur'] == 8 and fl31.R['walk_T'] > flow.WALK_T, (fl31.R['cur'], fl31.R.get('walk')))
    # 32. 壁の向こうのゴールへは、前に通れた隙間を通る (所有者 2026-12-31: G3 へは 7.4 時 0.5 m・開口 0.39 m の隙間からしか
    # 入れない。G3 の位置が分かっているのに、ほかの狭い隙間と 2.3 m の Nav2 の道を試して時間切れ)
    nv32 = FakeNav((0.1, -0.4, 0.0), np.zeros((0, 2)))
    nv32.w = lambda p: f'({p[0]:.2f}, {p[1]:.2f})'
    fl32 = types.SimpleNamespace(nav=nv32, M=types.SimpleNamespace(GAP_RETRY=40.0), log=logger, gap_tried=[])
    fl32.sight_ok = lambda p, q: False
    gpin = types.SimpleNamespace(A=np.array([-0.55, 0.30]), B=np.array([-0.18, 0.40]), IN=(-0.45, 0.85))
    flow.Flow.remember_gap(fl32, gpin)                      # G1 側へ入った
    fl32.good_gaps[0]['trail'] = [(-0.40, 0.70), (-0.60, 0.55), (-0.75, 0.45), (-0.80, 0.40)]   # 向こう側で動いた跡
    flow.Flow.out_of_gap(fl32, gpin.A, gpin.B)              # 戻って出た
    gp32 = flow.Flow.known_gap(fl32, (-0.85, 0.0), 10.0, 'G3')
    C32 = (gpin.A + gpin.B) / 2
    check('9-65 G2 のそばから、前に G1 側で動いた跡の近く (0.4 m) の G3 へは、その隙間を G1 側へ通る',
          gp32 is not None and float(np.dot(gp32.IN - C32, np.array([-0.1, 0.37]))) > 0, gp32 and gp32.IN)
    nv32.pose = (-0.6, 0.5, 0.0)
    check('9-66 その跡の近くにいれば (向こう側)、隙間は使わない', flow.Flow.known_gap(fl32, (-0.85, 0.0), 10.0, 'G3') is None)
    nv32.pose = (0.1, -0.4, 0.0)
    check('9-67 跡から遠いゴール (1.2 m) には、その隙間は使わない', flow.Flow.known_gap(fl32, (-0.85, -0.9), 10.0, 'G3') is None)
    fl32.sight_ok = lambda p, q: True
    check('9-67-2 ゴールが見えていれば、隙間は使わない', flow.Flow.known_gap(fl32, (-0.85, 0.0), 10.0, 'G3') is None)

    # 通ってきた道 (所有者 2026-12-31: 確定ゴールへは、明らかに開けた近道以外は、通ってきた道を最適化して向かう)
    def line(a, b, n):
        return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    cr = (line((0, 0), (0, 1), 20) + line((0, 1), (-0.8, 1), 16) + line((-0.8, 1), (-0.8, 0), 20)       # 行き
          + line((-0.8, 0), (-0.8, 1), 20) + line((-0.8, 1), (0.5, 1), 26) + line((0.5, 1), (0.5, 0), 20)
          + line((0.5, 0), (0.05, 0), 9))                                                                # 遠回りの帰り
    nv33 = FakeNav((0.05, 0.0, 0.0), np.zeros((0, 2)))
    fl33 = types.SimpleNamespace(nav=nv33, crumbs=cr, good_gaps=[])
    fl33.sight_ok = lambda p, q: True
    rt = flow.Flow.crumb_route(fl33, (-0.9, -0.4))
    L33 = sum(math.hypot(*(rt[i + 1] - rt[i])) for i in range(len(rt) - 1)) if rt else 99
    check('9-68 通ってきた道は、遠回りの帰り道でなく、つながった近い方をたどる (約 2.5 m)、ゴールの 0.7 m 以内で終わる',
          rt is not None and L33 < 2.7 and math.hypot(rt[-1][0] + 0.9, rt[-1][1] + 0.4) <= 0.7, round(L33, 2))
    cr2 = (line((0, 0), (0.8, 0), 16) + line((0.8, 0), (0.2, 0.05), 12) + line((0.2, 0.05), (1.0, 0.3), 16)   # 行ったり来たり
           + line((1.0, 0.3), (0.6, 0.6), 10) + line((0.6, 0.6), (0.9, 0.1), 10) + line((0.9, 0.1), (1.6, 0.0), 15))  # さまよい
    fl33b = types.SimpleNamespace(nav=FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2))), crumbs=cr2, good_gaps=[])
    fl33b.sight_ok = lambda p, q: math.hypot(p[0] - 2.0, p[1]) <= 0.45
    fl33b.seg_clear = lambda p, q, g=None, r=0: True
    fl33b.route_gap = lambda Q: flow.Flow.route_gap(fl33b, Q)
    fl33b.straighten = lambda Q, g: flow.Flow.straighten(fl33b, Q, g)
    rt2 = flow.Flow.crumb_route(fl33b, (2.0, 0.0))
    st2 = flow.Flow.straighten(fl33b, rt2, (2.0, 0.0)) if rt2 else []
    L2 = sum(math.hypot(*(st2[i + 1] - st2[i])) for i in range(len(st2) - 1)) if len(st2) > 1 else 99
    check('9-68-3 行ったり来たり・さまよった道 (約 4 m) は、壁がなければ 1 本の直線 (約 1.6 m) にする',
          len(st2) == 2 and L2 < 1.7, (len(st2), round(L2, 2)))
    fl33b.good_gaps = [{'A': np.array([1.2, -0.2]), 'B': np.array([1.2, 0.2]), 'C': np.array([1.2, 0.0]), 'n': np.array([1.0, 0.0])}]
    st3 = flow.Flow.straighten(fl33b, rt2, (2.0, 0.0))
    check('9-68-4 前に通った隙間は、直線にしても横切らずに、隙間の両側の点を残す',
          len(st3) == 4 and st3[1][0] < 1.2 < st3[2][0], [tuple(np.round(p, 2)) for p in st3])
    # 隙間の入口で終わらない: 隙間の開いた所越しにゴールが見える所でも、隙間を通った向こうまでたどる (今回の走行: G2 から
    # G3 への道が隙間の入口で終わり、隙間の中で動けなくなった)
    gap79 = {'A': np.array([1.2, 0.45]), 'B': np.array([1.2, 0.75]), 'C': np.array([1.2, 0.6]), 'n': np.array([1.0, 0.0])}
    cr79 = line((0, 0), (1.15, 0.6), 26) + line((1.15, 0.6), (1.5, 0.6), 8) + line((1.5, 0.6), (1.5, 0.3), 7)
    fl79 = types.SimpleNamespace(nav=FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2))), crumbs=cr79, good_gaps=[gap79])
    fl79.route_gap = lambda Q: flow.Flow.route_gap(fl79, Q)
    fl79.sight_ok = lambda p, q: p[0] > 1.2 or fl79.route_gap([np.asarray(p), np.asarray(q)]) is not None   # 隙間越しにだけ見える
    rt79 = flow.Flow.crumb_route(fl79, (1.7, 0.3))
    check('9-79 ゴールへの道は、前に通った隙間の入口 (隙間越しにゴールが見える所) で終わらず、隙間の向こうまでたどる',
          rt79 is not None and rt79[-1][0] > 1.25 and flow.Flow.route_gap(fl79, rt79) is not None,
          rt79 and tuple(np.round(rt79[-1], 2)))
    rh = flow.Flow.crumb_route(fl33, (0.0, 0.0), reach=flow.HOME_ROUTE_REACH)
    check('9-68-5 出発点へは、通ってきた道を出発点のすぐそば (10 cm 以内) までたどる',
          rh is not None and math.hypot(*rh[-1]) <= 0.10, rh and tuple(np.round(rh[-1], 2)))
    nv33.pose = [1.5, 1.5, 0.0]
    check('9-68-2 ロボットが通ってきた道から 0.3 m より遠ければ、道をたどらない', flow.Flow.crumb_route(fl33, (-0.9, -0.4)) is None)
    nv33.pose = [0.05, 0.0, 0.0]
    fl33.good_gaps = [{'A': np.array([-0.1, 0.52]), 'B': np.array([0.1, 0.52]), 'C': np.array([0.0, 0.52]), 'n': np.array([0.0, 1.0])}]
    gx = flow.Flow.route_gap(fl33, rt)
    check('9-69 道が前に通った隙間を横切る所を見つける', gx is not None and rt[gx[0]][1] < 0.52 < rt[gx[0] + 1][1], gx and gx[0])
    G34 = types.SimpleNamespace(OCC_TH=50, RES=0.025, SIZE=2.0, N=160)
    sc34 = np.zeros((160, 160), int)
    sc34[80, 99] = 100                                      # 壁の点 (0.49, 0.01)
    fl34 = types.SimpleNamespace(nav=types.SimpleNamespace(score=sc34), M=types.SimpleNamespace(gridmap=G34))
    check('9-70 近道の線の近くに地図の壁があれば通れない、離れていれば通れる、ゴールの棒は数えない',
          not flow.Flow.seg_clear(fl34, (0, 0), (1, 0)) and flow.Flow.seg_clear(fl34, (0, 0.3), (1, 0.3))
          and flow.Flow.seg_clear(fl34, (0, 0), (1, 0), g=(0.5, 0.0)))
    # 狭い隙間 (幅 0.39 m) は、斜めの直線で通らない: 直線が通る隙間を見つけ、覚えて、向きを合わせて通る (今回の走行: G1 から G2 への
    # 道の直線と Nav2 が隙間を斜めに通ろうとし、G1 側の壁に当たった。所有者の報告)
    import navigator as nvm
    class G80:
        OCC_TH, RES, SIZE, N = 50, 0.025, 2.0, 160

        class GridNavigator:
            @staticmethod
            def cell(p):
                return int((p[1] + 2.0) / 0.025), int((p[0] + 2.0) / 0.025)
    sc80 = np.zeros((160, 160), int)
    for yy in list(np.arange(-0.6, 0.41, 0.0125)) + list(np.arange(0.80, 1.6, 0.0125)):   # x=1.2 の壁。隙間は y 0.41〜0.80
        sc80[G80.GridNavigator.cell((1.2, yy))] = 100
    nv80 = FakeNav((0.7, 0.0, 0.0), np.zeros((0, 2)))
    nv80.score, nv80.w = sc80, (lambda p: str(tuple(np.round(p, 2))))
    fl80 = types.SimpleNamespace(nav=nv80, M=types.SimpleNamespace(gridmap=G80, find_gap=nvm.find_gap), log=logger)
    e80 = flow.Flow.seg_gap(fl80, (0.7, 0.0), (1.6, 1.2))
    check('9-80 隙間を斜めに通る直線から、その隙間 (幅 約 0.39 m、中心 y 約 0.6) を見つける',
          e80 is not None and abs(e80['C'][0] - 1.2) < 0.03 and 0.5 < e80['C'][1] < 0.7
          and 0.33 <= float(np.hypot(*(e80['B'] - e80['A']))) <= 0.45, e80 and (e80['C'], e80['A'], e80['B']))
    check('9-80-2 壁を横切る直線・壁まで届かない直線には、隙間を見つけない',
          flow.Flow.seg_gap(fl80, (0.7, 0.0), (1.6, -0.3)) is None and flow.Flow.seg_gap(fl80, (0.7, 0.0), (1.1, 0.6)) is None)
    fl80.crumbs = line((0.7, 0.0), (1.6, 1.2), 30)          # Nav2 で隙間を斜めに通った跡 (隙間は覚えていない)
    nv80.pose = [1.6, 1.2, 0.0]
    for f_ in ('crumb_route', 'straighten', 'route_gap', 'seg_gap', 'seg_clear'):
        setattr(fl80, f_, (lambda f_: lambda *a, **kw: getattr(flow.Flow, f_)(fl80, *a, **kw))(f_))
    fl80.sight_ok = lambda p, q: True
    rt80, gx80 = flow.Flow.plan_route(fl80, (0.75, 0.0), 0.10)
    check('9-80-3 通ってきた道の直線が覚えていない狭い隙間を通るなら、その隙間を覚え、道は隙間の両側の点を残して隙間を通る段で通る',
          rt80 is not None and gx80 is not None and len(getattr(fl80, 'good_gaps', [])) == 1
          and (rt80[gx80[0]][0] - 1.2) * (rt80[gx80[0] + 1][0] - 1.2) < 0,
          rt80 and [tuple(np.round(p, 2)) for p in rt80])
    nv35 = FakeNav((0.0, 0.0, 0.0), np.array([[1.5 * math.cos(a), 1.5 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 360, endpoint=False)]))   # 1.5 m 先の壁 (点がないと見えないとして回らない)
    nv35.line_clear = lambda p, half=0: True
    nv35.w = lambda p: str(p)
    fl35 = types.SimpleNamespace(nav=nv35, M=types.SimpleNamespace(N2_RING_N=16), log=logger, R=None)
    fl35.seg_clear = lambda p, q, g=None, r=0: True
    fl35.sight_ok = lambda p, q: True
    R35 = {'route': [np.array(p) for p in [(0.0, 0.0), (0.0, 0.3), (0.0, 0.6)]], 'rj': 0, 'rgap': None,
           'route_t': 0.0, 'route_T': 30.0, 'failed': set()}
    flow.Flow.follow_route(fl35, 1.0, 3, (0.0, 1.2), R35)
    w35 = nv35.pub.msg.angular.z if nv35.pub.msg is not None else 0
    check('9-71 道をたどるときは、まっすぐ行ける一番先の点へ向かう (向きが違えば、回る速さは下限以上で回る)',
          R35['rj'] == 2 and w35 >= flow.G_TURN_MIN, (R35['rj'], w35))
    # その場で回るとき、回る向きに実際に掃く所だけを見る (所有者 2027-01-02: G1 の棒の 20 cm 手前で、棒と反対へ回り、角が土台に入った)
    nvt = FakeNav((0.0, 0.0, 0.0), np.array([[0.17, 0.08]]))   # 左前 0.19 m に棒
    check('9-71-5 左前 0.19 m の棒と反対 (右) へ 30° 回ると、前の角が土台に入る', flow.turn_sweep_hits(nvt, math.radians(-30)) is True)
    check('9-71-6 同じ棒の方 (左) へ 30° 回るのは当たらない (円全体を見る turn_blocked では当たるとされる)',
          flow.turn_sweep_hits(nvt, math.radians(30)) is False and flow.turn_blocked(nvt) is True)
    # まっすぐ寄る所で、回ると角が物に当たるときは、先にまっすぐ下がる (所有者 2027-01-02。前回の走行: G3 のそばで
    # この向きをやめ、82 秒かかった)。後ろにも物があれば、この向きをやめる
    def walk_case(behind):
        wall = np.array([[0.115, yy] for yy in np.linspace(0.03, 0.40, 75)])
        if behind:
            wall = np.r_[wall, np.array([[-0.12, yy] for yy in np.linspace(-0.2, 0.2, 41)])]
        nv = FakeNav((0.0, 0.0, 0.0), np.r_[wall, ring35f])
        fl = types.SimpleNamespace(nav=nv, M=types.SimpleNamespace(N2_RING_N=16, N2_ARRIVE=0.05), log=logger,
                                   go=lambda s_, t_, why='': None)
        R = {'pts': [(0.0, -0.40)] * 16, 'cur': 12, 'walk': True, 'walk_t': 0.0, 'failed': set()}
        tt, backs, turned = 0.0, 0, False
        for _ in range(60):
            flow.Flow.walk(fl, tt, 1, (0.0, -1.5), R)
            m = nv.pub.msg
            if R['cur'] is None:
                break
            if m is not None and m.linear.x < 0:
                backs += 1
            if m is not None and m.angular.z < 0:
                turned = True
                break
            nv.move(0.1)
            tt += 0.1
        return R['cur'], backs, turned, nv.pose[0]
    ring35f = np.array([[1.5 * math.cos(a), 1.5 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 360, endpoint=False)])
    w_ok, w_bk = walk_case(False), walk_case(True)
    check('9-71-7 右へ回ると角が左前の壁に当たるときは、先にまっすぐ下がってから回る',
          w_ok[0] == 12 and w_ok[1] >= 1 and w_ok[2] and w_ok[3] < -0.005, w_ok)
    check('9-71-8 後ろにも物があれば下がらずに、この向きの点をやめる', w_bk[0] is None and w_bk[1] == 0, w_bk)
    # 道の次の点が後ろ側なら、回らずにバックで向かう (所有者 2027-01-02: G3 のタッチの後、真後ろの出発点へ回ろうとして道をやめた)
    ring35 = np.array([[1.5 * math.cos(a), 1.5 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 360, endpoint=False)])

    def back_case(pts, route):
        nv_ = FakeNav((0.0, 0.0, 0.0), pts)
        nv_.line_clear = lambda p, half=0: True
        nv_.w = lambda p: str(p)
        fl_b = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(N2_RING_N=16), log=logger, R=None)
        fl_b.seg_clear = lambda p, q, g=None, r=0: True
        fl_b.sight_ok = lambda p, q: True
        Rb = {'route': [np.array(p) for p in route], 'rj': 0, 'rgap': None, 'route_t': 0.0, 'route_T': 30.0, 'failed': set()}
        flow.Flow.follow_route(fl_b, 1.0, None, (0.0, 0.0), Rb, home=True)
        m_ = nv_.pub.msg
        return Rb, (m_.linear.x, m_.angular.z) if m_ is not None else (0.0, 0.0)
    Rb1, v1 = back_case(ring35, [(0.0, 0.0), (-0.3, -0.1), (-0.6, -0.2)])
    check('9-71-2 真後ろから 18° ずれた出発点へは、回らずにバックで向かい、向きを少し直す',
          Rb1['route'] is not None and v1[0] < -0.05 and 0 < abs(v1[1]) <= 0.4, v1)
    Rb2, v2 = back_case(np.r_[ring35, np.c_[np.full(11, -0.11), np.linspace(-0.05, 0.05, 11)]], [(0.0, 0.0), (-0.6, 0.0)])
    check('9-71-3 後ろ 11 cm に物があれば、バックせずに道をやめる', Rb2['route'] is None and v2[0] == 0.0, (Rb2['route'] is None, v2))
    Rb3, v3 = back_case(ring35, [(0.0, 0.0), (0.0, 0.6)])
    check('9-71-4 横 (90°) の点へは、これまでどおり回ってから前へ進む', Rb3['route'] is not None and v3[0] == 0.0 and v3[1] >= flow.G_TURN_MIN, v3)
    nv39 = FakeNav((0.0, 0.3, -math.pi / 2), np.zeros((0, 2)))   # G1 側 (隙間の向こう) から出発点 (0, -0.5) へ戻る
    nv39.w = lambda p: str(p)
    st39 = {}
    gap39 = {'A': np.array([-0.2, 0.0]), 'B': np.array([0.2, 0.0]), 'C': np.array([0.0, 0.0]), 'n': np.array([0.0, 1.0])}
    fl39 = types.SimpleNamespace(nav=nv39, M=types.SimpleNamespace(N2_RING_N=16), log=logger, R=None, HR={}, home_route_tried=True,
                                 go=lambda s_, t_, why='': st39.setdefault('to', s_))
    fl39.sight_ok = lambda p, q: True
    fl39.seg_clear = lambda p, q, g=None, r=0: True
    Q39 = [np.array(p) for p in [(0.0, 0.3), (0.0, 0.1), (0.0, -0.1), (0.0, -0.5)]]
    HR39 = {'route': Q39, 'rj': 0, 'rgap': (1, gap39), 'route_t': 0.0, 'route_T': 30.0, 'failed': set()}
    flow.Flow.follow_route(fl39, 1.0, None, (0.0, -0.5), HR39, home=True)
    check('9-75 出発点へは、通ってきた道の途中の隙間を、向きを合わせて通る (通った後に道を引き直す)',
          st39.get('to') == 'gap' and fl39.gap_back == 'home' and fl39.HR is None and fl39.home_route_tried is False
          and float(fl39.gp.IN[1]) < 0, (st39.get('to'), getattr(fl39, 'gap_back', None)))
    nv36 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    c36 = types.SimpleNamespace(x=1.0, y=0.1, n={1: 30})
    nv36.cam_on, nv36.cands3 = True, [c36]
    nv36.color_score = lambda c, k: None
    nv36.w = lambda p: str(p)
    fl36 = types.SimpleNamespace(nav=nv36, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={1: 'white'})),
                                 log=logger, gl={'c': c36, 't': 0.0})
    r36 = flow.Flow.glance(fl36, 1.0, 1)
    w36 = nv36.pub.msg.angular.z if nv36.pub.msg is not None else 0
    check('9-72 色を測るために向くとき、向きのずれが小さくても、回る速さは下限以上 (前は遅すぎて回らず、13 秒待った)',
          r36 and w36 >= flow.G_TURN_MIN, w36)
    # 9-72-2 向く角度が大きいときは、向き終えるまでの上限を延ばす。向き終える前の時間切れは、すぐ測り直す
    #        (所有者 2027-01-02: 前回の走行で、本物の G1 へ 143° 向く途中の 7 秒で諦め、30 秒見直さなかった)
    a72 = math.radians(143)
    c72 = types.SimpleNamespace(x=0.56 * math.cos(a72), y=0.56 * math.sin(a72), n={1: 30})
    nv72 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    nv72.cam_on, nv72.cands3 = True, [c72]
    nv72.color_score = lambda c, k: None
    nv72.w = lambda p: str(p)
    fl72 = types.SimpleNamespace(nav=nv72, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={1: 'white'})),
                                 log=logger, gl={'c': c72, 't': 0.0, 'e0': a72})
    r72a = flow.Flow.glance(fl72, 8.0, 1)                 # 前の上限 (7 秒) の後も、まだ向いている
    r72b = flow.Flow.glance(fl72, 14.0, 1)                # 延ばした上限 (3 + 143/15 + 1 ≈ 13.5 秒) の後: 時間切れ
    check('9-72-2 143° 向くときは 8 秒でも向き続け、向き終える前の時間切れは測り直す (見直し待ちにしない)',
          r72a and not r72b and id(c72) not in fl72.glanced and fl72.glance_retry.get(id(c72)) == 1,
          (r72a, r72b, fl72.glanced, fl72.glance_retry))
    fl72.gl = {'c': c72, 't': 20.0, 'e0': a72}
    flow.Flow.glance(fl72, 34.0, 1)                       # 2 回目も向き終えずに時間切れ: 見直し待ちにする
    check('9-72-3 測り直しは 1 回まで。2 回目の時間切れは、これまでどおり 30 秒見直さない',
          id(c72) in fl72.glanced and id(c72) not in fl72.glance_retry, (fl72.glanced, fl72.glance_retry))
    # 9-72-4 後のゴールの候補へ向くときも、向き終えるまでの上限を角度に合わせて延ばす (2027-01-02 水平展開)
    c74 = types.SimpleNamespace(x=0.56 * math.cos(a72), y=0.56 * math.sin(a72), n={3: 30})
    nv74 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    nv74.cands3, nv74.conf_on, nv74.conf = [c74], (lambda: True), (lambda c, k: 0.5)
    nv74.w = lambda p: str(p)
    fl74 = types.SimpleNamespace(nav=nv74, M=types.SimpleNamespace(), log=logger,
                                 side={'c': c74, 'k': 3, 't': 0.0, 'f0': 0.5, 'n0': 30, 'e0': a72})
    r74a = flow.Flow.side_look(fl74, 8.0, 1)              # 前の上限 (4 + 3 = 7 秒) の後も、まだ向いている
    r74b = flow.Flow.side_look(fl74, 16.0, 1)             # 延ばした上限 (4 + 143/15 + 1 ≈ 14.5 秒) の後
    check('9-72-4 後のゴールの候補へ 143° 向くときも、8 秒では打ち切らず、延ばした上限で打ち切る',
          r74a and not r74b and fl74.side is None, (r74a, r74b))
    # 9-76 隙間を戻るときは、入ってきた経路で、隙間の手前の中心線の上の点へ前進で戻る (所有者 2027-01-02: G1 にタッチした所から
    #      横へずれて手前の点へ行こうとして空回りし、位置が 32 cm 後ろへずれ、隙間を越えるのに 68 秒かかった)
    cr76 = [(0.5 - 0.05 * i, 0.0) for i in range(21)] + [(-0.5, 0.05 * i) for i in range(1, 9)]   # 隙間 (x=0) を -x へ通り、G1 の側へ
    nv76 = FakeNav((-0.5, 0.4, math.pi / 2), np.array([[2.0, 2.0], [-2.0, -2.0]]))   # 遠くの点だけ (見えている)
    nv76.w = lambda p: str(p)
    nv76.line_clear = lambda q, half=0.1: True
    fl76 = types.SimpleNamespace(nav=nv76, log=logger, tb=None, crumbs=cr76, seg_clear=lambda p, q, g=None, r=0: True)
    A76, B76, OUT76 = np.array([0.0, -0.2]), np.array([0.0, 0.2]), np.array([0.5, 0.0])
    t76, vs76, turned76 = 0.0, [], False
    while flow.Flow.track_back(fl76, t76, A76, B76, OUT76) and t76 < 40.0:
        m = nv76.pub.msg
        vs76.append((m.linear.x, m.linear.y))
        turned76 = turned76 or (abs(m.angular.z) > 0 and m.linear.x == 0)
        nv76.move(0.1)
        t76 += 0.1
    x76, y76, th76 = nv76.pose
    check('9-76 G1 の側から、入ってきた経路の手前の点 (中心から 30 cm、中心線の上) へ、回って前進だけで戻る',
          abs(x76 + 0.30) < 0.05 and abs(y76) < 0.05 and all(abs(vy) < 1e-9 and vx >= 0 for vx, vy in vs76) and turned76
          and t76 < 20.0, (round(x76, 3), round(y76, 3), round(th76, 2), round(t76, 1)))   # 向きは隙間の前で回って合わせる
    fl76b = types.SimpleNamespace(nav=nv76, log=logger, tb=None, crumbs=[(-0.5, 0.4), (-0.5, 0.3)],
                                  seg_clear=lambda p, q, g=None, r=0: True)
    check('9-76-2 入ってきた経路に中心線の上の点がなければ、これまでどおり隙間の前で合わせる',
          flow.Flow.track_back(fl76b, 0.0, A76, B76, OUT76) is False and fl76b.tb is False)
    # 9-77 Nav2 で見に行く所へ向かっている間は、色を測るために向く動きで Nav2 を取り消さない (所有者 2027-01-02)
    nv77 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    c77 = types.SimpleNamespace(x=0.8, y=0.0, n={1: 30})
    nv77.cam_on, nv77.cands3 = True, [c77]
    nv77.color_score = lambda c, k: None
    nv77.conf_on = lambda: False
    nv77.n2_active = lambda: True
    cancel77 = []
    nv77.n2_cancel = lambda: cancel77.append(1)
    fl77 = types.SimpleNamespace(nav=nv77, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={1: 'white'})),
                                 log=logger, gl=None, view=(1.0, 1.0), sight_ok=lambda p, q: True)
    r77 = flow.Flow.glance(fl77, 1.0, 1)
    check('9-77 Nav2 で向かっている間は、色を測るために向かない (Nav2 を取り消さない)',
          r77 is False and not cancel77 and fl77.view == (1.0, 1.0), (r77, cancel77, fl77.view))
    # 9-78 通ってきた道で戻れないとき、出発点が近く間に物がなければ、Nav2 を使わずにまっすぐ寄る。後ろならバックで (所有者 2027-01-02)
    nv78 = FakeNav((0.0, 0.0, 0.0), np.array([[2.0, 2.0], [-2.0, -2.0]]))
    fl78 = types.SimpleNamespace(nav=nv78, log=logger, home_direct={'t': 0.0, 'T': 10.0})
    r78a = flow.Flow.home_go_direct(fl78, 1.0, -0.40, -0.05)             # 出発点は後ろ 40 cm
    m78a = (nv78.pub.msg.linear.x, nv78.pub.msg.linear.y)
    r78b = flow.Flow.home_go_direct(fl78, 1.1, 0.40, 0.02)               # 前 40 cm
    m78b = (nv78.pub.msg.linear.x, nv78.pub.msg.linear.y)
    r78c = flow.Flow.home_go_direct(fl78, 1.2, 0.0, 0.40)                # 真横: 先に回る
    m78c = (nv78.pub.msg.linear.x, nv78.pub.msg.angular.z)
    r78d = flow.Flow.home_go_direct(fl78, 20.0, 0.40, 0.0)               # 時間切れ: Nav2 に任せる
    check('9-78 出発点へまっすぐ寄る: 後ろならバック、前なら前進、横なら先に回る。時間切れならやめる',
          r78a and m78a[0] < 0 and m78a[1] == 0.0 and r78b and m78b[0] > 0 and r78c and m78c[0] == 0.0 and m78c[1] > 0
          and r78d is False and fl78.home_direct is None, (m78a, m78b, m78c, r78d))
    # 9-79 通ってきた道を組めない理由を残す (所有者 2027-01-02: 前回の走行で、理由が分からなかった)
    nv79 = FakeNav((0.0, 0.0, 0.0), np.zeros((0, 2)))
    fl79 = types.SimpleNamespace(nav=nv79, crumbs=[(1.0, 1.0), (1.05, 1.0), (1.1, 1.0)])
    r79 = flow.Flow.crumb_route(fl79, (1.1, 1.0), reach=0.1)
    check('9-79 ロボットのそばに通った所がないときは、その理由を残す',
          r79 is None and 'そばに通った所がない' in (getattr(fl79, 'route_why', '') or ''), getattr(fl79, 'route_why', None))
    # 9-80 確度 80% 以上で覚えた候補は、確定として印を付ける (壁の判定をしない。所有者 2027-01-02)
    c80 = types.SimpleNamespace(n={3: 300}, x=0.43, y=0.57)
    c60 = types.SimpleNamespace(n={3: 300}, x=-0.8, y=0.0)
    cf80 = {id(c80): 0.90, id(c60): 0.60}
    nv80 = types.SimpleNamespace(conf_on=lambda: True, stage=0, touched=set(), cands3=[c80, c60], conf=lambda c, k: cf80[id(c)],
                                 cam_on=True, color_state=lambda c, k: 'ok', pose=(0.0, 0.0, 0.0), w=lambda p: str(p))
    fl80 = types.SimpleNamespace(nav=nv80, log=logger,
                                 M=types.SimpleNamespace(GOALS=[3], markers=types.SimpleNamespace(GOAL_COLORS={3: 'black'})))
    flow.Flow.note_sure(fl80)
    check('9-80 確度 90% で覚えた候補に確定の印が付き、60% の候補には付かない',
          getattr(c80, 'confirmed', False) is True and not getattr(c60, 'confirmed', False), (vars(c80), vars(c60)))
    # 25. 見えた回数が少ない候補では決めない (2026-12-31: 1 本に 31 回・白 0.44 の物を確度 70% で G1 に決めた)
    def dec(n1):
        c = types.SimpleNamespace(n={1: n1})
        nv_ = types.SimpleNamespace(by_kind={1: c}, conf_on=lambda: True, conf=lambda cc, k: 0.70,
                                    color_state=lambda cc, k: 'ok', cam_on=True)
        fl = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={1: 'white'})),
                                   dominant=lambda k: None, log=logger)
        return flow.Flow.decided(fl, 1) is c
    check('9-55 確度 70%・色が合っても、1 本に 31 回では決めない。50 回なら決める', not dec(31) and dec(50))
    # 26. 向かっている候補より、ずっと確かな候補が現れたら替える (2026-12-31: 70% の物へ向かい続け、97% の本物の G1 にタッチしなかった)
    def sw(f_other, n_other, st='ok'):
        tc = types.SimpleNamespace(n={1: 31})
        oc = types.SimpleNamespace(n={1: n_other})
        fs = {id(tc): 0.70, id(oc): f_other}
        nv_ = types.SimpleNamespace(cands3=[tc, oc], conf_on=lambda: True, conf=lambda c, k: fs[id(c)], cam_on=True,
                                    color_state=lambda c, k: st)
        fl = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(markers=types.SimpleNamespace(GOAL_COLORS={1: 'white'})))
        return flow.Flow.better_than(fl, tc, 1) is oc
    check('9-56 97%・467 回・色が合う候補が現れたら替える。80% や、30 回や、色が合わない候補には替えない',
          sw(0.97, 467) and not sw(0.80, 467) and not sw(0.97, 30) and not sw(0.97, 467, 'unknown'))
    # 27. 出発点へ戻るとき: 近い物から離れてから頼み直す・景色が合わず遠ければ近づき直す (2026-12-31: 壁際で Nav2 が道を引けず、
    # 27・33 cm 離れて景色が合わないまま止まった)
    nv27 = FakeNav((0.0, 0.0, 0.0), np.array([[0.0, 0.12]]))
    fl27 = types.SimpleNamespace(nav=nv27, log=logger, esc=None)
    ok27 = flow.Flow.away_from_near(fl27, 5.0)
    check('9-57 左 12 cm の物から、右へ離れる', ok27 and np.allclose(fl27.esc['d'], [0.0, -1.0]), fl27.esc)
    nv27b = FakeNav((0.0, 0.0, 0.0), np.array([[0.5, 0.5]]))
    check('9-58 近い物がなければ、離れない', not flow.Flow.away_from_near(types.SimpleNamespace(nav=nv27b, log=logger, esc=None), 5.0))

    def rescan(err, n=0, t=50.0):
        ended = []
        fl = types.SimpleNamespace(nav=nv27b, log=logger, home_t0=0.0, home_err=lambda: (err[0], err[1], 0.1), fine_t=50.0,
                                   home_sent=True, home_fails=3, home_rescan=n,
                                   sh=types.SimpleNamespace(step=lambda t: False, best=(err[0], err[1], 0.1), est=None))
        fl.end_home = lambda t, why='': ended.append(why)
        flow.Flow.s_home(fl, t, None)
        return not ended and fl.fine_t is None and fl.home_sent is False
    check('9-59 景色が合わず 43 cm 離れていれば、Nav2 で近づき直す。2 回まで。5 cm なら終える。時間が残り 30 秒を切れば終える',
          rescan((0.27, 0.335)) and not rescan((0.27, 0.335), n=2) and not rescan((0.03, 0.04))
          and not rescan((0.27, 0.335), t=flow.HOME_T - 20.0))
    # 29. 出発点へ: 続けて断られたら数えず、下がってから頼み直す (今回の走行: 棒のすぐ前から戻り始め、5 回を 1.5 秒で使い切った)
    def home_fail(times):
        ended = []
        nv_ = FakeNav((0.0, 0.0, 0.0), np.array([[0.12, 0.02]]))
        nv_.n2_state, nv_.n2_active, nv_.n2_cancel = 'failed', (lambda: False), (lambda: None)
        fl = types.SimpleNamespace(nav=nv_, log=logger, esc=None, home_t0=0.0, home_err=lambda: (-0.78, 0.12, 2.4),
                                   fine_t=None, home_sent=True, home_fails=0, home_map=(0.0, 0.0, 0.0), HR=None,
                                   home_route_tried=True, home_route_n=4, home_gap_checked=True, M=types.SimpleNamespace(
                                       nav_base=types.SimpleNamespace(rear_blocked=lambda nav: False)))
        fl.end_home = lambda t, why='': ended.append(why)
        fl.stalled = lambda t: False
        fl.find_gap = lambda *a: None
        fl.map_to_prog = lambda p: p
        fl.away_from_near = lambda t: flow.Flow.away_from_near(fl, t)
        for tt in times:
            fl.home_sent, fl.home_back_t = True, None
            nv_.n2_state = 'failed'
            flow.Flow.s_home(fl, tt, None)
        return fl.home_fails, ended
    hf = home_fail([10.0 + 0.3 * i for i in range(8)])
    check('9-78 0.3 秒ごとに 8 回断られても、1 回と数え、あきらめない', hf == (1, []), hf)
    hf2 = home_fail([10.0 + 4.0 * i for i in range(5)])
    check('9-78-2 4 秒ごとに 5 回断られたら、5 回と数えて、あきらめる (時間をかけた頼み直しの数は変えない)', hf2[0] == 5 and len(hf2[1]) == 1, hf2)
    # 28. 後のゴールの候補が見えていれば、向いて止まって確度を稼ぐ (所有者 2026-12-31: G1 のそばで G3 も見えていたはず)
    def side(d, conf3=0.27, cands=None):
        c3 = types.SimpleNamespace(x=d, y=0.0, n={3: 48})
        cs = cands or [c3]
        nv_ = FakeNav((0.0, 0.0, 0.0), np.array([[1.5 * math.cos(a), 1.5 * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 360, endpoint=False)]))   # 1.5 m 先の壁 (点がないと見えないとして回らない)
        nv_.cands3, nv_.stage, nv_.touched = cs, 0, {}
        nv_.conf_on = lambda: True
        nv_.conf = lambda c, k: conf3 if (c is c3 and k == 3) else 0.0
        nv_.w = lambda p: str(p)
        fl = types.SimpleNamespace(nav=nv_, M=types.SimpleNamespace(GOALS=(1, 2, 3)), log=logger, view=None)
        fl.sight_ok = lambda p, q: True
        orig = flow.base_block
        flow.base_block = lambda nav, gp=None: None
        try:
            r0 = flow.Flow.side_look(fl, 1.0, 1)
            r1 = flow.Flow.side_look(fl, 1.1, 1)            # 向いている (向きの差 0): 見続ける
            r2 = flow.Flow.side_look(fl, 1.1 + flow.SIDE_T + 0.2, 1)
        finally:
            flow.base_block = orig
        return r0, r1, r2
    check('9-60 0.8 m 先・確度 27% の G3 の候補は、向いて止まり、SIDE_T 秒で終える', side(0.8) == (True, True, False), side(0.8))
    check('9-61 2 m 先や、確度 80% の候補は見ない', side(2.0)[0] is False and side(0.8, conf3=0.80)[0] is False)
    # 29. 出発点で向きを合わせるとき、行き過ぎて振れ続けない (2027-01-01 今回の走行: 0.18 rad/s で回り続け、右 5°・左 6° の
    # 間を 45 秒行ったり来たりした)。地図の位置は 0.5 秒遅れ、eff の割合しか回らない (空回り)
    def turn_run(e0_deg, eff, lag=5, scan=False):
        nv_ = FakeNav((0.0, 0.0, math.radians(e0_deg)), np.zeros((0, 2)))
        ob = types.SimpleNamespace()
        hist, flips, last, t_ok = [], 0, None, None
        for i in range(300):
            t = i * 0.1
            hist.append(nv_.pose[2])
            e = -(hist[-lag] if len(hist) >= lag else hist[0])  # 遅れた向きで測る
            if abs(e) <= math.radians(0.5) and ob.__dict__.get('turn_p') is None:
                flow.send_xy(nv_, 0.0, 0.0)
                t_ok = t if t_ok is None else t_ok
                if t - t_ok >= 1.0:
                    return t, flips
            else:
                t_ok = None
                if scan:                                    # 景色に合わせる段: ずれによらず 0.5 秒までずつ
                    flow.turn_to(ob, nv_, e, t, math.radians(0.5), math.inf, 0.5)
                else:
                    flow.turn_to(ob, nv_, e, t, math.radians(0.5))
            m = nv_.pub.msg
            w = m.angular.z * eff if m is not None else 0.0
            sg = math.copysign(1.0, w) if abs(w) > 1e-6 else None
            if sg is not None and last is not None and sg != last:
                flips += 1
            last = sg if sg is not None else last
            nv_.pose[2] = flow.wrap(nv_.pose[2] + w * 0.1)
        return None, flips
    for e0, eff in ((4.0, 1.0), (-2.0, 1.0), (6.0, 0.5), (1.0, 0.3)):
        tr_, fl_ = turn_run(e0, eff)
        check(f'9-87 向き {e0:+.0f}° から（回る割合 {eff:.0%}、位置は 0.5 秒遅れ）、0.5° に 20 秒で合い、向きを変えて回るのは 2 回まで',
              tr_ is not None and tr_ <= 20.0 and fl_ <= 2, (tr_, fl_))
    for e0, eff in ((15.0, 1.0), (-15.0, 0.6), (4.0, 0.4)):
        tr_, fl_ = turn_run(e0, eff, lag=1, scan=True)
        check(f'9-87-2 景色に合わせる段: 向き {e0:+.0f}° から（回る割合 {eff:.0%}）、0.5° に 25 秒で合い、向きを変えて回るのは 2 回まで',
              tr_ is not None and tr_ <= 25.0 and fl_ <= 2, (tr_, fl_))
    # 30. 戻ったとき、ジャイロの向きと LiDAR の向きが 5° 以上違えば知らせる (所有者 2027-01-01: ログは +0.3°、実物は 1 時)
    def imu_logs(g_deg, scan_deg, imu=True):
        out = []
        nv_ = types.SimpleNamespace(imu_turn=lambda m: (math.radians(g_deg), 300.0) if imu else None)
        fl = types.SimpleNamespace(nav=nv_, imu0={'bias': 0.001}, scan_th=math.radians(scan_deg),
                                   log=lambda tag, x: out.append(x))
        flow.Flow.imu_check(fl, math.radians(scan_deg))
        return out
    check('9-88 ジャイロ -30°・景色 +0.4° なら注意を出す', any('[注意]' in x for x in imu_logs(-30.0, 0.4)), imu_logs(-30.0, 0.4))
    check('9-88-2 ジャイロ +1.0°・景色 +0.4° なら注意を出さず、向きの変化を書く',
          not any('[注意]' in x for x in imu_logs(1.0, 0.4)) and any('ジャイロで見た' in x for x in imu_logs(1.0, 0.4)))
    check('9-88-3 ジャイロが来なければ、比べられないと書く', any('読めない' in x for x in imu_logs(0.0, 0.0, imu=False)))
    print(f'{CHECKS[0]} checks, {len(FAILS)} failures')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
