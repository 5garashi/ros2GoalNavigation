#!/usr/bin/env python3
# ファイル名 / File: missions/goals/test_classify.py
# 概要 / Description: 目印の候補の本数の数え方と、ゴールの決め方・タッチ前の確かめを、Gazebo もロボットも使わずに確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-27
# 版 / Version: 1.13.0
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内、ROS 2 の環境を読み込んで / in Ubuntu with ROS 2 sourced):
#   python3 missions/goals/test_classify.py
# 実機の走行 (2026-12-27、real3goals-20261227c) で起きた場面を、同じ順の観測で再現する。
# ノードは作らない (rclpy.init を呼ばない)。地図の輪の確かめ (ring_clear) は、常に「壁なし」とする。
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import navigator as nv  # noqa: E402

failures = []


def check(name, ok, detail=''):
    print(('OK   ' if ok else 'FAIL ') + name + (f'  ({detail})' if detail and not ok else ''))
    if not ok:
        failures.append(name)


def make():
    """A GoalsNavigator without a ROS node: only what classify() and checked() use."""
    g = object.__new__(nv.GoalsNavigator)
    g.cands3, g.by_kind, g.warned, g.view_ok = [], {}, set(), set()
    g.touched, g.missing, g.unreachable = {}, {}, {}
    g.stage, g.view_pt, g.view_side, g.view_since = 0, None, 0, None
    g.lines = []
    g.log = lambda tag, text, echo=True: g.lines.append((tag, text))
    g.w = lambda p: f'({p[0]:.2f}, {p[1]:.2f})'
    g.ring_clear = lambda c: True
    g.now = lambda: 0.0
    g.el = lambda: 0.0
    g.begin_stage = lambda t: None
    g.path = []
    g.pose = (0.0, 0.0, 0.0)
    g.rejected, g.stalls, g.nopath_reset, g.nopath_since = set(), {}, set(), None
    g.beeper = None
    g.scan = None
    g.depth = None
    g.cam_on, g.cam_img, g.cam_t, g.cam_K = False, None, None, None
    g.cam = {'x': 0.061, 'y': 0.0, 'z': 0.102}
    return g


def camera_view(g, poles_color, bg=(120, 110, 100)):
    """Give g a 640 x 480 bgr8 image (robot at the origin facing +x) with each pole (x, y, (b, g, r)) drawn."""
    fx = fy = 587.6
    cx, cy = 320.0, 240.0
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = bg
    for x, y, col in poles_color:
        fwd = x - g.cam['x']
        u = cx - fx * y / fwd
        half = fx * 0.010 / fwd
        v0 = int(cy + fy * (g.cam['z'] - 0.178) / fwd)
        v1 = int(cy + fy * (g.cam['z'] - 0.0) / fwd)
        img[max(0, v0):min(480, v1), int(u - half):int(u + half) + 1] = col
    g.cam_on, g.cam_img, g.cam_t, g.cam_K = True, (img, 'bgr8'), 0.0, (fx, fy, cx, cy)


WHITE, BLACK, BROWN = (240, 240, 240), (20, 20, 20), (40, 70, 120)


def see(g, c, count, times):
    for _ in range(times):
        c.observe(c.x, c.y, count)
    g.classify()


nv.GOALS, nv.KNOWN, nv.NAV = (1, 2, 3), False, 'gridmap'

# 1. 本物の G2 (2 本) が、たまたま 1 回 3 本に見えても、G2 と決める
#    (直す前: 一番多い本数 3 が確定せず、G2 にも G3 にも決まらないまま、G2 を「無い」と判断した)
g = make()
c = nv.Cand(1.0, 0.0, 2)
g.cands3.append(c)
see(g, c, 2, 2)
check('2 poles seen 3 times -> G2', g.by_kind.get(2) is c)
see(g, c, 3, 1)
check('one 3-pole sighting does not undo G2', g.by_kind.get(2) is c and c.kind == 2)
see(g, c, 3, 2)
check('3 poles seen 3 times -> relabelled G3', g.by_kind.get(3) is c and 2 not in g.by_kind)

# 2. 先に G2 と思った目印が G3 と分かったら、「別の場所にも G2 らしい目印」とした本物の G2 を G2 にする
#    (実機のログ: 18.0 秒に注意、46.7 秒に見直し、48.7 秒に G2 を欠落とした)
g = make()
front = nv.Cand(-0.50, 0.03, 2)
real_g2 = nv.Cand(-1.67, 0.03, 2)
g.cands3 += [front, real_g2]
see(g, front, 2, 2)
check('front marker taken as G2 first', g.by_kind.get(2) is front)
see(g, real_g2, 2, 2)
see(g, real_g2, 3, 1)                       # 本物の G2 が、ほかの棒と並んで 1 回だけ 3 本に見えた
check('real G2 kept unlabelled while the front marker is G2', real_g2.kind is None
      and any(t == '注意' for t, _ in g.lines))
see(g, front, 3, 3)
check('front marker becomes G3 and the real G2 becomes G2',
      g.by_kind.get(3) is front and g.by_kind.get(2) is real_g2, f'by_kind={ {k: (v.x, v.y) for k, v in g.by_kind.items()} }')

# 3. 1 本の目印が 2 本に見えたのが 3 回未満なら、G1 のまま。ログには数えた本数 1 と回数を書く
#    (直す前: 「2 本と確かめました」と書いたうえで G1 としてタッチした)
g = make()
d = nv.Cand(-2.12, -0.32, 1)
g.cands3.append(d)
see(g, d, 1, 4)
check('1 pole seen 5 times -> G1', g.by_kind.get(1) is d)
see(g, d, 2, 2)
d.views = [0.0, math.radians(40)]
g.end_view = lambda: None
ok = g.checked(1, 0.0)
text = ' '.join(t for _, t in g.lines)
check('checked(G1) passes and logs 1 pole with the counts', ok and ('1 本' in text or '1 pole' in text)
      and ('2:2' in text), text[-200:])

# 4. 2 本に 3 回見えたら、G1 ではないとしてタッチしない
g = make()
d = nv.Cand(-2.12, -0.32, 1)
g.cands3.append(d)
see(g, d, 1, 4)
see(g, d, 2, 3)
d.views = [0.0, math.radians(40)]
g.end_view = lambda: None
check('1-pole marker confirmed as 2 poles is not touched as G1',
      g.by_kind.get(1) is not d and g.by_kind.get(2) is d)

# 5. 欠落と判断したとき、その本数に見えて使わなかった候補を理由つきで書く
g = make()
e = nv.Cand(0.5, 0.5, 2)
g.cands3.append(e)
e.observe(e.x, e.y, 3)
g.stage = 1
g.skip(2, 'test')
check('skip() lists the unused G2 candidate', any(t == '候補' for t, _ in g.lines), str(g.lines))

# 6. 先に G1 とした物に近づけず、地図を 2 回作り直したら、別の場所にも見えていた G1 の候補に繰り上げる
#    (実機 2026-12-27 run d: 棒ではない物を G1 とし、その手前の G2 に近寄れず、300 秒で時間切れ)
g = make()
decoy = nv.Cand(-2.18, -0.05, 1)
real_g1 = nv.Cand(-1.30, -0.31, 1)
g.cands3 += [decoy, real_g1]
see(g, decoy, 1, 4)
see(g, real_g1, 1, 4)
check('decoy taken as G1 first, real G1 kept as another candidate', g.by_kind.get(1) is decoy and real_g1.kind is None)
g.note_stall()
check('one map rebuild: still the first candidate', g.by_kind.get(1) is decoy)
g.note_stall()
check('two map rebuilds: the next candidate is promoted to G1',
      g.by_kind.get(1) is real_g1 and any(t == '繰り上げ' for t, _ in g.lines), str(g.lines[-3:]))
see(g, decoy, 1, 5)
check('the rejected candidate is never used again', g.by_kind.get(1) is real_g1 and decoy.kind == -1)

# 7. 行けないと判断したとき、ほかの候補があれば飛ばさずに繰り上げる。無ければ、これまでどおり飛ばす
g = make()
a, b = nv.Cand(1.0, 1.0, 2), nv.Cand(3.0, 1.0, 2)
g.cands3 += [a, b]
see(g, a, 2, 3)
see(g, b, 2, 3)
g.stage = 1
g.known = lambda k: (g.by_kind[k].x, g.by_kind[k].y) if k in g.by_kind else None
g.give_up(2, 'test')
check('give_up with another candidate promotes it and keeps the turn',
      g.by_kind.get(2) is b and g.stage == 1 and 2 not in g.unreachable)
g.give_up(2, 'test')
check('give_up with no other candidate skips the goal', g.stage == 2 and 2 in g.unreachable)

# 8. カメラで色を確かめる (--colors white,white,black)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
pole = nv.Cand(0.8, 0.1, 1)
g.cands3.append(pole)
camera_view(g, [(0.8, 0.1, WHITE)])
for _ in range(3):
    g.look_color(pole, [(0.8, 0.1)])
check('white pole seen white 3 times -> colour ok for G1', g.color_state(pole, 1) == 'ok', (pole.looks, pole.seen_col))
see(g, pole, 1, 4)
check('white single pole becomes G1', g.by_kind.get(1) is pole)

g = make()
leg = nv.Cand(0.8, -0.2, 1)
g.cands3.append(leg)
camera_view(g, [(0.8, -0.2, BROWN)])
for _ in range(3):
    g.look_color(leg, [(0.8, -0.2)])
see(g, leg, 1, 4)
check('brown furniture leg is not taken as G1 (colour differs)', g.color_state(leg, 1) == 'bad' and 1 not in g.by_kind,
      (leg.looks, leg.seen_col))

# 8-2. G1 と決めた後に色が違うと分かったら外し、次の候補を G1 にする
g = make()
first = nv.Cand(1.0, 0.0, 1)
second = nv.Cand(0.8, 0.3, 1)
g.cands3 += [first, second]
see(g, first, 1, 4)
see(g, second, 1, 4)
check('first candidate taken as G1 before any camera view', g.by_kind.get(1) is first)
camera_view(g, [(1.0, 0.0, BROWN), (0.8, 0.3, WHITE)])
for _ in range(3):
    g.look_color(first, [(1.0, 0.0)])
    g.look_color(second, [(0.8, 0.3)])
g.classify()
check('wrong colour: the label moves to the white candidate', g.by_kind.get(1) is second and first.kind is None,
      str(g.lines[-2:]))

# 8-3. 黒い G3 の 1 本が隠れて 2 本に見えても、白い G2 とはしない
g = make()
g3 = nv.Cand(1.0, 0.0, 2)
g.cands3.append(g3)
camera_view(g, [(1.0, 0.05, BLACK), (1.0, -0.05, BLACK)])
for _ in range(3):
    g.look_color(g3, [(1.0, 0.05), (1.0, -0.05)])
see(g, g3, 2, 3)
check('black marker seen as 2 poles is not taken as the white G2', 2 not in g.by_kind, (g3.looks, g3.seen_col))
see(g, g3, 3, 3)
check('then seen as 3 poles -> G3 (black)', g.by_kind.get(3) is g3)

# 8-4. 写っていない (横・後ろ) ときは数えない
g = make()
side = nv.Cand(0.0, 1.0, 1)
camera_view(g, [])
g.look_color(side, [(0.0, 1.0)])
g.look_color(side, [(-1.0, 0.0)])
check('poles outside the camera view are not counted', side.looks == 0)

# 8-5. 手前のものに隠れた棒は、色を数えない (実機 2026-12-27: 手前の黒い棒の色を、奥の白い棒の色として測った)
class Scan:
    def __init__(self, near):
        self.angle_min, self.angle_increment, self.range_min = 0.0, 2 * math.pi / 400, 0.1
        self.ranges = [float('inf')] * 400
        for i in range(-3, 4):
            self.ranges[i % 400] = near


g = make()
far = nv.Cand(1.2, 0.0, 1)
camera_view(g, [(1.2, 0.0, WHITE), (0.25, 0.0, BLACK)])
g.scan = Scan(0.25 - nv.nav_base.SCAN_X)
for _ in range(3):
    g.look_color(far, [(1.2, 0.0)])
check('a pole hidden behind a nearer black pole is not counted', far.looks == 0, (far.looks, far.seen_col))
g.scan = Scan(1.2 - nv.nav_base.SCAN_X)
camera_view(g, [(1.2, 0.0, WHITE)])
g.look_color(far, [(1.2, 0.0)])
check('the same pole in clear view is counted', far.looks == 1 and far.seen_col.get('white') == 1, (far.looks, far.seen_col))

# 8-6. 速く回っている間は数えない。画像を撮った時の向きで写す (実機 2026-12-27: 約 1 rad/s で回りながら測り、白を白と見なかった)
g = make()
g.scan = None
white = nv.Cand(1.0, 0.0, 1)
camera_view(g, [(1.0, 0.0, WHITE)])
g.pose_hist = [(9.0, 0.0, 0.0, -0.4), (10.0, 0.0, 0.0, 0.0), (10.3, 0.0, 0.0, 0.3)]
g.pose = (0.0, 0.0, 0.3)
g.cam_stamp = 10.0
g.look_color(white, [(1.0, 0.0)])
check('turning at 0.4 rad/s when the picture was taken: not counted', white.looks == 0, (white.looks, white.seen_col))
g.pose_hist = [(9.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, 0.0), (10.3, 0.0, 0.0, 0.3)]
g.look_color(white, [(1.0, 0.0)])
check('still when the picture was taken, turned since: the pose at the picture time is used', white.looks == 1 and white.seen_col.get('white') == 1,
      (white.looks, white.seen_col))

# 8-7. 色の合う候補を、先に見つけた色の確かめていない候補より先に G1 にする
g = make()
far = nv.Cand(2.9, 0.0, 1)
near = nv.Cand(0.8, 0.2, 1)
g.cands3 += [far, near]
camera_view(g, [(0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(near, [(0.8, 0.2)])
for _ in range(5):
    far.observe(far.x, far.y, 1)
    near.observe(near.x, near.y, 1)
g.classify()
check('a candidate seen in the right colour becomes G1 before an unchecked one found earlier', g.by_kind.get(1) is near,
      str(g.lines[-2:]))

# 8-8. G2 を探すとき、白く見えた 1 本の候補を、棒が隠れた白い G2 かもしれないとして見直しに行く (所有者の案 2026-12-27)
g = make()
g.rc_done = set()
g1 = nv.Cand(-1.0, 1.0, 1)
g.cands3.append(g1)
see(g, g1, 1, 5)
lone = nv.Cand(0.8, 0.2, 1)
leg = nv.Cand(0.6, -0.3, 1)
g.cands3 += [lone, leg]
camera_view(g, [(0.8, 0.2, WHITE), (0.6, -0.3, BROWN)])
for _ in range(3):
    g.look_color(lone, [(0.8, 0.2)])
    g.look_color(leg, [(0.6, -0.3)])
see(g, lone, 1, 4)
check('G2 search: G1 is elsewhere, and the white single pole is picked to count again', g.by_kind.get(1) is g1 and g.pick_recount(2) is lone, (lone.kind, lone.seen_col))
g.rc_done.add(id(lone))
check('G2 search: the brown leg is not picked, nor the one already rechecked', g.pick_recount(2) is None)

# 8-9. 写る位置が 1.5 cm (約 11 画素) ずれても、帯を動かして棒の色を測る (実機 2026-12-27: 走りながら 1〜2° ずれた)
g = make()
off = nv.Cand(0.8, 0.0, 1)
camera_view(g, [(0.8, 0.015, WHITE)])
g.look_color(off, [(0.8, 0.0)])
check('a white pole drawn 1.5 cm to the side is still measured white', off.seen_col.get('white') == 1, (off.looks, off.seen_col))
near = nv.Cand(0.28, 0.0, 1)
camera_view(g, [(0.28, 0.0, WHITE)])
g.look_color(near, [(0.28, 0.0)])
check('a pole closer than CAM_RANGE is not counted', near.looks == 0, (near.looks, near.seen_col))

# 8-10. 深さの画像で、棒と横の背景を分ける (実機 2026-12-27: 白い棒の横の暗い背景を「黒」と測った)
def scene(g, pole_y, pole_col, pole_depth, bg_col, bg_depth, x=0.6):
    """A pole at (x, pole_y) and, right beside it in the picture, a background strip of another colour."""
    camera_view(g, [(x, pole_y + 0.02, bg_col), (x, pole_y, pole_col)], bg=(120, 110, 100))
    img = g.cam_img[0]
    dep = np.full(img.shape[:2], bg_depth, np.float32)
    fwd = x - g.cam['x']
    u = 320.0 - 587.6 * pole_y / fwd
    half = 587.6 * 0.010 / fwd
    dep[:, int(u - half):int(u + half) + 1] = pole_depth
    g.depth = (dep, 10.0)
    g.cam_stamp = 10.0


g = make()
g.depth = None
w2 = nv.Cand(0.6, 0.0, 1)
scene(g, 0.0, WHITE, 0.6 - 0.061, BLACK, 0.0)
g.look_color(w2, [(0.6, 0.0)])
check('depth: white pole beside a dark background is measured white', w2.seen_col.get('white') == 1, (w2.looks, w2.seen_col))
b2 = nv.Cand(0.6, 0.0, 1)
scene(g, 0.0, BLACK, 0.0, WHITE, 2.0)
g.look_color(b2, [(0.6, 0.0)])
check('depth: black pole beside a far white wall is measured black', b2.seen_col.get('black') == 1, (b2.looks, b2.seen_col))

# 8-11. 箱のそばの白い G2 (壁の輪の確かめで落ちる) も、カメラで白と確かめれば G2 にする。黒は今までどおり
g = make()
box_side = nv.Cand(0.8, 0.0, 2)
g.cands3.append(box_side)
g.ring_clear = lambda c: False
camera_view(g, [(0.8, 0.05, WHITE), (0.8, -0.05, WHITE)])
for _ in range(3):
    g.look_color(box_side, [(0.8, 0.05), (0.8, -0.05)])
see(g, box_side, 2, 4)
check('white G2 beside a box (ring check fails) is taken as G2 once the camera sees white', g.by_kind.get(2) is box_side,
      (box_side.looks, box_side.seen_col))
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g3b = nv.Cand(0.8, 0.0, 3)
g.cands3.append(g3b)
g.ring_clear = lambda c: False
camera_view(g, [(0.8, 0.1, BLACK), (0.8, 0.0, BLACK), (0.8, -0.1, BLACK)])
for _ in range(3):
    g.look_color(g3b, [(0.8, 0.1), (0.8, 0.0), (0.8, -0.1)])
see(g, g3b, 3, 4)
check('black G3 beside a wall is still not taken (black is not vouched by colour)', 3 not in g.by_kind)
nv.markers.set_colors(nv.markers.DEFAULT_COLORS)

print(f"15 scenarios, failures: {len(failures)}")
sys.exit(1 if failures else 0)
