#!/usr/bin/env python3
# ファイル名 / File: missions/goals/test_classify.py
# 概要 / Description: 目印の候補の本数の数え方と、ゴールの決め方・タッチ前の確かめを、Gazebo もロボットも使わずに確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-27
# 版 / Version: 1.14.0
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内、ROS 2 の環境を読み込んで / in Ubuntu with ROS 2 sourced):
#   python3 missions/goals/test_classify.py
# 実機の走行 (2026-12-27、real3goals-20261227c) で起きた場面を、同じ順の観測で再現する。
# ノードは作らない (rclpy.init を呼ばない)。地図の輪の確かめ (ring_clear) は、常に「壁なし」とする。
import io
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import navigator as nv  # noqa: E402
nv.CONF_MODE = False   # 今までの決まりのテスト。確度で決めるテストは 8-71 で CONF_MODE = True にする

failures = []


def check(name, ok, detail=''):
    print(('OK   ' if ok else 'FAIL ') + name + (f'  ({detail})' if detail and not ok else ''))
    if not ok:
        failures.append(name)


def make():
    """A GoalsNavigator without a ROS node: only what classify() and checked() use."""
    g = object.__new__(nv.GoalsNavigator)
    g.cands3, g.by_kind, g.warned, g.view_ok = [], {}, set(), set()
    g.fallback = set()
    g.sv_queue, g.sv_since, g.sv_done, g.sv_tries = None, None, set(), {}
    g.sv_used, g.sv_last = {}, None
    g.hunt_used, g.hunt_last, g.hunting = {}, None, False
    g.ring_off = set()
    g.rc_done, g.rc_often = set(), {}
    g.peek_pt, g.peek_since, g.peek_at, g.peek_np, g.peek_n = None, None, None, None, {}
    g.behind_wall = set()
    g.narrow, g.stalls = set(), {}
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
    g.loose_keep = set()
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

# 6. 先に G1 とした物に近づけず、地図を 1 回作り直したら (3.8.0 で 2 回から 1 回)、別の場所にも見えていた G1 の候補に繰り上げる
#    (実機 2026-12-27 run d: 棒ではない物を G1 とし、その手前の G2 に近寄れず、300 秒で時間切れ)
g = make()
decoy = nv.Cand(-2.18, -0.05, 1)
real_g1 = nv.Cand(-1.30, -0.31, 1)
g.cands3 += [decoy, real_g1]
see(g, decoy, 1, 4)
see(g, real_g1, 1, 4)
check('decoy taken as G1 first, real G1 kept as another candidate', g.by_kind.get(1) is decoy and real_g1.kind is None)
g.kind_since = {}                                          # G1 に選んでから十分に時間が経った
g.note_stall()
check('one map rebuild: the next candidate is promoted to G1',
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
l0 = pole.looks
g.tf_age = 1.2
g.look_color(pole, [(0.8, 0.1)])
g.tf_age = 0.05
check('colour: no look is counted while the map position is old (1.2 s; 2026-12-31 g38: the boxes fell beside G2)',
      pole.looks == l0, (l0, pole.looks))
see(g, pole, 1, 4)
check('white single pole becomes G1', g.by_kind.get(1) is pole)

# 1.14.0: 色は、同じゴールの候補が複数あるときの順を決めるだけ。1 つだけなら、色によらず決める (所有者 2026-12-28: 暗いと色がなくなる)
g = make()
leg = nv.Cand(0.8, -0.2, 1)
g.cands3.append(leg)
camera_view(g, [(0.8, -0.2, BLACK)])
for _ in range(3):
    g.look_color(leg, [(0.8, -0.2)])
see(g, leg, 1, 4)
check('a lone black candidate is taken as the white G1 (colour alone never drops a candidate)', g.by_kind.get(1) is leg,
      (leg.looks, leg.seen_col))
white = nv.Cand(0.8, 0.2, 1)
g.cands3.append(white)
camera_view(g, [(0.8, -0.2, BLACK), (0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(white, [(0.8, 0.2)])
see(g, white, 1, 5)
check('then a white candidate is found: it replaces the black one as G1', g.by_kind.get(1) is white and leg.kind != 1,
      str(g.lines[-2:]))
g = make()
brown = nv.Cand(0.8, -0.2, 1)
g.cands3.append(brown)
camera_view(g, [(0.8, -0.2, BROWN)])
for _ in range(3):
    g.look_color(brown, [(0.8, -0.2)])
see(g, brown, 1, 4)
check('a lone candidate of no goal colour (brown) is still taken as G1 (colour only ranks)', g.by_kind.get(1) is brown,
      (brown.looks, brown.seen_col))

# 8-2. G1 と決めた後に、白に明らかに近い候補が見えたら、そちらを G1 にする (1.14.0)
g = make()
first = nv.Cand(1.0, 0.0, 1)
second = nv.Cand(0.8, 0.2, 1)
g.cands3 += [first, second]
see(g, first, 1, 4)
see(g, second, 1, 4)
check('first candidate taken as G1 before any camera view', g.by_kind.get(1) is first)
camera_view(g, [(1.0, 0.0, BROWN), (0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(first, [(1.0, 0.0)])
    g.look_color(second, [(0.8, 0.2)])
g.classify()
check('wrong colour: the label moves to the white candidate', g.by_kind.get(1) is second and first.kind != 1,
      str(g.lines[-2:]))

# 8-3. 黒い G3 の 1 本が隠れて 2 本に見えたら、ほかに候補がなければ G2 とし、3 本に見えたら G3 に直す (1.14.0)
g = make()
g3 = nv.Cand(1.0, 0.0, 2)
g.cands3.append(g3)
camera_view(g, [(1.0, 0.05, BLACK), (1.0, -0.05, BLACK)])
for _ in range(3):
    g.look_color(g3, [(1.0, 0.05), (1.0, -0.05)])
see(g, g3, 2, 3)
check('a lone black marker seen as 2 poles is taken as G2 (colour alone never drops it)', g.by_kind.get(2) is g3, (g3.looks, g3.seen_col))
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
        for i in range(-1, 2):                    # 棒は細い: 光線 3 本 (2027-01-02 幅の確かめ)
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

# 8-7-2. 色を確かめていない候補を G1 と決めて向かっている間に、白と確かめた候補が見えたら、そちらに替える (3.8.0)
#        (実機 2026-12-28: 色を確かめていない遠くの G1 に 90 秒向かい続け、白に 9/11 回見えた本物を後回しにした)
g = make()
far = nv.Cand(2.9, 0.0, 1)
near = nv.Cand(0.8, 0.2, 1)
g.cands3 += [far, near]
see(g, far, 1, 5)
check('an unchecked far candidate is G1 first', g.by_kind.get(1) is far)
camera_view(g, [(0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(near, [(0.8, 0.2)])
see(g, near, 1, 5)
check('a candidate confirmed white then replaces the unchecked G1', g.by_kind.get(1) is near and far.kind != 1, str(g.lines[-2:]))
g = make()
far = nv.Cand(2.9, 0.0, 1)
near = nv.Cand(0.8, 0.2, 1)
g.cands3 += [far, near]
see(g, far, 1, 5)
g.touched[1] = 5.0
camera_view(g, [(0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(near, [(0.8, 0.2)])
see(g, near, 1, 5)
check('but a touch is not cancelled because of an unchecked colour', g.by_kind.get(1) is far)

# 8-8. G2 を探すとき、白く見えた 1 本の候補を、棒が隠れた白い G2 かもしれないとして見直しに行く (所有者の案 2026-12-27)
g = make()
g.rc_done = set()
g1 = nv.Cand(-1.0, 1.0, 1)
g.cands3.append(g1)
see(g, g1, 1, 5)
g.touched[1], g.stage = 3.0, 1                     # G1 はタッチ済み、G2 を探している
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
# 近い棒 (カメラから CAM_NEAR〜CAM_RANGE[0]) は、下がらずに、深さを使わず LiDAR が棒に当たった列で測る (2026-12-31 所有者。
# 今回の走行: 本物の G1 から 0.3〜0.4 m に 150 秒いて色を測れず、別の物を G1 とした)
near = nv.Cand(0.28, 0.0, 1)
camera_view(g, [(0.28, 0.0, WHITE)])
g.look_color(near, [(0.28, 0.0)])
check('a near pole is not counted when LiDAR does not see it', near.looks == 0, (near.looks, near.seen_col))
g.scan = Scan(0.28 - nv.nav_base.SCAN_X)
g.look_color(near, [(0.28, 0.0)])
check('a pole 0.22 m in front of the camera is measured white with the LiDAR columns', near.looks == 1 and near.seen_col.get('white') == 1, (near.looks, near.seen_col))
# 実機の走行 m 2026-12-28: カメラから 0.22〜0.34 m では白い棒の深さが出ず、横の暗い所を「黒」と測った。近いときは深さを使わない
near2 = nv.Cand(0.38, 0.0, 1)
camera_view(g, [(0.38, 0.0, WHITE)])
g.depth, g.cam_stamp = (np.zeros(g.cam_img[0].shape[:2], np.float32), 0.0), 0.0
g.scan = Scan(0.38 - nv.nav_base.SCAN_X)
g.look_color(near2, [(0.38, 0.0)])
check('a pole 0.32 m in front of the camera without depth is still measured white', near2.looks == 1 and near2.seen_col.get('white') == 1, (near2.looks, near2.seen_col))
g.depth = None
near3 = nv.Cand(0.18, 0.0, 1)
camera_view(g, [(0.18, 0.0, WHITE)])
g.scan = Scan(0.18 - nv.nav_base.SCAN_X)
g.look_color(near3, [(0.18, 0.0)])
check('a pole closer than CAM_NEAR is not counted', near3.looks == 0, (near3.looks, near3.seen_col))
g.scan = None

# 8-9-2. 近くで十分に測った色は、遠くから測った色で変えない (2026-12-31 所有者: 近くで上がった G2 の確度を遠くで下げるのはおかしい)
g = make()
g.depth = None
nv.markers.set_colors(['white', 'white', 'black'])
w2c = nv.Cand(0.8, 0.0, 2)
camera_view(g, [(0.8, 0.0, WHITE)])
for _ in range(3):
    g.look_color(w2c, [(0.8, 0.0)])
q_near = g.color_score(w2c, 2)
g.pose = (-0.8, 0.0, 0.0)                                   # 1.6 m 離れて、暗く写る
camera_view(g, [(1.6, 0.0, BROWN)])
for _ in range(5):
    g.look_color(w2c, [(0.8, 0.0)])
check('a colour measured 3 times within COLOR_NEAR_D is not lowered by far looks', q_near is not None and q_near > 0.8
      and abs(g.color_score(w2c, 2) - q_near) < 1e-9 and w2c.looks == 3, (q_near, g.color_score(w2c, 2), w2c.looks))
far_only = nv.Cand(0.8, 0.0, 2)
for _ in range(3):
    g.look_color(far_only, [(0.8, 0.0)])
check('far looks still count while there are no near ones', far_only.looks == 3, far_only.looks)
g.pose = (0.0, 0.0, 0.0)

# 8-9-3. 多い本数に十分見えた後、少ない本数に見えたら (棒が隠れた)、重さを付けて多い本数に足す
# (2026-12-31 所有者: 3 本が角度で 2 本に見えるのはあり得る。2.8 本、2.7 本と徐々に減らすなど。G2 も同じ)
g3c = nv.Cand(0.0, 0.0, 3)
for _ in range(nv.FEWER_FROM[3] - 1):
    g3c.observe(0.0, 0.0, 3)
for _ in range(139):
    g3c.observe(0.0, 0.0, 2)
exp = sum(nv.FEWER_W * nv.FEWER_DECAY ** i for i in range(139))
check('G3 seen 15 times as 3, then 139 times as 2: about 0.9 x 0.99^i of them added to 3, none to 2',
      g3c.n[3] == nv.FEWER_FROM[3] + int(exp) and g3c.n[2] == 0 and g3c.fewer[2] == 139 and g3c.top() == 3,
      (g3c.n, round(exp, 1), g3c.counts()))
g3c.observe(0.0, 0.0, 3)
check('seen as 3 again: the weight starts from 0.9 again', g3c.since == 0, g3c.since)
g2c = nv.Cand(0.0, 0.0, 2)
for _ in range(nv.FEWER_FROM[2] - 1):
    g2c.observe(0.0, 0.0, 2)
for _ in range(10):
    g2c.observe(0.0, 0.0, 1)
check('G2 seen 15 times as 2, then 10 times as 1: 1-pole sightings go to 2 (weight 0.9)', g2c.n[1] == 0 and g2c.n[2] == 15 + 8,
      g2c.n)
few = nv.Cand(0.0, 0.0, 3)
for _ in range(2):
    few.observe(0.0, 0.0, 3)
for _ in range(20):
    few.observe(0.0, 0.0, 2)
check('seen as 3 only 3 times (by chance): 2-pole sightings stay 2', few.n[2] == 20 and few.n[3] == 3, few.n)

# 8-9-4. すぐそば (SAME_KIND_R 以内) の候補は同じ目印が分かれたもの: 壁の端かを決めるときに比べない
# (2026-12-31: G3 が 9 cm 離れた 2 つに分かれ、確度が 100% から 70% に下がった)
g = make()
g3a, g3b = nv.Cand(-0.92, 0.01, 3), nv.Cand(-0.83, 0.01, 3)
g3a.n, g3b.n = {1: 14, 2: 15, 3: 860}, {1: 11, 2: 2, 3: 126}
g.cands3 = [g3a, g3b]
g.ring_ok = lambda c: False
# 所有者 2027-01-02: 見えた回数では壁のそばの候補を戻さない (LiDAR の輪の調べだけ)
check('a G3 that fails the LiDAR ring check is not free, however often it was seen', g.free_or_vouched(g3a, 3) is False)
g3b.x = g3a.x + 1.0
check('a G3 that passes the LiDAR ring check is free', (setattr(g, 'ring_ok', lambda c: True), g.free_or_vouched(g3a, 3))[1] is True)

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

# 8-15. 深さの画像は床に近いほど写らない: 白い棒の上の方だけ距離が出て、横は距離の出ない暗い背景
#       (実機 2026-12-28: 白い棒を外して横の暗い所を測り、白い G2 を「黒」とした)
g = make()
g.depth = None
nv.markers.set_colors(['white', 'white', 'black'])
w3 = nv.Cand(0.6, 0.0, 1)
scene(g, 0.0, (150, 150, 150), 0.6 - 0.061, BLACK, 0.0)   # 暗い部屋の白 (V 0.59。白の基準 0.65 に届かない)
d = g.depth[0]
d[230:, :] = 0.0                                   # 帯 (行 約 188〜307) の 230 行より下は距離が出ない
g.look_color(w3, [(0.6, 0.0)])
check('depth only on the upper part of a dim white pole: closer to white than black (the dark side is not used)',
      w3.near_sum.get('white', 0) > w3.near_sum.get('black', 0),
      (w3.looks, w3.seen_col, w3.near_sum))

# 8-30. 白い紙を巻いた棒は深さが出ず (0)、後ろ 0.2 m の箱だけが距離を返す。箱の面を棒の距離とせず、白い棒を測る
#       (実機の走行 ab 2026-12-28: 箱 0.80 m を棒の距離とし、箱の列を測って、白い G2 を 14 回中 4 回だけ白とした)
g = make()
g.depth = None
nv.markers.set_colors(['white', 'white', 'black'])
w5 = nv.Cand(0.6, 0.0, 1)
scene(g, 0.0, WHITE, 0.0, (150, 120, 40), 0.6 - 0.061 + 0.19)   # 棒は深さ 0、まわりは濃い黄土色の箱 (棒より 0.19 m 奥)
g.scan = Scan(0.6 - nv.nav_base.SCAN_X)                          # LiDAR には白い棒が写る
for _ in range(3):
    g.look_color(w5, [(0.6, 0.0)])
check('a white pole with no depth in front of a box 0.19 m behind: measured white, not the box',
      w5.looks == 3 and w5.seen_col.get('white') == 3 and w5.near_sum.get('white', 0) > 1.0, (w5.looks, w5.seen_col, w5.near_sum))
# 棒が深さを返すとき (箱は奥) は、今までどおり棒の列を使う
w6 = nv.Cand(0.6, 0.0, 1)
scene(g, 0.0, WHITE, 0.6 - 0.061, (150, 120, 40), 0.6 - 0.061 + 0.19)
g.look_color(w6, [(0.6, 0.0)])
check('a white pole with depth in front of a box: measured white', w6.seen_col.get('white') == 1, (w6.looks, w6.seen_col, w6.near_sum))
g.scan = None

# 8-22. 走りながら見ると、LiDAR から求めた棒の位置が数 cm ずれる。棒が写るはずの位置から 1.5 cm 横に写り、
#       深さも LiDAR の距離より 13 cm 遠くても、白い棒を測る (実機の走行 h 2026-12-28: 色を見る帯が白い G2 の棒の
#       15〜20 画素左に外れ、深さの照合からも外れて、横の暗い所を測り、白 36 回中 0 回とした)
g = make()
g.depth = None
nv.markers.set_colors(['white', 'white', 'black'])
w4 = nv.Cand(0.6, 0.0, 1)
scene(g, -0.015, (150, 150, 150), 0.6 - 0.061 + 0.13, BLACK, 0.0)
for _ in range(3):
    g.look_color(w4, [(0.6, 0.0)])
check('a dim white pole 1.5 cm aside and 13 cm farther than the LiDAR estimate: closer to white than black',
      w4.looks == 3 and w4.near_sum.get('white', 0) > w4.near_sum.get('black', 0) + 0.3, (w4.looks, w4.seen_col, w4.near_sum))
b4 = nv.Cand(0.6, 0.0, 1)
scene(g, -0.015, BLACK, 0.0, WHITE, 1.2)
for _ in range(3):
    g.look_color(b4, [(0.6, 0.0)])
check('a black pole 1.5 cm aside in front of a far white wall: still black', b4.seen_col.get('black') == 3, (b4.looks, b4.seen_col, b4.near_sum))

# 8-11. 箱のそばの白い G2 (壁の輪の確かめで落ちる) も、カメラで白と確かめれば G2 にする。黒は今までどおり
g = make()
box_side = nv.Cand(0.8, 0.0, 2)
g.cands3.append(box_side)
g.ring_clear = lambda c: False
camera_view(g, [(0.8, 0.05, WHITE), (0.8, -0.05, WHITE)])
for _ in range(3):
    g.look_color(box_side, [(0.8, 0.05), (0.8, -0.05)])
see(g, box_side, 2, 4)
# 所有者 2027-01-02: 壁とゴールの棒は LiDAR で見分ける (ゴールは壁から 20 cm 以上)。色では壁のそばの候補を戻さない
check('a white candidate beside a box (ring check fails) is not taken as G2 by its colour (walls and poles are told apart by the LiDAR)',
      g.by_kind.get(2) is not box_side, (box_side.looks, box_side.seen_col))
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

# 8-12. Gazebo: 太陽の当たらない側の白い棒は灰色 (V 約 0.39) に写る。1 つだけなら G1 にする (1.13.0 は飛ばした)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
grey = nv.Cand(0.8, 0.1, 1)
g.cands3.append(grey)
camera_view(g, [(0.8, 0.1, (100, 100, 100))], bg=(92, 92, 92))
for _ in range(3):
    g.look_color(grey, [(0.8, 0.1)])
see(g, grey, 1, 4)
check('white pole rendered grey in shade is taken as G1', g.by_kind.get(1) is grey, (grey.looks, grey.seen_col))

# 8-13. 同じゴールの候補が 2 つ: 後から見つけても、白に近い方を G1 にする (2026-12-28 所有者の案)
g = make()
dark = nv.Cand(1.0, -0.3, 1)
light = nv.Cand(0.8, 0.2, 1)
g.cands3 += [dark, light]
camera_view(g, [(1.0, -0.3, (75, 75, 75)), (0.8, 0.2, (160, 160, 160))], bg=(92, 92, 92))
for _ in range(3):
    g.look_color(dark, [(1.0, -0.3)])
see(g, dark, 1, 4)
check('first, the only candidate (dark grey) is G1', g.by_kind.get(1) is dark)
for _ in range(3):
    g.look_color(light, [(0.8, 0.2)])
see(g, light, 1, 4)
check('a later candidate clearly closer to white replaces it', g.by_kind.get(1) is light and dark.kind is None,
      f'{g.color_score(dark, 1):.2f} {g.color_score(light, 1):.2f} {g.lines[-2:]}')
g.classify()
check('and it does not flip back', g.by_kind.get(1) is light)

# 8-14. G1 としてタッチした後に、白に明らかに近い候補が見つかったら、タッチを取り消してそちらを G1 にする (所有者 2026-12-28)
g = make()
g.stage = 1
undone = []
g.undo_touch = lambda k: (undone.append(k), g.touched.pop(k, None))
first = nv.Cand(1.0, -0.3, 1)
real = nv.Cand(0.8, 0.2, 1)
g.cands3 += [first, real]
camera_view(g, [(1.0, -0.3, (75, 75, 75)), (0.8, 0.2, (160, 160, 160))], bg=(92, 92, 92))
for _ in range(3):
    g.look_color(first, [(1.0, -0.3)])
see(g, first, 1, 4)
g.touched[1] = 10.0
for _ in range(3):
    g.look_color(real, [(0.8, 0.2)])
see(g, real, 1, 5)
check('after touching a dark candidate as G1, a clearly whiter one cancels the touch and becomes G1',
      g.by_kind.get(1) is real and undone == [1], f'{undone} {g.lines[-3:]}')
nv.markers.set_colors(nv.markers.DEFAULT_COLORS)

# 8-16. 全域を調べても G1 が決まらないとき、1 本に数回だけ見えた候補を、近い順に数え直しに行く
#       (実機 2026-12-28: 狭い部屋で 4 秒で「全域を調べ終えた」となり、1 本に 1〜3 回見えた候補 8 個を残して G1 を飛ばした)
g = make()
g.rc_done = set()
g.pose = (0.0, 0.0, 0.0)
far1 = nv.Cand(1.5, 0.0, 1)
near1 = nv.Cand(0.7, 0.3, 1)
two = nv.Cand(0.5, -0.3, 2)
g.cands3 += [far1, near1, two]
far1.observe(far1.x, far1.y, 1)
check('unsure recount: the nearest candidate seen as 1 pole (not yet decided) is picked',
      g.pick_recount(1, unsure=True) is near1 and near1.top() is None)
g.rc_done.add(id(near1))
check('unsure recount: then the next one; one never seen as 1 pole is not picked',
      g.pick_recount(1, unsure=True) is far1)
check('without unsure (and no camera), nothing is picked', g.pick_recount(1) is None)

# 8-17. 向かう先がないとき (ゴールを外した直後で、全域を調べ終えて境目もない) は、止まるだけで落ちない
#       (実機 2026-12-28: タッチ前の数え直しで G1 を外した直後に、drive が None を受けて止まった)
g = make()
g.view_pt, g.rc_pt, g.frontier = None, None, None
g.current = lambda: 1
sent = []
g.send = lambda v, w, **kw: sent.append((v, w))
g.drive = lambda t, s: (_ for _ in ()).throw(AssertionError('drive called without a target'))
try:
    g.move_to(0.0, None)
    ok = sent == [(0.0, 0.0)]
except AssertionError:
    ok = False
check('no target: move_to stops instead of calling drive with None', ok, sent)

# 8-18. タッチした時の写真をログの横に残す。走り終えたら、全部の候補をログのファイルにだけ書く (3.8.0、所有者の依頼)
import tempfile
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
camera_view(g, [(0.8, 0.0, WHITE)])
tmp = tempfile.mkdtemp()
lines = []
class FakeLog:
    path = os.path.join(tmp, 'run.log')
    def __call__(self, tag, text, echo=True):
        lines.append((tag, text, echo))
g.log = FakeLog()
before = g.cam_img[0].copy()
name = g.touch_photo(1)
check('touch photo does not draw on the camera image used for colours', np.array_equal(before, g.cam_img[0]))
check('touch photo is saved next to the log', name is not None and os.path.exists(os.path.join(tmp, name)) and name.startswith('run_G1_touch'),
      name)
c = nv.Cand(0.8, 0.0, 1)
g.cands3.append(c)
for _ in range(3):
    g.look_color(c, [(0.8, 0.0)])
g.dump_candidates()
check('candidate list is written to the log file only, with colour closeness',
      any(t == '候補' and not e and 'white' in x for t, x, e in lines), str(lines[-1:]))

# 8-19. 2 本の棒が見る向きにほぼ一直線に並び、中心が近く (棒の間の 0.65 倍未満) 測られても、捨てずに 1 本の候補にする
#       (実機 2026-12-28: 真後ろの G2 を 55 秒、2 本としても 1 本としても数えなかった)
nv.set_spacing(0.10)
g = make()
g.look_color = lambda c, pts: None
g._hits = [(-0.86, 0.05), (-0.81, 0.04)]          # 5 cm (< 6.5 cm)
g.sort_hits()
check('two poles measured 5 cm apart (spacing 10 cm) are kept as one candidate, not dropped',
      len(g.cands3) == 1 and g.cands3[0].n[1] == 1, [(c.x, c.y, c.counts()) for c in g.cands3])
g._hits = [(-0.86, 0.06), (-0.77, 0.04)]          # 9 cm: 2 本
g.sort_hits()
check('then seen 9 cm apart: the same candidate gets a 2-pole sighting', len(g.cands3) == 1 and g.cands3[0].n[2] == 1,
      [(c.x, c.y, c.counts()) for c in g.cands3])
nv.set_spacing(0.20)

# 8-20. タッチの前に、カメラでまだ見ていない同じ本数の候補を、その場で向いて見る。白に近ければ G1 を替える
#       (実機 2026-12-28: 1 本に 225 回見えた本物の G1 をカメラで一度も見ず、棚の下の暗い物を G1 としてタッチした)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
sent = []
g.send = lambda v, w, **kw: sent.append((v, w))
dark = nv.Cand(0.8, -0.2, 1)
real = nv.Cand(0.0, 0.6, 1)
g.cands3 += [dark, real]
camera_view(g, [(0.8, -0.2, (40, 40, 40))])
for _ in range(3):
    g.look_color(dark, [(0.8, -0.2)])
see(g, dark, 1, 5)
see(g, real, 1, 25)                     # 見回りで見に行くのは、20 回以上見えた候補
check('survey: G1 is the dark candidate first, the real one not yet seen by the camera',
      g.by_kind.get(1) is dark and real.looks == 0)
check('survey: the robot turns on the spot toward the unchecked candidate', g.survey(1, 0.0) and sent[-1][0] == 0.0 and sent[-1][1] > 0,
      sent[-1:])
g.pose = (0.0, 0.0, math.pi / 2)
check('survey: facing it, the robot stops to look', g.survey(1, 0.5) and sent[-1] == (0.0, 0.0), sent[-1:])
camera_view(g, [(0.6, 0.0, WHITE)])                 # ロボットから見て正面 = 世界の (0, 0.6)
for _ in range(3):
    g.look_color(real, [(0.0, 0.6)])
g.classify()
check('survey: the real one is seen white and becomes G1; the survey ends', g.by_kind.get(1) is real and not g.survey(1, 1.0),
      str(g.lines[-3:]))
nv.markers.set_colors(nv.markers.DEFAULT_COLORS)

# 8-21. G1 と決めた時にはほかの候補がなく、後から候補が見つかったときも、タッチの前に見に行く。一度見た候補は、また見に行かない
#       (実機の走行 h 2026-12-28: 0.5 s に G1 と決めた時に見る候補がなく、見回りを済みにしたため、3.8 s に候補になった本物の G1 を見なかった)
# 8-25. 決めた候補が「黒」と確かめられていても、黒への近さが弱ければ、タッチの前にほかの候補を見る
#       (実機の走行 p 2026-12-28: 黒への近さ 0.41 の棚の下の暗い物で見回りをやめ、本物の黒い G1 を見なかった)
nv.markers.set_colors(['black', 'white', 'black'])
g = make()
sent = []
g.send = lambda v, w, **kw: sent.append((v, w))
camera_view(g, [])
shelf = nv.Cand(0.8, -0.2, 1)
g.cands3.append(shelf)
see(g, shelf, 1, 5)
shelf.looks, shelf.seen_col, shelf.near_sum = 4, {'black': 3}, {'black': 0.68}   # まわりより目立つ度合い 0.17 (実機の走行 r のキャスター)
pole = nv.Cand(0.0, 0.9, 1)
g.cands3.append(pole)
see(g, pole, 1, 25)
check('a weak black (0.17) still sends the robot to look at the other candidate before the touch',
      g.by_kind.get(1) is shelf and g.color_state(shelf, 1) == 'ok' and g.survey(1, 0.0), g.lines[-2:])
g2 = make()
g2.send = lambda v, w, **kw: None
camera_view(g2, [])
sure = nv.Cand(0.8, -0.2, 1)
g2.cands3.append(sure)
see(g2, sure, 1, 5)
sure.looks, sure.seen_col, sure.near_sum = 4, {'black': 4}, {'black': 3.6}
other = nv.Cand(0.0, 0.9, 1)
g2.cands3.append(other)
see(g2, other, 1, 25)
check('a black that stands out clearly (0.9) is touched without looking at the other candidates', g2.by_kind.get(1) is sure and not g2.survey(1, 0.0))
mid = make()
sent2 = []
mid.send = lambda v, w, **kw: sent2.append((v, w))
camera_view(mid, [])
cur = nv.Cand(0.8, -0.2, 1)
mid.cands3.append(cur)
see(mid, cur, 1, 5)
o1, o2 = nv.Cand(0.0, 0.9, 1), nv.Cand(0.0, -0.9, 1)
mid.cands3 += [o1, o2]
see(mid, o1, 1, 25)
see(mid, o2, 1, 25)
started = mid.survey(1, 0.0)
cur.looks, cur.seen_col, cur.near_sum = 4, {'black': 4}, {'black': 2.0}   # 見回りの途中で 0.5 と確かめられた
check('while looking around, the robot stops and goes to touch once the chosen candidate is sure enough (0.5)',
      started and not mid.survey(1, 0.5) and mid.sv_queue is None, mid.lines[-2:])

# 8-26. 色の近さは、棒の帯だけで測り、まわりと比べない (2026-12-31 所有者: まわりより目立つ度合いでは、白い壁の前の白い棒・
#       黒い物の前の黒い棒を測れない。それまでは、明るい背景の前の黒い棒を影の中の暗い物より高くしていた: 実機の走行 q 2026-12-28)
BLACK = (15, 15, 15)
def _near(col, bg, name):
    g_ = make()
    camera_view(g_, [(0.8, 0.0, col)], bg=bg)
    p_ = nv.Cand(0.8, 0.0, 1)
    for _ in range(3):
        g_.look_color(p_, [(0.8, 0.0)])
    return p_.looks, p_.near_sum.get(name, 0) / max(p_.looks, 1), p_.seen_col
lw, qw, sw = _near(WHITE, (235, 235, 235), 'white')                 # 白い壁の前の白い棒 (今回の G1)
lk, qk, sk = _near(BLACK, (25, 25, 25), 'black')                     # 黒い物の前の黒い棒
lb, qb, _ = _near(BLACK, (170, 190, 200), 'black')                  # 明るい背景の前の黒い棒
check('a white pole before a white wall is still close to white and counted white (8-26)',
      lw == 3 and qw >= 0.8 and sw.get('white', 0) == 3, (round(qw, 2), sw))
check('a black pole before a black thing is still close to black and counted black (8-26)',
      lk == 3 and qk >= 0.8 and sk.get('black', 0) == 3, (round(qk, 2), sk))
check('the background does not change the closeness of the pole (8-26)', abs(qb - qk) < 0.05, (round(qb, 2), round(qk, 2)))
_ge = make()
camera_view(_ge, [(0.8, 0.33, WHITE)])                              # 画像の左端 (中心から半分の幅の 0.7 より外)
_pe = nv.Cand(0.8, 0.33, 1)
for _ in range(3):
    _ge.look_color(_pe, [(0.8, 0.33)])
check('a pole near the image edge is not measured (the strip drifts off the pole there) (8-26)', _pe.looks == 0, _pe.looks)

nv.markers.set_colors(['white', 'white', 'black'])
g = make()
sent = []
g.send = lambda v, w, **kw: sent.append((v, w))
camera_view(g, [])
dark = nv.Cand(0.8, -0.2, 1)
g.cands3.append(dark)
see(g, dark, 1, 5)
dark.looks, dark.near_sum = 3, {'white': 0.3}          # G1 とした候補の色は測れている
check('survey later: nothing else to look at when G1 is decided', g.by_kind.get(1) is dark and not g.survey(1, 0.0))
real = nv.Cand(0.0, 0.6, 1)
g.cands3.append(real)
see(g, real, 1, 25)
check('survey later: a candidate found afterwards is looked at before the touch', g.survey(1, 3.8) and sent[-1][0] == 0.0 and sent[-1][1] > 0,
      sent[-1:])
g.pose = (0.0, 0.0, math.pi / 2)                     # 向いた: 止まって見る
g.anchor = (0.0, 0.0, 0.0)
check('survey later: still looking after 4 s of holding (the hold lasts until the colour can be judged, up to 6 s)',
      g.survey(1, 4.0) and g.survey(1, 8.0) and sent[-1] == (0.0, 0.0), sent[-1:])
# 実機の走行 j 2026-12-28: 見回りの時間を「45 秒で 0.5 m 動けない」と数え、地図を作り直して本物の G2 を外した
check('survey later: standing still to look does not count as making no progress', g.anchor[2] == 8.0, g.anchor)
for t in (8.5 + 0.5 * i for i in range(30)):
    if not g.survey(1, t):
        break
check('survey later: a candidate whose colour could not be judged is looked at once more', g.survey(1, 30.0))
for t in (30.5 + 0.5 * i for i in range(40)):
    if not g.survey(1, t):
        break
check('survey later: after two looks, the same candidate is not looked at again', not g.survey(1, 60.0),
      str(g.lines[-2:]))
nv.markers.set_colors(nv.markers.DEFAULT_COLORS)

# 8-24. 棒の間 0.10 m の目印では、G3 から 0.43 m の 1 本を G3 の一部としない (2026-12-28 実機の走行 o: 黒い G1 を外した)
nv.set_spacing(0.10)
g = make()
g3 = nv.Cand(0.0, 0.0, 3)
see(g, g3, 3, 5)
g.cands3.append(g3)
part = nv.Cand(0.12, 0.0, 1)
g.cands3.append(part)
see(g, part, 1, 5)
lone = nv.Cand(-0.23, 0.36, 1)
g.cands3.append(lone)
see(g, lone, 1, 5)
g.classify()
check('spacing 0.10: a single pole 0.43 m from G3 becomes G1, one 0.12 m away is part of G3',
      g.by_kind.get(3) is g3 and g.by_kind.get(1) is lone and part.kind == -1, (lone.kind, part.kind))
nv.set_spacing(0.20)
check('spacing 0.20: the same-marker radius stays 0.5 m', nv.SAME_KIND_R == 0.5, nv.SAME_KIND_R)
check('spacing 0.20: no other pole within 0.35 m, as before', abs(nv.LONE_R - 0.35) < 1e-9, nv.LONE_R)
# 実機の走行 w 2026-12-28: 棒の間 0.10 m の G2 から 0.25 m の所に箱の端が見えても、G2 として数える
nv.set_spacing(0.10)
g = make()
g._hits = [(-1.20, -0.40), (-1.10, -0.40), (-1.20, -0.65)]   # G2 の 2 本と、0.25 m 離れた箱の端
g.sort_hits()
check('spacing 0.10: a 2-pole marker 0.25 m from a box edge is counted', any(c.n[2] == 1 for c in g.cands3),
      [(c.x, c.y, c.counts()) for c in g.cands3])
nv.set_spacing(0.20)

# 8-27. 家具のそばで輪の調べを通らなくても、同じ本数のほかの候補よりずっと多く見えた候補は候補にする。
#       同じ色の近さなら、見えた回数の多い候補を先にする (実機の走行 s 2026-12-28: 2 本に 1694 回見えた本物の G2 を使わず、4 回の物にタッチ)
g = make()
real2 = nv.Cand(-1.1, -0.4, 2)
weak2 = nv.Cand(-0.8, -1.0, 2)
g.ring_clear = lambda c: c is not real2
g.cands3 += [weak2, real2]
see(g, weak2, 2, 4)
see(g, real2, 2, 300)
# 所有者 2027-01-02: 家具のそば (輪の調べを通らない) の候補は、多く見えても G2 にしない
check('a candidate beside furniture (fails the ring check) is not taken as G2 however often it was seen', g.by_kind.get(2) is not real2, (real2.kind, weak2.kind))
g = make()
few = nv.Cand(-1.1, -0.4, 2)
g.ring_clear = lambda c: c is not few
g.cands3.append(few)
see(g, few, 2, 20)
check('beside furniture and seen only 20 times, it is still not taken', g.by_kind.get(2) is None, few.kind)
g = make()
a2, b2 = nv.Cand(-1.1, -0.4, 2), nv.Cand(-0.8, -1.0, 2)
g.cands3 += [a2, b2]
see(g, a2, 2, 4)
see(g, b2, 2, 50)
g.by_kind.clear()
a2.kind = b2.kind = None
g.classify()
check('with the same colour closeness, the candidate seen more often is chosen first', g.by_kind.get(2) is b2, (a2.kind, b2.kind))

# 8-28. 1 本に何千回も見え、2 本にはたまたま 3 回だけ見えた白い棒は、G2 にしない (実機の走行 t 2026-12-28)
g = make()
lone_w = nv.Cand(-0.98, 0.39, 1)
g.cands3.append(lone_w)
see(g, lone_w, 1, 400)
see(g, lone_w, 2, 3)
check('a single pole seen 400 times and as 2 poles only 3 times stays a 1-pole candidate', lone_w.top() == 1, lone_w.counts())
g2c = nv.Cand(-1.7, 0.0, 2)
see(g, g2c, 1, 130)
see(g, g2c, 2, 600)
check('a real G2 seen 130 times as 1 pole and 600 times as 2 poles is still a 2-pole candidate', g2c.top() == 2, g2c.counts())
# 色を確かめていない候補から替えるのは、替える先が十分に目立つときだけ (実機の走行 t: 黒への近さ 0.09 の物に替えた)
nv.markers.set_colors(['black', 'white', 'black'])
g = make()
camera_view(g, [])
u1 = nv.Cand(0.8, 0.5, 1)
g.cands3.append(u1)
see(g, u1, 1, 5)
faint = nv.Cand(-1.5, -1.0, 1)
g.cands3.append(faint)
see(g, faint, 1, 5)
faint.looks, faint.seen_col, faint.near_sum = 4, {'black': 4}, {'black': 0.36}
g.classify()
check('the robot does not switch from an unchecked candidate to one that looks black but hardly stands out (0.09)',
      g.by_kind.get(1) is u1, (u1.kind, faint.kind))
nv.markers.set_colors(['white', 'white', 'black'])

# 8-29. 見回りを絞る (実機の走行 v 2026-12-28: 見回り 13 回、G1 だけで 108 秒。色を一度も測らずに白い棒を黒い G1 とした)
nv.markers.set_colors(['black', 'white', 'black'])
g = make()
sentv = []
g.send = lambda v, w, **kw: sentv.append((v, w))
camera_view(g, [])
chosen = nv.Cand(0.0, 0.8, 1)
g.cands3.append(chosen)
see(g, chosen, 1, 30)
rare = nv.Cand(0.0, -0.8, 1)
g.cands3.append(rare)
see(g, rare, 1, 6)
check('the chosen candidate whose colour is not measured is looked at itself, and a candidate seen only 6 times is not',
      g.survey(1, 0.0) and g.sv_queue == [chosen], [(o.x, o.y) for o in (g.sv_queue or [])])
g.pose = (0.0, 0.0, math.pi / 2)
g.anchor = (0.0, 0.0, 0.0)
t = 0.0
while t < 40.0 and g.survey(1, t):
    t += 0.5
    if t > 6.0:                                       # 次の候補が見つかり続けるとする
        g.sv_queue = None
        g.sv_done.clear()
        g.sv_tries.clear()
check('looking around for one goal stops after about 30 s in total', 29.0 <= g.sv_used.get(1, 0.0) <= 31.0 and not g.survey(1, t),
      (t, g.sv_used))
nv.markers.set_colors(['white', 'white', 'black'])

# 8-23. 電灯の下では、白い棒が黄色っぽく写る (2026-12-28 実機 k・l のタッチの写真で測った値。0〜255)。
# 白と見るが、同じ色合いで鮮やかな床・段ボールは白と見ない。黄色の棒とも分ける
px = lambda *c: np.array([c], float) / 255.0
warm_white = [px(212, 192, 148), px(169, 154, 65), px(197, 158, 97), px(197, 171, 97)]
warm_bg = [px(129, 99, 11), px(101, 72, 16), px(127, 97, 6), px(158, 119, 15)]
check('warm light: white poles that look yellowish count as white', all(nv.color_mask('white', c)[0] for c in warm_white))
check('warm light: the floor and cardboard of the same hue do not count as white', not any(nv.color_mask('white', c)[0] for c in warm_bg))
check('warm light: white poles are closer to white than the floor by 0.25 or more',
      min(nv.color_near('white', c)[0] for c in warm_white) - max(nv.color_near('white', c)[0] for c in warm_bg) >= 0.25,
      [round(float(nv.color_near('white', c)[0]), 2) for c in warm_white + warm_bg])
check('warm light: yellowish white poles are not taken as yellow, and a neutral white still counts as white',
      not any(nv.color_mask('yellow', c)[0] for c in warm_white) and nv.color_mask('white', px(215, 214, 206))[0]
      and nv.color_mask('yellow', px(230, 200, 20))[0])

# 8-31. 車輪の空回り: 前へ進めと言っているのに 2 秒で 3 cm も動かなければ、すぐ前にレーザーに写らない低い物があるとして
#       地図に書く (実機の走行 ae 2026-12-28: 低い障害物を押し続け、15 秒たってから下がった)
gm = nv.gridmap
g = make()
g.score = np.zeros((gm.N, gm.N), np.int16)
g.inflate_k, g.soft_k = g._disk(gm.INFLATE), g._disk(gm.SOFT)
g.low, g.slip_ref, g.backup_until, g.v_out = [], None, None, 0.15
g.marker_o = lambda: None
g.pose = (0.0, 0.0, 0.0)
slips = [g.watch_slip(t) for t in (0.0, 0.5, 1.0, 1.6)][1:]   # 動き出しの 0.6 秒は比べない (走行 bm)
fx = int((gm.ROBOT_R + 0.03 + gm.SIZE) / gm.RES)
c0 = int(gm.SIZE / gm.RES)
check('wheels spinning for 1 s: a low object is mapped right in front', slips == [False, False, 'forward'] and len(g.low) > 0 and bool(g.blocked[c0, fx]),
      (slips, len(g.low)))
g2 = make()
g2.score = np.zeros((gm.N, gm.N), np.int16)
g2.inflate_k, g2.soft_k = g._disk(gm.INFLATE), g._disk(gm.SOFT)
g2.low, g2.slip_ref, g2.backup_until, g2.v_out = [], None, None, 0.15
g2.marker_o = lambda: None
moved = []
for i, t in enumerate((0.0, 1.0, 2.1, 3.2)):
    g2.pose = (0.1 * i, 0.0, 0.0)
    moved.append(g2.watch_slip(t))
check('moving forward normally: no wheel slip', moved == [False] * 4 and g2.low == [], moved)
g2.pose, g2.slip_ref, g2.v_out = (0.0, 0.0, 0.0), None, 0.0
g2.w_out = 0.0
check('standing still (nothing told): no wheel slip', [g2.watch_slip(t) for t in (0.0, 1.0, 2.1)] == [False] * 3)
g2.w_out, g2.slip_ref = 0.6, None
turns = []
for i, t in enumerate((0.0, 0.5, 1.0)):
    g2.pose = (0.0, 0.0, 0.3 * i)                        # 言ったとおりに回る
    turns.append(g2.watch_slip(t))
check('turning on the spot as told: no wheel slip', turns == [False] * 3, turns)
g2.pose, g2.slip_ref = (0.0, 0.0, 0.0), None
n_low = len(g2.low)
check('told to turn but the heading does not change: touching something at the side (8-61, 2026-12-29)',
      [g2.watch_slip(t) for t in (0.0, 0.5, 1.0)] == [False, False, 'turn'] and len(g2.low) == n_low)
g2.slip_ref, g2.v_out = None, 0.05
slow = []
for i, t in enumerate((0.0, 0.5, 1.0, 1.6)):
    g2.pose = (0.005 * i, 0.0, 0.0)                      # ゆっくり寄るとき (0.05 m/s) に押し当たる
    slow.append(g2.watch_slip(t))
check('going slowly (0.05 m/s) against something: wheel slip within 1.6 s (8-61)', slow[-1] == 'forward', slow)
g2.slip_ref, g2.v_out = None, 0.08
creep = []
for i, t in enumerate((0.0, 0.5, 1.0)):
    g2.pose = (0.015 * i, 0.0, 0.0)                      # 0.08 m/s と言って秒速 3 cm で進む (走行 bk の 9.3 s)
    creep.append(g2.watch_slip(t))
check('told 0.08 m/s but moving 3 cm/s: not wheel slip (run bk 2026-12-29)', creep == [False] * 3, creep)
g2.slip_ref = None
decel = []
for t, v, x in ((0.0, 0.12, 0.0), (0.5, 0.12, 0.008), (0.6, 0.02, 0.009), (1.0, 0.0, 0.010), (1.6, 0.0, 0.010)):
    g2.v_out, g2.pose = v, (x, 0.0, 0.0)                 # 道がなくて止まりかける (走行 bl の 12.2 s: 6.1 cm と言って 1.5 cm)
    decel.append(g2.watch_slip(t))
check('slowing down to a stop: not wheel slip (run bl 2026-12-29)', 'forward' not in decel, decel)
g2.slip_ref = None
again = []
for i, t in enumerate((0.0, 0.5, 1.0, 1.6)):
    g2.v_out, g2.pose = 0.08, (0.005 * i, 0.0, 0.0)     # 止まりかけの後、また進めと言って押し当たる
    again.append(g2.watch_slip(t))
check('pushing again after slowing down: still wheel slip', again[-1] == 'forward', again)
# 8-75. 位置の更新が止まっている間 (実機の走行 cd 2026-12-29: 5.7 秒止まってから 59° 跳んだ) は、空回りとしない
import time as _time
_real = nv.nav_base.REAL
nv.nav_base.REAL = True
g2.slip_ref, g2.slip_go, g2.v_out, g2.w_out = None, None, 0.12, 0.0
g2.pose, g2.pose_wall = (0.0, 0.0, 0.0), _time.monotonic()
stl, stl_logs = [], []
g2.log = lambda tag, text, echo=True: stl_logs.append(text)
for t in (0.0, 0.7, 1.0, 1.6, 2.2):
    if t >= 1.0:
        g2.pose_wall = _time.monotonic() - 1.0          # 1 秒、位置が更新されていない
    stl.append(g2.watch_slip(t))
nv.nav_base.REAL = _real
check('the position is not updated for 1 s while told to go: not wheel slip, logged once (8-75, run cd 2026-12-29)',
      'forward' not in stl and len(stl_logs) == 1 and g2.slip_ref is None, (stl, stl_logs))
g2.slip_ref, g2.slip_go, g2.v_out = None, None, 0.0
start = []
for t, v, x in ((0.0, 0.0, 0.0), (0.3, 0.08, 0.0), (0.8, 0.08, 0.003), (1.3, 0.08, 0.010), (1.9, 0.08, 0.040), (2.5, 0.08, 0.080)):
    g2.v_out, g2.pose = v, (x, 0.0, 0.0)                 # 下がった後に動き出す: 最初は車輪とレーザーの位置が遅れる (走行 bm の 19.9 s)
    start.append(g2.watch_slip(t))
check('starting to move after backing up: the slow start is not wheel slip (run bm 2026-12-29)', 'forward' not in start, start)
g2.w_out = 0.0
g2.v_out, g2.slip_ref, g2.low = 0.15, None, []
g2.pose = (0.0, 0.0, 0.0)
g2.marker_o = lambda: (gm.ROBOT_R + 0.03, 0.0)
[g2.watch_slip(t) for t in (0.0, 1.0, 2.1)]
check('pushing against the marker base: the marker area is not mapped as a low object',
      all(math.hypot(px - gm.ROBOT_R - 0.03, py) >= g2.MARKER_R for px, py in g2.low), g2.low)

# 8-32. 色を測る帯は、LiDAR が棒の距離に当たっている向きの列だけに置く。黒い棒も後ろの遠い白い壁も深さが出ないとき、
#       帯が黒い棒のあいだの白い壁に乗らない (実機の走行 ae 2026-12-28: G3 の黒い棒のあいだの白い壁を測り、白い G1 とした)
class ScanAt:
    def __init__(self, hits, far=3.0):
        """hits: [(angle [rad], range)]. 720 beams of 0.5 deg; the others see a wall at far."""
        self.angle_min, self.angle_increment, self.range_min = 0.0, 2 * math.pi / 720, 0.1
        self.ranges = [far] * 720
        for ang, r in hits:
            self.ranges[int(round(ang / self.angle_increment)) % 720] = r


g = make()
g.depth = None
nv.markers.set_colors(['white', 'white', 'black'])
gap = nv.Cand(1.2, 0.0, 1)
camera_view(g, [(1.2, 0.025, BLACK), (1.2, -0.025, BLACK)], bg=WHITE)    # 黒い棒 2 本のあいだに白い壁
g.depth = (np.zeros(g.cam_img[0].shape[:2], np.float32), 10.0)
g.cam_stamp = 10.0
lx = 1.2 - nv.nav_base.SCAN_X
g.scan = ScanAt([(math.atan2(sy, lx) + d, math.hypot(lx, sy)) for sy in (0.025, -0.025) for d in (-0.003, 0.003)])
for _ in range(3):
    g.look_color(gap, [(1.2, 0.0)])
check('black poles with a white wall between them (no depth anywhere): the strip stays on the poles, not white',
      gap.seen_col.get('white', 0) == 0 and gap.near_sum.get('white', 0) < gap.near_sum.get('black', 0), (gap.looks, gap.seen_col, gap.near_sum))
g.scan = None

# 8-33. 見回った候補がどれもゴールの色に見えないとき、タッチの前に見ていない所を最大 HUNT_MAX 秒探し続ける
#       (所有者の判断 2026-12-28。実機の走行 ae: 本物の白い G1 は壁の向こうで 4 回しか見えず、見えた候補から選んだ)
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g.cam_on = True
g.explored_all = False
dummy = nv.Cand(1.0, 0.5, 1)
dummy.looks, dummy.seen_col, dummy.near_sum = 5, {'black': 5}, {'black': 4.0, 'white': 0.25}
g.cands3.append(dummy)
see(g, dummy, 1, 30)
hunts = [g.hunt(1, 0.5 * i) for i in range(4)]
check('no candidate looks white: search on before touching', g.by_kind.get(1) is dummy and hunts == [True] * 4 and g.hunting, (hunts, g.by_kind))
for i in range(4, 200):
    if not g.hunt(1, 0.5 * i):
        break
check(f'the search goes on for at most {nv.HUNT_MAX:.0f} s', abs(g.hunt_used.get(1, 0) - nv.HUNT_MAX) <= 0.6 and not g.hunting,
      (g.hunt_used, g.hunting))
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g.cam_on, g.explored_all = True, False
white = nv.Cand(1.0, 0.5, 1)
white.looks, white.seen_col, white.near_sum = 5, {'white': 5}, {'white': 4.0}
g.cands3.append(white)
see(g, white, 1, 30)
check('a candidate clearly looks white: no search, go to touch', not g.hunt(1, 0.0))
g.cands3[0].seen_col, g.cands3[0].near_sum = {'black': 5}, {'black': 4.0, 'white': 0.25}
g.explored_all = True
check('the whole area already searched: no search, go to touch', not g.hunt(1, 0.0))

# 8-34. 探し続けている間に、見ていない所の境目が無ければ、NONE_WAIT 秒の後に「全域を見終えた」として探すのをやめる
#       (実機の走行 af 2026-12-28: 待ち始めの時刻を毎回消し、境目が無いまま 60 秒止まっていた)
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g.cam_on, g.explored_all = True, False
dk = nv.Cand(1.0, 0.5, 1)
dk.looks, dk.seen_col, dk.near_sum = 5, {'black': 5}, {'black': 4.0, 'white': 0.25}
g.cands3.append(dk)
see(g, dk, 1, 30)
g.frontier, g.frontier_t, g.frontier_since, g.none_since = None, -1e9, 0.0, None
g.failed, g.retried = [], True
g.pick_frontier = lambda: None
g.pick_peek = lambda: None
g.no_path, g.nopath_since = False, None
g.send = lambda v, w, ramp=True: None
g.pause_until, g.view_pt, g.rc_pt = None, None, None
g.survey = lambda k, t: False
g.update_map = lambda: False
g.publish_map = g.detect_pole = g.sort_hits = lambda *a: None
g.clear_around = g.keep_out = lambda *a: None
g.checked = lambda k, t: False
g.move_to = lambda t, ns: None
g.announced = set()
t, stopped = 0.0, None
while t < 30.0:
    g.control(t, 0.0)
    if g.explored_all and stopped is None:
        stopped = t
    t += 0.1
check('searching on with no frontier left: stops after about NONE_WAIT s, not after HUNT_MAX s',
      stopped is not None and stopped <= nv.NONE_WAIT + 1.0, (stopped, g.hunt_used))

# 8-35. 全域を調べても G3 がないときは、最後の手として、壁の端とした候補も G3 の候補にする
#       (実機の走行 ai 2026-12-28: 黒い G3 が壁から 0.2〜0.3 m にあり、壁の端として外され、G3 を飛ばした)
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g.ring_clear = lambda c: False
g3 = nv.Cand(0.5, 0.5, 3)
g.cands3.append(g3)
see(g, g3, 3, 14)
check('a 3-pole candidate beside a wall is not G3 at first', g.by_kind.get(3) is None, g.by_kind)
check('last resort: it becomes G3 when the whole area is searched', g.last_resort(3) and g.by_kind.get(3) is g3, g.by_kind)
check('the last resort is used only once', not g.last_resort(3))
g = make()
g.ring_clear = lambda c: False
check('no wall-end candidate: nothing to fall back on', not g.last_resort(3) and 3 not in g.ring_off)

# 8-36. 全域を調べても G3 がないとき、3 本に見えていなくても、よく見えた候補 (壁のそばでも) に近づいて数え直す。
#       最後の手は、3 本に LAST_RESORT_N 回以上見えたものか、数え直したものだけ
#       (実機の走行 aj 2026-12-28: 本物の黒い G3 は 1 本に 200 回、2 本に 41 回。3 本に 3 回だけの、壁の向こうの物を選んだ)
g = make()
nv.markers.set_colors(['white', 'white', 'black'])
g.ring_clear = lambda c: False
g.rc_often = {}
hidden = nv.Cand(0.5, 0.5, 1)
for cnt, times in ((1, 200), (2, 41)):
    for _ in range(times):
        hidden.observe(hidden.x, hidden.y, cnt)
weak = nv.Cand(-0.4, -1.5, 3)
for cnt, times in ((1, 41), (2, 11), (3, 3)):
    for _ in range(times):
        weak.observe(weak.x, weak.y, cnt)
rare = nv.Cand(1.5, 0.0, 1)
for _ in range(20):
    rare.observe(rare.x, rare.y, 1)
real2 = nv.Cand(-0.5, -0.5, 2)                     # 本物の G2 (2 本に 412 回)
for _ in range(412):
    real2.observe(real2.x, real2.y, 2)
g.cands3 += [real2, hidden, weak, rare]
g.classify()
check('last resort skips a candidate seen as 3 poles only 3 times', not g.last_resort(3) and g.by_kind.get(3) is None, g.by_kind)
g.ring_off = set()
# 所有者 2027-01-02 から、2 本に 412 回の壁のそばの候補も G2 にならないため、近い方の real2 を数え直しに選ぶ
check('after searching the whole area: go near an often-seen candidate beside a wall to count again', g.pick_recount(3, unsure=True) in (hidden, real2))
g.rc_done.add(id(hidden))
check('a candidate seen only 20 times in all is not approached', g.pick_recount(3, unsure=True) is not rare)
for _ in range(4):
    hidden.observe(hidden.x, hidden.y, 3)
g.classify()
check('recounted and seen as 3 poles: the last resort takes it', g.last_resort(3) and g.by_kind.get(3) is hidden, g.by_kind)

# 8-37. 地図を作り直しても道がないとき、「行けない」の前に、壁からの距離を縮めて狭い道を試す
#       (実機の走行 ak 2026-12-28: 壁のそばの G3 へは狭い道しかなく、「行けない」とした)
g = make()
g.score = np.zeros((nv.N, nv.N), np.int16)
g.low = []
g.inflate_r, g.inflate_k = nv.gridmap.INFLATE, g._disk(nv.gridmap.INFLATE)
row = nv.N // 2
# すき間の中心から壁の升目までを、狭い道の距離より長く、ふだんの距離より短くする (ロボットの大きさは設定で変わる)
cells = int(nv.NARROW_INFLATE / nv.RES) + 1
assert nv.NARROW_INFLATE < cells * nv.RES < nv.gridmap.INFLATE, (nv.NARROW_INFLATE, nv.gridmap.INFLATE)
half = cells - 1
c0 = nv.N // 2
g.score[row, :c0 - half] = nv.OCC_TH                   # 壁にすき間 (gap) が 1 つ
g.score[row, c0 + half + 1:] = nv.OCC_TH
g.set_inflate(nv.gridmap.INFLATE)
check('a narrow gap is closed at the usual distance from walls', g.blocked[row, c0])
g.no_path, g.nopath_since, g.nopath_reset, g.narrow = True, None, set(), set()
g.forget_map = lambda: None
gave = []
g.give_up = lambda k, why: gave.append(k)
for t in (0.0, 10.1, 10.2, 20.3):
    g.watch_no_path(3, t)
check('no path after rebuilding the map: try a narrow way first', 3 in g.narrow and not gave and not g.blocked[row, c0],
      (g.narrow, gave))
for t in (20.4, 30.5):
    g.watch_no_path(3, t)
check('still no path on the narrow way: unreachable', gave == [3], gave)
g.set_inflate(nv.gridmap.INFLATE)
check('the usual distance is restored', g.blocked[row, c0])

# 8-38. 数え直しに行く所は、横と手前が通れなければ、全周から探す (実機の走行 al 2026-12-28: 壁のそばの G3 で 3 か所とも通れず、飛ばした)
g = make()
g.ring_clear = lambda c: False
g.cam_on = False
g.pose = (0.0, 0.0, 0.0)
g.rc_cand, g.rc_pt, g.rc_since = None, None, None
g.path = []
g.move_to = lambda t, ns: None
g.blocked = np.ones((nv.N, nv.N), bool)
far = nv.Cand(1.0, 0.0, 1)
for cnt, times in ((1, 45), (2, 33)):
    for _ in range(times):
        far.observe(far.x, far.y, cnt)
g.cands3.append(far)
free_pt = (far.x + nv.VIEW_STAND, far.y)                # 候補の向こう側 (180°) だけ空いている
cy, cx = g.cell(free_pt)
g.blocked[cy, cx] = False
check('only the far side is free: still goes there to count again', g.recount(3, 0.0, False, unsure=True) and g.rc_pt is not None
      and math.hypot(g.rc_pt[0] - free_pt[0], g.rc_pt[1] - free_pt[1]) < 0.06, g.rc_pt)

# 8-39. 壁のそばで 3 本に 18 回見えた候補は、最後の手で G3 にする。輪の調べに一度落ちた候補は、ずっと落ちる
#       (実機の走行 am 2026-12-28: 本物の G3 は 1:357・2:105・3:18 だったが、別の物を先に見に行き、地図を作り直した後に壁の向こうの物を G3 にした)
g = make()
g.ring_clear = lambda c: False
g.cam_on = False
g.pose = (0.0, 0.0, 0.0)
one = nv.Cand(0.5, 0.0, 1)
for _ in range(342):
    one.observe(one.x, one.y, 1)
g3w = nv.Cand(1.5, 0.0, 1)
for cnt, times in ((1, 357), (2, 105), (3, 18)):
    for _ in range(times):
        g3w.observe(g3w.x, g3w.y, cnt)
r2 = nv.Cand(-0.7, -0.5, 2)                        # 本物の G2
for _ in range(400):
    r2.observe(r2.x, r2.y, 2)
r1 = nv.Cand(-1.2, 0.6, 1)                         # 本物の G1
for _ in range(500):
    r1.observe(r1.x, r1.y, 1)
g.cands3 += [r1, r2, one, g3w]
g.classify()
check('the wall-side candidate seen as 3 poles 18 times is taken by the last resort', g.last_resort(3) and g.by_kind.get(3) is g3w,
      g.by_kind)
# 輪の調べに一度落ちた候補は、地図を作り直して壁が消えても、輪の調べを通らない
g = make()
calls = iter([False, True])
g.ring_clear = lambda c: next(calls)
w = nv.Cand(0.0, 1.0, 3)
check('a candidate that once failed the ring check keeps failing it after the map is cleared', not g.ring_ok(w) and not g.ring_ok(w))

# 8-40. 全域を調べてもゴールがないとき、壁沿いに動いて壁の裏をのぞく (所有者の案 2026-12-28)。
#       壁のそばの升目は通れないため「境目」にならない、まだ見ていない所も、のぞく先にする (実機の走行 aj〜an)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)          # 見た、空いている所
g.low = []
g.searched = np.ones((nv.N, nv.N), bool)
g.peek_done = np.zeros((nv.N, nv.N), bool)
g.failed = []
c0 = nv.N // 2
wall_x = c0 + int(0.6 / nv.RES)                        # ロボットの 0.6 m 前に壁。その裏に、壁で囲まれた、まだ見ていない所
g.score[c0 - 21:c0 + 22, wall_x:wall_x + 31] = nv.OCC_TH
g.score[c0 - 20:c0 + 21, wall_x + 1:wall_x + 30] = 0
h = int(nv.gridmap.INFLATE / nv.RES) - 1               # 手前の壁に狭いすき間 (ふだんの距離では通れない)
g.score[c0 - h:c0 + h + 1, wall_x] = -5
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
cy0, cx0 = g.cell(g.pose)
assert (cy0, cx0) == (c0, c0), (cy0, cx0)
check('behind a wall: no frontier, since the free cells next to it are too close to the wall', g.pick_frontier() is None)
p = g.pick_peek()
check('behind a wall: a place to look from is found in front of the narrow gap', p is not None and p[0] > 0.2 and abs(p[1]) < 0.3, p)
g.peek_pt = p
g.end_peek()
p2 = g.pick_peek()
check('a place already looked from is not picked again', p2 is None or math.hypot(p2[0] - p[0], p2[1] - p[1]) > nv.PEEK_STAND, (p, p2))

# 8-41. 棒の影 (棒の裏の小さな見えない所) は、のぞく先にしない。のぞきに行く途中で地図を作り直しても、時間で終える
#       (実機の走行 ao 2026-12-28: タッチした G2 のそばの影へ行こうとして近づけず、地図を作り直すたびに続け、220 秒くり返した)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.searched = np.ones((nv.N, nv.N), bool)
g.peek_done = np.zeros((nv.N, nv.N), bool)
g.failed = []
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
pole = nv.Cand(0.8, 0.0, 2)
g.cands3.append(pole)
py_, px_ = g.cell((0.8, 0.0))
g.score[py_ - 1:py_ + 2, px_ + 1:px_ + 4] = 0          # 棒の裏の、小さな見えない所
check('the shadow behind a pole is not a place to look from', g.pick_peek() is None)
g.peek_pt, g.peek_since, g.peek_at, g.peek_np = (1.5, 0.0), 0.0, None, None
g.no_path = False
g.explored_all = False
g.move_to = lambda t, ns: None
g.send = lambda v, w, ramp=True: None
check('an ongoing peek is kept going', g.peek(3, 1.0, False) and g.peek_pt is not None)
g.peek(3, nv.PEEK_TIMEOUT + 1.0, False)
check('an ongoing peek ends on its time limit', g.peek_pt is None)

# 8-42. 実物: タッチの距離でも、ゴールとの間に壁があればタッチとしない (実機の走行 ap 2026-12-28: 壁の手前 25 cm で G3 とした)
g = make()
g.pose = (0.0, 0.0, 0.0)
g.path = []
real_before = nv.nav_base.REAL
nv.nav_base.REAL = True
goal = (0.25, 0.0)
lx = goal[0] - nv.nav_base.SCAN_X
g.scan = ScanAt([(0.0, lx - 0.03), (0.005, lx - 0.03), (-0.005, lx - 0.03)])   # 棒そのもの
check('a clear line to the goal: a touch', not g.wall_between(3, goal) and 3 not in g.behind_wall)
g.scan = ScanAt([(0.0, lx - 0.13), (0.005, lx - 0.13), (-0.005, lx - 0.13)])   # 手前 13 cm に壁
check('a wall between the robot and the goal: not a touch, and its nearby walls are kept', g.wall_between(3, goal) and 3 in g.behind_wall)
g.scan = ScanAt([(0.0, 0.05), (0.005, 0.05), (-0.005, 0.05)])                  # 壁に寄りすぎて測れない (range_min 以下)
check('too close to the wall to measure: still a wall between', g.wall_between(3, goal))
g.scan = ScanAt([], far=float('inf'))                                              # ゴールの向きに何も返らない
check('no laser return after a wall was seen: still a wall between', g.wall_between(3, goal))
nv.nav_base.REAL = real_before
g.scan = None

# 8-43. --search-from start: まだ見ていない所を、出発点から近い順に見に行く (所有者の案 2026-12-28)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.searched = np.ones((nv.N, nv.N), bool)
g.failed = []
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
g.start_xy = (-1.0, 0.0)
for cxm in (1.0, -1.6):                                 # ロボットの 1 m 前と、出発点の 0.6 m 後ろに、見ていない所
    cy, cx = g.cell((cxm, 0.0))
    g.score[cy - 3:cy + 4, cx - 3:cx + 4] = 0
order_before = nv.explore.SEARCH_FROM
nv.explore.SEARCH_FROM = 'robot'
pr = g.pick_frontier()
nv.explore.SEARCH_FROM = 'start'
ps = g.pick_frontier()
nv.explore.SEARCH_FROM = order_before
check('robot order: the unexplored place nearest the robot first', pr is not None and pr[0] > 0, pr)
check('start order: the unexplored place nearest the start point first', ps is not None and ps[0] < -1.0, ps)

# 8-44. 実物: その本数に少ししか見えていない候補は、最後のゴールでも近くで別の向きから確かめ、それでも少なければ使わない
#       (実機の走行 aq 2026-12-28: 3 本に 3 回だけ見えた椅子のキャスターを、確かめずに G3 としてタッチした)
real_before = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.pose = (0.0, 0.0, 0.0)
caster = nv.Cand(0.3, 0.0, 3)
for cnt, times in ((1, 65), (2, 5), (3, 3)):
    for _ in range(times):
        caster.observe(caster.x, caster.y, cnt)
g.cands3.append(caster)
g.blocked = np.zeros((nv.N, nv.N), bool)
g.path = []
g.by_kind[3] = caster
caster.kind = 3
check('weakly seen G3: not touched before a close check', not g.checked(3, 0.0))
caster.views = [0.0, math.radians(40)]
check('weakly seen G3 even from another direction: not used', not g.checked(3, 1.0) and id(caster) in g.rejected and g.by_kind.get(3) is None,
      (g.rejected, g.by_kind))
g = make()
g.pose = (0.0, 0.0, 0.0)
sure = nv.Cand(0.3, 0.0, 3)
for _ in range(20):
    sure.observe(sure.x, sure.y, 3)
g.cands3.append(sure)
g.by_kind[3] = sure
sure.kind = 3
check('G3 seen as 3 poles often: touched without the extra check', g.checked(3, 0.0))
nv.nav_base.REAL = real_before

# 8-45. 境目がなくなったら、「探し終えた」とする前に、壁で見えない所をのぞく (所有者の要望 2026-12-28:
#       まず、出発点に近い壁で見えない所を確かめる。実機の走行 ar: 壁の向こうの物を G3 とし、のぞかずに 240 秒かけた)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.searched = np.ones((nv.N, nv.N), bool)
g.peek_done = np.zeros((nv.N, nv.N), bool)
g.failed, g.retried = [], True
c0 = nv.N // 2
wall_x = c0 + int(0.6 / nv.RES)
g.score[c0 - 21:c0 + 22, wall_x:wall_x + 31] = nv.OCC_TH
g.score[c0 - 20:c0 + 21, wall_x + 1:wall_x + 30] = 0
h = int(nv.gridmap.INFLATE / nv.RES) - 1
g.score[c0 - h:c0 + h + 1, wall_x] = -5
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
g.frontier, g.frontier_t, g.frontier_since, g.none_since = None, -1e9, 0.0, None
g.explored_all = False
g.no_path = False
g.rc_cand, g.rc_pt = None, None
g.skip = lambda k, why: None
g.send = lambda v, w, ramp=True: None
g.move_to = lambda t, ns: None
t = 0.0
while t < nv.NONE_WAIT + 1.0:
    g.seek_frontier(3, t, False)
    t += 0.1
check('no frontier left: look behind the wall before the area counts as searched', g.peek_pt is not None and not g.explored_all,
      (g.peek_pt, g.explored_all))

# 8-46. 壁に寄ったときも、壁の升目を通る道を計画しない。間に壁のあるゴールでは、ゴールのまわりの点を無視する範囲を狭める
#       (実機の走行 as 2026-12-28: G3 の手前の壁にぶつかり、壁をゴールの近くまで押してタッチとした)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.cost = np.ones((nv.N, nv.N), np.float32)
c0 = nv.N // 2
g.score[c0 - 8:c0 + 9, c0 + 2] = nv.OCC_TH             # ロボットの 0.10 m 前に、幅 0.85 m の壁
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
g.stage = 2
goal = (0.30, 0.0)
g.target_o = lambda: goal
path = g.plan()
walls = [p for p in (path or []) if g.score[g.cell(p)] >= nv.OCC_TH]
check('next to a wall: the path goes round it, not through its cells', path is not None and not walls, (len(path or []), walls[:3]))
g.behind_wall = set()
check('a goal without a wall between: points within R_GOAL of it are ignored', abs(g.MARKER_R - nv.R_GOAL) < 1e-9)
g.behind_wall = {3}
check('a goal with a wall between: only points near its poles (pole_clear) are ignored', abs(g.MARKER_R - g.pole_clear(3)) < 1e-9)

# 8-47. 近づけないゴールを、ほかの候補に替える前に、狭い道を試す
#       (実機の走行 at 2026-12-28: 壁の向こうの本物の G3 を地図の作り直し 1 回で外し、椅子のキャスターを G3 とした)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.inflate_r, g.inflate_k = nv.gridmap.INFLATE, g._disk(nv.gridmap.INFLATE)
g.narrow, g.stalls, g.path = set(), {}, []
g.stage = 2
real3 = nv.Cand(0.5, 0.5, 3)
caster3 = nv.Cand(-1.5, 0.5, 3)
for _ in range(28):
    real3.observe(real3.x, real3.y, 3)
for _ in range(14):
    caster3.observe(caster3.x, caster3.y, 3)
g.cands3 += [real3, caster3]
g.by_kind[3] = real3
real3.kind = 3
g.note_stall()
check('cannot get near G3: try a narrow way before switching', g.by_kind.get(3) is real3 and 3 in g.narrow
      and abs(g.inflate_r - nv.NARROW_INFLATE) < 1e-9, (g.narrow, g.inflate_r))
g.note_stall()
check('still cannot get near on the narrow way: switch to the next candidate', id(real3) in g.rejected, g.by_kind)

# 8-48. 壁の向こうのゴールへは、壁を突き抜けず、回り込んでタッチできる所へ行く
#       (実機の走行 au 2026-12-28: G3 の棒は中心から 0.06 m、壁は 0.10 m。0.12 m の壁を消す範囲で壁に穴があき、
#       ゴールのまわりは膨らませた壁を通れるとしていたため、穴を通る 0.29 m の道を引いては壁の前で止まり、160 秒動けなかった)
sp0 = nv.markers.SPACING
nv.markers.SPACING = 0.10
tr0 = nv.TOUCH_ROBOT
nv.TOUCH_ROBOT = nv.ROBOT_R + nv.MARKER_BASE_R + nv.TOUCH_MARGIN     # 実機のタッチの距離 (壁の向こうの判断は実機だけ)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.cost = np.ones((nv.N, nv.N), np.float32)
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
g.stage = 3
goal = (0.27, 0.0)
c0 = nv.N // 2
wx = g.cell((0.17, 0.0))[1]
g.score[c0 - 8:c0 + 9, wx] = nv.OCC_TH                   # ロボットの 0.17 m 前に、幅 0.85 m の壁 (ゴールの中心から 0.10 m)
g.set_inflate(nv.gridmap.INFLATE)
g.soft_k = g._disk(nv.gridmap.SOFT)
g.behind_wall = {3}
g.current = lambda: 3
g.known = lambda k: goal if k == 3 else None
g.target_o = lambda: goal
g.view_pt, g.hunting = None, False
check('the pole ring of G3 (spacing 0.10) is cleared, not the wall 0.10 m away', g.pole_clear(3) < 0.095, g.pole_clear(3))
g.clear_around(goal, g.pole_clear(3))
check('clearing around G3 keeps the wall in front of it', int((g.score[c0 - 8:c0 + 9, wx] >= nv.OCC_TH).sum()) == 17)
ends = g.end_cells()
check('touch places for G3 lie on the open side of the wall', bool(ends) and all(g.center(e)[0] > 0.17 for e in ends), len(ends or ()))
path = g.plan()
cells = [g.cell(p) for p in (path or [])]
cross = [c for c in cells if c[1] == wx and c0 - 8 <= c[0] <= c0 + 8]
check('the path goes round the wall, not through it', path is not None and not cross and cells[-1] in ends, (len(cells), cross[:3]))
g.path = path or []
check('a fresh path next to the wall is not judged blocked at once', not g.path_blocked())
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True                                  # 実機: 間に壁があると分かる前から、棒の輪だけを無視する (走行 av: 壁にぶつかった)
g.behind_wall = set()
check('real robot: only points near the poles are ignored, also before a wall is found', abs(g.MARKER_R - g.pole_clear(3)) < 1e-9 and g.MARKER_R < 0.10, g.MARKER_R)
check('real robot: wheel slip on the marker base is not taken as a low obstacle', g.BASE_R >= nv.MARKER_BASE_R)
ends2 = g.end_cells()
check('real robot: touch places are used before a wall is found', bool(ends2) and all(g.center(e)[0] > 0.17 for e in ends2), len(ends2 or ()))
g.behind_wall = {3}
nv.nav_base.REAL = real0
nv.markers.SPACING = sp0
nv.TOUCH_ROBOT = tr0
blk = np.zeros((4, 4), bool)
blk[0, 1] = blk[1, 0] = True
check('a diagonal step between two wall cells is not allowed', not g.edge_free(blk, (0, 0), (1, 1)) and g.edge_free(blk, (2, 2), (3, 3)))
g.path = [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5)]
check('the length left on the path is measured from the robot', abs(g.path_left() - 1.0) < 1e-6, g.path_left())
g.low = [(0.30, 0.30)]
g.score[:] = -5
g.score[g.cell((0.0, 0.5))] = nv.OCC_TH
g.clear_around((0.0, 0.5), 0.1)
check('clearing around a goal keeps the low objects found by wheel slip', bool(g.blocked[g.cell((0.30, 0.30))]))

# 8-49. 実機: 狭い道しかないときだけ狭い道を通る。広い道があれば広い道を通る
#       (実機の走行 aw 2026-12-28: 決まった幅では G3 への道がなく、狭い道を試すまでに地図の作り直しと待ちで 60 秒以上使った)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.soft_k = g._disk(nv.gridmap.SOFT)
check('real robot: each goal starts at least WALL_MIN_REAL (0.14 m, the owner 2026-12-30) from walls', nv.WALL_MIN_REAL - 1e-9 <= g.base_inflate() <= max(nv.NARROW_INFLATE, nv.WALL_MIN_REAL) + 1e-9, g.base_inflate())
g.inflate_r, g.inflate_k = nv.gridmap.INFLATE, g._disk(nv.gridmap.INFLATE)
g.use_base_inflate()
src = open(nv.__file__, encoding='utf-8').read()
check('real robot: the first goal also uses the narrow no-go distance (run bl 2026-12-29)',
      abs(g.inflate_r - g.base_inflate()) < 1e-9 and src.count('self.use_base_inflate()') >= 2, g.inflate_r)
c0 = nv.N // 2
gap = int(round(2 * (nv.NARROW_INFLATE + 0.03) / nv.RES)) + 1       # NARROW では通れ、INFLATE では通れない隙間
g.score[c0 - 20:c0 + 21, c0 + 6] = nv.OCC_TH
g.score[c0 - gap // 2:c0 - gap // 2 + gap, c0 + 6] = -5               # 壁の真ん中に狭い隙間
g.set_inflate(g.base_inflate())
g.pose = (0.0, 0.0, 0.0)
goal = (0.8, 0.0)
g.target_o = lambda: goal
g.end_cells = lambda: None
p1 = g.plan()
check('only a narrow way: the path goes through the gap', p1 is not None and len(p1) < 30, len(p1 or []))
g.score[c0 + 21:, c0 + 6] = -5                                          # 壁の上の端が開く: 遠回りだが広い道ができる
g.score[c0 - 20:c0 + 21, c0 + 6] = nv.OCC_TH
g.score[c0 - gap // 2:c0 - gap // 2 + gap, c0 + 6] = -5
g.score[c0 + 6:c0 + 21, c0 + 6] = -5
g.set_inflate(g.base_inflate())
p2 = g.plan()
near = [p for p in (p2 or []) if abs(p[0] - (c0 + 6 + 0.5) * nv.RES + nv.gridmap.SIZE) < 0.06 and abs(p[1]) < 0.15]
check('a wide way as well: the path avoids the narrow gap', p2 is not None and not near, (len(p2 or []), near[:2]))
nv.nav_base.REAL = real0

# 8-50. 実機: 推定の中心が数 cm ずれ、棒の点が壁の升目になっても、タッチできる所が残る
#       (実機の走行 ax 2026-12-28 の「道なし」の原因の候補として確かめた。この形では再現せず、原因は別)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
sp0 = nv.markers.SPACING
nv.markers.SPACING = 0.10
tr0 = nv.TOUCH_ROBOT
nv.TOUCH_ROBOT = nv.ROBOT_R + nv.MARKER_BASE_R + nv.TOUCH_MARGIN
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.soft_k = g._disk(nv.gridmap.SOFT)
goal = (0.5, 0.0)
for a in (0.0, 2.1, 4.2):                                 # 推定の中心から 0.09 m に写った棒の点
    g.score[g.cell((goal[0] + 0.09 * math.cos(a), goal[1] + 0.09 * math.sin(a)))] = nv.OCC_TH
g.set_inflate(g.base_inflate())
g.pose = (0.0, 0.0, 0.0)
g.stage = 3
g.behind_wall = set()
g.current = lambda: 3
g.known = lambda k: goal if k == 3 else None
g.target_o = lambda: goal
g.view_pt, g.hunting = None, False
ends = g.end_cells()
check('poles mapped a little off the centre: touch places remain', bool(ends), len(ends or ()))
path = g.plan()
check('poles mapped a little off the centre: a path to a touch place is found', path is not None and g.cell(path[-1]) in ends)
nv.markers.SPACING = sp0
nv.TOUCH_ROBOT = tr0
nv.nav_base.REAL = real0

# 8-51. 実機: 道がないとき、ゴールと決まっていない候補の台のまわりは通れるとする。ゴールと決まった候補の台は避けたまま
#       (実機の走行 ay 2026-12-28: G1 の台と、1 本に 12 回見えただけの物のまわりの範囲が通り道を閉じ、G3 へ行けなかった)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.soft_k = g._disk(nv.gridmap.SOFT)
g.set_inflate(g.base_inflate())
g.pose = (0.0, 0.0, 0.0)
g.stage = 3
g.view_pt = None
g1c = nv.Cand(0.6, 0.4, 1); g1c.kind = 1
junk = nv.Cand(0.6, -0.4, 1)
g.cands3 = [g1c, junk]
g.by_kind = {1: g1c}
g.known = lambda k: (1.5, 0.0) if k == 3 else ((0.6, 0.4) if k == 1 else None)
g.keep_out(3)
check('real robot: the bases of all pole-like candidates are kept away from at first', bool(g.blocked[g.cell((0.6, 0.4))]) and bool(g.blocked[g.cell((0.6, -0.4))]))
g.no_path, g.nopath_since = True, None
g.watch_no_path(3, 10.0)
g.blocked = g._dilate(g.with_low(g.score >= nv.OCC_TH), g.inflate_k)
g.keep_out(3)
check('no path: only the bases of candidates decided as goals are kept away from', 3 in g.loose_keep
      and bool(g.blocked[g.cell((0.6, 0.4))]) and not bool(g.blocked[g.cell((0.6, -0.4))]))
nv.nav_base.REAL = real0

# 8-52. 実機の最後の寄せ: ゴールのそばでは、いま見えている棒でゴールの位置を直す。となりの壁の端は棒に数えない
#       (所有者の選択 2026-12-28、実機の走行 az: 推定の中心から 0.25 m でタッチとしたが、本物の G3 から外れていた)
def cast_scan(circles, segs=(), far=3.0):
    sc = ScanAt([], far=far)
    ox = nv.nav_base.SCAN_X
    for i in range(720):
        a = i * sc.angle_increment
        dx, dy = math.cos(a), math.sin(a)
        best = far
        for (cx, cy, rr) in circles:
            fx, fy = cx - ox, cy
            tca = fx * dx + fy * dy
            d2 = fx * fx + fy * fy - tca * tca
            if tca > 0 and d2 <= rr * rr:
                best = min(best, tca - math.sqrt(rr * rr - d2))
        for (x1, y1, x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            tt = ((x1 - ox) * ey - y1 * ex) / den
            uu = ((x1 - ox) * dy - y1 * dx) / den
            if tt > 0 and 0 <= uu <= 1:
                best = min(best, tt)
        sc.ranges[i] = best
    return sc
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
sp0 = nv.markers.SPACING
nv.markers.SPACING = 0.10
g = make()
g.pose = (0.0, 0.0, 0.0)
g.pose_at = lambda t: g.pose
g.stamp_of = lambda m: 0.0
ctr = (0.50, 0.05)
ring = 0.10 / (2 * math.sin(math.pi / 3))
poles = [(ctr[0] + ring * math.cos(a), ctr[1] + ring * math.sin(a)) for a in (0.0, 2 * math.pi / 3, 4 * math.pi / 3)]
c3 = nv.Cand(0.42, 0.0, 3); c3.kind = 3
g.by_kind = {3: c3}
g.scan = cast_scan([(px, py, 0.015) for px, py in poles], segs=[(0.40, -0.12, 0.40, -0.60)])   # 3 本と、そばの壁 (端が 0.12 m)
got = g.final_approach(3, (0.42, 0.0))
check('final approach: the centre is corrected from the 3 poles seen now', math.hypot(got[0] - ctr[0], got[1] - ctr[1]) < 0.02, got)
check('final approach: the candidate keeps the corrected centre', math.hypot(c3.x - ctr[0], c3.y - ctr[1]) < 0.02)
far_pole = max(poles, key=lambda p: p[0])
c3.x, c3.y = 0.42, 0.0
g.scan = cast_scan([(px, py, 0.015) for px, py in poles if (px, py) != far_pole])               # 奥の 1 本が見えない
got = g.final_approach(3, (0.42, 0.0))
check('final approach: with 2 of 3 poles seen, the centre is put beyond them', math.hypot(got[0] - ctr[0], got[1] - ctr[1]) < 0.02, got)
g.scan = cast_scan([], segs=[(0.40, -0.12, 0.40, -0.60)])                                        # 壁の端だけ
check('final approach: only the end of a wall is seen, so the estimate is kept', g.final_approach(3, (0.42, 0.0)) == (0.42, 0.0))
g.pose = (-1.0, 0.0, 0.0)
check('final approach: far from the goal, the estimate is kept', g.final_approach(3, (0.42, 0.0)) == (0.42, 0.0))
g.scan = None
nv.markers.SPACING = sp0
nv.nav_base.REAL = real0

# 8-53. 水平展開: explore の棒の見分けも、スキャンの継ぎ目 (0°) をまたぐ棒を 1 本として見つける
class _Hdr:
    class stamp:
        sec, nanosec = 1, 0
g = make()
g.pose = (0.0, 0.0, 0.0)
g.pose_at = lambda t: g.pose
g.det_stamp = None
got = []
g.add_candidate = lambda ox, oy: got.append((ox, oy))
sc = cast_scan([(1.0 + nv.nav_base.SCAN_X, 0.0, 0.015)], far=3.0)   # 真正面 (継ぎ目) に棒 1 本
sc.header = _Hdr
sc.range_max = 30.0
g.scan = sc
nv.explore.ExploreNavigator.detect_pole(g)
check('explore: a pole on the scan seam is found once', len(got) == 1 and abs(got[0][0] - (1.0 + nv.nav_base.SCAN_X)) < 0.03, got)
g.scan = None

# 8-54. 実機: タッチの前に、その場でゴールの方を向き、止まってから写真を撮る (所有者の依頼 2026-12-28、実機の走行 ba)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.face = {}
sent = []
g.send = lambda v, w: sent.append((v, w))
g.pose = (0.0, 0.0, 0.0)
goal = (0.0, 0.25)                                         # 左 90° にゴール
check('facing: the goal is to the left, so the robot turns left on the spot', g.face_goal(3, goal, 10.0) and sent[-1][0] == 0.0 and sent[-1][1] > 0)
g.pose = (0.0, 0.0, math.radians(85))
check('facing: aligned, the robot stops and waits for a new camera picture', g.face_goal(3, goal, 11.0) and sent[-1] == (0.0, 0.0))
check('facing: after the wait, the touch goes ahead', not g.face_goal(3, goal, 11.0 + nv.FACE_SETTLE + 0.01))
g.face = {}
g.pose = (0.0, 0.0, math.pi)
for tt in range(int(nv.FACE_TIMEOUT) + 1):                  # 毎秒呼ばれる (止まらずに向き続けている)
    g.face_goal(2, goal, float(tt))
check('facing: if turning takes too long, the touch goes ahead anyway', not g.face_goal(2, goal, nv.FACE_TIMEOUT + 0.1))
nv.nav_base.REAL = real0

# 8-55. 壁の影の縁に棒の形の候補が並んでも、壁の裏をのぞく。外すのは、棒のまわりに収まる小さな影だけ
#       (実機の走行 bc 2026-12-28: 壁の端などの候補のまわりの縁を消したため、G1 を隠す壁の裏をのぞかず、黒いダミーを G1 とした)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low = []
g.soft_k = g._disk(nv.gridmap.SOFT)
g.searched = np.ones((nv.N, nv.N), bool)
g.peek_done = np.zeros((nv.N, nv.N), bool)
g.pose = (0.0, 0.0, 0.0)
g.known = lambda k: None
y0c, y1c = g.cell((0.0, -0.30))[0], g.cell((0.0, 0.30))[0]
wxc = g.cell((0.50, 0.0))[1]
g.score[y0c:y1c + 1, wxc] = nv.OCC_TH                              # 幅 0.6 m の壁
g.score[y0c:y1c + 1, wxc + 1:g.cell((2.80, 0.0))[1] + 1] = 0         # 壁の裏の見ていない所 (長さ 2.3 m)
g.set_inflate(nv.gridmap.INFLATE)
g.cands3 = [nv.Cand(xm, ym, 1) for xm in (0.8, 1.55, 2.3, 2.8) for ym in (-0.3, 0.3)] + [nv.Cand(2.8, 0.0, 1)]
pk = g.pick_peek()
check('the shadow of a wall with pole-like candidates along it is still looked into', pk is not None, pk)
small = np.zeros((6, 6), bool); small[0, :] = True
ins = np.zeros((6, 6), bool); ins[0, :3] = True
check('a part with too few cells outside the pole circles is dropped', not g.parts_with(small, ins, 4).any() and g.parts_with(small, ins, 3).any())

# 8-56. 見回りでは、壁のそばの候補も、よく見えていれば色を見る (白などのゴールだけ。黒は色で戻さない)
#       (実機の走行 bd 2026-12-28: 壁のすぐ裏の本物の白い G1 は 1 本に 54 回見えたが、壁のそばとして一度も色を見ず、黒いダミーにタッチした)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
sent = []
g.send = lambda v, w, **kw: sent.append((v, w))
dark = nv.Cand(0.8, -0.2, 1)
side = nv.Cand(0.0, 0.6, 1)
side.walled = True                                         # まわりの輪の調べを通らない (壁のそば)
g.cands3 += [dark, side]
camera_view(g, [(0.8, -0.2, (40, 40, 40))])
see(g, dark, 1, 5)
see(g, side, 1, 54)
check('survey: the wall-side candidate is not a G1 candidate before its colour is seen', g.by_kind.get(1) is dark and side not in g.alternatives(1, dark))
g.survey(1, 0.0)
check('survey: a wall-side candidate is not looked at (its colour would not make it a candidate; owner 2027-01-02)',
      side not in (g.sv_queue or []), [(o.x, o.y) for o in (g.sv_queue or [])])
g3 = make()
g3.send = lambda v, w, **kw: None
d3 = nv.Cand(0.8, -0.2, 3)
s3 = nv.Cand(0.0, 0.6, 3)
s3.walled = True
g3.cands3 += [d3, s3]
camera_view(g3, [(0.8, -0.2, (40, 40, 40))])
see(g3, d3, 3, 5)
see(g3, s3, 3, 54)
g3.survey(3, 0.0)
check('survey: a wall-side candidate is not looked at for a black goal', s3 not in (g3.sv_queue or []))

# 8-57. 色で外した候補を戻さない / 選んだばかりの候補を作り直しで外さない / 色で勝つ候補はすぐ外さない / 寄せでずれ続けない
#       (実機の走行 be 2026-12-29: 白の本物の G1 を選んで 14 秒後、前からの作り直しで「近づけない」と外し、
#        白に 31 回中 0 回の黒いダミーを G1 に戻してタッチした。寄せを重ねて目標が 50 cm 動いた)
nv.markers.set_colors(['white', 'white', 'black'])
T = [100.0]
g = make()
g.el = lambda: T[0]
g.narrow.add(1)                                            # 狭い道はもう試した
leg = nv.Cand(0.8, -0.2, 1)
white = nv.Cand(0.8, 0.2, 1)
third = nv.Cand(-0.5, -1.2, 1)
g.cands3 += [leg, white]
camera_view(g, [(0.8, -0.2, BLACK), (0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(leg, [(0.8, -0.2)])
    g.look_color(white, [(0.8, 0.2)])
see(g, leg, 1, 4)
see(g, white, 1, 5)
check('8-57: the whiter candidate is G1', g.by_kind.get(1) is white, str(g.lines[-2:]))
check('8-57: the black one, dropped for colour, is no alternative', leg not in g.alternatives(1, white))
g.cands3.append(third)
see(g, third, 1, 4)
T[0] = 110.0
g.note_stall()
check('8-57: a map rebuild 10 s after choosing G1 is not counted against it', g.stalls.get(id(white), 0) == 0 and g.by_kind.get(1) is white,
      g.stalls)
T[0] = 130.0
g.note_stall()
check('8-57: one rebuild does not drop the candidate that wins on colour', g.by_kind.get(1) is white, str(g.lines[-2:]))
g.note_stall(); g.note_stall()
check('8-57: after 3 rebuilds it is dropped', g.by_kind.get(1) is not white, (g.stalls, [(o.x, o.y, o.kind, o.n) for o in g.cands3], g.alternatives(1, white), g.lines[-3:]))
check('8-57: the black one dropped for colour does not come back as G1', g.by_kind.get(1) is not leg,
      (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y)))
g = make()
leg = nv.Cand(0.8, -0.2, 1)
white = nv.Cand(0.8, 0.2, 1)
g.cands3 += [leg, white]
camera_view(g, [(0.8, -0.2, BLACK), (0.8, 0.2, WHITE)])
for _ in range(3):
    g.look_color(leg, [(0.8, -0.2)])
    g.look_color(white, [(0.8, 0.2)])
see(g, leg, 1, 4)
see(g, white, 1, 5)
g.reject(white, 1, '近づけない', 'cannot be reached')
check('8-57: when the whiter G1 is rejected, the black one dropped for colour is not taken back', g.by_kind.get(1) is not leg,
      str(g.lines[-2:]))
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
sp0 = nv.markers.SPACING
nv.markers.SPACING = 0.10
g = make()
g.pose = (0.0, 0.0, 0.0)
g.pose_at = lambda t: g.pose
g.stamp_of = lambda m: 0.0
c1 = nv.Cand(0.40, 0.0, 1); c1.kind = 1
g.by_kind = {1: c1}
goal = (0.40, 0.0)
for step in range(6):                                      # 棒が 1 回ごとに 0.10 m ずつ横にずれて見える (隣の物を追う)
    g.scan = cast_scan([(0.40, 0.10 * (step + 1), 0.015)])
    goal = g.final_approach(1, goal)
check('8-57: repeated final approaches stay within FINAL_MATCH of the first estimate', math.hypot(goal[0] - 0.40, goal[1]) <= nv.FINAL_MATCH + 1e-6, goal)
g.scan = None
nv.markers.SPACING = sp0
nv.nav_base.REAL = real0

# 8-58. 近づけずに外した所のそばの候補は後回し (実機の走行 be 2026-12-29: 上の壁の出っ張り 3 つに次々に向かった)
g = make()
g.failed_at = [(0.0, 1.0)]
nearb = nv.Cand(0.1, 0.95, 1)
farb = nv.Cand(-1.0, -0.5, 1)
g.cands3 += [nearb, farb]
for _ in range(20):
    nearb.observe(nearb.x, nearb.y, 1)
see(g, farb, 1, 6)
check('8-58: a candidate near a spot that could not be reached is tried after the others', g.by_kind.get(1) is farb,
      (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y)))

# 8-59. 「行けない」と飛ばす前に、壁の端とした候補も試す。色がはっきり違う物は、色を見ていない物の後。
#       実機では、順番がまだのゴールを、台にぶつからない広さだけ避ける
#       (実機の走行 bf 2026-12-29: 壁の裏の白い G1 (1 本に 70 回、色は見ていない) を壁の端として使わずに G1 を飛ばした。
#        左回りの道は G3 の 0.40 m の範囲にふさがれていた)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
camera_view(g, [(0.8, -0.2, BLACK)])
far = nv.Cand(3.0, 1.0, 1)
dark_end = nv.Cand(0.8, -0.2, 1); dark_end.walled = True
real_g1 = nv.Cand(-0.5, 1.0, 1); real_g1.walled = True
g.cands3 += [far, dark_end, real_g1]
for _ in range(3):
    g.look_color(dark_end, [(0.8, -0.2)])
see(g, far, 1, 5)
for _ in range(900):
    dark_end.observe(dark_end.x, dark_end.y, 1)
see(g, real_g1, 1, 70)
g.stage = 1
g.known = lambda k: (g.by_kind[k].x, g.by_kind[k].y) if k in g.by_kind else None
check('8-59: the only free candidate is G1', g.by_kind.get(1) is far)
check('8-59: an often-seen wall end clearly not white is not taken as a free candidate', not g.free_or_vouched(dark_end, 1))
g.give_up(1, 'test')
check('8-59: giving up on it tries the wall-side candidates instead of skipping G1', g.stage == 1 and 1 not in g.unreachable)
check('8-59: of them, the one whose colour is not seen comes before the one clearly not white', g.by_kind.get(1) is real_g1,
      (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y), g.color_score(dark_end, 1), g.color_score(real_g1, 1), g.lines[-4:]))
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
check('8-59: real robot: a later goal is kept away from only by the marker base and 3 cm',
      abs(g.later_keep_r(1) - (nv.ROBOT_R + nv.MARKER_BASE_R + nv.BASE_CLEAR)) < 1e-9 and g.later_keep_r(1) < nv.KEEP_OUT, g.later_keep_r(1))
g.loose_keep.add(1)
check('8-59: real robot with no path: 1 cm', abs(g.later_keep_r(1) - (nv.ROBOT_R + nv.MARKER_BASE_R + nv.LOOSE_CLEAR)) < 1e-9)
nv.nav_base.REAL = False
check('8-59: Gazebo keeps KEEP_OUT (the referee counts a touch)', g.later_keep_r(1) == nv.KEEP_OUT)
nv.nav_base.REAL = real0

# 8-60. タッチの直前に色がはっきり違い、ほかに G1 になりうる候補があれば、タッチせずにそちらを試す。なければタッチする
#       (実機の走行 bh 2026-12-29: 白に 0/7 回の黒い棒に G1 としてタッチし、0.2 m 横の本物の白い G1 をやり直して時間切れ)
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
camera_view(g, [(0.8, -0.2, BLACK)])
blk = nv.Cand(0.8, -0.2, 1)
g.cands3.append(blk)
for _ in range(3):
    g.look_color(blk, [(0.8, -0.2)])
see(g, blk, 1, 5)
check('8-60: a lone black candidate is G1', g.by_kind.get(1) is blk)
check('8-60: with no other candidate, it is still touched', not g.wrong_color_at_touch(1, (blk.x, blk.y)) and g.by_kind.get(1) is blk)
wht = nv.Cand(1.0, 0.3, 1)
g.cands3.append(wht)
see(g, wht, 1, 12)
check('8-60: the black one stays G1 until the touch', g.by_kind.get(1) is blk, (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y)))
camera_view(g, [(0.8, -0.2, WHITE)])                        # 近くで向いて撮ると白い (走行 bi: 本物の G2)
check('8-60: if the picture taken now, facing it, looks white, it is touched after all', not g.wrong_color_at_touch(1, (blk.x, blk.y)) and g.by_kind.get(1) is blk)
camera_view(g, [(0.8, -0.2, BLACK)])
check('8-60: just before the touch, the clearly wrong colour puts it aside', g.wrong_color_at_touch(1, (blk.x, blk.y)))
check('8-60: the other candidate becomes G1', g.by_kind.get(1) is wht, (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y)))

# 8-62. 実機: 深度カメラで、レーザーより低い物を地図に書く。続けて写った所だけ。写らなくなれば消える。いま向かうゴールの台は書かない
#       (所有者の依頼 2026-12-29: 障害物にぶつかる前に、深度カメラの画像でも判断してほしい)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.cam = {'x': 0.061, 'y': 0.0, 'z': 0.102, 'focal_scale': 1.0}
g.cam_K = (587.6, 587.8, 320.0, 240.0)
g.pose = (0.0, 0.0, 0.0)
g.current = lambda: 1
g.known = lambda k: None
def box_depth(dist, top, half=0.10):
    """A box face dist ahead of the robot centre, from the floor up to top, half wide each side."""
    fx, fy, cx, cy = g.cam_K
    dd = dist - g.cam['x']
    img = np.zeros((480, 640), np.float32)
    for v in range(480):
        up = g.cam['z'] - (v - cy) * dd / fy
        if 0.0 <= up <= top:
            for u in range(640):
                if abs(-(u - cx) * dd / fx) <= half:
                    img[v, u] = dd
    return img
boxd = box_depth(0.30, 0.08)
front = (int(gm.SIZE / gm.RES), int((0.30 + gm.SIZE) / gm.RES))
for i in range(2):
    g.depth = (boxd, float(i))
    g.watch_depth(1.0 * i)
check('8-62: a low box seen in 2 pictures is not drawn yet', front not in getattr(g, 'depth_cells', set()))
g.depth = (boxd, 2.0)
g.watch_depth(2.0)
check('8-62: seen in 3 pictures in a row, the low box is drawn on the map', front in g.depth_cells, sorted(getattr(g, 'depth_cells', set()))[:5])
g.low = []
wall = g.with_low(np.zeros((gm.N, gm.N), bool))
check('8-62: and the map has it', bool(wall[front]))
tall = box_depth(0.30, 0.30)
g2 = make(); g2.cam, g2.cam_K, g2.pose, g2.current, g2.known = g.cam, g.cam_K, g.pose, g.current, g.known
for i in range(4):
    g2.depth = (box_depth(0.80, 0.08), float(i))
    g2.watch_depth(1.0 * i)
check('8-62: farther than 0.5 m, nothing is drawn (the laser and the map see it later)', not getattr(g2, 'depth_cells', set()))
def floor_depth(h):
    """The floor as the real camera gives it (2026-12-29): only 0.20-0.25 m ahead, at height h."""
    fx, fy, cx, cy = g.cam_K
    img = np.zeros((480, 640), np.float32)
    for v in range(427, 479):
        dd = (g.cam['z'] - h) * fy / (v - cy)
        if 0.20 <= dd <= 0.25:
            img[v, 200:440] = dd
    return img
g5 = make(); g5.cam, g5.cam_K, g5.pose, g5.current, g5.known = g.cam, g.cam_K, g.pose, g.current, g.known
for i in range(4):
    g5.depth = (floor_depth(0.034), float(i))
    g5.watch_depth(1.0 * i)
check('8-62: the floor, seen up to 3.4 cm high by the real camera, is not drawn', not getattr(g5, 'depth_cells', set()))
g6 = make(); g6.cam, g6.cam_K, g6.pose, g6.current, g6.known = g.cam, g.cam_K, g.pose, g.current, g.known
g6.score = np.zeros((gm.N, gm.N), np.int16)
g6.score[front[0], front[1] + 1] = gm.OCC_TH                 # レーザーが、箱の 5 cm 奥に壁を見ている
for i in range(4):
    g6.depth = (boxd, float(i))
    g6.watch_depth(1.0 * i)
check('8-62: low points next to a wall the laser sees are not drawn again (run bj)', front not in getattr(g6, 'depth_cells', set()))
g7 = make(); g7.cam, g7.cam_K, g7.pose, g7.current, g7.known = g.cam, g.cam_K, g.pose, g.current, g.known
g7.cands3.append(nv.Cand(0.34, 0.0, 1))                     # 箱の位置に棒の候補: その台 (keep_out が避ける)
for i in range(4):
    g7.depth = (boxd, float(i))
    g7.watch_depth(1.0 * i)
check('8-62: the base of a pole candidate is not drawn (keep_out keeps away from it; run bj)', front not in getattr(g7, 'depth_cells', set()))
empty = np.zeros((480, 640), np.float32)
for i in range(3, 9):
    g.depth = (empty, float(i))
    g.watch_depth(1.0 * i)
check('8-62: when no longer seen where the camera looks, it fades', front not in g.depth_cells)
g3 = make(); g3.cam, g3.cam_K, g3.pose, g3.current = g.cam, g.cam_K, g.pose, g.current
g3.known = lambda k: (0.30, 0.0)
for i in range(4):
    g3.depth = (boxd, float(i))
    g3.watch_depth(1.0 * i)
check('8-62: the base of the goal now approached is not drawn', front not in getattr(g3, 'depth_cells', set()))
nv.nav_base.REAL = False
g4 = make(); g4.cam, g4.cam_K, g4.pose, g4.current, g4.known = g.cam, g.cam_K, g.pose, g.current, g.known
for i in range(4):
    g4.depth = (boxd, float(i))
    g4.watch_depth(1.0 * i)
check('8-62: Gazebo: the depth camera is not used for obstacles', not getattr(g4, 'depth_cells', set()))
nv.nav_base.REAL = real0

# 8-63. 細かな判断の記録: 道がふさがった升と、その原因 (レーザーの壁・空回りの印・深度カメラ・候補の台)。位置の記録の列
#       (所有者の依頼 2026-12-29: ロボットの細かな判断も記録に残す)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.score = np.zeros((gm.N, gm.N), np.int16)
g.low, g.inflate_r, g.spawn = [], gm.INFLATE, (0.0, 0.0)
g.current = lambda: 1
g.known = lambda k: None
cellat = lambda x, y: (int((y + gm.SIZE) / gm.RES), int((x + gm.SIZE) / gm.RES))
cwall = cellat(1.0, 0.0)
g.score[cwall] = gm.OCC_TH
src = g.block_sources(cellat(1.1, 0.0))
check('8-63: a cell next to a laser wall: the cause is the laser wall', src and src[0][0] == 'laser wall', src)
g.low = [(2.0, 0.0)]
src = g.block_sources(cellat(2.05, 0.0))
check('8-63: next to a wheel-slip mark: that is named', any(k == 'wheel-slip mark' for k, _, _ in src), src)
g.depth_cells = {cellat(3.0, 0.0)}
src = g.block_sources(cellat(3.05, 0.0))
check('8-63: next to a depth-camera object: that is named', any(k == 'depth-camera low object' for k, _, _ in src), src)
g.cands3.append(nv.Cand(4.0, 0.0, 1))
src = g.block_sources(cellat(4.2, 0.0))
check('8-63: inside the keep-out of a pole-candidate base: that is named', any(k == 'keep-out of a pole-candidate base' for k, _, _ in src), src)
g.lines = []
g.log_block(10.0, cellat(1.1, 0.0))
check('8-63: the blocked path cell and its cause are logged', any(tg == 'ふさがり' and 'laser wall' in tx for tg, tx in g.lines), g.lines)
g.v_out, g.w_out, g.slip_last, g.path, g.no_path = 0.08, 0.3, (0.08, 0.004, 0.0, 0.0), [], False
row = g.csv_more()
check('8-63: the position record has the told speeds, the slip check, the marks and the path', len(row) == 12 and row[0] == '0.080' and row[3] == '0.004', row)
g.batt = [(0.0, 7280)]
check('8-63: the position record has the battery voltage (mV) last, empty when none came', g.csv_more()[-2] == '7280' and row[-2] == '', g.csv_more())
nv.nav_base.REAL = real0

# 8-64. 狭い道を試した後も近づけずに地図を作り直し続けたら、そのゴールをあきらめる。位置を知っているときも
#       (2026-12-29 Gazebo の回帰: --known --fence 2 で、柵に囲まれた G2 に 900 秒まで押し当たった)
known0 = nv.KNOWN
nv.KNOWN = True
g = make()
g.stage, g.given, g.refined = nv.GOALS.index(2), {2: (1.0, 1.0)}, {}
gave = []
g.give_up = lambda k, why: gave.append(k)
g.narrow = set()
for _ in range(nv.NARROW_STALL_GIVE_UP):
    g.note_narrow_stall()
check('narrow way not tried yet: map rebuilds alone do not give up (8-64)', gave == [], gave)
g.narrow = {2}
for i in range(nv.NARROW_STALL_GIVE_UP):
    g.refined = {2: (1.0 + 0.02 * i, 1.0)}               # 位置を測り直して少し動いても、同じ場所として数える
    g.note_narrow_stall()
check('narrow way tried and the map rebuilt 3 times: give up that goal, also with --known (8-64)',
      gave == [] and g.give_up_next is not None and g.give_up_next[0] == 2, (gave, g.give_up_next))
gave.append(g.give_up_next[0])                            # control() の始めで、あきらめる (走る途中ではない)
gave.clear()
g.narrow_stalls = {}
g.note_narrow_stall()
g.refined = {2: (2.0, 1.0)}                               # 別の場所へ向かい直した: 数え直す
g.note_narrow_stall()
g.note_narrow_stall()
check('heading for another place: the count starts again (8-64)', gave == [], gave)
nv.KNOWN = known0

# 8-65. 通れなかった所を覚え、次は別の道を先に試す (2026-12-29 所有者の依頼「同じところを、さまよっている。もっと全体を
#       見渡すアルゴリズムほしい」。実機の走行 bm: 130 秒、同じ所で下がっては計画し直した)
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low, g.soft_k, g.avoid = [], g._disk(nv.gridmap.SOFT), []
g.avoid_cost = np.zeros((nv.N, nv.N), np.float32)
g.set_inflate(nv.gridmap.INFLATE)
c0 = nv.N // 2
g.score[c0 - 12:c0 + 13, c0 + 10] = nv.OCC_TH                          # 目指す点の手前の壁。上と下から回り込める
g.set_inflate(nv.gridmap.INFLATE)
g.pose = (0.0, 0.0, 0.0)
g.target_o = lambda: (1.0, 0.0)
g.end_cells = lambda: None
logs = []
g.log = lambda tag, text: logs.append((tag, text))
p1 = g.plan()
side1 = 1 if max(p[1] for p in p1) > 0.3 else -1
g.path = p1
g.pose = next(p for p in p1 if abs(p[1]) > 0.4) + (0.0,)               # 片側の回り込みの途中で行き詰まった
fp = g.note_failed_passage('test')
g.pose = (0.0, 0.0, 0.0)
p2 = g.plan()
side2 = 1 if max(p[1] for p in p2) > 0.3 else -1
check('a passage that did not work is remembered and the next plan goes round the other side (8-65)',
      fp is not None and p2 is not None and side2 == -side1 and any(t == '記録' for t, _ in logs), (side1, side2, fp))
if side1 == 1:                                                          # 反対側を地図の端まで閉じる: 通れなかった所しか道がない
    g.score[:c0 - 2, c0 + 10] = nv.OCC_TH
else:
    g.score[c0 + 3:, c0 + 10] = nv.OCC_TH
g.set_inflate(nv.gridmap.INFLATE)
p3 = g.plan()
check('if the remembered passage is the only way, it is still used (8-65)',
      p3 is not None and min(math.hypot(p[0] - fp[0], p[1] - fp[1]) for p in p3) < nv.gridmap.AVOID_R, p3 is None)
g.path = [(0.0, 0.0), (0.5, 0.0), (0.95, 0.0)]
g.pose = (0.8, 0.0, 0.0)
check('right next to the target: not remembered (every path ends there) (8-65)', g.note_failed_passage('test') is None)

# 8-66. 実機: 今の順番のゴールの候補が少なく見えただけで遠ければ、先にまだ見ていない所を見て回る
#       (2026-12-29 所有者の依頼「もっと全体を見渡す」。実機の走行 bp: 1 本に 5 回しか見えない 2.2 m 先の物などに約 210 秒使った)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = make()
g.stage, g.stage_t, g.explored_all = nv.GOALS.index(1), 0.0, False
g.now = lambda: 10.0
g.free_or_vouched = lambda c, m: True
weak = nv.Cand(2.0, 0.0, 1)
weak.n[1] = 5
g.cands3 = [weak]
g.classify()
check('real robot: a far candidate seen only 5 times does not become the goal yet (8-66, run bp)',
      g.by_kind.get(1) is None and weak.kind is None and any(('見て回ります' in t or 'looking at unexplored places first' in t) for _, t in g.lines), (weak.kind, g.lines[-2:]))
weak.n[1] = nv.COMMIT_N
g.classify()
check('the same candidate seen COMMIT_N times becomes the goal (8-66)', g.by_kind.get(1) is weak, weak.kind)
near = nv.Cand(0.5, 0.0, 1)
near.n[1] = 5
check('a candidate seen only 5 times but within COMMIT_NEAR may become the goal (8-66)', g.worth_going(near, 1))
check('a candidate for a later goal is remembered as before (8-66)', g.worth_going(nv.Cand(2.0, 0.0, 2), 2))
weak2 = nv.Cand(2.0, 1.0, 1)
weak2.n[1] = 5
g.explored_all = True
ok_all = g.worth_going(weak2, 1)
g.explored_all, g.now = False, (lambda: nv.COMMIT_WAIT_REAL + 1.0)
ok_wait = g.worth_going(weak2, 1)
check('after looking everywhere, or after COMMIT_WAIT, a weak candidate may become the goal (8-66)', ok_all and ok_wait, (ok_all, ok_wait))
nv.nav_base.REAL = False
g.now = lambda: 10.0
check('Gazebo: candidates are taken as before (8-66)', g.worth_going(weak2, 1))
nv.nav_base.REAL = real0

# 8-67. 細かな判断の記録: 今の順番のゴールの候補を、見えた回数の多い順に、状態とともにログに書く (走行 bq 2026-12-29)
nv.nav_base.REAL = True
g.lines = []
g.explored_all, g.now = False, (lambda: 10.0)
g.cands3 = [weak, weak2]
g.log_cands()
txt = ' '.join(t for _, t in g.lines)
check('the candidate summary lists the goal and the one still waiting, most seen first (8-67)',
      len(g.lines) == 1 and txt.index('(2.00, 0.00)') < txt.index('(2.00, 1.00)') and ('looking first' in txt or '見て回り中' in txt)
      and ('goal' in txt or 'ゴール' in txt), txt)
nv.nav_base.REAL = real0

# 8-68. 実機: 0.30 m の間を通る (2026-12-29 所有者の依頼。実機の走行 br: 箱と紙の壁の間 0.36 m を通らず、G1 へ行けなかった)
nv.nav_base.REAL = True
g = make()
g.score = np.full((nv.N, nv.N), -5, np.int16)
g.low, g.soft_k = [], g._disk(nv.gridmap.SOFT)
c0 = nv.N // 2
results = {}
for off in range(5):                                       # 間が升目のどこにかかっても
    for r in (0.155, nv.GAP_INFLATE):
        g.score[:] = -5
        x0 = 0.40 + off * 0.01                             # 左の壁の面 [m]。右の壁の面は 0.30 m 先
        for ix in range(nv.N):
            a = ix * nv.RES - nv.gridmap.SIZE
            if (a + nv.RES > x0 - 0.3 and a < x0) or (a < x0 + 0.60 and a + nv.RES > x0 + 0.30):
                g.score[c0 - 4:c0 + 30, ix] = nv.OCC_TH       # 2 枚の壁。間を通らなければ、上へ大きく回る
        g.set_inflate(r)
        g.pose = (x0 + 0.15, -0.5, 0.0)
        g.target_o = lambda: (x0 + 0.15, 0.5)
        g.end_cells = lambda: None
        p = g.plan()
        results[(off, r)] = p is not None and max(abs(q[0] - (x0 + 0.15)) for q in p) < 0.2
check('real robot: a 0.30 m gap would be passed with GAP_INFLATE, wherever it falls on the cells (8-68)',
      all(results[(o, nv.GAP_INFLATE)] for o in range(5)), results)
check('real robot: the robot keeps at least 0.14 m from walls (the owner 2026-12-30: 14 cm when moving forward or back)', g.base_inflate() >= 0.14 - 1e-9)
check('with 0.155 m (before 2026-12-29) the same gap was closed (8-68)', not any(results[(o, 0.155)] for o in range(5)), results)
nv.nav_base.REAL = real0
src = open(nv.gridmap.__file__, encoding='utf-8').read()
check('the front check uses half the body width, not the radius (8-68)', 'abs(py) < nav_base.HALF_W + 0.03' in src)

# 8-69. 実機の走行 bs (2026-12-29): (a) 色を確かめた候補は、近くで別の向きから見て少なく見えただけでは外さない。
#       (b) 地図を作り直すときは、空回りの印と深さカメラの低い物も消す (自分の印で隅に閉じ込められた)
nv.nav_base.REAL = True
g = make()
g.end_view = lambda: None
g.stage = nv.GOALS.index(1)
gw = nv.Cand(0.3, 0.0, 1)
gw.n[1] = 8
gw.views = [0.0, math.radians(90)]
g.by_kind = {1: gw}
gw.kind = 1
g.color_sure = lambda c, k: True
ok_white = g.checked(1, 10.0)
gd = nv.Cand(0.6, 0.0, 1)
gd.n[1] = 8
gd.views = [0.0, math.radians(90)]
g.by_kind = {1: gd}
gd.kind = 1
g.color_sure = lambda c, k: False
ok_dark = g.checked(1, 10.0)
check('real robot: a candidate confirmed white is not dropped for few sightings up close (8-69a, run bs)', ok_white is True and id(gw) not in g.rejected, ok_white)
check('a candidate with colour not confirmed is still dropped (8-69a)', ok_dark is False and id(gd) in g.rejected, ok_dark)
g = make()
g.score = np.zeros((nv.N, nv.N), np.int16)
g.inflate_k, g.soft_k = g._disk(nv.gridmap.INFLATE), g._disk(nv.gridmap.SOFT)
g.searched = np.zeros((nv.N, nv.N), bool)
g.forgets, g.explored_all, g.retried, g.none_since = 0, False, False, None
g.recent_hits = lambda: (np.zeros(0), np.zeros(0))
g.low = [(0.3, 0.0), (0.3, 0.05)]
g.dobs, g.depth_cells = {(10, 10): 5}, {(10, 10)}
g.forget_map()
check('rebuilding the map clears the wheel-slip marks and the depth-camera low objects (8-69b, run bs)',
      g.low == [] and not g.depth_cells and not g.dobs and any('wheel-slip' in t or '空回りの印' in t for _, t in g.lines), g.lines[-2:])

# 8-70. 実機の走行 bt: 全域を調べたとした後も、少なく見えた遠い候補より、ずっと多く見えた壁の端の候補を先にする。
#       2 本・3 本にとても多く見えた候補は、色の見回りをせず、地図の作り直し 1 回では外さない
g = make()
g.stage, g.stage_t, g.explored_all = nv.GOALS.index(1), 0.0, True
g.now = lambda: 10.0
weak = nv.Cand(2.0, 0.0, 1)
weak.n[1] = 7
end = nv.Cand(0.9, 0.5, 1)
end.n[1] = 80
g.cands3 = [weak, end]
g.free_or_vouched = lambda c, m: c is not end
g.classify()
blocked = g.by_kind.get(1)
g.ring_off.add(1)
g.classify()
check('after the whole area is searched, a much more often seen wall-end candidate comes before a weak far one (8-70, run bt)',
      blocked is None and g.strong_end(weak, 1) is None, (blocked, g.by_kind.get(1)))
g = make()
g.stage, g.stage_t, g.explored_all = nv.GOALS.index(1), 0.0, True
g.now = lambda: 10.0
weak2 = nv.Cand(2.0, 0.0, 1)
weak2.n[1] = 7
end2 = nv.Cand(0.9, 0.5, 1)
end2.n[1] = 20
g.cands3 = [weak2, end2]
g.free_or_vouched = lambda c, m: c is not end2
g.classify()
check('a wall-end candidate not seen much more often does not hold back the weak one (8-70)', g.by_kind.get(1) is weak2, g.by_kind.get(1))
s2 = nv.Cand(0.5, 0.0, 2)
s2.n[2] = nv.STRONG_N
s1 = nv.Cand(0.5, 0.0, 1)
s1.n[1] = 5 * nv.STRONG_N
g.color_score = lambda c, k: None
unmeasured = g.strong(s2, 2)
g.color_score = lambda c, k: 0.01
different = g.strong(s2, 2)
g.color_score = lambda c, k: 0.24
check('2 poles seen STRONG_N times with the colour measured are strong; 1 pole never is (8-70, runs bt and bp)',
      g.strong(s2, 2) and not g.strong(s1, 1) and not g.strong(None, 2))
check('a candidate whose colour was never measured, or clearly differs, is not strong (8-70, run bu: a humidifier)',
      not unmeasured and not different, (unmeasured, different))
src = io.open(nv.__file__, encoding='utf-8').read()
check('strong candidates skip the colour survey and hunt and need STALL_STRONG_PROMOTE rebuilds (8-70)',
      'self.strong(c, k) or spent and not own' in src and 'self.explored_all or self.strong(c, k)' in src
      and 'max(need, STALL_STRONG_PROMOTE)' in src)

# 8-71. 確度で決める (所有者の案 2026-12-29): 候補を外さず確度を下げる。CONF_SURE 以上でその場で決め、より高い候補で訂正し、
#       全域を調べた後はいちばん高いもの、CONF_NONE 以下しかなければなし。タッチ後の訂正は G1 からやり直す
nv.CONF_MODE = True
def cmake(stage_goal=1, explored=False):
    g = make()
    g.stage, g.stage_t, g.explored_all = nv.GOALS.index(stage_goal), 0.0, explored
    g.now = lambda: 10.0
    g.free_or_vouched = lambda c, m: True
    g.color_score = lambda c, k: None
    return g
def cand(x, y, checked=True, **n):
    c = nv.Cand(x, y, 1)
    c.n = {1: 0, 2: 0, 3: 0}
    for kk, v in n.items():
        c.n[int(kk[1:])] = v
    if checked:
        c.views = [0.0, math.radians(90)]                 # 本数を別の向きから確かめた
    return c
g = cmake()
a1, a2, a3 = cand(1, 0, n1=300), cand(2, 0, n1=60), cand(3, 0, n1=300, n2=300)
check('confidence grows with sightings and falls with sightings of more poles (8-71)',
      g.conf(a1, 1) > g.conf(a2, 1) > 0 and g.conf(a3, 1) < 0.5 * g.conf(a1, 1), (g.conf(a1, 1), g.conf(a2, 1), g.conf(a3, 1)))
b3 = cand(1, 0, n1=200, n3=100)
check('for G3, sightings with fewer poles do not lower the confidence (a pole hidden) (8-71)', g.conf(b3, 3) > 0.5 * (1 - math.exp(-100 / nv.CONF_N0)), g.conf(b3, 3))
g.color_score = lambda c, k: 0.01
low = g.conf(a1, 1)
g.color_score = lambda c, k: 0.5
high = g.conf(a1, 1)
g.free_or_vouched = lambda c, m: False
wall = g.conf(a1, 1)
check('colour raises or lowers the confidence; a wall end lowers it but does not drop it (8-71)', high > low > 0 and 0 < wall < high, (low, high, wall))
g = cmake()
g.color_score = lambda c, k: 0.5
sure = cand(1.5, 0, n1=400)
g.cands3 = [sure]
g.classify()
check('a candidate at CONF_SURE or more becomes the goal at once (8-71)', g.by_kind.get(1) is sure and g.conf(sure, 1) >= nv.CONF_SURE, g.conf(sure, 1))
g = cmake()
mid = cand(1.5, 0, n1=80)
g.cands3 = [mid]
g.classify()
first = g.by_kind.get(1)
g.explored_all = True
g.classify()
check('a weaker candidate waits until the whole area is searched, then the best one is taken (8-71)',
      first is None and g.by_kind.get(1) is mid, (first, g.conf(mid, 1)))
g = cmake(explored=True)
weak = cand(1.5, 0, n1=10)
g.cands3 = [weak]
g.classify()
check('after the whole search, candidates at CONF_NONE or less are not taken (the goal is missing) (8-71)',
      g.by_kind.get(1) is None and g.conf(weak, 1) <= nv.CONF_NONE, g.conf(weak, 1))
g = cmake()
g.color_score = lambda c, k: 0.5
A, B = cand(1.5, 0, n1=120), cand(-1.5, 0, n1=125)
g.cands3 = [A]
g.classify()
g.cands3 = [A, B]
g.classify()
keepA = g.by_kind.get(1)
B.n[1] = 600
g.color_score = lambda c, k: 0.5 if c is B else 0.2
g.classify()
check('a clearly more likely candidate replaces the chosen one; a slightly more likely one does not (8-71)',
      keepA is A and g.by_kind.get(1) is B, (keepA is A, g.by_kind.get(1) is B))
g = cmake(stage_goal=2)
g.color_score = lambda c, k: 0.5
G1a, G2a = cand(1.5, 0, n1=400), cand(0, 1.5, n2=400)
g.cands3 = [G1a, G2a]
g.classify()
g.touched = {1: 5.0, 2: 8.0}
g.stage = nv.GOALS.index(3)
G2b = cand(0, -1.5, n2=900)
G2a.n[2] = 120
g.color_score = lambda c, k: 0.5 if c is not G2a else 0.15
g.cands3.append(G2b)
logs = []
g.log = lambda tag, text: logs.append((tag, text))
g.classify()
check('after G2 is touched, a clearly more likely G2 makes the robot redo the touches from G1 (8-71, the owner 2026-12-29)',
      g.by_kind.get(2) is G2b and g.by_kind.get(1) is G1a and g.stage == 0 and not g.touched and g.redos == 1
      and any(t == '取り消し' for t, _ in logs), (g.stage, g.touched, getattr(g, 'redos', None)))
g = cmake()
g.color_score = lambda c, k: 0.5
R = cand(1.5, 0, n1=400)
g.cands3 = [R]
g.classify()
f0 = g.conf(R, 1)
g.reject(R, 1, 'テスト', 'test')
check('rejecting lowers the confidence instead of dropping the candidate for good (8-71)',
      id(R) not in g.rejected and abs(g.conf(R, 1) - f0 * nv.CONF_REJECT) < 1e-9, (f0, g.conf(R, 1)))
g = cmake()
g.color_score = lambda c, k: 0.5
one = cand(1.5, 0, n1=200)
pair = cand(1.6, 0.1, n2=300)
g.cands3 = [one, pair]
alone = cmake()
alone.color_score = lambda c, k: 0.5
check('a 1-pole view right next to a 2-pole candidate is that marker, not G1 (8-71, run bv)',
      g.conf(one, 1) < 0.5 * alone.conf(one, 1), (g.conf(one, 1), alone.conf(one, 1)))
g = cmake()
g.el = lambda: 10.0
g.color_score = lambda c, k: 0.1
A2, B2 = cand(1.5, 0, n1=60), cand(-1.5, 0, n1=60)
g.cands3 = [A2]
g.explored_all = True
g.classify()
B2.n[1] = 300
g.cands3 = [A2, B2]
g.classify()
held = g.by_kind.get(1) is A2
g.el = lambda: 40.0
g.classify()
check('a candidate just chosen is kept for CONF_HOLD unless the new one reaches CONF_SURE (8-71, run bv)',
      held and g.by_kind.get(1) is B2, (held, g.by_kind.get(1) is B2))
g = cmake()
g.color_score = lambda c, k: 0.5
u1, u2, u3 = cand(1.5, 0, checked=False, n1=600), cand(0, 1.5, checked=False, n2=600), cand(0, -1.5, checked=False, n3=600)
check('G1 and G2 stay below CONF_SURE until the pole count is checked from another direction; G3 does not need it (8-71, the owner 2026-12-29)',
      g.conf(u1, 1) <= nv.CONF_UNCHECKED and g.conf(u2, 2) <= nv.CONF_UNCHECKED and g.conf(u3, 3) >= nv.CONF_SURE
      and g.conf(cand(1.5, 0, n1=600), 1) >= nv.CONF_SURE, (g.conf(u1, 1), g.conf(u2, 2), g.conf(u3, 3)))
g = cmake()
g.pose = (0.0, 0.0, 0.0)
g.cands3 = [cand(1.5, 0, n1=200)]
logs = []
g.log = lambda tag, text, echo=True: logs.append(text)
g.log_cands()
check('in confidence mode the candidate line lists the candidates with their confidence (8-71, run bw: the line was empty)',
      logs and ('conf ' in logs[-1] or '確度 ' in logs[-1]) and ('m colour' in logs[-1] or 'm 色' in logs[-1]), logs[-1:])
src = io.open(nv.__file__, encoding='utf-8').read()
check('the run ends with a long low beep (8-72, the owner 2026-12-29)',
      'nav.beeper(1, on_time=END_BEEP_ON, freq=END_BEEP_FREQ)' in src and nv.END_BEEP_FREQ < 2000 and nv.END_BEEP_ON >= 0.5)
g = cmake(explored=True)
g.pose = (0.0, 0.0, 0.0)
dec = cand(0.2, 0, n1=400)
g.cands3 = [dec]
g.classify()
dec.looks = 3
dec.near_sum = {'white': 0.0}
g.color_score = nv.GoalsNavigator.color_score.__get__(g)
g.cam_on = True
g.look_color = lambda c, pts: None
stopped = g.wrong_color_at_touch(1, (0.2, 0.0))
check('confidence mode: a candidate measured clearly not white is not touched even with no other candidate, and drops (8-71, runs bw and bx)',
      stopped is True and g.by_kind.get(1) is not dec and g.conf(dec, 1) < nv.CONF_NONE, (stopped, g.conf(dec, 1)))
g = cmake(stage_goal=3)
g.pose = (0.0, 0.0, 0.0)
g.cam_on = True
t2 = cand(0.5, 0.5, n2=300)
near = cand(0.9, 0.5, n2=40, n1=600)                                  # G2 から 0.4 m (走行 cc)
far = cand(-1.0, 0.0, n1=500, n2=20)
g.cands3 = [t2, near, far]
g.by_kind = {2: t2}
t2.kind = 2
g.touched = {1: 1.0, 2: 2.0}
g.ring_ok = lambda c: True
pick = g.pick_recount(3, unsure=True)
check('confidence mode: recounts skip candidates next to a touched goal and go to the most often seen one first (8-71, runs bw and bx)',
      pick is far, pick and (pick.x, pick.y))
g = cmake(explored=True)
g.pose = (0.0, 0.0, 0.0)
g.color_score = lambda c, k: 0.5
lp = cand(0.5, 0, n1=170, n2=30)
g.cands3 = [lp]
g.classify()
chosen = g.by_kind.get(1) is lp
lp.n[2] = 400                                                           # 近くで数えると 2 本
for _ in range(5):
    if g.by_kind.get(1) is not None:
        g.checked(1, 10.0)
    g.classify()
check('confidence mode: a candidate counted with more poles up close loses confidence and is not chosen again and again (8-71, run by)',
      chosen and g.by_kind.get(1) is not lp and g.conf(lp, 1) < nv.CONF_NONE, (chosen, g.conf(lp, 1)))
g = cmake(stage_goal=3)
g.cam_on = True
g.explored_all = False
g3 = cand(-1.0, 0.0, n3=100)
g.by_kind = {3: g3}
g3.kind = 3
g.pose = (-0.6, 0.0, 0.0)
h_black = g.hunt(3, 10.0)
g1c = cand(1.0, 0.0, n1=100)
g.by_kind = {1: g1c}
g.stage = 0
g.pose = (0.6, 0.0, 0.0)
h_near = g.hunt(1, 10.0)
check('confidence mode: no colour search for a black goal or right next to the goal (8-71, run bz: lost G3 at 0.4 m)',
      h_black is False and h_near is False, (h_black, h_near))
g = cmake(explored=True)
g.pose = (0.0, 0.0, 0.0)
g.color_score = lambda c, k: 0.5
far1 = cand(2.0, 1.0, n1=300)
g.cands3 = [far1]
g.classify()
g.reject(far1, 1, 'テスト', 'test')
far2 = cand(2.05, 1.03, n1=300)                                       # 地図を作り直して、同じ場所に新しい候補
check('confidence mode: a place taken as wrong stays lower when a new candidate appears there (8-71, run ca)',
      abs(g.conf(far2, 1) - g.conf(far1, 1)) < 1e-9 and g.conf(far2, 1) < 0.5 * g.conf(cand(-2.0, 1.0, n1=300), 1),
      (g.conf(far1, 1), g.conf(far2, 1)))
g = cmake()
g.cam_on = True
g.pose = (0.0, 0.0, 0.0)
g.color_score = lambda c, k: None
gc = cand(0.8, 0.0, n1=90)
other = cand(0.0, 0.9, n1=90)
g.cands3 = [gc, other]
g.by_kind = {1: gc}
gc.kind = 1
g.alternatives = lambda k, c: [other]
g.sv_used = {1: nv.SURVEY_GOAL_MAX + 1.0}
g.send = lambda *a, **kw: None
looks = g.survey(1, 50.0)
check('confidence mode: with the look-around time used up, the robot still turns once to the chosen candidate only (8-71, run ca)',
      looks is True and g.sv_queue == [gc], (looks, g.sv_queue))
g = cmake()
g.color_score = lambda c, k: 0.6
g.color_sure = lambda c, k: True
few = cand(0.8, 0.0, n1=88)
sure_few = g.conf(few, 1)
g.color_sure = lambda c, k: False
check('confidence mode: a candidate confirmed white close up reaches CONF_SURE with few sightings (8-71, run ca)',
      sure_few >= nv.CONF_SURE > g.conf(few, 1), (sure_few, g.conf(few, 1)))
g = cmake()
g.pose = (0.0, 0.0, 0.0)
g.color_score = lambda c, k: 0.5
bc = cand(1.5, 0, n1=400)
g.cands3 = [bc]
logs = []
g.log = lambda tag, text, echo=True: logs.append((tag, text, echo))
g.classify()
board = [t for tag, t, e in logs if tag == '確度表' and e]
check('confidence mode: deciding a goal writes a framed confidence board, shown in the terminal, with the chosen one starred (8-73, the owner 2026-12-29)',
      len(board) >= 6 and board[0].startswith('┌') and board[-1].startswith('└') and any(t.startswith('│ G1') for t in board)
      and any('★' in t and '%' in t and '[' in t for t in board) and any(t.startswith('│ G3') for t in board), board[:3])
g = cmake()
g.pose = (0.0, 0.0, 0.0)
g.time_limit = 300.0
g.done = 'timeout'
g.touched = {1: 80.0}
g.missing = {3: 240.0}
g.touch_info = {1: (0.49, None)}
logs = []
g.log = lambda tag, text, echo=True: logs.append((tag, text, echo))
g.summary(248.6, 3.3, False)
sm = [t for tag, t, e in logs if tag == 'まとめ' and e]
check('the end writes a framed summary with the result, time and every goal, shown in the terminal (8-74, the owner 2026-12-29)',
      len(sm) >= 7 and sm[0].startswith('┏') and any('300' in t for t in sm) and any(t.startswith('┃ G1') and '49%' in t for t in sm)
      and any(t.startswith('┃ G3') for t in sm) and any(tag == '確度表' for tag, _, _ in logs), sm[:3])
g = cmake()
g.cam_on = True
g.pose = (0.0, 0.0, 0.0)
lbc = cand(0.26, 0.0, n1=200)
g.by_kind = {1: lbc}
lbc.kind = 1
first = g.look_back(1, 50.0)
second = g.look_back(1, 60.0)
g.color_score = lambda c, k: 0.6
other_k = cand(0.26, 0.0, n1=200)
g.by_kind = {1: other_k}
measured = g.look_back(1, 70.0)
check('confidence mode: before touching a white goal whose colour was never measured, the robot backs up once to look (8-71, runs bw and cc)',
      first is True and second is False and measured is False and g.look_back_until == 50.0 + nv.LOOK_BACK_T, (first, second, measured))
nv.CONF_MODE = False
nv.nav_base.REAL = real0

n = sum(1 for line in open(__file__, encoding='utf-8') if line.startswith('check('))
nv.CONF_MODE = True
# 8-76. 低い確度でタッチしたゴールに、より高い候補があれば、カメラで見に行き、白と確かめられれば訂正する (走行 ce 2026-12-29)
g = cmake(stage_goal=3, explored=True)
g.cam_on = True
g.pose = (0.0, 0.0, 0.0)
dec, real = cand(0.5, 1.0, n1=900), cand(1.2, 0.0, n1=150)
g.cands3 = [dec, real]
dec.kind = 1
g.by_kind = {1: dec}
g.touched = {1: 200.0}
g.touch_info = {1: (0.36, 0.27)}
g.conf = lambda c, k: {id(dec): 0.36, id(real): 0.45}.get(id(c), 0.0) if k == 1 else 0.0
sent, rlogs = [], []
g.send = lambda v, w, ramp=True: sent.append((v, w))
g.log = lambda tag, text, echo=True: rlogs.append(text)
looking = g.recheck_touched(10.0)
check('a goal touched at 36% with a 45% candidate not yet colour-checked: the robot turns to look at it (8-76, run ce)',
      looking and g.tc_cur is not None and g.tc_cur[1] is real, (looking, rlogs[-1:]))
g.color_score = lambda c, k: 0.6 if c is real else None
done_look = g.recheck_touched(11.0)
check('once the colour is measured, the look ends (8-76)', not done_look and g.tc_cur is None and not g.recheck_touched(12.0))
g.color_sure = lambda c, k: c is real
check('a white-confirmed candidate higher by CONF_SWITCH beats the low-confidence touch (8-76)',
      g.beats_touch(1, real, 0.47) and not g.beats_touch(1, real, 0.40))
g.color_sure = lambda c, k: False
check('not confirmed by the camera: no correction below CONF_SURE (8-76)', not g.beats_touch(1, real, 0.47))
g.touch_info = {1: (0.85, 0.6)}
g.color_sure = lambda c, k: True
check('a goal touched at CONF_SURE or more is not corrected this way (8-76)', not g.beats_touch(1, real, 0.97))

# 8-77. 地図の作り直しで向かう先が消えても、drive は落ちずに止まる (実機の走行 cf 2026-12-29)
g = make()
g.pose = (0.0, 0.0, 0.0)
g.target_o = lambda: None
g.watch_progress = lambda t: None
dsent = []
g.send = lambda v, w, ramp=True: dsent.append((v, w))
try:
    g.drive(5.0, False)
    ok77 = dsent == [(0.0, 0.0)]
except Exception as e:                                  # noqa: BLE001
    ok77 = repr(e)
check('drive with no target (the frontier vanished in a map rebuild): stops instead of crashing (8-77, run cf)', ok77 is True, ok77)

nv.CONF_MODE = False
# 8-78. プログラムの誤りで止まっても、終わりの音・まとめ・誤りの中身を残す (実機の走行 cf 2026-12-29)
import inspect as _insp
_src = _insp.getsource(nv.main)
nv.CONF_MODE = True
g = cmake()
g.pose = (0.0, 0.0, 0.0)
g.time_limit, g.done = 300.0, 'error'
elogs = []
g.log = lambda tag, text, echo=True: elogs.append((tag, text))
g.summary(216.8, 4.0, False)
nv.CONF_MODE = False
check('a program error in the main loop: the robot stops, beeps, writes the error and the summary (8-78, run cf)',
      "except Exception" in _src and "nav.done = 'error'" in _src and _src.index("nav.done = 'error'") < _src.index('END_BEEP_ON')
      and any(tag == 'まとめ' and ('error' in t or '誤り' in t) for tag, t in elogs), elogs[:2])

# 8-79. 実物: タッチの前に、ゴールの距離に棒がレーザーで見えなければタッチしない (実機の走行 cf 2026-12-29)
g = make()
g.pose = (0.0, 0.0, 0.0)
g.path = []
_rb = nv.nav_base.REAL
nv.nav_base.REAL = True
goal = (0.25, 0.0)
lx = goal[0] - nv.nav_base.SCAN_X
asent, alogs, arej = [], [], []
g.send = lambda v, w, ramp=True: asent.append((v, w))
g.log = lambda tag, text, echo=True: alogs.append(text)
g.reject = lambda c, k, ja, en: arej.append(k)
pc = nv.Cand(0.25, 0.0, 1)
g.by_kind = {1: pc}
g.scan = ScanAt([(0.0, lx), (0.005, lx), (-0.005, lx)])                          # 棒が見える
seen = g.pole_absent(1, goal, 10.0)
g.scan = ScanAt([], far=1.5)                                                     # その向きは 1.5 m まで空いている
first, later = g.pole_absent(1, goal, 11.0), g.pole_absent(1, goal, 11.0 + nv.POLE_ABSENT_T + 0.1)
g.by_kind = {2: pc}
off = math.atan2(0.05, lx)                                                       # 2 本の棒の間を抜ける中心の向き
g.scan = ScanAt([(off, math.hypot(lx, 0.05)), (-off, math.hypot(lx, 0.05))], far=1.5)
two = g.pole_absent(2, goal, 20.0)
nv.nav_base.REAL = _rb
g.scan = None
check('the laser sees the pole at the goal distance: touch allowed (8-79)', seen is False)
check('the direction of the goal is open beyond it: no touch; after POLE_ABSENT_T the candidate is rejected (8-79, run cf)',
      first is True and later is True and arej == [1] and any('no pole' in t or '棒はありません' in t for t in alogs), (first, later, arej))
check('G2: the centre direction passes between the 2 poles, but the poles beside it count (8-79)', two is False)

# 8-80. 実物: 1.2 m より遠くから見ただけの所は「探した」としない (実機の走行 cf・cg 2026-12-29、所有者: 未確認の所に入って確かめる)
g = make()
g.pose = (0.0, 0.0, 0.0)
g.pose_at = lambda t: (0.0, 0.0, 0.0)
g.stamp_of = lambda m: 0.0
g.searched = np.zeros((nv.N, nv.N), bool)
g.scan = ScanAt([], far=2.5)                                                     # どの向きも 2.5 m 先に壁
_rb = nv.nav_base.REAL
nv.nav_base.REAL = True
g.mark_searched()
def _cell(x, y):
    return int((y + nv.gridmap.SIZE) / nv.RES), int((x + nv.gridmap.SIZE) / nv.RES)
near_s, far_s = bool(g.searched[_cell(1.0, 0.0)]), bool(g.searched[_cell(1.8, 0.0)])
nv.nav_base.REAL = _rb
g.searched[:] = False
g.mark_searched()
sim_far = bool(g.searched[_cell(1.8, 0.0)])
g.scan = None
check('real robot: a cell seen from 1.0 m is searched, one seen only from 1.8 m is not (8-80, runs cf, cg)', near_s and not far_s, (near_s, far_s))
check('Gazebo: cells seen within SEARCH_R are searched as before (8-80)', sim_far)

# 8-81. 実物: 境目への道がなくても、すぐにあきらめず、ゴールと決まった候補の台だけを避けて探し直す。見直す位置は 15 秒で切り上げる
#       (実機の走行 ch 2026-12-29、所有者: 未知の領域を切り開く)
_sf = _insp.getsource(nv.GoalsNavigator.seek_frontier)
_i = _sf.index('if self.no_path and self.frontier is not None')
check('real robot: a frontier with no path is retried with the loose keep-out before it is abandoned (8-81, run ch)',
      'loose_keep' in _sf[_i:] and _sf[_i:].index('loose_keep') < _sf[_i:].index('self.failed.append'))
check('confidence mode: a viewpoint that cannot be reached is given up after VIEW_TIMEOUT_CONF (8-81)',
      nv.VIEW_TIMEOUT_CONF <= 15.0 and 'VIEW_TIMEOUT_CONF' in _insp.getsource(nv.GoalsNavigator))

# 8-82. 実物: 狭い道は体の幅の半分 + 1.5 cm まで縮めて試す。境目への道も狭い道で試す (実機の走行 ci 2026-12-29)
_rb = nv.nav_base.REAL
nv.nav_base.REAL = True
nr_real = nv.GoalsNavigator.narrow_r()
nv.nav_base.REAL = _rb
nr_sim = nv.GoalsNavigator.narrow_r()
_sf = _insp.getsource(nv.GoalsNavigator.seek_frontier)
check('real robot: even the narrow way keeps WALL_MIN_REAL (0.14 m) from walls (the owner 2026-12-30; was half the body width + 1.5 cm), Gazebo keeps NARROW_INFLATE (8-82)',
      abs(nr_real - nv.WALL_MIN_REAL) < 1e-9 and nr_sim == nv.NARROW_INFLATE, (nr_real, nr_sim))
check('real robot: a frontier with no path is also tried with the narrow way before it is abandoned (8-82)',
      'self.set_inflate(self.narrow_r())' in _sf and _sf.index('self.set_inflate(self.narrow_r())') < _sf.index('self.failed.append(self.frontier)\n            self.frontier = None'))

# 8-83. 確度で決めるとき: すべての向き (SIDES) から近づけなかったときだけ「行けない」とする (所有者の決まり 2026-12-29、走行 cj)
nv.CONF_MODE = True
g = cmake(stage_goal=2)
gc2 = cand(1.0, 0.0, n2=300)
gc2.kind = 2
g.by_kind = {2: gc2}
g.stage = nv.GOALS.index(2)
g.known = lambda kk: (1.0, 0.0) if kk == 2 else None
g.stalls = {id(gc2): 3}
slog = []
g.log = lambda tag, text, echo=True: slog.append(text)
g.pose = (0.5, 0.0, 0.0)                                  # 後ろ (出発のときの向きで) から近づいた
r1 = g.try_other_side(2)
r2 = g.try_other_side(2)                                  # 同じ向きのまま、また近づけない
r3 = g.try_other_side(2)
r4 = g.try_other_side(2)
nv.CONF_MODE = False
check('the first failed side is remembered and another side is tried; unreachable only after all sides (8-83, the owner)',
      [r1, r2, r3, r4] == [True, True, True, False] and len(g.side_tried[(2, id(gc2))]) == nv.SIDES and id(gc2) not in g.stalls,
      ([r1, r2, r3, r4], slog[-1:]))
check('side_of: the four sides around a goal (8-83)',
      [nv.GoalsNavigator.side_of((0, 0), p) for p in ((-1, 0), (0, -1), (1, 0), (0, 1))] == [0, 1, 2, 3])

# 8-84. 何度見ても一度も白に見えない候補は白ではない。実物は道がなければすぐに狭い道も試す (実機の走行 ck 2026-12-29)
nv.CONF_MODE = True
g = cmake(stage_goal=2)
g.cam_on = True
cl = cand(1.0, 0.0, n2=300)
cl.looks, cl.seen_col = 272, {'white': 0}
g.color_score = lambda c, kk: 0.45                     # CONF_WEAK_Q より上 (上限にかからない値で比べる)
f_never = g.conf(cl, 2)
cl.seen_col = {'white': 160}                            # 白に見えた割合が COLOR_OK 以上 (色を確かめた): 上限にかからない値で比べる
f_some = g.conf(cl, 2)
cl.seen_col = {'white': 60}                             # 60 / 272 は色を確かめていない: タッチの下限より低く抑える (所有者 2027-01-02)
f_unchk = g.conf(cl, 2)
cl.seen_col = {'white': 0}
cl.looks = 5
small = g.color_never(cl, 2)
nv.CONF_MODE = False
check('white in 0 of 272 views: clearly not white, the confidence falls; with 160 of 272 it does not (8-84, run ck)',
      f_never < 0.5 * f_some, (f_never, f_some))
check('8-120 colour not confirmed (white in 60 of 272 views): capped below CONF_SURE, not below the touch minimum (owner 2027-01-02)',
      f_unchk <= nv.CONF_COLOR_UNCHECKED < nv.CONF_SURE and nv.CONF_COLOR_UNCHECKED > nv.CONF_TOUCH_MIN, (f_unchk, f_some))
check('only 5 views: not enough to say it is never white (8-84)', small is False)
cd3 = cand(-0.85, -0.03, n3=300)
cd3.looks, cd3.seen_col = 3, {'black': 0}
g.color_score = lambda c, kk: 0.18
nv.CONF_MODE = True
f_dummy = g.conf(cd3, 3)
cd3.seen_col = {'black': 3}
f_black = g.conf(cd3, 3)
nv.CONF_MODE = False
check('8-120 a white dummy G3 (black in 0 of 3 views) is not decided on the spot (below CONF_SURE); seen black in 3 of 3 it may be (g86)',
      f_dummy < nv.CONF_SURE and f_black >= f_dummy, (f_dummy, f_black))
_wn = _insp.getsource(nv.GoalsNavigator.watch_no_path)
check('real robot: at the first no-path to a goal, the narrow way is tried at once (8-84, run ck)',
      'self.set_inflate(self.narrow_r())' in _wn and _wn.index('self.set_inflate(self.narrow_r())') < _wn.index('if t - self.nopath_since < NOPATH_WAIT'))

# 8-85. 見に行く所: 低い壁の裏は「近くから見た」にならず、裏を見られる所を選ぶ (実機の走行 ch〜ck 2026-12-29、所有者)
_N, _R = nv.N, nv.RES
sc = np.full((_N, _N), -6, np.int16)                      # 全部空いた床と分かっている
wl = np.zeros((_N, _N), bool)
_c = nv.gridmap.GridNavigator.cell
_w0 = _c((0.0, 0.5))                                     # 出発点の左 0.5 m に、前後 1.2 m の低い壁
wl[_w0[0], _w0[1] - 12:_w0[1] + 13] = True
hist = [_c((x * 0.2, y * 0.2)) for x in range(-10, 11) for y in range(-10, 2)]   # 壁の手前は全部近くから見た
cov = nv.covered_map(wl, hist, nv.VIEW_COVER_R)
behind, front = _c((0.0, 0.8)), _c((0.0, 0.4))
check('a cell behind a low wall is not seen from close by; one in front is (8-85)', (not cov[behind]) and cov[front])
r = nv.plan_viewpoint(wl, sc, cov, (0.0, 0.0), (0.0, 0.0), 0.10, [])
check('the place to go and look is behind the wall (8-85, runs ch-ck)', r is not None and r[0][1] > 0.5, r)
r2 = nv.plan_viewpoint(wl, sc, cov, (0.0, 0.0), (0.0, 0.0), 0.10, [r[0]] if r else [])
check('a place given up is not chosen again (8-85)', r2 is not None and r and math.hypot(r2[0][0] - r[0][0], r2[0][1] - r[0][1]) > 0.4, (r, r2))
full = [_c((x * 0.2, y * 0.2)) for x in range(-12, 13) for y in range(-12, 13)]
check('nothing left to look at when everything was seen from close by (8-85)',
      nv.plan_viewpoint(np.zeros((_N, _N), bool), sc, nv.covered_map(np.zeros((_N, _N), bool), full, nv.VIEW_COVER_R), (0.0, 0.0), (0.0, 0.0), 0.10, []) is None)
_pf = _insp.getsource(nv.GoalsNavigator.pick_frontier)
check('only the real robot in confidence mode uses the place to go and look; Gazebo keeps the frontier (8-85)',
      'nav_base.REAL and self.conf_on()' in _pf and 'super().pick_frontier()' in _pf)

# 8-86. 実機・確度: 近くても確度の低い候補には向かわない。決めたゴールに同じ向きから 2 回近づけなければ回り込む (走行 cl)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
nv.CONF_MODE = True
g = cmake(stage_goal=1)
g.stage_t, g.explored_all = 0.0, False
g.now = lambda: 10.0
g.pose = (0.0, 0.0, 0.0)
cw = cand(0.5, 0.0, n1=50)
a_low = g.conf_admit(1, cw, 0.22)
a_mid = g.conf_admit(1, cw, 0.6)
check('real robot: a 22% candidate 0.5 m away is not headed for; a 60% one is (8-86, run cl)', (a_low, a_mid) == (False, True), (a_low, a_mid))
gc1 = cand(0.6, 0.0, n1=300)
g.by_kind[1] = gc1
g.known = lambda kk: (0.6, 0.0) if kk == 1 else None
g.path = [(0.3, 0.0)]
tried = []
g.try_other_side = lambda kk: tried.append(kk) or True
g.note_failed_passage('test')
n1 = len(tried)
g.note_failed_passage('test')
check('two failed approaches from the same side near the decided goal: go round to another side (8-86, run cl)',
      (n1, len(tried)) == (0, 1), (n1, tried))
nv.CONF_MODE = False
nv.nav_base.REAL = real0

# 8-87. --mover nav2: 遠くへは自分の計画の終わりへ Nav2 に頼み、近くでは自分で寄る。Nav2 が着けなければ「道がない」(2026-12-30 所有者の判断)
q = nv.to_map_frame((1.0, 0.0), (0.0, 0.0, 0.0), (2.0, 1.0, math.pi / 2))
check('to_map_frame: a point 1 m ahead goes 1 m ahead in the map too (8-87)', abs(q[0] - 2.0) < 1e-9 and abs(q[1] - 2.0) < 1e-9, q)
mover0 = nv.MOVER
nv.MOVER = 'nav2'
g = cmake(stage_goal=1)
g.pose = (0.0, 0.0, 0.0)
g.n2_state, g.n2_goal, g.n2_fail_t, g.n2_fail_tgt, g.n2_sent, g.n2_handle, g.n2_token = None, None, -1e9, None, 0, None, None
g.v_out, g.w_out, g.stamped = 0.0, 0.0, False
g.pub = type('P', (), {'publish': lambda self, m: None})()
sent, own = [], []
g.n2_send = lambda p: (sent.append(p), setattr(g, 'n2_state', 'sent'), setattr(g, 'n2_goal', p)) and True
g.target_o = lambda: (1.5, 0.0)
g.plan = lambda: [(0.0, 0.0), (0.7, 0.0), (1.2, 0.0)]
g.log_plan = lambda t, p: None
g.publish_path = lambda: None
g.last_plan, g.plans, g.path = -1e9, 0, []
_sup = nv.gridmap.GridNavigator.drive
nv.gridmap.GridNavigator.drive = lambda self, t, ns: own.append(t)
g.drive(1.0, False)
far_ok = sent == [(1.2, 0.0)] and not own
g.target_o = lambda: (0.08, 0.0)
g.drive(2.0, False)
near_ok = own == [2.0] and g.n2_state != 'sent'
g.target_o = lambda: (1.5, 0.0)
g.n2_state = 'failed'
g.note_failed_passage = lambda why: None
g.drive(3.0, False)
fail_ok = g.no_path is True
nv.gridmap.GridNavigator.drive = _sup
nv.MOVER = mover0
check("nav2: a far target goes to Nav2 as the end of this program's own plan (8-87)", far_ok, (sent, own))
check('nav2: within N2_NEAR this program drives itself and Nav2 is stopped (8-87)', near_ok, (own, g.n2_state))
check('nav2: N2_NEAR is small, so Nav2 drives through narrow ways to a place to look (8-87, the robot pushed the paper wall)', nv.N2_NEAR <= 0.10)
check('nav2: when Nav2 could not get there, the target counts as having no path (8-87)', fail_ok)
check('the default mover is self: Gazebo and earlier runs are unchanged (8-87)', mover0 == 'self')

# 8-88. --mover nav2 の起動の確かめ: Nav2 の velocity_smoother は「ほかに速度を送るもの」に数えない (2026-12-30 段階 2 の最初の走行が、これで止まった)
class _PI:
    def __init__(self, n): self.node_name = n
_infos = [_PI('velocity_smoother')]
check('start check: Nav2 velocity_smoother is allowed with --mover nav2 (8-88)', nv.other_cmd_publishers(_infos, 'nav2') == 0)
check('start check: the same publisher still stops the self mover (8-88)', nv.other_cmd_publishers(_infos, 'self') == 1)
check('start check: another app still stops --mover nav2 (8-88)', nv.other_cmd_publishers(_infos + [_PI('app_node')], 'nav2') == 1)

# 8-89. 探している間に、近くの色を測っていない候補へ向いて色を測る (glance)。Nav2 が動かなければ取り消す。色を見に行く候補は 3 個まで (2026-12-30 段階 2)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = cmake(stage_goal=1)
g.cam_on, g.pose, g.rejected = True, (0.0, 0.0, 0.0), set()
g.v_out, g.w_out, g.stamped = 0.0, 0.0, False
g.pub = type('P', (), {'publish': lambda self, m: None})()
cmds = []
g.send = lambda v, w, ramp=True: cmds.append((v, w))
gc = cand(0.0, 0.7, n1=40)                                 # 左 0.7 m、色を測っていない
g.cands3 = [gc, cand(0.0, 1.8, n1=40)]
turned = g.glance(1, 1.0) and cmds and cmds[-1][0] == 0.0 and cmds[-1][1] > 0
g.pose = (0.0, 0.0, math.pi / 2)
held = g.glance(1, 2.0) and cmds[-1] == (0.0, 0.0)
g.color_score = lambda c, k: 0.9 if c is gc else None
done = g.glance(1, 3.0) is False and g.gl_state is None
again = g.glance(1, 4.0) is False                          # 一度見た候補と、遠い候補には向かない
check('glance: turns to a near candidate whose colour is not measured (8-89)', bool(turned), cmds)
check('glance: stops and looks once facing it (8-89)', held, cmds[-1])
check('glance: ends once the colour is measured (8-89)', done)
check('glance: does not turn to the same candidate again or to one beyond GLANCE_R (8-89)', again)
g3 = cmake(stage_goal=3)
g3.cam_on, g3.pose, g3.rejected, g3.cands3 = True, (0.0, 0.0, 0.0), set(), [cand(0.0, 0.7, n3=40)]
g.gl_done |= {(1, -1), (1, -2)}
g.cands3.append(cand(0.0, -0.7, n1=40))
check('glance: at most GLANCE_N_MAX per goal (8-89)', g.glance(1, 5.0) is False)
check('glance: not for the black G3 (colour does not tell it from furniture legs) (8-89)', g3.glance(3, 1.0) is False)
nv.nav_base.REAL = real0
g4 = cmake(stage_goal=1)
g4.cam_on, g4.pose, g4.rejected, g4.cands3 = True, (0.0, 0.0, 0.0), set(), [cand(0.0, 0.7, n1=40)]
check('glance: not in Gazebo (the simulated runs are unchanged) (8-89)', g4.glance(1, 1.0) is False)
mover0 = nv.MOVER
nv.MOVER = 'nav2'
g = cmake(stage_goal=1)
g.pose = (0.0, 0.0, 0.0)
g.n2_state, g.n2_goal, g.n2_fail_t, g.n2_fail_tgt, g.n2_sent, g.n2_handle, g.n2_token = 'active', (1.2, 0.0), -1e9, None, 1, None, None
g.target_o = lambda: (1.5, 0.0)
g.plan = lambda: [(0.0, 0.0), (0.7, 0.0), (1.2, 0.0)]
g.log_plan = lambda t, p: None
g.publish_path = lambda: None
g.last_plan, g.plans, g.path = 0.0, 1, [(0.0, 0.0), (1.2, 0.0)]
g.no_path = False
g.drive(1.0, False)
g.drive(1.0 + nv.N2_STALL + 0.5, False)
check('nav2: a request with no movement for N2_STALL s is cancelled and counts as failed (8-89)', g.n2_state == 'failed', g.n2_state)
nv.MOVER = mover0
check('survey: at most SURVEY_N_MAX candidates are looked at before a touch (8-89)', nv.SURVEY_N_MAX == 3)

# 8-90. --mover nav2: 決めたゴールへは、まわり 360° の 16 の向きを Nav2 で計画し、短い向きから。失敗した向きと両隣は使わず、全部だめならあきらめる (2026-12-30 所有者の指示)
mover0 = nv.MOVER
nv.MOVER = 'nav2'
g = cmake(stage_goal=1)
g.pose, g.view_pt, g.hunting, g.touched, g.ring = (0.0, 0.0, 0.0), None, False, {}, None
g.n2_state, g.n2_goal, g.n2_handle, g.n2_token, g.n2_sent = None, None, None, None, 0
g.v_out, g.w_out, g.stamped = 0.0, 0.0, False
g.pub = type('P', (), {'publish': lambda self, m: None})()
G = (1.0, 0.0)
g.known = lambda k: G
g.target_o = lambda: G
lens = {i: 1.0 + 0.1 * i for i in range(16)}               # 0° (ゴールの向こう側) が一番短いとする
g.n2_plan_len = lambda p, cb: (cb(lens[min(range(16), key=lambda i: math.hypot(p[0] - G[0] - 0.27 * math.cos(2 * math.pi * i / 16), p[1] - G[1] - 0.27 * math.sin(2 * math.pi * i / 16)))]), True)[1]
sent = []
g.n2_send = lambda p, face=None: (sent.append(p), setattr(g, 'n2_state', 'sent'), setattr(g, 'n2_goal', p)) and True
given = []
g.give_up = lambda k, why: given.append(why)
g.n2_stalled = lambda t: False
for tt in range(20):
    g.drive(float(tt), False)
first = sent and math.hypot(sent[0][0] - 1.27, sent[0][1]) < 1e-6
check('ring: the direction with the shortest Nav2 path is tried first (8-90)', bool(first), sent[:1])
check('ring: no touch before reaching a ring point (8-90)', g.ring_ready(1) is False)
g.n2_state = 'failed'
for tt in range(20, 45):
    g.drive(float(tt), False)
check('ring: after a failure, that direction and its two neighbours are left out (8-90)', g.ring['failed'] == {15, 0, 1}, g.ring['failed'])
second = sent[-1]
check('ring: the next try is another direction (8-90)', math.hypot(second[0] - 1.27, second[1]) > 0.1 and len(sent) == 2, sent)
g.n2_state = 'canceled'
g.drive(45.0, False)
check("ring: a cancel by this program itself is not counted as a failed direction (8-90)", g.ring['failed'] == {15, 0, 1})
for rnd in range(20):
    g.n2_state = 'failed'
    for tt in range(25):
        g.drive(50.0 + rnd * 30 + tt, False)
    if given:
        break
check('ring: when every direction failed, the goal is given up (8-90)', len(given) == 1, (given, g.ring and g.ring['failed']))
g.ring = None
sent.clear()
for tt in range(20):
    g.drive(1000.0 + tt, False)
g.pose = (sent[0][0], sent[0][1], math.pi)
own = []
_sup = nv.gridmap.GridNavigator.drive
nv.gridmap.GridNavigator.drive = lambda self, t, ns: own.append(t)
g.live_poles = lambda: [(G[0], G[1], 0.03)]
g.scan_points = lambda *a, **kw: []
cmd = []
_send = nv.nav_base.BaseNavigator.send
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
g.drive(1100.0, False)
early = g.ring_ready(1)
fwd = bool(cmd) and cmd[-1][0] > 0
g.pose = (G[0] + 0.19, G[1], math.pi)
g.drive(1101.0, False)
nv.nav_base.BaseNavigator.send = _send
nv.gridmap.GridNavigator.drive = _sup
check('ring: at the point it drives straight to the pole, without planning on its own map (8-90)', own == [] and fwd, (own, cmd))
check('ring: the touch is allowed only once the LiDAR is N2_CLOSE_GAP from the pole (8-90)', not early and g.ring_ready(1))
g.pose = (G[0] + 0.25, G[1], math.pi)
g.ring.update(arrived=True, close_ok=False, close_t=1100.0, cur=0)
g.scan_points = lambda *a, **kw: [(-0.13, 0.0)]            # 後ろ 0.13 m に壁 (ゴールから 0.38 m)
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
g.drive(1102.0, False)
nv.nav_base.BaseNavigator.send = _send
check('ring: something other than the goal within 0.16 m of the LiDAR fails this direction (8-90)', not g.ring['arrived'] and 0 in g.ring['failed'])
# 8-114 (2027-01-02 owner): while moving in, only things ahead stop it at 0.16 m; beside or behind, 3 cm from the body
cb = nv.close_blocker
check('close: a thing beside the body at 0.125 m from the centre (3.95 cm from the side) does not stop it (8-114)',
      cb([(0.0, 0.125)]) is None, cb([(0.0, 0.125)]))
check('close: a thing beside the body 2.5 cm from the side stops it (8-114)', cb([(0.0, -0.11)]) is not None)
check('close: a thing ahead at 0.15 m from the centre stops it, at 0.17 m it does not (8-114)',
      cb([(0.15, 0.0)]) is not None and cb([(0.17, 0.0)]) is None)
check('close: a thing behind 2.4 cm from the back stops it (8-114)', cb([(-0.13, 0.0)]) is not None)
g.ring.update(arrived=True, close_ok=False, close_t=1100.0, cur=4, failed=set())
g.pose = (G[0] + 0.17, G[1], math.pi)
g.live_poles = lambda: [(G[0], G[1], 0.03)]
g.scan_points = lambda *a, **kw: [(0.17 - 0.05 * u, 0.10 * u) for u in np.linspace(0.0, 1.0, 12)]  # 壁の続き (点が続く) が LiDAR から 0.156 m
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
g.drive(1103.0, False)
nv.nav_base.BaseNavigator.send = _send
check('ring: the wall continuing from a wall end taken as the pole stops the approach before a crash (8-90)', not g.ring['arrived'] and 4 in g.ring['failed'])
# 地図での位置が 20 cm ずれ、ゴールの推定が本物の棒から離れた: LiDAR が目の前に見る棒に合わせて寄る (2026-12-31 今回の走行:
# G1 の棒の 13 cm 手前で、その棒を「ゴールの外の物」として寄れず、G1 を行けないと判断した)
g.ring.update(arrived=True, close_ok=False, close_t=1100.0, cur=6, failed=set())
real = (G[0] + 0.03, G[1] + 0.11)                          # 本物の棒 (推定 G から 11 cm。15 cm までは合わせる: 所有者 2027-01-02)
g.pose = (real[0] + 0.13, real[1], math.pi)
g.live_poles = lambda: []                                   # 地図とスキャンの時刻の位置が食い違い、地図では棒が見つからない
g.scan_points = lambda *a, **kw: [(0.13, 0.0), (0.135, 0.01), (0.135, -0.01)]
cmd = []
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
g.drive(1104.0, False)
nv.nav_base.BaseNavigator.send = _send
check('ring: with the map 11 cm off, the pole the LiDAR sees 0.13 m ahead is taken as the goal, not as something else (8-91)',
      g.ring['arrived'] and g.ring.get('close_ok') and not g.ring['failed'], (g.ring.get('failed'), cmd))
check('ring: the shift from the estimate to the pole the LiDAR sees is kept for the touch (8-91)',
      abs(g.ring.get('aim_shift', (0, 0))[1] - 0.11) < 0.03, g.ring.get('aim_shift'))
g.ring.pop('aim_shift', None)
# 合わせる棒は、推定から 35 cm 以内だけ: 遠い別の物には合わせず、これまでどおり外の物として止まる
g.ring.update(arrived=True, close_ok=False, close_t=1100.0, cur=8, failed=set())
far = (G[0], G[1] + 0.60)
g.pose = (far[0] + 0.13, far[1], math.pi)
g.live_poles = lambda: []
g.scan_points = lambda *a, **kw: [(0.13, 0.0)]
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
g.drive(1105.0, False)
nv.nav_base.BaseNavigator.send = _send
check('ring: a pole 60 cm from the estimate is not taken as the goal; the approach stops (8-91)',
      not g.ring['arrived'] and 8 in g.ring['failed'] and 'aim_shift' not in g.ring)
# 3 本 (間 0.10 m): 輪の推定が 15 cm ずれても、いちばん近い棒に寄る。となりの棒はゴールの点とみなす
_sp = nv.markers.SPACING
nv.markers.SPACING = 0.10
c3 = (G[0], G[1] + 0.15)                                    # 本物の輪の中心 (推定 G から 15 cm)
r3 = 0.10 / (2 * math.sin(math.pi / 3))
poles3 = [(c3[0] + r3 * math.cos(a), c3[1] + r3 * math.sin(a)) for a in (0.0, 2 * math.pi / 3, 4 * math.pi / 3)]
g.pose = (poles3[0][0] + 0.15, poles3[0][1], math.pi)
g.live_poles = lambda: []
g.scan_points = lambda *a, **kw: [(g.pose[0] - px, py - g.pose[1]) for px, py in poles3]   # 向き pi: 前 = -x
R3 = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 2, 'failed': set(), 'len': {}}
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
g.n2_close(1106.0, 3, G, R3)
check('ring: G3 with the estimate 15 cm off, the nearest pole 0.15 m ahead is reached; its neighbours count as the goal (8-92)',
      R3['close_ok'] and not R3['failed'] and 'aim_shift' not in R3, R3)
# 3 本のとき、まっすぐな壁 (0.13 m) は棒としない: 壁はゴールの外の物として止まる
R3w = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 2, 'failed': set(), 'len': {}}
g.pose = (G[0] + 0.30, G[1], math.pi)
g.scan_points = lambda *a, **kw: [(0.13, yy) for yy in np.linspace(-0.2, 0.2, 81)]
g.n2_close(1107.0, 3, G, R3w)
nv.nav_base.BaseNavigator.send = _send
nv.markers.SPACING = _sp
check('ring: for G3, a straight wall 0.13 m ahead is not taken as a pole; the approach stops (8-92)',
      not R3w.get('close_ok') and 2 in R3w['failed'], R3w)
# 8-107. 1 本: 地図が 42 cm ずれても、車体の進む幅の中の 16 cm 先の棒は、向かう棒とする (2026-12-31 今回の走行: 確度 100% の
# G1 の棒が正面 16 cm にあったのに「ゴールの外の物」として寄れず、確度を下げて見失った)
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
real1 = (G[0], G[1] + 0.13)
g.pose = (real1[0] + 0.16, real1[1], math.pi)
g.live_poles = lambda: []
g.scan_points = lambda *a, **kw: [(0.16, 0.0), (0.165, 0.01), (0.165, -0.01)]
R1 = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
g.n2_close(1108.0, 1, G, R1)
check('ring: with the map 13 cm off, the pole 0.16 m ahead in the lane of the body is taken as G1 (8-107)',
      R1['close_ok'] and not R1['failed'] and abs(R1.get('aim_shift', (0, 0))[1] - 0.13) < 0.03, R1)
# 30 cm ずれた所の細い物 (段ボールの端) は G1 としない (所有者 2027-01-02。今回の走行: 推定から 30 cm 動かしてタッチした)
R1f = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {},
       'walk_pole': (G[0], G[1] + 0.30)}
g.pose = (G[0] + 0.16, G[1] + 0.30, math.pi)
g.n2_close(1108.5, 1, G, R1f)
check('ring: a thin object 30 cm from the estimate, even where the walk stage stopped for it, is not taken as G1 (8-118)',
      not R1f.get('close_ok') and 'aim_shift' not in R1f and R1f.get('walk_pole') is None, R1f)
# 同じ 16 cm 先でも、車体の進む幅の外 (横 25 cm) の細い物は、地図から 35 cm を超えてずれていれば向かう棒としない
R1s = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
g.pose = (real1[0] + 0.05, real1[1] + 0.25, math.pi)
g.scan_points = lambda *a, **kw: [(0.05, 0.25)]
g.n2_close(1109.0, 1, G, R1s)
check('ring: a thin object beside the lane, more than 35 cm from the estimate, is not taken as G1 (8-107)',
      not R1s['close_ok'] and 'aim_shift' not in R1s, R1s)
# 前の細い物が 2 つ (どちらも推定に合う): いちばん近いもの (斜め前) でなく、正面の棒に寄る
R1t = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
g.pose = (G[0] + 0.19, G[1], math.pi)
g.scan_points = lambda *a, **kw: [(0.19, 0.0), (0.12, 0.14)]
g.n2_close(1110.0, 1, G, R1t)
check('ring: of two thin objects that fit the estimate, the one straight ahead is taken, not the nearer one to the side (8-107)',
      R1t['close_ok'] and abs(R1t.get('aim_shift', (1, 1))[0]) < 0.02 and abs(R1t.get('aim_shift', (1, 1))[1]) < 0.02, R1t)
# 本物の G1 が左前 (40°) 0.19 m、別の細い物が正面 0.30 m (推定から 0.18 m): 推定に近い本物へ向く (2026-12-31 g37: 正面の物へ
# 進み、左前の G1 の台を車体の角で 10 cm 押した)
R1u = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
a40 = math.radians(40.0)
g.pose = (G[0] - 0.19 * math.cos(a40), G[1] - 0.19 * math.sin(a40), 0.0)
g.scan_points = lambda *a, **kw: [(0.19 * math.cos(a40), 0.19 * math.sin(a40)), (0.30, 0.0)]
cmd_u = []
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd_u.append((v, w))
g.n2_close(1111.0, 1, G, R1u)
check('ring: with G1 0.19 m to the front left and another thin object straight ahead, the robot turns to G1, not drives on (8-107)',
      not R1u['failed'] and cmd_u and cmd_u[-1][0] == 0.0 and cmd_u[-1][1] > 0, (R1u, cmd_u))
# 8-115. 1 本: 棒のそば 6 cm に壁の端があって細い棒と見分けられず、推定が 10 cm ずれていても、直前に LiDAR で測った棒の所の
# 物は G1 とし、ゴールの外の物としない (所有者 2027-01-02。今回の走行: G1 の棒を 0.16 m に測った直後、同じ物をゴールの外の物とした)
real5 = (G[0], G[1] + 0.10)
g.pose = (real5[0] + 0.15, real5[1], math.pi)
g.live_poles = lambda: []
g.scan_points = lambda *a, **kw: [(0.15, 0.0)] + [(0.17, yy) for yy in np.linspace(0.06, 0.16, 11)]
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: None
R5a = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
g.n2_close(1112.0, 1, G, R5a)
R5b = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}, 'walk_pole': real5}
g.n2_close(1113.0, 1, G, R5b)
check('ring: without the pole just measured, G1 beside a wall end is taken as something else (the case of the run, 8-115)',
      4 in R5a['failed'], R5a)
check('ring: with the pole just measured by the LiDAR, the same object is G1 and the robot is at the touch distance (8-115)',
      R5b['close_ok'] and not R5b['failed'], R5b)
# 8-115-2. 推定のそばに別の細い物 (ダミー) があっても、直前に測った棒の所の物を G1 とする (所有者 2027-01-02 次の走行: 最初の寄りで
# タッチせず、引き返して別の向きからタッチした)
g.pose = (real5[0] + 0.15, real5[1], math.pi)
g.scan_points = lambda *a, **kw: [(0.15, 0.0), (0.15, 0.10)]        # 正面 0.15 m に G1、左前の推定 G の所に細い物
R5c = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}, 'walk_pole': real5}
g.n2_close(1113.5, 1, G, R5c)
check('ring: another thin object nearer the estimate does not take the place of the pole just measured (8-115)',
      R5c['close_ok'] and not R5c['failed'], R5c)
# 8-116. 寄る段で、棒と反対へ向き直すと角が土台に入るときは、回らずにまっすぐ下がる
a30 = math.radians(25.0)
g.pose = (G[0] - 0.19 * math.cos(a30), G[1] - 0.19 * math.sin(a30), math.radians(60.0))   # 棒は右へ 35° 
g.scan_points = lambda *a, **kw: [(0.19 * math.cos(math.radians(-35)), 0.19 * math.sin(math.radians(-35)))]
cmd_b = []
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd_b.append((v, w))
R6 = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
g.n2_close(1114.0, 1, G, R6)
check('ring: G1 0.19 m to the front right and the robot turning right to it: the turn is safe, so it turns (8-116)',
      cmd_b and cmd_b[-1][0] == 0.0 and cmd_b[-1][1] < 0, cmd_b)
cmd_b.clear()
g.scan_points = lambda *a, **kw: [(0.18, 0.06)]                   # 棒は左前 0.19 m (18°)
R7 = {'arrived': True, 'close_ok': False, 'close_t': 1100.0, 'cur': 4, 'failed': set(), 'len': {}}
G7 = (g.pose[0] + 0.60, g.pose[1])                                  # 向かう所は右へ 60° (棒から 0.5 m 超)
g.n2_close(1115.0, 1, G7, R7)
check('ring: turning right to an aim with a pole 0.19 m to the front left would swing the corner into its base: back straight off (8-116)',
      cmd_b and cmd_b[-1][0] < 0 and cmd_b[-1][1] == 0.0 and not R7['failed'], (cmd_b, R7))
nv.nav_base.BaseNavigator.send = _send
nv.MOVER = mover0

# 8-91. 実機・確度: タッチの下限 (CONF_TOUCH_MIN) より低い候補にはタッチしない。前の寄せで向いた扱いのまま、タッチしない (2026-12-30 段階 2)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = cmake(stage_goal=1)
g.pose, g.rejected = (0.0, 0.0, 0.0), set()
g.conf_on = lambda: True
lc = cand(0.3, 0.0, n1=30)
g.by_kind = {1: lc}
g.conf = lambda c, k: 0.27
rej = []
g.reject = lambda c, k, ja, en: rej.append(c)
g.send = lambda v, w, ramp=True: None
check('touch: a candidate below CONF_TOUCH_MIN is not touched and is put aside (8-91)', g.low_conf_touch(1) is True and rej == [lc])
g.conf = lambda c, k: 0.6
check('touch: a candidate at or above CONF_TOUCH_MIN is touched (8-91)', g.low_conf_touch(1) is False)
g.face = {}
cmds = []
g.send = lambda v, w, ramp=True: cmds.append((v, w))
goal_ = (-0.3, 0.0)                                         # 真後ろ
g.pose = (0.0, 0.0, math.pi)
g.face_goal(1, goal_, 1.0)
for tt in (1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0):
    g.face_goal(1, goal_, tt)
g.pose = (0.0, 0.0, 0.0)                                    # 後で、反対を向いた所から寄り直した
cmds.clear()
turning = g.face_goal(1, goal_, 40.0)
check('touch: a later approach turns to face the goal again, not using an old facing (8-91)', turning is True and cmds and cmds[-1][1] != 0.0, cmds)
logs_ = []
g.log = lambda tag, msg, echo=True: logs_.append(msg)
g.face = {}
g.pose = (0.0, 0.0, 0.0)
for tt in (100.0, 100.1, 100.2, 100.3):
    g.face_goal(1, goal_, tt)
check('touch: "turning to face" is logged once per approach, not every step (8-91)', len(logs_) == 1, logs_)
nv.nav_base.REAL = real0

# 8-92. --mover nav2: 自分の地図で道がなくても、Nav2 の計画で道があれば、そこへ Nav2 に頼む。Nav2 にもなければ「道がない」(2026-12-30 段階 2)
mover0 = nv.MOVER
nv.MOVER = 'nav2'
g = cmake(stage_goal=3)
g.pose, g.view_pt, g.hunting, g.touched, g.ring = (0.0, 0.0, 0.0), None, False, {}, None
g.n2_state, g.n2_goal, g.n2_fail_t, g.n2_fail_tgt, g.n2_sent, g.n2_handle, g.n2_token = None, None, -1e9, None, 0, None, None
g.v_out, g.w_out, g.stamped = 0.0, 0.0, False
g.pub = type('P', (), {'publish': lambda self, m: None})()
g.known = lambda k: None
g.target_o = lambda: (1.5, 0.0)
g.plan = lambda: None
g.log_plan = lambda t, p: None
g.publish_path = lambda: None
g.last_plan, g.plans, g.path = -1e9, 0, []
sent = []
g.n2_send = lambda p, face=None: (sent.append(p), setattr(g, 'n2_state', 'sent'), setattr(g, 'n2_goal', p)) and True
answer = {}
g.n2_plan_len = lambda p, cb: (answer.setdefault('cb', cb), True)[1]
g.drive(1.0, False)
asking = g.no_path is False and not sent
answer['cb'](0.9)
g.last_plan = -1e9
g.drive(2.0, False)
check('nav2: with no path on its own map, the robot waits for Nav2 planner (8-92)', asking)
check("nav2: Nav2's planner has a path, so the target goes to Nav2 directly (8-92)", sent == [(1.5, 0.0)] and g.no_path is False, (sent, g.no_path))
g.target_o = lambda: (-1.5, 0.0)
g.n2_plan_len = lambda p, cb: (cb(None), True)[1]
g.last_plan = -1e9
g.drive(3.0, False)
check('nav2: with no path for Nav2 either, the target has no path (8-92)', g.no_path is True)
nv.MOVER = mover0

# 8-93. 実機のタッチ: 目の前の物の幅で、棒と壁を見分ける (2026-12-30 段階 2: 壁の外から壁にタッチした)
_a = np.radians(np.arange(360.0))
_r = np.full(360, 2.0, np.float32)
_r[[358, 359, 0, 1, 2]] = 0.30                             # 0.30 m 先の細い棒 (幅 約 2 cm)
check('wall_width: a thin pole in front of a far wall is narrow (8-93)', nv.wall_width(_r, _a, 0.05, 0) < 0.05, nv.wall_width(_r, _a, 0.05, 0))
_w = np.full(360, 2.0, np.float32)
for j in range(-40, 41):
    _w[j % 360] = 0.30 / math.cos(math.radians(j))         # 0.30 m 先の平らな壁
check('wall_width: a flat wall in front is wide (8-93)', nv.wall_width(_w, _a, 0.05, 0) > 0.3, nv.wall_width(_w, _a, 0.05, 0))

# 8-94. --mover nav2: 位置は SLAM の地図の位置 (出発点を原点に直したもの)。車輪の積み重ねのずれを持ち込まない (2026-12-30 段階 2)
m0 = nv.map_origin((2.0, 1.0, math.pi / 2), (0.0, 0.0, 0.0))
p1 = nv.from_map_frame((2.0, 2.0, math.pi / 2), m0)        # 地図で 1 m 前 (地図の +y) へ進んだ
check('map pose: 1 m ahead on the map is 1 m ahead from the start (8-94)', abs(p1[0] - 1.0) < 1e-9 and abs(p1[1]) < 1e-9 and abs(p1[2]) < 1e-9, p1)
q = nv.to_map_frame((0.5, 0.3), p1, (2.0, 2.0, math.pi / 2))
back = nv.from_map_frame((q[0], q[1], 0.0), m0)
check('map pose: to_map_frame and from_map_frame agree (8-94)', abs(back[0] - 0.5) < 1e-9 and abs(back[1] - 0.3) < 1e-9, back)
mover0 = nv.MOVER
nv.MOVER = 'nav2'
g = cmake(stage_goal=1)
g.pose, g.pose_hist, g.t0_sim, g.done, g.path_len = (0.0, 0.0, 0.0), __import__("collections").deque(maxlen=10), None, None, 0.0
g.n2_tf = object()
maps = [(2.0, 1.0, math.pi / 2), (2.0, 1.4, math.pi / 2)]
g.n2_map_pose = lambda: maps[0]
g.advance(1.0, 0.0, 0.0)
g.n2_map_pose = lambda: maps[1]
g.advance(1.1, 0.05, 0.0)                                   # 車輪は 0.05 m と言うが、地図では 0.4 m
check('nav2: the pose follows the map pose, not the wheel distance (8-94)', abs(g.pose[0] - 0.4) < 1e-9 and abs(g.pose[1]) < 1e-9, g.pose)
nv.MOVER = mover0

# 8-95. タッチの写真: 推定の位置ではなく、そのそばに今見えている棒の方を向く (2026-12-30 段階 2: ブザーは G1 のそばで鳴ったが、写真はダミー)
g = cmake(stage_goal=1)
g.live_poles = lambda: [(0.3, -0.2), (0.3, 0.6)]           # 右前に本物の棒、左に別の物
aim = g.face_aim(1, (0.3, 0.0))
check('face: turns to the pole seen near the estimate, not to the estimate itself (8-95)', aim == (0.3, -0.2), aim)
g.live_poles = lambda: [(1.5, 1.5)]
check('face: with no pole near, the estimate is used (8-95)', g.face_aim(1, (0.3, 0.0)) == (0.3, 0.0))

# 8-96. 白への近さが低い物は、何度見えても CONF_WEAK_MAX まで。CAM_NEAR より近い候補へは、向いたまま下がって測る (2026-12-30 段階 2。
#       2026-12-31 所有者: それより遠ければ、近くても下がらずに測る)
g = cmake(stage_goal=1)
g.cands3 = []
g.color_sure = lambda c, k: False
g.color_never = lambda c, k: False
g.free_or_vouched = lambda c, k: True
g.count_checked = lambda c, k: True
leg = cand(-1.9, 1.0, n1=1000)
g.color_score = lambda c, k: 0.31
check('conf: a weakly white object seen 1000 times stays at CONF_WEAK_MAX (8-96)', g.conf(leg, 1) <= nv.CONF_WEAK_MAX + 1e-9, g.conf(leg, 1))
g.color_score = lambda c, k: 0.65
check('conf: a clearly white one is not capped (8-96)', g.conf(leg, 1) > nv.CONF_WEAK_MAX, g.conf(leg, 1))
nv.markers.set_colors(['white', 'white', 'black'])
g3 = cmake(stage_goal=3)
g3.cands3 = []
for a in ('color_sure', 'color_never', 'free_or_vouched', 'count_checked'):
    setattr(g3, a, getattr(g, a))
g3.color_score = lambda c, k: 0.2
check('conf: the cap is not used for the black goal (8-96)', g3.conf(cand(0.0, 1.0, n3=1000), 3) > nv.CONF_WEAK_MAX)
real0 = nv.nav_base.REAL
nv.nav_base.REAL = True
g = cmake(stage_goal=1)
g.cam_on, g.pose, g.rejected = True, (0.0, 0.0, math.pi / 2), set()
g.scan = None
cmds = []
g.send = lambda v, w, ramp=True: cmds.append((v, w))
g.color_score = lambda c, k: None
g.cands3 = [cand(0.0, 0.2, n1=40)]                          # 0.2 m: 近いが、下がらずに測る (2026-12-31 所有者)
started = g.glance(1, 1.0)
holds = g.glance(1, 2.0) and cmds[-1] == (0.0, 0.0)
g = cmake(stage_goal=1)
g.cam_on, g.pose, g.rejected = True, (0.0, 0.03, math.pi / 2), set()   # 0.17 m: カメラでも測れないほど近い
g.scan = None
g.send = lambda v, w, ramp=True: cmds.append((v, w))
g.color_score = lambda c, k: None
g.cands3 = [cand(0.0, 0.2, n1=40)]
g.glance(1, 1.0)
backs = g.glance(1, 2.0) and cmds[-1][0] < 0 and cmds[-1][1] == 0.0
check('glance: a candidate 0.2 m away is looked at too (8-96)', started)
check('glance: 0.2 m away, it stops and looks without backing up (8-96)', holds, cmds)
check('glance: closer than CAM_NEAR, it backs up facing it (8-96)', backs, cmds[-1])
nv.nav_base.REAL = real0

# 8-97. 決めたゴールの位置が少し動いても、だめだった向きは覚えておく。大きく動けば調べ直す (2026-12-30 段階 2、所有者「同じようなところをうろうろ」)
g = cmake(stage_goal=1)
g.pose, g.ring = (0.0, 0.0, 0.0), None
g.n2_active = lambda: False
g.n2_cancel = lambda: None
g.n2_state = None
g.n2_plan_len = lambda p, cb: True
g.v_out, g.w_out, g.stamped = 0.0, 0.0, False
g.pub = type('P', (), {'publish': lambda self, m: None})()
g.n2_ring(1.0, False, 1, (1.0, 0.0))
g.ring['failed'] |= {0, 1, 15}
g.n2_ring(2.0, False, 1, (1.0, 0.2))
check('ring: the goal moved 0.2 m, so the failed directions are kept (8-97)', g.ring['failed'] == {0, 1, 15} and g.ring['g'] == (1.0, 0.2), g.ring['failed'])
g.n2_ring(3.0, False, 1, (1.0, 0.8))
check('ring: the goal moved 0.6 m, so all directions are checked again (8-97)', g.ring['failed'] == set())
g.ring['len'] = {i: 1.0 for i in range(8)}
g.n2_ring(4.0, False, 1, (1.0, 0.85))
check('ring: a small move keeps the path lengths already checked, so the check ends (8-97, the robot stood 150 s)', len(g.ring['len']) >= 8, g.ring['len'])

# 8-98. 実機・Nav2: 色を測れていない候補や、Nav2 で近づけなかった候補のそばでは、見ていない所を探すのをやめない (2026-12-30 段階 2)
real0, mover0, conf0 = nv.nav_base.REAL, nv.MOVER, nv.CONF_MODE
nv.nav_base.REAL, nv.MOVER, nv.CONF_MODE = True, 'nav2', True
def _hg():
    g = cmake(stage_goal=1)
    g.cam_on, g.pose, g.explored_all, g.ring, g.peek_pt = True, (0.0, 0.0, 0.0), False, None, None
    c = cand(-0.3, 0.3, n1=40)
    g.by_kind, g.cands3 = {1: c}, [c]
    g.strong = lambda c, k: False
    g.color_sure = lambda c, k: False
    g.alternatives = lambda k, c: []
    return g, c
g, c = _hg()
check('hunt: next to a candidate whose colour is not measured, it keeps searching (8-98)', g.hunt(1, 1.0) is True)
g, c = _hg()
g.color_score = lambda o, k: 0.3
check('hunt: next to a measured candidate that Nav2 can reach, it stops searching (8-98)', g.hunt(1, 1.0) is False)
g, c = _hg()
g.color_score = lambda o, k: 0.3
g.ring = {'k': 1, 'failed': {3, 4, 5}}
check('hunt: next to a candidate Nav2 could not reach from a direction, it keeps searching (8-98)', g.hunt(1, 1.0) is True)
nv.nav_base.REAL, nv.MOVER, nv.CONF_MODE = real0, mover0, conf0

# 8-99. 実機・Nav2・位置を教えないとき: 最初の SWEEP_T 秒は、ゴールに近づかずに全体を見て回る。その後は探しに戻らない (所有者の承認 2026-12-30)
real0, mover0 = nv.nav_base.REAL, nv.MOVER
nv.nav_base.REAL, nv.MOVER = True, 'nav2'
g = cmake(stage_goal=1)
g.el = lambda: 50.0
g.n2_active = lambda: False
g.classify = lambda: None
check('sweep: within SWEEP_T it looks round, as a search (8-99)', g.sweeping(1, 50.0) is True and g.hunting is True)
g.el = lambda: nv.SWEEP_T + 1.0
_sw = g.sweeping(1, 130.0)
check('sweep: after SWEEP_T it ends and goes to the goals (8-99)', _sw is False and g.hunting is False and getattr(g, 'sweep_done', None), (_sw, g.hunting, getattr(g, 'sweep_done', None), g.el()))
check('sweep: after it, no more searching before a touch (8-99)', all(g.hunt_used[kk] >= nv.HUNT_MAX for kk in nv.GOALS))
g2 = cmake(stage_goal=1, explored=True)
g2.n2_active, g2.classify, g2.el = (lambda: False), (lambda: None), (lambda: 30.0)
check('sweep: ends early once the whole area is seen (8-99)', g2.sweeping(1, 30.0) is False)
nv.MOVER = 'self'
g3 = cmake(stage_goal=1)
g3.el = lambda: 10.0
check('sweep: not used without Nav2 (8-99)', g3.sweeping(1, 10.0) is False)
nv.nav_base.REAL, nv.MOVER = real0, mover0

# 8-100. タッチの直前: カメラで白とはっきり確かめた候補は、確度が下限より低くなっていてもタッチする (2026-12-30 段階 2)
real0, conf0 = nv.nav_base.REAL, nv.CONF_MODE
nv.nav_base.REAL, nv.CONF_MODE = True, True
nv.markers.set_colors(['white', 'white', 'black'])
g = cmake(stage_goal=1)
c = cand(-0.39, 0.66, n1=1000)
g.by_kind = {1: c}
g.conf = lambda cc, k: 0.39
g.color_sure = lambda cc, k: True
check('touch: a candidate confirmed white is touched even at 39% (8-100)', g.low_conf_touch(1) is False)
check('touch: the place penalty reaches only CONF_PEN_R = 0.15 m (8-100)', nv.CONF_PEN_R == 0.15)
nv.nav_base.REAL, nv.CONF_MODE = real0, conf0

# 8-101. Nav2 が通れない 39 cm ほどの隙間: 地図から見つけ、手前で向きを合わせてから前進だけで通す (所有者の指示 2026-12-30)
_box = [(-0.435, yy) for yy in np.arange(-0.11, 0.111, 0.05)] + [(xx, 0.11) for xx in np.arange(-0.525, -0.434, 0.05)]
_wall = [(-0.30 + f * 0.25, 0.40 + f * 0.24) for f in np.linspace(0, 1, 7)]
_pts = np.array(_box + _wall)
gg = nv.find_gap(_pts, (-0.10, 0.10), (-0.70, 0.75))
check('gap: the gap between the box corner and the wall end is found (8-101)',
      gg is not None and 0.28 <= gg[2] <= 0.36 and math.hypot(gg[0][0] + 0.37, gg[0][1] - 0.255) < 0.08, gg)
check('gap: its normal points from the robot side to the target side (8-101)',
      gg is not None and (-0.70 - gg[0][0]) * gg[1][0] + (0.75 - gg[0][1]) * gg[1][1] > 0)
_pts2 = np.vstack([_pts, [(-0.25, 0.70)]])                 # 壁の向こうの棒 (壁との間が狭い)
gg2 = nv.find_gap(_pts2, (-0.10, 0.10), (-0.50, 0.95))
check('gap: a narrow place behind a wall is not taken; the gap the robot can see is (8-101)',
      gg2 is not None and math.hypot(gg2[0][0] + 0.37, gg2[0][1] - 0.255) < 0.08, gg2)
check('gap: none when the robot and the target are on the same side (8-101)', nv.find_gap(_pts, (-0.10, 0.10), (0.30, -0.30)) is None)
real0, mover0 = nv.nav_base.REAL, nv.MOVER
nv.nav_base.REAL, nv.MOVER = True, 'nav2'
g = cmake(stage_goal=1)
cmd = []
_send = nv.nav_base.BaseNavigator.send
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
g.log = lambda *a, **k: None
g.n2_active = lambda: False
g.ring = None
c0, n0 = (0.0, 0.0), (1.0, 0.0)
g.gp = {'c': c0, 'n': n0, 'w': 0.36, 't': 0.0, 'st': 'go', 'sent': True, 'tgt': (1.0, 0.0)}
g.pose = (-0.2, 0.0, 0.0)
g.scan_points = lambda *a, **k: [(0.0, 0.19), (0.0, -0.19)]  # 両横 19 cm に壁
go = g.gap_step(1.0) and cmd[-1][0] > 0
g.scan_points = lambda *a, **k: [(0.0, 0.08)]               # 横 8 cm (GAP_SIDE 10 cm より近い)
side = g.gap_step(2.0) and g.gp is None
g.gp = {'c': c0, 'n': n0, 'w': 0.36, 't': 0.0, 'st': 'go', 'sent': True, 'tgt': (1.0, 0.0)}
g.pose = (0.31, 0.0, 0.0)
through = g.gap_step(3.0) and g.gp is None and g.n2_fail_tgt is None
g.gp = {'c': c0, 'n': n0, 'w': 0.36, 't': 0.0, 'st': 'turn', 'sent': True, 'tgt': (1.0, 0.0)}
g.pose = (-0.35, 0.0, 1.0)
turn = g.gap_step(4.0) and cmd[-1][0] == 0.0 and cmd[-1][1] < 0
# 8-102. 隙間の時間は「手前へ行く」と「通り抜ける」で別に数える。手前で中心線に近ければ Nav2 を使わない
g.gp = {'c': c0, 'n': n0, 'w': 0.36, 't': 0.0, 'st': 'pre', 'sent': False, 'tgt': (1.0, 0.0)}
g.pose = (-0.30, 0.01, 0.0)
g.scan_points = lambda *a, **k: [(0.0, 0.19), (0.0, -0.19)]
skip = g.gap_step(5.0) and g.gp is not None and g.gp['st'] in ('turn', 'go') and g.gp.get('t_go') == 5.0
g.scan_points = lambda *a, **k: [(0.0, 0.19), (0.0, -0.19)]
long_ok = g.gap_step(5.0 + 29.0) and g.gp is not None       # 始めから 34 秒でも、通り抜けは 29 秒目
g.gp = {'c': c0, 'n': n0, 'w': 0.36, 't': 0.0, 'st': 'pre', 'sent': True, 'tgt': (1.0, 0.0)}
g.pose = (-0.8, 0.4, 0.0)
g.n2_state = 'active'
g.n2_stalled = lambda t: False
pre_out = g.gap_step(nv.GAP_PRE_T + 1.0) and g.gp is None
nv.nav_base.BaseNavigator.send = _send
nv.nav_base.REAL, nv.MOVER = real0, mover0
check('gap: already in front and near the centre line, it lines up without Nav2 (8-102)', skip)
check('gap: the pass time counts from lining up, not from the start (8-102)', long_ok)
check('gap: GAP_PRE_T limits the drive to the point in front (8-102)', pre_out)
check('gap: a gap far off the way is not chosen (8-102)',
      nv.find_gap(np.array(_box + _wall + [(-1.58, 0.53), (-1.22, 0.53)]), (-0.50, 0.30), (-0.65, 0.13)) is None)
check('gap: in the gap with 19 cm at each side, it moves forward (8-101)', go, cmd[-3:])
check('gap: something within 10 cm (GAP_SIDE) at the side stops the pass (8-101)', side)
check('gap: once GAP_POST beyond the centre, the pass ends and the failure memory is cleared (8-101)', through)
check('gap: in front of the gap it first turns to face across it (8-101)', turn, cmd[-1:])

# 8-103. 向きの点で、色を測っていない白のゴール: 寄る前に、向いたまま下がって色を測る。測れないときは時間で寄る (2026-12-30 段階 2)
real0, conf0 = nv.nav_base.REAL, nv.CONF_MODE
nv.nav_base.REAL, nv.CONF_MODE = True, True
nv.markers.set_colors(['white', 'white', 'black'])
g = cmake(stage_goal=1)
g.log = lambda *a, **k: None
g.cam_on = True
c = cand(-0.34, 0.73, n1=1000)
g.by_kind = {1: c}
cmd = []
_send = nv.nav_base.BaseNavigator.send
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
_rb = nv.nav_base.rear_blocked
nv.nav_base.rear_blocked = lambda self: False
g.pose = (-0.34, 0.43, math.pi / 2)
R = {'k': 1, 'g': (-0.34, 0.73), 'cur': 4, 'arrived': True, 'close_t': 0.0}
g.color_score = lambda cc, k: None
back = g.n2_look_color(1.0, 1, (-0.34, 0.73), 0.15, R) and cmd[-1][0] < 0
hold = g.n2_look_color(2.0, 1, (-0.34, 0.73), 0.30, R) and cmd[-1] == (0.0, 0.0)
tout = g.n2_look_color(1.0 + nv.N2_COLOR_T + 0.5, 1, (-0.34, 0.73), 0.47, R) is False and R['close_t'] == 1.0 + nv.N2_COLOR_T + 0.5
again = g.n2_look_color(20.0, 1, (-0.34, 0.73), 0.30, R) is False
R2 = {'k': 1, 'g': (-0.34, 0.73), 'cur': 4, 'arrived': True, 'close_t': 0.0}
g.color_score = lambda cc, k: 0.8
measured = g.n2_look_color(1.0, 1, (-0.34, 0.73), 0.30, R2) is False
nv.markers.set_colors(['white', 'white', 'black'])
g.color_score = lambda cc, k: None
g.by_kind = {3: c}
black = g.n2_look_color(1.0, 3, (-0.34, 0.73), 0.30, {'k': 3, 'g': (-0.34, 0.73), 'cur': 4, 'arrived': True}) is False
nv.nav_base.BaseNavigator.send = _send
nv.nav_base.rear_blocked = _rb
nv.nav_base.REAL, nv.CONF_MODE = real0, conf0
check('ring point: colour not measured and 0.15 m from the pole, it backs up facing it (8-103)', back, cmd[-3:])
check('ring point: 0.30 m from the pole, it holds still to measure without backing up (8-103)', hold, cmd[-1:])
check('ring point: after N2_COLOR_T s it moves in, and the move-in timer restarts (8-103)', tout)
check('ring point: the colour look is done once per ring point (8-103)', again)
check('ring point: no colour look when the colour is already measured (8-103)', measured)
check('ring point: no colour look for a black goal (8-103)', black)

# 8-104. 隙間の手前の点が近く、間に物がなければ、Nav2 を使わずに自分で行く (2026-12-30 段階 2: Nav2 が「出発点が壁の中」と断り続けた)
real0, mover0 = nv.nav_base.REAL, nv.MOVER
nv.nav_base.REAL, nv.MOVER = True, 'nav2'
g = cmake(stage_goal=1)
cmd = []
_send = nv.nav_base.BaseNavigator.send
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
g.log = lambda *a, **k: None
g.n2_active = lambda: False
asked = []
g.n2_send = lambda p, face=None: asked.append(p) or True
g.ring = None
c0, n0 = (0.0, 0.0), (1.0, 0.0)
g.gp = {'c': c0, 'n': n0, 'w': 0.38, 't': 0.0, 'st': 'pre', 'sent': False, 'tgt': (1.0, 0.0)}
g.pose = (-0.30, 0.12, 0.0)                                 # 手前の点 (-0.35, 0) まで 0.13 m、中心線から 12 cm
g.scan_points = lambda *a, **k: [(0.0, 0.40), (0.0, -0.40)]
st1 = g.gap_step(1.0) and g.gp['st'] == 'self' and not asked
moved = g.gap_step(1.1) and cmd[-1] != (0.0, 0.0)
g.pose = (-0.35, 0.01, 0.0)
st2 = g.gap_step(1.2) and g.gp['st'] in ('turn', 'go')
g.gp = {'c': c0, 'n': n0, 'w': 0.38, 't': 0.0, 'st': 'pre', 'sent': False, 'tgt': (1.0, 0.0)}
g.pose = (-0.30, 0.12, -math.pi / 2)
g.scan_points = lambda *a, **k: [(0.0, -0.06)]               # 手前の点との間に物 (ロボットの右 6 cm)
blocked = g.gap_step(2.0) and g.gp['st'] == 'pre' and asked
nv.nav_base.BaseNavigator.send = _send
nv.nav_base.REAL, nv.MOVER = real0, mover0
check('gap: the point in front is 0.13 m away with nothing between, so it goes there itself, not with Nav2 (8-104)', st1)
check('gap: it moves towards the point in front (8-104)', moved, cmd[-1:])
check('gap: at the point in front it lines up (8-104)', st2)
check('gap: with something between, it asks Nav2 as before (8-104)', blocked, asked)

# 8-105. Codex の見直し (2026-12-30): LiDAR を読めないときは止まる。自分で手前へ行く間にも時間の上限。前に物があれば失敗
real0, mover0 = nv.nav_base.REAL, nv.MOVER
nv.nav_base.REAL, nv.MOVER = True, 'nav2'
g = cmake(stage_goal=1)
cmd = []
_send = nv.nav_base.BaseNavigator.send
nv.nav_base.BaseNavigator.send = lambda self, v, w, ramp=True: cmd.append((v, w))
g.log = lambda *a, **k: None
g.n2_active = lambda: False
g.ring = None
c0, n0 = (0.0, 0.0), (1.0, 0.0)
def _bad(*a, **k):
    raise RuntimeError('no scan')
g.gp = {'c': c0, 'n': n0, 'w': 0.38, 't': 0.0, 'st': 'go', 'sent': True, 'tgt': (1.0, 0.0), 't_go': 0.0}
g.pose = (-0.2, 0.0, 0.0)
g.scan_points = _bad
stop_go = g.gap_step(1.0) and cmd[-1] == (0.0, 0.0) and g.gp is not None
g.gp = {'c': c0, 'n': n0, 'w': 0.38, 't': 0.0, 'st': 'self', 'sent': False, 'tgt': (1.0, 0.0)}
g.pose = (-0.45, 0.10, 0.0)
stop_self = g.gap_step(1.0) and cmd[-1] == (0.0, 0.0) and g.gp is not None
g.scan_points = lambda *a, **k: []
tout = g.gap_step(nv.GAP_PRE_T + 1.0) and g.gp is None
g.gp = {'c': c0, 'n': n0, 'w': 0.38, 't': 0.0, 'st': 'self', 'sent': False, 'tgt': (1.0, 0.0)}
g.scan_points = lambda *a, **k: [(0.10, 0.0)]
ahead = g.gap_step(1.0) and g.gp is None
nv.nav_base.BaseNavigator.send = _send
nv.nav_base.REAL, nv.MOVER = real0, mover0
check('gap: the LiDAR cannot be read while passing, so it stops (8-105)', stop_go, cmd[-1:])
check('gap: the LiDAR cannot be read on the way to the point in front, so it stops (8-105)', stop_self, cmd[-1:])
check('gap: driving itself to the point in front also ends at GAP_PRE_T (8-105)', tout)
check('gap: something ahead on the way to the point in front ends the pass as failed (8-105)', ahead)
check('gap: lining up needs the centre line within 2 cm (8-105)', nv.GAP_SKIP_LAT == 0.02 and nv.GAP_PRE_TOL <= 0.025)

# バッテリー低下で止める (8-106、所有者 2026-12-31: その場で止まる)
_b = type('B', (), {})()
_now = _time.monotonic()
_b.batt = [(_now - 9.5 + i, 6750) for i in range(10)]
low1 = nv.GoalsNavigator.battery_low(_b)
_b.batt = [(_now - 9.5 + i, 6890) for i in range(10)]                # 2027-01-01 の走行で止まった値: もう止めない
low0 = nv.GoalsNavigator.battery_low(_b)
_b.batt = [(_now - 9.5 + i, 6750 if i == 5 else 7100) for i in range(10)]
low2 = nv.GoalsNavigator.battery_low(_b)
_b.batt = [(_now - 2.0 + i, 6700) for i in range(3)]
low3 = nv.GoalsNavigator.battery_low(_b)
_b.batt = []
check('battery: a median below 6.8 V (the robot\'s buzzer) over 10 s stops the robot (8-106)', low1 == 6750, low1)
check('battery: 6.89 V no longer stops it (8-106-2, owner 2027-01-01: match the buzzer)', low0 is None, low0)
check('battery: one low reading does not stop it (8-106)', low2 is None, low2)
check('battery: 2 s of readings is too short to judge (8-106)', low3 is None, low3)
check('battery: no readings (simulation) does nothing (8-106)', nv.GoalsNavigator.battery_low(_b) is None)

# 地図での位置が止まったら走行をやめる (8-113、所有者 2027-01-01: 位置が 87 秒遅れたまま走ってぶつかった)
_p = type('P', (), {})()
_p.t0_sim, _p.tf_age = 0.0, 12.0
dead1 = nv.GoalsNavigator.pose_dead(_p)
_p.tf_age = 2.0
dead0 = nv.GoalsNavigator.pose_dead(_p)
_p.t0_sim, _p.tf_age = None, 30.0
dead2 = nv.GoalsNavigator.pose_dead(_p)
del _p.tf_age
_p.t0_sim = 0.0
dead3 = nv.GoalsNavigator.pose_dead(_p)
check('pose: a map position 12 s old stops the run (8-113)', dead1 == 12.0, dead1)
check('pose: 2 s old (the delays seen in other runs) does not stop it (8-113)', dead0 is None, dead0)
check('pose: before the start it does not stop (8-113)', dead2 is None, dead2)
check('pose: no age known (simulation) does nothing (8-113)', dead3 is None, dead3)

# 流れ (--flow): タッチした目印のそばの候補は、ほかのゴールにしない (2026-12-31: G1 にタッチした所から 8 cm の候補を G2 にした)
flow0, cm0 = nv.FLOW, nv.CONF_MODE
nv.FLOW, nv.CONF_MODE = True, True
nv.markers.set_colors(['white', 'white', 'white'])
g = make()
g1c = nv.Cand(0.0, 1.0, 1)
dup = nv.Cand(0.05, 1.06, 2)                                # 同じ目印が 2 本に見えた
g2c = nv.Cand(1.5, -0.5, 2)
g.cands3 += [g1c, dup, g2c]
see(g, g1c, 1, 30)
g.touched[1] = 10.0
g.touched_xy = {1: (0.0, 1.0)}
g.stage = 1
see(g, dup, 2, 60)
see(g, g2c, 2, 10)
g.classify()
check('flow: a candidate at the touched G1 is not taken as G2', g.by_kind.get(2) is not dup,
      (g.by_kind.get(2) and (g.by_kind[2].x, g.by_kind[2].y)))
nv.FLOW, nv.CONF_MODE = flow0, cm0

# --area: 出発点からこの距離より遠い候補はゴールにしない (所有者 2026-12-31: コースの外の白い家電を G1 にした)
area0, cm0 = nv.AREA, nv.CONF_MODE
for cm in (True, False):
    nv.AREA, nv.CONF_MODE = 1.3, cm
    nv.markers.set_colors(['white', 'white', 'white'])
    g = make()
    g.start_xy = (0.0, 0.0)
    far1 = nv.Cand(0.56, -1.50, 1)                          # 1.60 m: コースの外
    in1 = nv.Cand(-0.4, 0.75, 1)                            # 0.85 m
    g.cands3 += [far1, in1]
    see(g, far1, 1, 200)
    see(g, in1, 1, 20)
    check(f'--area 1.3: a candidate 1.6 m from the start is not a goal; the one inside is G1 (by confidence: {cm})',
          g.by_kind.get(1) is in1, (g.by_kind.get(1) and (g.by_kind[1].x, g.by_kind[1].y)))
nv.AREA = 0.0
g = make()
g.start_xy = (0.0, 0.0)
far1 = nv.Cand(0.56, -1.50, 1)
g.cands3.append(far1)
see(g, far1, 1, 20)
check('--area 0 (default): no limit', g.by_kind.get(1) is far1)
nv.AREA, nv.CONF_MODE = area0, cm0

# 8-108. 通った隙間の端のそばの白い候補は、白くても壁の端とする (2027-01-01 所有者: 隙間の紙の壁の端を G1 としてタッチした。
# 端から 5 cm、1 本に 22 回、白 0.69。本物の G1 は色を測らないまま確度 49%)
import types as _types
cm0 = nv.CONF_MODE
nv.CONF_MODE = True
nv.markers.set_colors(['white', 'white', 'black'])
g = make()
endc = nv.Cand(-0.28, 0.48, 1)
real1 = nv.Cand(-0.48, 0.84, 1)
g.cands3 += [endc, real1]
camera_view(g, [(-0.28, 0.48, WHITE)])
for _ in range(3):
    g.look_color(endc, [(-0.28, 0.48)])
see(g, endc, 1, 22)
c_before = g.conf(endc, 1)
g.flow = _types.SimpleNamespace(good_gaps=[{'A': np.array([-0.475, 0.095]), 'B': np.array([-0.325, 0.465]),
                                            'C': np.array([-0.40, 0.28])}])
c_after = g.conf(endc, 1)
check('8-108 a white candidate 5 cm from an end of a passed gap is a wall end: lower confidence, not vouched by its colour',
      g.near_gap_end(endc) and not g.free_or_vouched(endc, 1) and c_after < c_before and not g.near_gap_end(real1),
      (c_before, c_after))
nv.CONF_MODE = cm0

# The gyro: added up by its own timestamps (45 readings a second), the standstill rate taken off (2027-01-01: only 12
# readings in 20 s reached the busy node, and the sum missed the turns in between)
gi = _types.SimpleNamespace(imu_int=0.0, imu_t=None, imu_stamp=None, imu_n=0, imu_hist=[], imu_yaw=None,
                            imu_gap=0.0, imu_lost=0.0)
def _imu(sec, wz):
    m = _types.SimpleNamespace(angular_velocity=_types.SimpleNamespace(z=wz),
                               header=_types.SimpleNamespace(stamp=_types.SimpleNamespace(sec=int(sec), nanosec=int((sec % 1) * 1e9))),
                               orientation=_types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))
    nv.GoalsNavigator.on_gyro(gi, m)
for i in range(45 * 4):                                     # 4 秒止まっている (ずれ 0.002 rad/s)
    _imu(100.0 + i / 45, 0.002)
mk = nv.GoalsNavigator.imu_mark(gi)
for i in range(45 * 2):                                     # 2 秒で左へ 90° 回る
    _imu(104.0 + i / 45, math.pi / 4 + 0.002)
tn = nv.GoalsNavigator.imu_turn(gi, mk)
check('8-109 gyro: 4 s still then 90 deg left in 2 s: the standstill rate is measured and the turn is about +90 deg',
      mk is not None and mk['bias'] is not None and abs(mk['bias'] - 0.002) < 1e-4 and tn is not None
      and abs(math.degrees(tn[0]) - 90.0) < 3.0, (mk and mk['bias'], tn and math.degrees(tn[0])))
_imu(108.0, 0.0)                                            # 2 秒届かなかった (回った量が分からない)
_imu(108.0 + 1 / 45, 0.0)
st = nv.GoalsNavigator.imu_stats(gi, mk)
check('8-110 gyro: a 2 s gap is reported (longest gap and time not added up), readings are counted since the mark',
      st is not None and abs(st['gap'] - 2.0) < 0.05 and abs(st['lost'] - 2.0) < 0.05 and st['n'] == 45 * 2 + 2, st)
# 遅れて届いた古い値 (時刻が戻る) は足さない (2027-01-01: 主のノードでも同じ値を受け取り、二重・逆順に足していた)
i0 = gi.imu_int
_imu(108.0 + 0.5 / 45, 1.0)                                  # 最後は 108.0 + 1/45
check('8-111 gyro: a late reading (its time is before the last one) adds nothing',
      gi.imu_int == i0 and not hasattr(nv.GoalsNavigator, '_x'), (i0, gi.imu_int))
check('8-112 gyro: the thread\'s handler is not on_imu (nav_base subscribes on_imu on the main node as well)',
      'on_imu' not in nv.GoalsNavigator.__dict__, list(k for k in nv.GoalsNavigator.__dict__ if 'imu' in k or 'gyro' in k))

# Nav2 の近くの地図は odom の座標で台の円を覚えるため、地図の直し (map -> odom) が動いたら消して描き直す
# (所有者 2027-01-02。前回の走行: G3 のそばの何もない所で、古い円が残り道ができなかった)
class _TF:
    def __init__(self):
        self.mo = (0.0, 0.0, 0.0)
    def lookup_transform(self, a, b, t):
        x, y, th = self.mo
        tr = _types.SimpleNamespace(translation=_types.SimpleNamespace(x=x, y=y),
                                    rotation=_types.SimpleNamespace(w=math.cos(th / 2), x=0.0, y=0.0, z=math.sin(th / 2)))
        return _types.SimpleNamespace(transform=tr)
class _CL:
    def __init__(self):
        self.n = 0
    def service_is_ready(self):
        return True
    def call_async(self, req):
        self.n += 1
_o = _types.SimpleNamespace(n2_tf=_TF(), base_clear=[_CL(), _CL()], base_mo=None, base_mo_t=-1e9, log=lambda *a: None)
_cur = [(0.4, 0.5, 0.064)]
nv.GoalsNavigator.clear_on_shift(_o, _cur)
_o.n2_tf.mo = (0.02, 0.0, math.radians(1.0))
nv.GoalsNavigator.clear_on_shift(_o, _cur)
_n_small = _o.base_clear[0].n
_o.n2_tf.mo = (0.05, 0.0, 0.0)
nv.GoalsNavigator.clear_on_shift(_o, _cur)
_n_big = _o.base_clear[0].n
_o.n2_tf.mo = (0.10, 0.0, 0.0)
nv.GoalsNavigator.clear_on_shift(_o, _cur)                  # 3 秒たたないうちは、もう一度は消さない
check('8-117 map -> odom moved 2 cm / 1 deg: the local costmap is kept; 5 cm: it is cleared (the global one is not); not again within 3 s',
      _n_small == 0 and _n_big == 1 and _o.base_clear[0].n == 1 and _o.base_clear[1].n == 0,
      (_n_small, _n_big, _o.base_clear[0].n, _o.base_clear[1].n))

# 8-119 壁の輪を Nav2 の地図 (2.5 cm) で 4.5〜10.5 cm に数える (所有者 2027-01-02 今回の走行: 20〜30 cm の輪では、28〜30 cm に
# ダミーと壁の縁がある本物の G1 が壁の端になった)
class _RO:
    pass
def _ring(cells, c=(0.0, 0.0), res=0.025):
    import numpy as _np
    occ = _np.zeros((40, 40), bool)
    ox = oy = -0.5
    for (x, y) in cells:
        occ[int((y - oy) // res), int((x - ox) // res)] = True
    r = _RO(); r.n2_grid = (occ, res, ox, oy); r.pose = (0.0, 0.0, 0.0); r.n2_map_pose = lambda: (0.0, 0.0, 0.0)
    r.n2_ring_count = lambda cc: nv.GoalsNavigator.n2_ring_count(r, cc)
    return nv.GoalsNavigator.ring_clear(r, nv.Cand(c[0], c[1], 1)), nv.GoalsNavigator.n2_ring_count(r, nv.Cand(c[0], c[1], 1))
_wall = [(i * 0.025, j) for i in range(-16, 17) for j in (0.0, 0.025)]  # 棒の中心を通る壁の線 (地図では 2 升ほどの太さ。走行の地図で 4 升以上)
_near = [(0.28, 0.0), (0.0, 0.30), (-0.25, 0.05), (0.21, -0.21)]         # 20〜30 cm の物 (ダミー・壁の縁)
_own = [(0.10, 0.0), (-0.10, 0.0)]                                       # G2 の自分の 2 本 (中心から 10 cm)
_own3 = [(0.0, 0.115), (0.10, -0.058), (-0.10, -0.058)]                  # G3 の自分の 3 本
check('8-119 Nav2 map ring 4.5-10.5 cm: a wall line through the candidate is a wall end; objects 20-30 cm away and the goal\'s own poles are not',
      _ring(_wall)[0] is False and _ring(_near)[0] is True and _ring(_own)[0] is True and _ring(_own3)[0] is True,
      (_ring(_wall), _ring(_near), _ring(_own), _ring(_own3)))
_r0 = _RO(); _r0.n2_grid = None
check('8-119 without the Nav2 map, the ring is not counted there (the own map is used)', nv.GoalsNavigator.n2_ring_count(_r0, nv.Cand(0, 0, 1)) is None)

# 8-121 決めた候補が CONF_SURE を割れば差によらず替える・CONF_SURE 未満どうしは色を確かめた候補を先に (所有者 2027-01-02 今回の走行)
def _rank(fa, fb, col_b, kind_a=True):
    g_ = cmake(stage_goal=3)
    g_.cam_on = True
    a_, b_ = cand(-0.85, -0.03, n3=400), cand(0.42, 0.55, n3=400)
    g_.cands3 = [a_, b_]
    g_.conf = lambda c, k: (fa if c is a_ else fb) if k == 3 else 0.0
    g_.color_state = lambda c, k: 'ok' if (c is b_ and col_b) else 'unknown'
    g_.conf_admit = lambda k, c, f: True
    g_.by_kind = {3: a_} if kind_a else {}
    if kind_a:
        a_.kind = 3
        g_.kind_since = {id(a_): -1e9}
    nv.CONF_MODE = True
    try:
        g_.classify_conf()
    finally:
        nv.CONF_MODE = False
    return g_.by_kind.get(3) is b_
check('8-121 the chosen candidate at 63% gives way to one at 70% (below CONF_SURE, no CONF_SWITCH margin)', _rank(0.63, 0.70, False) is True)
check('8-121 at 85% the chosen candidate keeps its place against 90% (CONF_SWITCH margin above CONF_SURE)', _rank(0.85, 0.90, False) is False)
check('8-121 below CONF_SURE, a colour-confirmed 60% candidate comes before an unconfirmed 75% one', _rank(0.75, 0.60, True, kind_a=False) is True)
# 8-122 Nav2 の地図がまだないときは、壁の端と決めず、覚えもしない
_rw = _RO(); _rw.n2_tf = object(); _rw.n2_grid = None; _rw.pose = (0.0, 0.0, 0.0)
_rw.n2_ring_count = lambda cc: nv.GoalsNavigator.n2_ring_count(_rw, cc)
_rw.ring_clear = lambda cc: False
_cw = nv.Cand(0.0, 0.0, 1)
check('8-122 before the Nav2 map arrives, a candidate is not taken (or remembered) as a wall end', nv.GoalsNavigator.ring_ok(_rw, _cw) is True and not getattr(_cw, 'walled', False))

# 8-123 出発点の景色合わせの間は、地図の位置が古くても走行を終わらせない (所有者 2027-01-02)
_pd = _RO(); _pd.tf_age = 12.0; _pd.t0_sim = 0.0; _pd.flow = _types.SimpleNamespace(sh=None)
_d1 = nv.GoalsNavigator.pose_dead(_pd)
_pd.flow.sh = object()
_d2 = nv.GoalsNavigator.pose_dead(_pd)
check('8-123 the map position 12 s old ends the run, but not during the start-view alignment', _d1 == 12.0 and _d2 is None, (_d1, _d2))

# 8-124 壁 (中心から 4.5〜10.5 cm に 8 升以上) の候補は、Nav2 のときは確度 0 (候補から外す)。戻る間はゴールを替えない
g = cmake(stage_goal=1)
g.n2_tf = object()
cw = cand(-0.15, 0.64, n1=400)
g.free_or_vouched = lambda c, kk: False
nv.CONF_MODE = True
f_wall = g.conf(cw, 1)
g.free_or_vouched = lambda c, kk: True
f_free = g.conf(cw, 1)
nv.CONF_MODE = False
check('8-124 with Nav2, a candidate taken as a wall has confidence 0 (left out); a free one does not', f_wall == 0.0 and f_free > 0.0, (f_wall, f_free))
import flow as _flow_m
check('8-124 going home (homing), the flow does not switch to a surer goal candidate',
      'and not self.homing' in _insp.getsource(_flow_m.Flow.step))

# 8-125 LiDAR で棒の距離に続く面が広い (壁) ときは、色を測らない。細い棒は測る (所有者 2027-01-02: 壁と棒の区別は LiDAR で。
#       実機の走行で、黒い G1 ダミーのそばの白い段ボールの壁の端を、白 0.80 と測った)
class WallScan:
    def __init__(self, near, n_side):
        self.angle_min, self.angle_increment, self.range_min = 0.0, 2 * math.pi / 400, 0.1
        self.ranges = [float('inf')] * 400
        for i in range(-n_side, n_side + 1):
            self.ranges[i % 400] = near
g = make()
g.depth = None
wl = nv.Cand(0.8, 0.0, 1)
camera_view(g, [(0.8, 0.0, WHITE)])
g.scan = WallScan(0.8 - nv.nav_base.SCAN_X, 12)                 # 24 本 (約 0.2 m) 続く面
for _ in range(3):
    g.look_color(wl, [(0.8, 0.0)])
w_wall = g.scan_width(0.8, 0.0, 0.8 - nv.nav_base.SCAN_X)
pl = nv.Cand(0.8, 0.0, 1)
g.scan = WallScan(0.8 - nv.nav_base.SCAN_X, 1)                  # 3 本の細い棒
for _ in range(3):
    g.look_color(pl, [(0.8, 0.0)])
w_pole = g.scan_width(0.8, 0.0, 0.8 - nv.nav_base.SCAN_X)
g.scan = None
check('8-125 a wide surface at the pole distance (a wall) is not measured; a narrow pole is measured white',
      wl.looks == 0 and pl.looks == 3 and pl.seen_col.get('white') == 3 and w_wall > nv.POLE_SCAN_W > w_pole,
      (wl.looks, pl.looks, pl.seen_col, round(w_wall, 3), round(w_pole, 3)))

# 8-126 一度壁とした候補は、升目が RING_N2_FREE 以下に減るまで壁のまま (所有者 2027-01-02: 升目 7〜9 で揺れ、7 の一瞬に G1 に決めた)
g = cmake(stage_goal=1)
g.n2_tf = object()
cj = cand(0.55, -1.51, n1=260)
seq = [9, 7, 6, 5, 7, 8]
res = []
for cnt in seq:
    g.n2_ring_count = lambda c, _n=cnt: _n
    res.append(g.ring_ok(cj))
check('8-126 wall judgement holds until the cells drop to RING_N2_FREE: 9,7,6 stay a wall, 5 frees it, 7 stays free, 8 is a wall again',
      res == [False, False, False, True, True, False], res)

# 8-127 確定したゴールは、壁の判定をしない (所有者 2027-01-02: 本物の G3 が、近づくと升目 7〜8 になり壁とされた)
g = cmake(stage_goal=1)
g.n2_tf = object()
g.n2_ring_count = lambda c: 9
cc = cand(0.43, 0.57, n1=260)
before = g.ring_ok(cc)
cc.confirmed = True
after, conf_after = g.ring_ok(cc), g.conf(cc, 1)
cw = cand(0.43, 0.57, n1=260)
cw.walled = True
cw.confirmed = True
check('8-127 a confirmed goal with 9 wall cells (or remembered as a wall) stays ok and keeps its confidence',
      before is False and after is True and conf_after > 0 and g.ring_ok(cw) is True, (before, after, conf_after))

# 8-128 壁から空ける距離 (inflate_r) を、地図の始めに持ち、読む所は持たないときも落ちない (2027-01-02 Gazebo の回帰:
# 塀で囲んだ G2 へ道がなく地図を作り直す所で AttributeError で止まった)
_gsrc = open(os.path.join(os.path.dirname(os.path.abspath(nv.__file__)), '..', '..', 'navigators', 'gridmap', 'navigator.py'),
             encoding='utf-8').read()
_nsrc = open(nv.__file__, encoding='utf-8').read()
check('8-128 the grid map sets inflate_r at start, and no place reads it without a default',
      'self.inflate_r = INFLATE' in _gsrc and re.search(r'=\s*self\.inflate_r\s*$', _nsrc, re.M) is None)

print(f"{n} checks, failures: {len(failures)}")
sys.exit(1 if failures else 0)
