#!/usr/bin/env python3
# ファイル名 / File: missions/goals/navigator.py
# 概要 / Description: 統合したゴールのルール: ゴールの数・置き方・座標を渡すか・動き方をパラメーターで選び、行けるゴールに G1→G2→G3 の順にタッチする
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu。世界を起動し、teleop_keyboard は止めておく):
#   python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/navigator.py                 # three_goals と同じ
#   python3 .../navigator.py --count 2 --all-present                    # two_goals と同じ
#   python3 .../navigator.py --count 1 --all-present --known            # gridmap と同じ課題
#   python3 .../navigator.py --nav reactive --wander wall --give-up 300 # 地図を作らずに探す
#   python3 .../navigator.py --known --fence 2                          # G2 を塀で囲む
# 仕様は同じフォルダーの README.md。記録は同じフォルダーの logs/ に残る。
"""Goals mission: one program for the single and multi-goal tasks.

Based on missions/three_goals/navigator.py. The task is chosen with parameters:
  --count N        goals G1..GN (1-3). G1 one red pole, G2 two blue, G3 three yellow.
  --all-present    every goal is placed (otherwise each with probability P_PRESENT).
  --known          the coordinates of the placed goals are passed to the robot's rule.
                   It then goes to them without searching; a pole of the right kind seen
                   near a passed coordinate (REFINE_R) is used instead of the coordinate.
  --no-pole        (with --known) no poles, only the floor disk: the robot uses the
                   coordinates alone.
  --nav            gridmap (map + A*; searches frontiers) or reactive (no map).
  --wander         (reactive, searching) random: straight, then a random free heading
                   when a wall comes near; wall: follow the wall on the left.
  --give-up S      (reactive) a goal not touched S seconds after its turn began is
                   skipped: missing if never seen, unreachable if its position is known.
  --fence K,...    a fence (taller than the lidar plane) around these goals.

With gridmap, a goal whose position is known but has no path, even with unseen cells
treated as free, for NOPATH_WAIT seconds, twice (the map is rebuilt once in between),
is unreachable and skipped. A goal never found after the whole area was explored is
missing and skipped.

The goal positions chosen here go to the Gazebo markers, RViz2 and the referee
(referee.py). They are passed to the robot's rule only with --known.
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
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from rclpy.node import Node  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

import markers  # noqa: E402
import nav_base  # noqa: E402
from i18n import tag as _tag, tr  # noqa: E402
try:
    import referee  # noqa: E402  (Gazebo の gz の部品を使う。実物のロボットの中には無い)
except ImportError:
    referee = None
import world_spec  # noqa: E402
from nav_base import ROBOT_R, wrap  # noqa: E402

if referee:
    referee.ROBOT = nav_base.ROBOT.get('gz_model') or referee.ROBOT   # 審判が位置を読む Gazebo のモデル
TOUCH = referee.TOUCH if referee else 0.15   # タッチの範囲 [m]。referee.py と同じ値 (実物では RViz2 の円にだけ使う)


def _load(name, rel):
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, rel))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


explore = _load('explore_navigator', 'navigators/explore/navigator.py')
reactive = _load('reactive_navigator', 'navigators/reactive/navigator.py')
gridmap = explore.gridmap
RES, N, OCC_TH = gridmap.RES, gridmap.N, gridmap.OCC_TH

GOALS = (1, 2, 3)           # --count で 1〜3 に変わる
KNOWN = False               # --known: ゴールの座標をロボットのルールに渡す
NAV = 'gridmap'             # --nav: gridmap / reactive
WANDER = 'random'           # --wander: random / wall (reactive で探すとき)
GIVE_UP = 300.0             # --give-up: reactive で、1 つのゴールに使う時間の上限 [s]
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
OBS_KEEP = 10               # 目印の位置は、新しい観測ほど重く見る。最初の 10 回 (スキャン約 2 秒分) は平均し、その後は新しい観測を 1/10 の重さで混ぜる。ロボットが思う自分の位置がずれても、目印を見直せば、その推定の位置がずれに付いてくる
SAME_KIND_R = 0.5           # 同じ種類の候補がこの距離以内に 2 つあれば、同じゴール [m]
R_GOAL = 0.20               # 目指すゴールのまわりの、壁にしない範囲 [m] (塀の内側 0.275 m より内側)
KEEP_OUT = 0.40             # 順番がまだのゴールのまわりのこの範囲に入らない [m]
MARKER_BASE_R = 0.095       # 実物: ゴールの中心から目印の台の縁までの上限 [m] (--marker-reach で変える。1.10.0)。goalMarker 0.2.0 の G2 は台の中心から 28.9 mm ずれ、最も遠い縁まで 92.9 mm (1.9.2。前は台の半径の上限 0.09)
TOUCH_MARGIN = 0.03         # 実物: ロボットの体と目印の台の間に残す距離 [m]
MARKER_REACH_RANGE = (0.0, 0.30)   # --marker-reach に使える範囲 [m]
# ロボットが「タッチした」と判断する距離 [m]。Gazebo: 審判の 0.15 m より内側を狙う (目印は見た目だけで、ぶつからない)。
# 実物: 棒と台は本物なので、中心まで行くとぶつかる。体 (半径) が台に触れない手前で止まった所をタッチとする (1.8.0)
TOUCH_ROBOT = ROBOT_R + MARKER_BASE_R + TOUCH_MARGIN if nav_base.REAL else 0.06
TOUCH_PAUSE = 1.0           # タッチしたら、この秒数止まる [s]
REFINE_R = 0.30             # --known: 渡した座標からこの距離以内に、その本数の棒が見えたら、棒の位置に合わせる [m]
CAMERA = True               # --no-camera で False: カメラで色を確かめない
CAM_MAX_AGE = 0.3           # これより古い画像は使わない (ロボットが回ると、写った位置がずれる) [s]
CAM_RANGE = (0.25, 2.0)     # カメラから前へこの距離の目印だけ、色を見る (ロボットの中心から約 0.3 m より先。近いほど、少しの位置のずれで棒から外れる。2026-12-27 実機) [m]
POLE_BAND = (0.04, 0.15)    # 色を見る、棒の床からの高さの範囲 (実物の棒は 0.178 m、台の上から) [m]
POLE_STRIP = 0.006          # 色を見る、棒の真ん中の帯の半分の幅 [m] (棒の太さは約 0.02 m)
POLE_SLIDE = 0.015          # 色を見る帯を、写るはずの位置から左右にこの幅 (棒の太さの半分ほど) まで動かし、色がいちばんはっきりした所で測る [m]
POLE_SLIDE_PX = 6           # 動かす幅の下限 [画素] (遠くても、向きの 1° ほどのずれを拾う)
DEPTH_TOL = 0.10            # 深さの画像で、棒の距離からこの差までの画素を棒とみなす [m]
DEPTH_MAX_DT = 0.25         # 色の画像とこの時間差までの深さの画像を使う [s]
COLOR_PIX = 0.4             # 帯の点のうち、この割合以上がその色なら、その色の棒 (1 回の見え方)
COLOR_LOOKS = 3             # 色で判断するのに要る、カメラで見た回数
COLOR_OK = 0.5              # 見た回数のうち、この割合以上がゴールの色なら「色が合う」
COLOR_BAD = 0.25            # 見た回数のうち、ゴールの色がこの割合より少なければ「色が違う」: そのゴールに決めない
STALL_PROMOTE = 2           # 見つけたゴールへ向かう間に、近づけずに地図を作り直した回数がこれに達し、同じ本数のほかの候補があれば、ほかの候補に繰り上げる
HIDE_HALF = 0.03            # 色を見る前に、棒の中心から左右この幅の向きにレーザーで手前のものがないかを確かめる [m]
HIDE_MARGIN = 0.06          # 棒よりこれ以上手前に何かあれば、棒は隠れているとして色を数えない [m]
CAM_TURN_MAX = 0.15         # これより速く回っている間 (rad/s) は、カメラで色を数えない
CAM_TURN_DT = 0.2           # 回る速さを、画像を撮った時刻の前のこの時間 (s) の向きの差で測る
BASE_CLEAR = 0.03            # 実物: 棒の形の候補の台の縁から、ロボットの縁までこれだけ離して通る [m]
CAM_DEBUG = None            # --camera-debug: カメラで色を見た画像を保存するフォルダー
CAM_DEBUG_MAX = 400         # 保存する画像の数の上限
RECOUNT_TIMEOUT = 50.0 * nav_base.TIME_SCALE    # 色の合う候補を見直しに行って、この秒数で終わらなければやめる [s]
NOPATH_WAIT = 10.0          # gridmap: 位置の分かったゴールへの道がない状態がこの秒数続いたら、行けないと疑う [s]
VIEW_DIST = 1.0             # 目印からこの距離以内で見たときだけ、見た向きを数える (遠いと細い棒を見落とす) [m]
VIEW_SPAN = math.radians(30)  # 見た向きの広がりがこれ以上になってからタッチする (3 本の棒が隠れて見える向きは ±9°、60° ごと)
VIEW_START = 0.6            # 目印にこの距離まで近づいても向きが足りなければ、横へ回って見直す [m]
VIEW_STAND = 0.45           # 見直す位置の、目印からの距離 [m]
VIEW_TURN = math.radians(45)  # 見直す位置は、今の向きからこの角度だけ回った所
VIEW_TIMEOUT = 25.0 * nav_base.TIME_SCALE         # 見直す位置にこの秒数で着けなければ、反対側を試す。両方だめならそのまま進む [s]
NONE_WAIT = 2.0             # 行き先の境目がない状態が、止まったままこの秒数続いたら (スキャン約 10 回)、調べ終えたとみなす [s]
SEARCH_R = explore.POLE_RANGE[1]  # 棒を探す距離の上限。地図はこれより遠く (3.4 m) まで書くので、この距離以内で見た所を別に記録する [m]
TIME_LIMIT = 900.0          # gridmap で、あきらめるまでの秒数 (シミュレーション時間)
STATUS_EVERY = 2.0          # 状態をログに書く間隔 [s]
CSV_EVERY = 1.0             # 位置を CSV に書く間隔 [s]
# 地図なしで歩き回る / wandering without a map
WANDER_V = 0.9 * nav_base.ROBOT['max_speed']   # 歩き回る速さ [m/s] (burger では 0.18)
WANDER_FRONT = 0.45         # 前がこれより近ければ、向きを変える (ロボットの中心から) [m]
WANDER_FREE = 0.8           # 新しい向きは、この距離まで空いていること [m]
WANDER_STRAIGHT = (6.0, 14.0)  # random: まっすぐ進む時間の範囲。過ぎたら、空いている向きへ変える [s]
WALL_D = 0.35               # wall: 左の壁との間 [m]
WALL_LOST = 0.70            # wall: 左の壁がこれより遠ければ、左へ回り込んで壁を探す [m]
ESCAPE_TIME = 20.0          # reactive: この秒数近づけなければ、少し下がって向きを変える [s]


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


def color_mask(name, rgb):
    """Pixels (N x 3, RGB 0..1) that look like the colour name. Ranges in HSV, checked under room light (2026-12-27)."""
    mx = rgb.max(axis=1)
    mn = rgb.min(axis=1)
    v = mx
    s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0.0)
    r, g, b = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    d = np.maximum(mx - mn, 1e-6)
    h = np.where(mx == r, (g - b) / d % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 60.0
    if name == 'black':
        return v < 0.25
    if name == 'white':
        return (v > 0.65) & (s < 0.2)
    if name == 'red':
        return (s > 0.45) & (v > 0.25) & ((h < 15) | (h >= 345))
    if name == 'yellow':
        return (s > 0.45) & (v > 0.35) & (h >= 40) & (h < 70)
    if name == 'green':
        return (s > 0.35) & (v > 0.25) & (h >= 80) & (h < 160)
    if name == 'blue':
        return (s > 0.35) & (v > 0.2) & (h >= 190) & (h < 260)
    return np.zeros(len(rgb), bool)


class Cand:
    """A place where poles were seen together: a goal candidate (odom coordinates)."""

    def __init__(self, x, y, count):
        self.x, self.y = x, y     # 中心の推定 (いちばん多い本数で見えたときの平均。新しい観測ほど重い)
        self.m = count            # 同時に見えた本数の最大
        self.k = 1                # 中心の推定に使った回数
        self.n = {1: 0, 2: 0, 3: 0}
        self.n[count] = 1
        self.kind = None          # 決めたゴールの番号 (1〜3)
        self.views = []           # 近くで見たときの、目印から見たロボットの向き [rad]
        self.looks = 0            # カメラで見た回数
        self.seen_col = {}        # 色の名前 -> その色に見えた回数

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

    def top(self):
        """The largest pole count seen side by side often enough (CONFIRM), or None.
        A count seen only once or twice (a pole of something else lined up by chance) does not decide the goal."""
        return next((j for j in (3, 2, 1) if self.n[j] >= CONFIRM[j]), None)

    def counts(self):
        return ', '.join(f'{j}:{self.n[j]}' for j in (1, 2, 3) if self.n[j])

    def observe(self, x, y, count):
        self.n[count] += 1
        if count > self.m:                       # もっと多い本数で見えた: 推定をやり直す
            self.m, self.k = count, 1
            self.x, self.y = x, y
        elif count == self.m:
            self.k = min(self.k + 1, OBS_KEEP)   # 上限を超えたら、新しい観測を 1/OBS_KEEP の重さで混ぜる
            self.x += (x - self.x) / self.k
            self.y += (y - self.y) / self.k


class GoalsNavigator(explore.ExploreNavigator):
    KNOWS_GOAL = False
    MARKER_R = R_GOAL

    def __init__(self, goals_world, spawn, time_limit, log, true_pose):
        super().__init__(spawn, spawn, time_limit)           # 1 つのゴールのしくみは使わない
        self.goals_w = goals_world                          # 表示と審判のため。--known のときだけ、ルールにも渡す
        self.goals_o = {k: (g[0] - spawn[0], g[1] - spawn[1]) if g else None for k, g in goals_world.items()}
        self.given = dict(self.goals_o) if KNOWN else {}    # ロボットのルールに渡したゴールの座標 (odom)
        self.refined = {}                                   # --known: 棒に合わせた位置 (odom)
        self.log = log
        self.rejected = set()                               # 違うと分かった候補 (id)。もう番号を付けない
        self.rc_cand, self.rc_pt, self.rc_since, self.rc_done = None, None, None, set()   # 色の合う候補の本数の見直し
        self.stalls = {}                                    # 候補 (id) -> 向かう間に、近づけずに地図を作り直した回数
        self.beeper = nav_base.make_beeper(self)            # ロボットの設定の buzzer。無ければ None
        self.cam = nav_base.ROBOT.get('camera') if CAMERA else None   # ロボットの設定の camera。無ければ色を確かめない
        self.cam_on = self.cam is not None
        self.cam_img = None                                 # (画像 H x W x 3, 'rgb8' か 'bgr8')
        self.cam_t = None
        self.cam_K = None                                   # (fx, fy, cx, cy)
        self.cam_warned = False
        self.depth = None                                   # (深さ H x W [m]、0 は測れなかった画素, 撮った時刻)
        if self.cam_on:
            self.create_subscription(Image, self.cam['image'], self.on_image, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, self.cam['info'], self.on_cam_info, qos_profile_sensor_data)
            if self.cam.get('depth'):
                self.create_subscription(Image, self.cam['depth'], self.on_depth, qos_profile_sensor_data)
        cols = '、'.join(f'G{k} {markers.COLOR_JA[markers.GOAL_COLORS[k]]}' for k in GOALS)
        cols_en = ', '.join(f'G{k} {markers.GOAL_COLORS[k]}' for k in GOALS)
        self.log('配置', tr(f'目印の色: {cols}（' + ('LiDAR で見つけた目印の色を、カメラで確かめる' if self.cam_on else 'カメラは使わない') + '）',
                 f'marker colours: {cols_en} (' + ('the camera checks the colour of the markers found with the LiDAR' if self.cam_on else 'the camera is not used') + ')'))
        if self.beeper:
            self.log('配置', tr('タッチしたと判断したら、ブザーをゴールの番号の回数鳴らします（G1 は 1 回、G2 は 2 回、G3 は 3 回）',
                     'When the robot judges that it touched a goal, it sounds the buzzer as many times as the goal number (G1 once, G2 twice, G3 three times)'))
        self.true_pose = true_pose                          # CSV に書くためだけ。ルールは使わない
        self.cands3 = []                                    # Cand の並び
        self.by_kind = {}                                   # 決めたゴール: 番号 -> Cand
        self._hits = []
        self.stage = 0                                      # GOALS[stage] が今の順番
        self.stage_t = None                                 # 今の順番になった時刻 (reactive のあきらめ)
        self.touched = {}                                   # 番号 -> ロボットがタッチしたと判断した経過秒
        self.missing = {}                                   # 番号 -> 無いと判断した経過秒
        self.unreachable = {}                               # 番号 -> 行けないと判断した経過秒
        self.explored_all = False                           # 全域を調べ終えた
        self.retried = False                                # あきらめた境目を、もう一度確かめた
        self.none_since = None                              # 行き先の境目がなくなった時刻
        self.searched = np.zeros((N, N), bool)              # 棒を探せる距離 (SEARCH_R) 以内で見た升目
        self.nopath_since = None                            # 位置の分かったゴールへの道がなくなった時刻
        self.nopath_reset = set()                           # 道がないため地図を作り直したゴール
        self.pause_until = None
        self.announced = None                               # ログに書いた「今していること」
        self.last_csv = -1e9
        self.warned = set()
        self.view_pt = None                                 # 本数を見直すために回る位置 (odom)
        self.view_side = 0                                  # 試した側の数 (0, 1, 2)
        self.view_since = None
        self.view_ok = set()                                # 本数を確かめ終えた候補 (id)
        # reactive / 地図なし
        self.r_best = float('inf')
        self.r_best_t = None
        self.escape_until = None
        self.escape_turn = 1
        self.last_choice = 0.0
        self.w_state = 'go'                                 # 歩き回り: go / turn
        self.w_heading = None                               # random: 目指す向き (odom) [rad]
        self.w_until = 0.0                                  # random: まっすぐ進むのをやめる時刻
        self.w_found_wall = False                           # wall: 壁を見つけた

    # ---- 状態 / state -----------------------------------------------------------------
    def current(self):
        return GOALS[self.stage] if self.stage < len(GOALS) else None

    def known(self, k):
        """The position the robot uses for goal k (odom), or None."""
        if KNOWN:
            return self.refined.get(k) or self.given.get(k)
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
        if g is None and self.rc_pt is not None:
            return self.rc_pt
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
        self.note_stall()

    # ---- カメラで色を確かめる / checking the colour with the camera ---------------------------------
    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            if not self.cam_warned:
                self.cam_warned = True
                self.log('注意', tr(f'カメラの画像の形式 {msg.encoding} には対応していないため、色を確かめません',
                         f'The camera image encoding {msg.encoding} is not supported, so the colour is not checked'))
            return
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        self.cam_img = (a.reshape(msg.height, msg.width, 3), msg.encoding)
        self.cam_t = self.now()
        self.cam_stamp = self.stamp_of(msg)

    def on_depth(self, msg):
        """The depth image registered to the colour image (camera.depth): 16UC1 in mm or 32FC1 in m."""
        if msg.encoding in ('16UC1', 'mono16'):
            d = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000.0
        elif msg.encoding == '32FC1':
            d = np.nan_to_num(np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width], nan=0.0, posinf=0.0)
        else:
            return
        self.depth = (d, self.stamp_of(msg))

    def on_cam_info(self, msg):
        if msg.k[0] > 0:
            self.cam_K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def look_color(self, c, pts):
        """If the poles pts (odom) are all in the camera view, look at the middle strip of each pole and count the colour seen."""
        if not self.cam_on or self.cam_img is None or self.cam_K is None or self.pose is None:
            return
        if self.now() - self.cam_t > CAM_MAX_AGE:
            return
        img, enc = self.cam_img
        fx, fy, cx, cy = self.cam_K
        fx, fy = fx * self.cam.get('focal_scale', 1.0), fy * self.cam.get('focal_scale', 1.0)
        h, w = img.shape[:2]
        x, y, yaw = self.pose
        stamp = getattr(self, 'cam_stamp', None)
        hist = getattr(self, 'pose_hist', None)
        if stamp is not None and hist and abs(stamp - hist[-1][0]) > 1.0:
            stamp = hist[-1][0]                                # 時刻が合っていないカメラ: いまの向きで回る速さを測る
        if stamp is not None and hist:
            # 画像を撮った時の向きで写す。速く回っている間は、時刻の小さなずれでも棒から外れるため数えない
            # (2026-12-27 実機: 約 1 rad/s で回りながら白い棒を見て、3 回とも棒の外を測った)
            x, y, yaw = self.pose_at(stamp)
            before = self.pose_at(stamp - CAM_TURN_DT)[2]
            if abs(nav_base.wrap(yaw - before)) > CAM_TURN_MAX * CAM_TURN_DT:
                return
        dep = None
        if self.depth is not None and stamp is not None and abs(self.depth[1] - stamp) <= DEPTH_MAX_DT \
                and self.depth[0].shape[:2] == img.shape[:2]:
            dep = self.depth[0]
        cs, sn = math.cos(yaw), math.sin(yaw)
        names, boxes = [], []
        for px, py in pts:
            dx, dy = px - x, py - y
            fwd = cs * dx + sn * dy - self.cam['x']
            left = -sn * dx + cs * dy - self.cam.get('y', 0.0)
            if not CAM_RANGE[0] <= fwd <= CAM_RANGE[1]:
                return                                     # 目印の全部が写っていない
            if self.hidden(dx * cs + dy * sn, -dx * sn + dy * cs):
                return                                     # 手前のものに隠れている: 色はそのものの色
            u = int(round(cx - fx * left / fwd))
            hw = max(1, int(fx * POLE_STRIP / fwd))
            v0 = max(0, int(cy + fy * (self.cam['z'] - POLE_BAND[1]) / fwd))
            v1 = min(h - 1, int(cy + fy * (self.cam['z'] - POLE_BAND[0]) / fwd))
            sl = max(POLE_SLIDE_PX, int(fx * POLE_SLIDE / fwd))
            if u - sl - hw < 0 or u + sl + hw >= w or v1 - v0 < 3:
                return
            # 写るはずの位置のまわり (±sl) を見て、帯の幅で色がいちばんはっきりした所の色にする
            # (2026-12-27 実機: 走りながらだと、焦点距離を直した後も 1〜2° ずれて、棒の横を測ることがあった)
            area = img[v0:v1 + 1, u - sl - hw:u + sl + hw + 1].astype(np.float32) / 255.0
            if enc == 'bgr8':
                area = area[:, :, ::-1]
            rows, cols = area.shape[:2]
            ker = np.ones(2 * hw + 1) / (2 * hw + 1)
            use = np.ones((rows, cols), bool)
            if dep is not None:
                # 深さで棒と背景を分ける: 棒の距離にある画素 (白などの棒)。無ければ、距離の出ない画素 (黒い棒は赤外線を返さない)。
                # 距離の違う背景は使わない (2026-12-27 実機: 白い棒の横の暗い背景を「黒」と測った)
                d = dep[v0:v1 + 1, u - sl - hw:u + sl + hw + 1]
                at = np.abs(d - fwd) < DEPTH_TOL                   # 深さはカメラから前への距離
                use = at if at.mean(axis=0).max() >= 0.5 else (d <= 0)
            okcol = np.convolve(use.mean(axis=0), ker, mode='valid')     # 帯の位置ごとの、使える画素の割合
            best, best_f, best_u = None, 0.0, u
            for name in set(markers.GOAL_COLORS[k] for k in GOALS):
                m = color_mask(name, area.reshape(-1, 3)).reshape(rows, cols) & use
                share = np.convolve(m.sum(axis=0) / rows, ker, mode='valid') / np.maximum(okcol, 1e-6)
                share[okcol < 0.5] = 0.0                                 # 帯の半分以上が棒の画素の所だけ
                i = int(np.argmax(share))
                if share[i] > best_f:
                    best, best_f, best_u = name, float(share[i]), u - sl + i
            names.append(best if best_f >= COLOR_PIX else None)
            boxes.append((best_u - hw, v0, best_u + hw, v1, best, best_f, u - sl - hw, u + sl + hw))
        c.looks += 1
        if CAM_DEBUG:
            self.save_look(img, enc, c, boxes)
        top = max(set(names), key=names.count)
        if top is not None and names.count(top) * 2 > len(names):
            c.seen_col[top] = c.seen_col.get(top, 0) + 1

    def save_look(self, img, enc, c, boxes):
        """--camera-debug: save the picture of one look, with the measured strips and the colour found."""
        n = getattr(self, '_debug_n', 0)
        if n >= CAM_DEBUG_MAX:
            return
        self._debug_n = n + 1
        try:
            import cv2
        except ImportError:
            return
        out = np.ascontiguousarray(img if enc == 'bgr8' else img[:, :, ::-1])
        for x0, y0, x1, y1, best, f, a0, a1 in boxes:
            cv2.rectangle(out, (a0, y0), (a1, y1), (0, 200, 255), 1)          # 探した範囲 / searched
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 0, 255), 1)            # 色を決めた帯 / strip used
            cv2.putText(out, f'{best or "-"} {f:.2f}', (max(0, x0 - 20), max(10, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        os.makedirs(CAM_DEBUG, exist_ok=True)
        num = self.cands3.index(c) + 1 if c in self.cands3 else 0
        cv2.imwrite(os.path.join(CAM_DEBUG, f'{self.el():07.1f}s_cand{num:03d}_{c.top() or 0}_at{c.x:+.2f}{c.y:+.2f}.jpg'), out)

    def hidden(self, rx, ry):
        """True if the latest scan sees something clearly nearer than the pole at (rx, ry) (robot frame),
        in the directions the camera looks through to reach the pole's middle strip. The camera sits
        close to the lidar, so a nearer object there also covers the pole in the image (2026-12-27: a
        near black pole was measured as the colour of the white poles behind it)."""
        s = getattr(self, 'scan', None)
        if s is None:
            return False
        lx = rx - nav_base.SCAN_X
        d = math.hypot(lx, ry)
        if d < 1e-3:
            return False
        a0 = math.atan2(ry, lx)
        half = math.atan2(HIDE_HALF, d)
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        diff = np.abs((a - a0 + math.pi) % (2 * math.pi) - math.pi)
        near = (diff <= half) & np.isfinite(r) & (r > s.range_min) & (r < d - HIDE_MARGIN)
        return bool(near.any())

    def color_state(self, c, k):
        """'ok' / 'bad' / 'unknown': whether candidate c looked like the colour of G{k} in the camera."""
        if not self.cam_on or c.looks < COLOR_LOOKS:
            return 'unknown'
        f = c.seen_col.get(markers.GOAL_COLORS[k], 0) / c.looks
        return 'ok' if f >= COLOR_OK else 'bad' if f < COLOR_BAD else 'unknown'

    def color_note(self, c, k):
        """Text for the log: the colour check of candidate c as G{k}."""
        if not self.cam_on:
            return '', ''
        name = markers.GOAL_COLORS[k]
        n = c.seen_col.get(name, 0)
        if c.looks < COLOR_LOOKS:
            return (f'。色はカメラで確かめられなかった（{c.looks} 回しか写らなかった）',
                    f'; the colour could not be checked with the camera (seen only {c.looks} times)')
        return (f'。色: {markers.COLOR_JA[name]}に見えたのは、カメラで {c.looks} 回見たうち {n} 回',
                f'; colour: looked {name} in {n} of {c.looks} camera views')

    # ---- 違うと分かった候補と、繰り上げ / rejecting a candidate and promoting the next ------------
    def alternatives(self, k, c):
        """Other candidates that may become G{k} when c is rejected: seen often enough as k poles, not part of another marker."""
        return [o for o in self.cands3 if o is not c and id(o) not in self.rejected
                and o.kind is None and o.top() == k and self.free_or_vouched(o, k)]

    def reject(self, c, k, ja, en):
        """The marker c taken for G{k} is wrong: never use it again. classify() then promotes the next candidate."""
        self.rejected.add(id(c))
        c.kind = -1
        self.nopath_since = None
        self.nopath_reset.discard(k)
        self.drop_kind(c, k, ja, en)
        self.classify()

    def note_stall(self):
        """Count map rebuilds while heading for a goal already found. After STALL_PROMOTE, if another candidate
        with the same number of poles exists, the found one is taken as wrong (e.g. an object that looks like
        a pole, behind another marker) and the next candidate is promoted."""
        if KNOWN:
            return
        k = self.current()
        c = self.by_kind.get(k) if k is not None else None
        if c is None:
            return
        self.stalls[id(c)] = self.stalls.get(id(c), 0) + 1
        if self.stalls[id(c)] >= STALL_PROMOTE and self.alternatives(k, c):
            n = self.stalls[id(c)]
            self.reject(c, k, f'地図を {n} 回作り直しても近づけないため、使わないことにしました',
                        f'could not be reached even after rebuilding the map {n} times, so it is no longer used')

    # ---- 棒の見分け / pole grouping -----------------------------------------------------
    def detect_pole(self):
        """Find markers as one small object, then count the poles inside it (as in three_goals)."""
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
        pt = lambda k: (r[k] * math.cos(k * da), r[k] * math.sin(k * da))  # noqa: E731
        dist = lambda k1, k2: math.hypot(pt(k1)[0] - pt(k2)[0], pt(k1)[1] - pt(k2)[1])  # noqa: E731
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
        self._hits.append((ox, oy))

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
            self.look_color(best, g)

    def free_or_vouched(self, c, k):
        """ring_clear, or the camera confirmed the colour of G{k} (not black). A marker placed close to a box
        or a wall fails the ring check, but furniture ends are rarely white or coloured; black is not used
        this way (furniture legs and shadows look black). 2026-12-27 real robot: the white G2 beside a box
        was taken as the end of a wall."""
        if self.ring_clear(c):
            return True
        col = markers.GOAL_COLORS[k]
        return col != 'black' and self.color_state(c, k) == 'ok'

    def ring_clear(self, c):
        """Few wall cells on a ring around c: a marker standing free, not the end of a wall.
        Without a map (reactive) this cannot be checked; the views from VIEW_SPAN apart are used instead."""
        if NAV == 'reactive':
            return True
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

    def refine(self):
        """--known: a pole of the right kind seen near a passed coordinate replaces the coordinate."""
        for k, g in self.given.items():
            if g is None or k in self.refined:
                continue
            for c in self.cands3:
                if c.top() == k and math.hypot(c.x - g[0], c.y - g[1]) <= REFINE_R:
                    self.refined[k] = (c.x, c.y)
                    self.log('棒', tr(f'G{k} の棒 ({markers.LABELS[k]}) が、渡された座標 {self.w(g)} から '
                     f'{math.hypot(c.x - g[0], c.y - g[1]):.2f} m の {self.w((c.x, c.y))} に見えました。'
                     '棒の位置に合わせます',
                     f'The marker of G{k} ({markers.LABELS[k]}) was seen at {self.w((c.x, c.y))}, '
                     f'{math.hypot(c.x - g[0], c.y - g[1]):.2f} m from the coordinates given {self.w(g)}. '
                     'Using the marker position'))
                    break

    def classify(self):
        if KNOWN:
            self.refine()
            return
        # カメラで色が合うと確かめた候補を先に見る (ほかは見つけた順)。色の違う候補を外した後、遠くの
        # 確かめていない候補より、色の合う候補を繰り上げる (2026-12-27 実機: 3 m 先の届かない候補に 90 s ずつ使った)
        for c in list(self.cands3):                        # 先に、色の違う候補からゴールの番号を外す
            m = c.top()
            if id(c) in self.rejected or m is None or m not in GOALS:
                continue
            if c.kind == m and self.by_kind.get(m) is c and self.color_state(c, m) == 'bad':
                c.kind = None                              # 色が違う: その番号を外す (本数が変われば、別の番号になれる)
                ja, en = self.color_note(c, m)
                self.drop_kind(c, m, f'カメラで見ると、色が {markers.COLOR_JA[markers.GOAL_COLORS[m]]} ではありませんでした{ja}',
                               f'did not look {markers.GOAL_COLORS[m]} in the camera{en}')

        def color_ok(c):
            m = c.top()
            return m in GOALS and self.color_state(c, m) == 'ok'
        for c in sorted(self.cands3, key=lambda c: not color_ok(c)):
            if id(c) in self.rejected:
                continue                                   # 違うと分かった候補
            m = c.top()                                    # 決めるのに足りる回数見えた、いちばん多い本数
            if m is None or m not in GOALS:
                continue                                   # まだ決められない / --count より多い本数: このルールのゴールではない
            if c.kind is not None and c.kind >= m:
                continue
            if not self.free_or_vouched(c, m):
                continue
            if self.color_state(c, m) == 'bad':
                continue                                   # カメラで見ると、そのゴールの色ではない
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
                elif m in self.touched or m in self.missing or m in self.unreachable or (turn is None or m < turn):
                    note = tr('。順番は過ぎています', '. Its turn has passed')
                if (m, id(c)) in self.warned:              # 前に「別の場所にも G{m} らしい目印」とした候補
                    self.log('繰り上げ', tr(f'G{m} と思っていた目印が違うと分かったため、次の候補 {self.w((c.x, c.y))} を G{m} にします（{seen}{note}）',
                             f'The marker taken for G{m} turned out to be wrong, so the next candidate at {self.w((c.x, c.y))} becomes G{m} ({seen}{note})'))
                else:
                    self.log('発見', tr(f'G{m}（{markers.LABELS[m]}）を見つけました: 位置 {self.w((c.x, c.y))}、{seen}{note}', f'Found G{m} ({markers.LABELS[m]}): position {self.w((c.x, c.y))}, {seen}{note}'))

    # ---- 地図の手直し / map edits ------------------------------------------------------
    def clear_around(self, p, r):
        """Wall cells within r of p (a disk, so a fence just outside r stays) are not walls."""
        cy, cx = self.cell(p)
        k = int(math.ceil(r / RES))
        yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= r * r
        y0, x0 = cy - k, cx - k
        ys, xs, ye, xe = max(0, y0), max(0, x0), min(N, cy + k + 1), min(N, cx + k + 1)
        if ys >= ye or xs >= xe:
            return
        sub = self.score[ys:ye, xs:xe]
        mask = disk[ys - y0:ye - y0, xs - x0:xe - x0] & (sub >= OCC_TH)
        if mask.any():
            sub[mask] = 0
            wall = self.score >= OCC_TH
            self.blocked = self._dilate(wall, self.inflate_k)
            self.cost = np.where(self._dilate(wall, self.soft_k), 1.0 + gridmap.SOFT_COST, 1.0).astype(np.float32)

    def later_goals(self, turn):
        """Positions (odom) of goals whose turn has not come yet."""
        return [self.known(k) for k in GOALS if turn is not None and k > turn and self.known(k) is not None]

    def keep_out(self, turn):
        """Goals whose turn has not come yet are no-go zones (touching them now does not count)."""
        k_out = int(math.ceil(KEEP_OUT / RES))
        yy, xx = np.ogrid[-k_out:k_out + 1, -k_out:k_out + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= KEEP_OUT ** 2
        for p in self.later_goals(turn):
            cy, cx = self.cell(p)
            y0, x0 = cy - k_out, cx - k_out
            ys, xs = max(0, y0), max(0, x0)
            ye, xe = min(N, cy + k_out + 1), min(N, cx + k_out + 1)
            if ys < ye and xs < xe:
                self.blocked[ys:ye, xs:xe] |= disk[ys - y0:ye - y0, xs - x0:xe - x0]
        if not nav_base.REAL:
            return
        # 実物: 目印の台はレーザーより低く、地図に写らない。棒の形の候補 (ゴールでないと分かったものも) のまわりに、
        # 台の縁まで + 余裕の範囲を通らない (2026-12-27 実機: 黒い 1 本のダミーの台にぶつかった)
        goal = self.known(turn) if turn is not None else None
        r = ROBOT_R + MARKER_BASE_R + BASE_CLEAR
        k_b = int(math.ceil(r / RES))
        yy, xx = np.ogrid[-k_b:k_b + 1, -k_b:k_b + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= r ** 2
        for c in self.cands3:
            if goal is not None and math.hypot(c.x - goal[0], c.y - goal[1]) < SAME_KIND_R:
                continue                                   # いま向かうゴール: 近づいてタッチする
            if self.view_pt is not None and c is self.by_kind.get(turn):
                continue
            if self.pose is not None and math.hypot(c.x - self.pose[0], c.y - self.pose[1]) < r:
                continue                                   # もう範囲の中にいる (出発点のすぐ前の目印など): 閉じ込めない
            cy, cx = self.cell((c.x, c.y))
            y0, x0 = cy - k_b, cx - k_b
            ys, xs = max(0, y0), max(0, x0)
            ye, xe = min(N, cy + k_b + 1), min(N, cx + k_b + 1)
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
            self.stage_t = t
            self.r_best_t = t
            self.w_until = t + random.uniform(*WANDER_STRAIGHT)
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
        found = tr('・', ', ').join(f'G{k}' for k in GOALS if self.known(k)) or tr('なし', 'none')
        true = []
        for k in GOALS:
            g = self.goals_o[k]
            true.append(f'G{k} {math.hypot(g[0] - x, g[1] - y):.2f} m' if g else tr(f'G{k} 無し', f'G{k}: not placed'))
        plans = tr(f'計画 {self.plans} 回  ', f'plans {self.plans}  ') if NAV == 'gridmap' else ''
        who = '' if KNOWN else tr('(ロボットは知らない) ', ' (unknown to the robot)')
        self.log('状態', tr(f'{self.phase():8s}  推定位置 {self.w((x, y))}  位置の分かったゴール {found}  '
                           f'{plans}{who}本当の距離: {" / ".join(true)}',
                           f'{self.phase():8s}  estimated position {self.w((x, y))}  goals located {found}  '
                           f'{plans}true distances{who}: {" / ".join(true)}'))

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
        new_scan = False
        if NAV == 'gridmap':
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
        if KNOWN and self.given.get(k) is None:
            self.skip(k, tr('座標が渡されていない（置かれていない）', 'no coordinates passed (not placed)'))
            return
        goal = self.known(k)
        if NAV == 'gridmap':
            if goal is not None:
                self.clear_around(goal, R_GOAL)
            self.keep_out(k)
        elif t - self.stage_t > GIVE_UP:                    # reactive: このゴールに使う時間を過ぎた
            if goal is not None:
                self.give_up(k, tr(f'{GIVE_UP:.0f} 秒たってもタッチできなかった', f'not touched after {GIVE_UP:.0f} s'))
            else:
                self.skip(k, tr(f'{GIVE_UP:.0f} 秒探しても見つからなかった', f'not found after searching {GIVE_UP:.0f} s'))
            return

        if goal is not None:
            self.none_since = None
            how = (tr('渡された座標', 'coordinates given') if KNOWN and k not in self.refined
               else tr('見つけた位置', 'position found') if not KNOWN else tr('棒に合わせた位置', 'position adjusted to the poles'))
            self.announce(('go', k), '目標', tr(f'G{k} へ向かいます: {how} {self.w(goal)}', f'Heading for G{k}: {how} {self.w(goal)}'))
            if not self.checked(k, t):
                self.move_to(t, new_scan)
                return
            if math.hypot(goal[0] - x, goal[1] - y) < TOUCH_ROBOT:
                self.touched[k] = self.el()
                if self.beeper:
                    self.beeper(k)                          # G1 は 1 回、G2 は 2 回、G3 は 3 回
                basis = (tr('棒の位置で判断', 'based on the pole position') if (not KNOWN or k in self.refined) else tr('渡された座標で判断', 'based on the coordinates given'))
                if not KNOWN:
                    ja, en = self.color_note(self.by_kind[k], k)
                    basis += tr(ja, en)
                self.log('タッチ', tr(f'G{k} にタッチしたと判断しました ({basis}): 推定位置 {self.w((x, y))}、'
                     f'G{k} の位置 {self.w(goal)}',
                     f'The robot judged that it touched G{k} ({basis}): estimated position {self.w((x, y))}, '
                     f'position of G{k} {self.w(goal)}'))
                self.next_stage(t)
                return
            self.move_to(t, new_scan)
            if NAV == 'gridmap' and self.view_pt is None:
                self.watch_no_path(k, t)
            return

        # 今の順番のゴールをまだ見つけていない: 探す / search for it
        self.announce(('search', k), '目標', tr(f'G{k} を探します', f'Searching for G{k}')
                      + (tr(f'（地図なし、歩き回り方: {"ランダムに進む" if WANDER == "random" else "壁に沿って進む"}）',
                                 f' (no map, wandering: {"random walk" if WANDER == "random" else "wall following"})')
                         if NAV == 'reactive' else ''))
        if NAV == 'reactive':
            self.wander(t)
            return
        if self.recount(k, t, new_scan):
            return
        if self.explored_all:
            self.skip(k, tr('全域を調べ終えた', 'searched the whole area'))
            return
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
            self.skip(k, tr('全域を調べ終えた', 'searched the whole area'))
            return
        self.none_since = None
        self.drive(t, new_scan)
        if self.no_path:
            self.log('探索', tr(f'境目 {self.w(self.frontier)} への道がないため、あきらめます', f'No path to the frontier {self.w(self.frontier)}, so abandoning it'), echo=False)
            self.failed.append(self.frontier)
            self.frontier = None

    def move_to(self, t, new_scan):
        if NAV == 'gridmap':
            self.drive(t, new_scan)
        else:
            self.steer(t, self.target_o())

    def watch_no_path(self, k, t):
        """gridmap: no path to a known goal even with unseen cells free, for NOPATH_WAIT, twice -> unreachable."""
        if not self.no_path:
            self.nopath_since = None
            return
        if self.nopath_since is None:
            self.nopath_since = t
            return
        if t - self.nopath_since < NOPATH_WAIT:
            return
        self.nopath_since = None
        if k not in self.nopath_reset:
            self.nopath_reset.add(k)
            self.log('到達不能', tr(f'G{k} への道が {NOPATH_WAIT:.0f} 秒見つかりません。地図の見間違いかもしれないので、'
                         '地図を作り直して確かめます',
                         f'No path to G{k} for {NOPATH_WAIT:.0f} s. The map may be wrong, '
                         'so rebuilding the map to check'))
            self.forget_map()
            return
        self.give_up(k, tr(f'まだ見ていない所を通れるとしても、道がない状態が {NOPATH_WAIT:.0f} 秒続いた（地図を作り直しても同じ）。'
                         'まわりを壁で囲まれている',
                         f'no path for {NOPATH_WAIT:.0f} s even when unexplored space is treated as passable, also after rebuilding the map. '
                         'The goal is surrounded by walls'))

    # ---- 地図なしで動く / moving without a map -------------------------------------------
    def points(self, ignore=None):
        """Scan points (robot frame), plus a ring of points around goals whose turn has not come yet."""
        pts = self.scan_points(self.to_robot(ignore) if ignore is not None else None, R_GOAL)
        for p in self.later_goals(self.current()):
            for i in range(16):
                a = 2 * math.pi * i / 16
                pts.append(self.to_robot((p[0] + KEEP_OUT * math.cos(a), p[1] + KEEP_OUT * math.sin(a))))
        return pts

    def steer(self, t, target):
        """Go to target (odom) without a map: the reactive rule's choice of a free heading."""
        x, y, yaw = self.pose
        dist = math.hypot(target[0] - x, target[1] - y)
        if getattr(self, '_r_tgt', None) is None or math.hypot(target[0] - self._r_tgt[0], target[1] - self._r_tgt[1]) > 0.3:
            self._r_tgt = target
            self.r_best, self.r_best_t = float('inf'), t
        if dist < self.r_best - 0.05:
            self.r_best, self.r_best_t = dist, t
        if self.escape_until is None and t - self.r_best_t > ESCAPE_TIME:
            self.escape_until = t + 3.0
            self.escape_turn = random.choice((-1, 1))
            self.r_best, self.r_best_t = dist, t + 3.0
            self.log('行き詰まり', tr(f'{ESCAPE_TIME:.0f} 秒近づけなかったため、少し下がって'
                         f'{"左" if self.escape_turn > 0 else "右"}へ向きを変えます (目指す点まで {dist:.2f} m)',
                         f'No progress toward the target for {ESCAPE_TIME:.0f} s, so backing up a little and turning '
                         f'{"left" if self.escape_turn > 0 else "right"} ({dist:.2f} m to the target)'))
        if self.escape_until is not None:
            if t < self.escape_until - 1.5:
                if nav_base.rear_blocked(self):
                    self.escape_until = t + 1.5            # 後ろにものがある: 下がらず、向きだけ変える
                    self.send(0, 0)
                else:
                    self.send(-0.08, 0)
            elif t < self.escape_until:
                self.send(0, self.escape_turn * reactive.W_MAX)
            else:
                self.escape_until = None
            return
        bearing = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        pts = self.points(target)
        need = min(reactive.LOOKAHEAD, dist)
        cands = sorted((math.radians(d) for d in range(-120, 121, 5)),
                       key=lambda a: abs(a - bearing) + 0.3 * abs(a - self.last_choice))
        if abs(bearing) > math.radians(120):
            cands.insert(0, bearing)
        choice = None
        for th in cands:
            if reactive.ReactiveNavigator.free_length(pts, th, need) >= need - 1e-6:
                choice = th
                break
        self.last_choice = choice if choice is not None else 0.0
        if choice is None:
            choice = max(cands, key=lambda a: reactive.ReactiveNavigator.free_length(pts, a, reactive.LOOKAHEAD))
            self.send(0, math.copysign(reactive.W_MAX * 0.6, choice))
            return
        if abs(choice) > reactive.TURN_IN_PLACE:
            self.send(0.0, math.copysign(min(reactive.W_TURN, max(0.3, 1.5 * abs(choice))), choice))
            return
        ahead = reactive.ReactiveNavigator.free_length(pts, choice, reactive.LOOKAHEAD)
        v = reactive.V_MAX * min(1.0, ahead / reactive.LOOKAHEAD) * min(1.0, dist / 0.4)
        self.send(max(0.03, v), 1.5 * choice)

    def wander(self, t):
        if WANDER == 'wall':
            self.follow_wall()
        else:
            self.random_walk(t)

    def random_walk(self, t):
        """Go straight; when a wall comes near (or after a while), turn to a random free heading."""
        x, y, yaw = self.pose
        pts = self.points()
        fl = reactive.ReactiveNavigator.free_length
        if self.w_state == 'turn':
            err = wrap(self.w_heading - yaw)
            if abs(err) > math.radians(8):
                self.send(0.0, math.copysign(min(reactive.W_TURN, max(0.4, 1.5 * abs(err))), err))
                return
            self.w_state = 'go'
            self.w_until = t + random.uniform(*WANDER_STRAIGHT)
        front = fl(pts, 0.0, WANDER_FREE)
        if front < WANDER_FRONT or t > self.w_until:
            why = tr('壁が近づいた', 'the robot came close to a wall') if front < WANDER_FRONT else tr('しばらくまっすぐ進んだ', 'went straight for a while')
            free = [math.radians(d) for d in range(-180, 180, 15)
                    if abs(math.radians(d)) > math.radians(30) and fl(pts, math.radians(d), WANDER_FREE) >= WANDER_FREE - 1e-6]
            if not free:
                free = [max((math.radians(d) for d in range(-180, 180, 15)), key=lambda a: fl(pts, a, WANDER_FREE))]
            a = random.choice(free)
            self.w_heading = wrap(yaw + a)
            self.w_state = 'turn'
            self.log('歩き回り', tr(f'{why}ので、ランダムに選んだ向き（今から {math.degrees(a):+.0f}°）へ変えます', f'{why}, so turning in a random direction ({math.degrees(a):+.0f}° from the current heading)'), echo=False)
            self.send(0.0, 0.0)
            return
        self.send(WANDER_V * min(1.0, (front - ROBOT_R) / 0.5), 0.0)

    def follow_wall(self):
        """Keep a wall on the left at WALL_D (the left-hand rule)."""
        pts = self.points()
        fl = reactive.ReactiveNavigator.free_length
        front = fl(pts, 0.0, 1.0)
        left = min((math.hypot(px, py) for px, py in pts
                    if math.radians(45) <= math.atan2(py, px) <= math.radians(135)), default=9.0)
        if front < WANDER_FRONT:
            if not self.w_found_wall:
                self.w_found_wall = True
                self.log('歩き回り', tr('壁を見つけました。左手を壁につけるように、壁に沿って進みます', 'Found a wall. Following it, keeping it on the left'), echo=False)
            self.send(0.0, -0.8)                          # 前がふさがった: 右へ回る
            return
        if not self.w_found_wall:
            self.send(WANDER_V, 0.0)                      # まず、まっすぐ進んで壁を見つける
            return
        if left > WALL_LOST:
            self.send(0.10, 0.6)                          # 左の壁がなくなった: 左へ回り込む
            return
        w = max(-0.8, min(0.8, 2.0 * (left - WALL_D)))
        self.send(WANDER_V * min(1.0, (front - ROBOT_R) / 0.5), w)

    # ---- タッチの前に本数を確かめる / check the pole count before touching ------------------
    def checked(self, k, t):
        """True when goal k may be touched. Close views from directions VIEW_SPAN apart are needed:
        a G3 (or G2) seen with a pole hidden behind another looks like fewer poles from one direction.
        With --known the coordinates come from outside, so there is nothing to check. Without a map
        (reactive) the last goal is checked too, because wall ends cannot be told apart on the map."""
        if KNOWN:
            return True
        c = self.by_kind[k]
        if (k == max(GOALS) and NAV == 'gridmap') or id(c) in self.view_ok:
            return True
        top = c.top()
        if top is not None and top > k:
            self.drop_kind(c, k, f'数えると {top} 本で、G{k} の本数より多い目印でした。タッチしません',
                           f'was counted as having {top} poles, more than G{k} has. It will not be touched')
            c.kind = None                                  # 本数で決め直す (classify)
            return False
        x, y, _ = self.pose
        if c.span() >= VIEW_SPAN:
            self.view_ok.add(id(c))
            self.log('確認', tr(f'G{k} の本数を、向きが {math.degrees(c.span()):.0f}° 違う所から確かめました: '
                     f'{k} 本 (近くで {len(c.views)} 回見た。本数ごとの回数 {c.counts()})',
                     f'Counted the poles of G{k} from viewing directions {math.degrees(c.span()):.0f}° apart: '
                     f'{k} pole{"s" if k != 1 else ""} (close-up observations: {len(c.views)}; sightings per pole count {c.counts()})'))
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
                     f'{k} 本として進みます',
                     f'Could not see G{k} from another direction (spread {math.degrees(c.span()):.0f}°). '
                     f'Going on, assuming {k} pole{"s" if k != 1 else ""}'))
                self.view_ok.add(id(c))
                self.end_view()
                return True
        return False

    def pick_recount(self, k):
        """A candidate that may be G{k} with a pole hidden: seen with fewer poles than G{k}, but in the
        camera it looked the colour of G{k}. The nearest one not yet rechecked, or None.
        (2026-12-27, the owner's idea: a white single pole may be the white G2 seen with one pole hidden.)"""
        if KNOWN or not self.cam_on:
            return None
        want = markers.GOAL_COLORS[k]
        x, y, _ = self.pose
        best = None
        for c in self.cands3:
            if id(c) in self.rejected or id(c) in self.rc_done or c.kind is not None:
                continue
            if (c.top() or 0) >= k:
                continue                                   # もう k 本以上と決まった: 本数の数え方 (classify) に任せる
            if c.looks < COLOR_LOOKS or c.seen_col.get(want, 0) < COLOR_OK * c.looks:
                continue
            if not self.ring_clear(c):
                continue
            d = math.hypot(c.x - x, c.y - y)
            if best is None or d < best[0]:
                best = (d, c)
        return best[1] if best else None

    def recount(self, k, t, new_scan):
        """While searching for G{k}: go and look again at a candidate of the right colour from another
        direction, before exploring. True while doing so (this step is used up)."""
        c = self.rc_cand
        if c is not None:
            why = None
            if id(c) in self.rejected or c.kind is not None:
                why = ('ほかの目印と分かった', 'turned out to be another marker')
            elif (c.top() or 0) >= k:
                why = (f'{k} 本に見えた', f'seen as {k} poles')
            elif c.span() >= VIEW_SPAN:
                why = (f'向きが {math.degrees(c.span()):.0f}° 違う所から見ても {c.m} 本だった',
                       f'still {c.m} pole{"s" if c.m != 1 else ""} from viewing directions {math.degrees(c.span()):.0f}° apart')
            elif t - self.rc_since > RECOUNT_TIMEOUT:
                why = (f'{RECOUNT_TIMEOUT:.0f} 秒で見直せなかった', f'could not look again within {RECOUNT_TIMEOUT:.0f} s')
            if why is None:
                self.move_to(t, new_scan)
                return True
            self.rc_done.add(id(c))
            self.rc_cand = self.rc_pt = None
            self.path = []
            self.log('確認', tr(f'候補 {self.w((c.x, c.y))} の見直しを終えました: {why[0]}',
                     f'Finished looking again at the candidate at {self.w((c.x, c.y))}: {why[1]}'))
            return False
        c = self.pick_recount(k)
        if c is None:
            return False
        x, y, _ = self.pose
        base = math.atan2(y - c.y, x - c.x)
        p = None
        for a in (base + math.pi / 2, base - math.pi / 2, base):
            q = (c.x + VIEW_STAND * math.cos(a), c.y + VIEW_STAND * math.sin(a))
            cy, cx = self.cell(q)
            if 0 <= cy < N and 0 <= cx < N and not self.blocked[cy, cx]:
                p = q
                break
        if p is None:
            self.rc_done.add(id(c))
            return False
        self.rc_cand, self.rc_pt, self.rc_since = c, p, t
        self.path = []
        col = markers.GOAL_COLORS[k]
        self.log('確認', tr(f'候補 {self.w((c.x, c.y))} は {c.m} 本に見えたが、カメラでは G{k} と同じ{markers.COLOR_JA[col]}色に見えた'
                 f'（{c.looks} 回のうち {c.seen_col.get(col, 0)} 回）。棒が隠れた G{k} かもしれないため、{self.w(p)} から見て本数を数え直します',
                 f'The candidate at {self.w((c.x, c.y))} was seen with {c.m} pole{"s" if c.m != 1 else ""}, but looked {col} like G{k} in the camera '
                 f'({c.seen_col.get(col, 0)} of {c.looks} views). It may be G{k} with a pole hidden, so counting its poles again from {self.w(p)}'))
        self.move_to(t, new_scan)
        return True

    def start_view(self, c, k, t, sign):
        x, y, _ = self.pose
        if self.view_side == 0:
            self.view_base = math.atan2(y - c.y, x - c.x)   # 反対側も、最初の向きから測る
        base = self.view_base
        for s in ((sign, -sign) if self.view_side == 0 else (sign,)):
            a = base + s * VIEW_TURN
            p = (c.x + VIEW_STAND * math.cos(a), c.y + VIEW_STAND * math.sin(a))
            cy, cx = self.cell(p)
            if (self.view_side > 0 or NAV == 'reactive'
                    or not (0 <= cy < N and 0 <= cx < N and self.blocked[cy, cx])):
                break
        self.view_pt = p
        self.view_side += 1
        self.view_since = t
        self.path = []
        if self.view_side == 1:
            self.log('確認', tr(f'G{k} らしい目印 ({k} 本) に近づきました。棒が重なって隠れていないか確かめるため、'
                     f'横の {self.w(p)} へ回って、別の向きから見ます',
                     f'Near a possible G{k} marker ({k} pole{"s" if k != 1 else ""}). To check that no pole is hidden behind another, '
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
        self.begin_stage(self.now())
        self.log('取り消し', tr(f'G{old} へのタッチを取り消します (その目印は G{old} ではなかった)。G{old} を探し直します', f'Removing the recorded touch of G{old} (that marker was not G{old}). Searching for G{old} again'))

    def begin_stage(self, t):
        self.stage_t = t
        self.frontier = None
        self.failed = []                                    # 探し直すので、あきらめた境目を忘れる
        self.retried = False
        self.nopath_since = None
        self.path = []
        self.w_state = 'go'
        self.w_until = t + random.uniform(*WANDER_STRAIGHT)
        self.end_view()

    def next_stage(self, t):
        self.stage += 1
        self.pause_until = t + TOUCH_PAUSE
        self.begin_stage(t + TOUCH_PAUSE)
        self.send(0, 0, ramp=False)

    def skip(self, k, why):
        self.missing[k] = self.el()
        self.log('欠落', tr(f'G{k} は見つかりませんでした（{why}）。G{k} を飛ばします', f'G{k} was not found ({why}). Skipping G{k}'))
        for c in self.cands3:                              # 後で確かめられるよう、使わなかった候補と理由を残す
            if not c.n[k] or c.kind == k:
                continue
            top = c.top()
            if top is None:
                ja, en = '決めるのに足りる回数、同じ本数で見えていない', 'no count seen often enough to decide'
            elif top != k:
                ja, en = f'{top} 本の目印と数えた', f'counted as a marker with {top} poles'
            elif self.color_state(c, k) == 'bad':
                ja, en = 'カメラで見ると、色が違った', 'did not look the right colour in the camera'
            elif c.kind == -1:
                ja, en = '本数の多い目印、または同じ目印の別の候補とした', 'taken as a marker with more poles, or another candidate of the same marker'
            elif not self.free_or_vouched(c, k):
                ja, en = 'まわりに壁があり、壁の端とした', 'walls around it, taken as the end of a wall'
            else:
                ja, en = 'ほかの理由', 'other reason'
            self.log('候補', tr(f'G{k} に使わなかった候補 {self.w((c.x, c.y))}: 本数ごとの回数 {c.counts()}、{ja}',
                     f'Candidate not used for G{k} at {self.w((c.x, c.y))}: sightings per pole count {c.counts()}; {en}'))
        self.stage += 1
        self.begin_stage(self.now())

    def give_up(self, k, why):
        c = self.by_kind.get(k)
        if not KNOWN and c is not None and self.alternatives(k, c):
            self.reject(c, k, f'行けないと判断したため（{why}）、使わないことにしました',
                        f'cannot be reached ({why}), so it is no longer used')
            return
        self.unreachable[k] = self.el()
        self.log('到達不能', tr(f'G{k} {self.w(self.known(k))} には行けないと判断しました（{why}）。G{k} を飛ばします', f'Judged that G{k} {self.w(self.known(k))} cannot be reached ({why}). Skipping G{k}'))
        self.stage += 1
        self.begin_stage(self.now())

    def finish(self):
        self.send(0, 0, ramp=False)
        miss = tr('・', ', ').join(f'G{k}' for k in sorted(self.missing))
        unr = tr('・', ', ').join(f'G{k}' for k in sorted(self.unreachable))
        rest = ''.join([tr(f'（{miss} は無し）', f' (missing: {miss})') if miss else '', tr(f'（{unr} には行けない）', f' (unreachable: {unr})') if unr else ''])
        if not self.touched:
            self.done = 'no_goals'
            self.log('停止', tr('タッチできるゴールが 1 つもありませんでした。ここで停止します', 'No goal could be touched. Stopping here') + rest)
        else:
            order = ' → '.join(f'G{k}' for k in sorted(self.touched))
            self.done = 'reached'
            self.log('完了', tr(f'行けるゴールに順にタッチしました: {order}{rest}', f'Touched the reachable goals in order: {order}{rest}'))

    def publish_marker(self):
        stamp = self.get_clock().now().to_msg()
        for k in (1, 2, 3):
            g = self.goals_o.get(k)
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
            mk.scale.x = mk.scale.y = 2 * TOUCH
            mk.scale.z = 0.1
            r, gg, b = markers.VIEW_RGB[k]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, gg, b, 0.6
            self.mpub.publish(mk)
        for k in GOALS:                                     # ロボットが使っている位置 (球)
            p = self.known(k)
            if p is None:
                continue
            mk = Marker()
            mk.header.frame_id = 'odom'
            mk.header.stamp = stamp
            mk.ns, mk.id, mk.type, mk.action = 'found', k, Marker.SPHERE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = p[0], p[1], 0.3
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = 0.12
            r, gg, b = markers.VIEW_RGB[k]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, gg, b, 1.0
            self.mpub.publish(mk)


def pick_goals(spec, start, rng, all_present):
    """Each goal is present (always, or with probability P_PRESENT); present goals are away from the start and each other."""
    present = {k: all_present or rng.random() < P_PRESENT for k in GOALS}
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
    global GOALS, KNOWN, NAV, WANDER, GIVE_UP, MARKER_BASE_R, TOUCH_ROBOT, CAMERA, CAM_DEBUG
    ap = argparse.ArgumentParser(description=tr('ゴールの数・置き方・座標を渡すか・動き方を選び、行けるゴールに G1→G2→G3 の順にタッチする', 'Choose the number of goals, the layout, whether to pass coordinates and the navigation strategy, and touch the reachable goals in the order G1->G2->G3'))
    ap.add_argument('--count', type=int, default=3, choices=(1, 2, 3), help=tr('ゴールの数 (G1〜GN)。省略時 3', 'number of goals (G1 to GN), default 3'))
    ap.add_argument('--all-present', action='store_true', help=tr('ゴールを必ず置く (省略時は、それぞれ 70%% の確率で置く)', 'always place every goal (default: each with a 70%% chance)'))
    ap.add_argument('--known', action='store_true', help=tr('置いたゴールの座標を、ロボットのルールに渡す', 'pass the coordinates of the placed goals to the rule'))
    ap.add_argument('--no-pole', action='store_true', help=tr('棒を置かず、床の円だけにする (--known のときだけ)', 'no poles, only circles on the floor (with --known only)'))
    ap.add_argument('--nav', choices=('gridmap', 'reactive'), default='gridmap', help=tr('動き方。省略時 gridmap', 'navigation strategy, default gridmap'))
    ap.add_argument('--wander', choices=('random', 'wall'), default='random',
                    help=tr('reactive で探すときの歩き回り方: random (ランダムに進む) / wall (壁に沿って進む)。省略時 random', 'how the robot wanders while searching with reactive: random (random walk) / wall (wall following), default random'))
    ap.add_argument('--give-up', type=float, default=GIVE_UP,
                    help=tr('reactive で、1 つのゴールに使う時間の上限 [s]。過ぎたら「無い」か「行けない」とみなす。省略時 300', 'with reactive, time limit per goal [s]; after the limit the goal is treated as missing or unreachable, default 300'))
    ap.add_argument('--fence', default='', help=tr('塀で囲むゴールの番号 (例: 2 や 1,3)', 'numbers of the goals to fence in (for example 2 or 1,3)'))
    ap.add_argument('--seed', type=int, help=tr('乱数の種 (同じ値で同じ配置)', 'random seed (the same value gives the same layout)'))
    for k in (1, 2, 3):
        ap.add_argument(f'--g{k}', type=float, nargs=2, metavar=('X', 'Y'), help=tr(f'G{k} を置く (世界の座標 [m])', f'place G{k} at this position (world coordinates [m])'))
    ap.add_argument('--none', action='store_true', help=tr('ゴールを 1 つも置かない', 'place no goal at all'))
    ap.add_argument('--spacing', type=float, default=markers.SPACING,
                    help=tr(f'G2・G3 の棒の間 (中心から中心) [m]。{SPACING_RANGE[0]}〜{SPACING_RANGE[1]}、省略時 {markers.SPACING}', f'spacing of the G2 and G3 poles (center to center) [m], {SPACING_RANGE[0]} to {SPACING_RANGE[1]}, default {markers.SPACING}'))
    ap.add_argument('--marker-reach', type=float, default=MARKER_BASE_R,
                    help=tr(f'実物: ゴールの中心から目印の台の縁までの上限 [m]。止まる距離は ロボットの半径 + これ + {TOUCH_MARGIN}。{MARKER_REACH_RANGE[0]}〜{MARKER_REACH_RANGE[1]}、省略時 {MARKER_BASE_R}',
                            f'real robot: upper limit of the distance from the goal centre to the edge of the marker base [m]; the robot stops at robot radius + this + {TOUCH_MARGIN}; {MARKER_REACH_RANGE[0]} to {MARKER_REACH_RANGE[1]}, default {MARKER_BASE_R}'))
    ap.add_argument('--colors', default=','.join(markers.DEFAULT_COLORS),
                    help=tr(f'G1,G2,G3 の目印の色 ({", ".join(markers.COLOR_NAMES)} から。例: white,white,black)。Gazebo の目印の色と、カメラで確かめる色。省略時 {",".join(markers.DEFAULT_COLORS)}',
                            f'colours of the G1,G2,G3 markers (from {", ".join(markers.COLOR_NAMES)}; for example white,white,black): the colour of the Gazebo markers and the colour the camera checks; default {",".join(markers.DEFAULT_COLORS)}'))
    ap.add_argument('--no-camera', action='store_true', help=tr('カメラで目印の色を確かめない', 'do not check the marker colours with the camera'))
    ap.add_argument('--camera-debug', metavar='DIR', help=tr(f'カメラで色を見た画像を、測った所の枠をつけて DIR に保存する (最大 {CAM_DEBUG_MAX} 枚)',
                                                           f'save each picture the camera checked a colour in, with the measured strips drawn, to DIR (at most {CAM_DEBUG_MAX})'))
    ap.add_argument('--world', choices=world_spec.names(), help=tr('世界 (省略時は、動いている世界を自動で判定)', 'world (default: detect the running world)'))
    ap.add_argument('--time-limit', type=float,
                    help=tr('あきらめるまでの秒数 (シミュレーション時間)。省略時は gridmap 900、reactive は ゴールの数 × --give-up + 300', 'seconds before giving up (simulation time); default 900 for gridmap, number of goals x --give-up + 300 for reactive'))
    ap.add_argument('--log-dir', default=os.path.join(HERE, 'logs'), help=tr('記録を書くフォルダー', 'folder for the records'))
    ap.add_argument('--log-name', help=tr('記録のファイル名 (拡張子なし)。省略時は始めた日時', 'record file name without extension (default: the start date and time)'))
    ap.add_argument('--no-wait', action='store_true', help=tr('実物で、ゴールの棒を置くのを待たない', 'on a real robot, do not wait for the goal poles to be placed'))
    args = ap.parse_args()
    real = nav_base.REAL
    if real and not args.world:
        ap.error(tr('実物のロボットでは、--world で部屋の世界 (例: room) を指定してください', 'On a real robot, specify the room world with --world (for example --world room)'))
    if not SPACING_RANGE[0] <= args.spacing <= SPACING_RANGE[1]:
        ap.error(tr(f'--spacing は {SPACING_RANGE[0]}〜{SPACING_RANGE[1]} m にしてください', f'--spacing must be {SPACING_RANGE[0]} to {SPACING_RANGE[1]} m'))
    if args.no_pole and not args.known:
        ap.error(tr('--no-pole は --known と一緒に使ってください (棒がないと、ロボットはゴールを探せません)', 'Use --no-pole together with --known (without poles the robot cannot search for the goals)'))
    if not MARKER_REACH_RANGE[0] <= args.marker_reach <= MARKER_REACH_RANGE[1]:
        ap.error(tr(f'--marker-reach は {MARKER_REACH_RANGE[0]}〜{MARKER_REACH_RANGE[1]} m にしてください', f'--marker-reach must be {MARKER_REACH_RANGE[0]} to {MARKER_REACH_RANGE[1]} m'))
    MARKER_BASE_R = args.marker_reach
    colors = [n.strip().lower() for n in args.colors.split(',') if n.strip()]
    if not 1 <= len(colors) <= 3 or any(n not in markers.COLOR_NAMES for n in colors):
        ap.error(tr(f'--colors は、{", ".join(markers.COLOR_NAMES)} から 1〜3 個を , で区切って書いてください (例: white,white,black): {args.colors}',
                    f'Write --colors as 1 to 3 of {", ".join(markers.COLOR_NAMES)} separated by commas (for example white,white,black): {args.colors}'))
    markers.set_colors(colors + list(markers.DEFAULT_COLORS[len(colors):]))
    CAMERA = not args.no_camera
    CAM_DEBUG = args.camera_debug
    TOUCH_ROBOT = ROBOT_R + MARKER_BASE_R + TOUCH_MARGIN if real else 0.06
    if args.give_up <= 0:
        ap.error(tr('--give-up は 0 より大きくしてください', '--give-up must be greater than 0'))
    GOALS = tuple(range(1, args.count + 1))
    KNOWN, NAV, WANDER, GIVE_UP = args.known, args.nav, args.wander, args.give_up
    for k in (1, 2, 3):
        if getattr(args, f'g{k}') and k not in GOALS:
            ap.error(tr(f'--g{k} は --count {args.count} では使えません', f'--g{k} cannot be used with --count {args.count}'))
    try:
        fenced = {int(v) for v in args.fence.replace(' ', '').split(',') if v}
    except ValueError:
        ap.error(tr('--fence は、ゴールの番号を , で区切って書いてください (例: 2 や 1,3)', 'Write --fence as goal numbers separated by commas (for example 2 or 1,3)'))
    if not fenced <= set(GOALS):
        ap.error(tr(f'--fence には {", ".join(str(k) for k in GOALS)} の番号だけを書いてください', f'Use only the numbers {", ".join(str(k) for k in GOALS)} in --fence'))
    time_limit = args.time_limit or (TIME_LIMIT if NAV == 'gridmap' else len(GOALS) * GIVE_UP + 300.0)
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
    probe = Node('goals_probe')
    got = {}
    probe.create_subscription(Odometry, nav_base.TOPICS['odom'], lambda m: got.setdefault('odom', m), 10)
    t_end = time.time() + 20
    while 'odom' not in got and time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.5)
    others = probe.count_publishers(nav_base.TOPICS['cmd_vel'])
    if 'odom' not in got:
        print(tr(f'中止: {nav_base.TOPICS["odom"]} を受け取れませんでした。'
                 + ('ロボットを動かす部分 (bringup) を起動してください。' if real else 'ロボットのいる世界を起動してください。'),
                 f'Aborted: no messages received on {nav_base.TOPICS["odom"]}. '
                 + ('Start the robot bringup.' if real else 'Start a world with the robot in it.')))
        return 2
    if others > 0:
        print(tr(f'中止: ほかに {nav_base.TOPICS["cmd_vel"]} を送っているものがあります ({others} 個)。'
                 + ('ロボットのアプリの自動起動などを止めてください (robots/README.md)。' if real else 'teleop_keyboard を止めてください。'),
                 f'Aborted: another publisher is sending on {nav_base.TOPICS["cmd_vel"]} ({others}). '
                 + ('Stop the app of the robot (and its automatic start) (robots/README.en.md).' if real else 'Stop teleop_keyboard.')))
        return 2
    if nav_base.position_missing(probe):
        return 2
    p = got['odom'].pose.pose.position
    start_w = spawn if real else (p.x + spawn[0], p.y + spawn[1])   # 実物は、走り始めた所が出発点 (nav_base と同じ)
    probe.destroy_node()

    rng = random.Random(args.seed)
    manual = args.none or any(getattr(args, f'g{k}') for k in GOALS)
    if manual:
        goals = {k: tuple(getattr(args, f'g{k}')) if getattr(args, f'g{k}') else None for k in GOALS}
        angles = {k: rng.uniform(0, 2 * math.pi) for k in GOALS}
        how = tr('決めた配置', 'fixed layout')
    else:
        goals, angles = pick_goals(spec, start_w, rng, args.all_present)
        how = tr(f'ランダム (seed {args.seed})', f'random (seed {args.seed})') if args.seed is not None else tr('ランダム', 'random')
        how += tr('、必ず置く', ', always placed') if args.all_present else tr(f'、それぞれ {P_PRESENT * 100:.0f}% の確率で置く', f', each placed with a {P_PRESENT * 100:.0f}% chance')
    fenced = {k for k in fenced if goals.get(k) is not None}

    name = args.log_name or (time.strftime('%Y%m%d-%H%M%S')
                             + (f'_seed{args.seed}' if args.seed is not None and not manual else ''))
    log = RunLog(os.path.join(args.log_dir, name))
    log('配置', tr(f'世界 {world}、ゴール G1〜G{len(GOALS)}、{how}', f'world {world}, goals G1 to G{len(GOALS)}, {how}'))
    log('配置', tr('ロボットのルールに渡すもの: ' + ('置いたゴールの座標（置かなかったゴールは、座標を渡さない）' if KNOWN
                                                else 'なし（どのゴールがあるかも、その座標も渡さない）'),
                  'Passed to the rule: ' + ('the coordinates of the placed goals (none for goals not placed)' if KNOWN
                                           else 'nothing (the robot is not told which goals exist or where they are)')))
    nav_text = (tr('gridmap（地図を作り、A* で道を計画する）', 'gridmap (builds a map and plans paths with A*)') if NAV == 'gridmap'
                else tr(f'reactive（地図を作らない。探すときは{"ランダムに進む" if WANDER == "random" else "壁に沿って進む"}。'
                        f'1 つのゴールに {GIVE_UP:.0f} 秒まで）',
                        f'reactive (no map; searches by {"random walk" if WANDER == "random" else "wall following"}, '
                        f'up to {GIVE_UP:.0f} s per goal)'))
    log('配置', tr(f'動き方: {nav_text}。時間切れ {time_limit:.0f} 秒', f'navigation strategy: {nav_text}. Time limit {time_limit:.0f} s'))
    log('配置', tr('ロボット', 'robot') + f': {nav_base.ROBOT["label"]} (robots/{nav_base.ROBOT["name"]}.yaml)')
    log('配置', nav_base.speed_text())
    for k in GOALS:
        g = goals[k]
        log('配置', tr(f'G{k}（{markers.LABELS[k]}）: ', f'G{k} ({markers.LABELS[k]}): ') + (f'({g[0]:.2f}, {g[1]:.2f})' if g else tr('置かない', 'not placed'))
                + (tr('、塀で囲む', ', fenced in') if k in fenced else ''))
    log('配置', (tr('棒は置かない（床の円だけ）', 'no poles (circles on the floor only)') if args.no_pole
                else tr(f'G2・G3 の棒の間: {markers.SPACING * 100:.0f} cm (ロボットも知っている目印の形)',
                        f'spacing of the G2 and G3 poles: {markers.SPACING * 100:.0f} cm (the robot also knows this marker shape)')))
    log('配置', tr('行けるゴールに G1 → G2 → G3 の順にタッチします。無いゴールと行けないゴールは飛ばします', 'Touching the reachable goals in the order G1 -> G2 -> G3. Missing and unreachable goals are skipped'))
    log('記録', tr(f'このログ: {log.path}  位置の記録 (1 秒ごと): {log.csv_path}', f'This log: {log.path}  position record (every second): {log.csv_path}'))
    if real:
        log('配置', tr('実物: Gazebo の目印・塀・審判は使いません。人が次の位置にゴールの棒（と塀）を置き、結果も人が見て確かめます', 'Real robot: no Gazebo marks, fences or referee. A person places the goal poles (and fences) at the positions below and checks the result by eye'))
        log('配置', tr(f'実物: ゴールの中心から {TOUCH_ROBOT:.3f} m の所で止まり、タッチとします（ロボットの半径 {ROBOT_R:.2f} m + ゴールの中心から台の縁まで {MARKER_BASE_R:.3f} m（--marker-reach） + {TOUCH_MARGIN:.2f} m）',
                       f'Real robot: the robot stops {TOUCH_ROBOT:.3f} m from the goal centre and counts that as a touch (robot radius {ROBOT_R:.2f} m + goal centre to base edge {MARKER_BASE_R:.3f} m (--marker-reach) + {TOUCH_MARGIN:.2f} m)'))
        for k in GOALS:
            g = goals[k]
            if g:
                log('配置', tr(f'G{k}（{markers.LABELS[k]}）: 出発点から前へ {g[0] - start_w[0]:.2f} m、左へ {g[1] - start_w[1]:.2f} m',
                  f'G{k} ({markers.LABELS[k]}): {g[0] - start_w[0]:.2f} m ahead of and {g[1] - start_w[1]:.2f} m to the left of the start')
                + (tr('、塀で囲む', ', fenced in') if k in fenced else ''))
        if not args.no_wait:
            input(tr('ゴールの棒を置き、ロボットを出発点に正面を前へ向けて置いてから、Enter を押してください: ', 'Place the goal poles, put the robot at the start facing forward, then press Enter: '))
    else:
        markers.remove_all()
        if not markers.spawn(goals, angles, with_poles=not args.no_pole):
            log('注意', tr('Gazebo にゴールの目印を置けませんでした', 'Could not place the goal markers in Gazebo'))
        for k in sorted(fenced):
            if not markers.spawn_fence(k, goals[k]):
                log('注意', tr(f'Gazebo に G{k} の塀を置けませんでした', f'Could not place the fence of G{k} in Gazebo'))

    ref_holder = {}
    nav = GoalsNavigator(goals, spawn, time_limit, log,
                         lambda: ref_holder['ref'].true_pose() if 'ref' in ref_holder else None)
    log.clock = lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None
    if not real and referee is None:
        print(tr('中止: Gazebo の gz の部品 (gz.transport13) を読み込めません。ROS 2 Jazzy と Gazebo の環境で実行してください。', 'Aborted: cannot load the Gazebo gz module (gz.transport13). Run in a ROS 2 Jazzy and Gazebo environment.'))
        return 2
    ref = None if real else referee.Referee(goals, fenced, log.clock, log)
    if ref:
        ref_holder['ref'] = ref
    if ref and not ref.ok:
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
    if ref:
        time.sleep(1.0)                                # 審判が止まった位置を受け取るまで待つ

    el_sim = nav.now() - nav.t0_sim if nav.t0_sim else 0.0
    el_wall = time.time() - nav.t0_wall if nav.t0_wall else 0.0
    fmt = lambda v: '—' if v is None else tr(f'{v:.1f} 秒', f'{v:.1f} s')  # noqa: E731
    log('結果', (tr(f'かかった時間: {el_wall:.1f} 秒、', f'time taken: {el_wall:.1f} s, ') if real
                else tr(f'かかった時間: シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒、',
                        f'time taken: simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s, '))
                + tr(f'走った距離 {nav.path_len:.2f} m', f'distance driven {nav.path_len:.2f} m'))
    wrong = False
    for k in GOALS:
        g = goals[k]
        p = nav.known(k)
        found = (tr('使った位置 ', 'position used ') + nav.w(p)) if p else tr('見つけていない', 'not found')
        if g and p:
            err = math.hypot(p[0] + spawn[0] - g[0], p[1] + spawn[1] - g[1])
            found += tr(f' ({"置いた位置" if real else "本当の位置"}との差 {err:.2f} m)', f' (distance from the {"placed" if real else "true"} position: {err:.2f} m)')
        robot = (tr(f'タッチ {fmt(nav.touched[k])}', f'touched {fmt(nav.touched[k])}') if k in nav.touched
                 else tr(f'無いと判断 {fmt(nav.missing[k])}', f'judged missing {fmt(nav.missing[k])}') if k in nav.missing
                 else tr(f'行けないと判断 {fmt(nav.unreachable[k])}', f'judged unreachable {fmt(nav.unreachable[k])}') if k in nav.unreachable else '—')
        truth = tr('無し', 'none') if g is None else f'({g[0]:.2f}, {g[1]:.2f})' + (tr('、塀あり', ', fenced') if k in fenced else '')
        judge = (tr('なし（実物）', 'none (real robot)') if ref is None
                 else tr(f'タッチ {fmt(ref.touched[k])}', f'touched {fmt(ref.touched[k])}') if k in ref.touched
                 else tr('置かれていない', 'not placed') if g is None
                 else tr('塀で囲まれている（タッチしなくてよい）', 'fenced in (no touch needed)') if k in fenced else tr('タッチなし', 'not touched'))
        # 判断が本当と合っているか: 無い→無いと判断、塀→無い・行けないと判断、行ける→タッチ
        if g is None:
            ok_k = k in nav.missing
        elif k in fenced:
            ok_k = k in nav.missing or k in nav.unreachable
        else:
            ok_k = k in nav.touched
        if not ok_k and nav.done in ('reached', 'no_goals'):
            wrong = True
        log('結果', tr(f'G{k}: {"置いた位置" if real else "本当"} {truth}、{found}、ロボット: {robot}、審判: {judge}',
                     f'G{k}: {"placed" if real else "true"} {truth}, {found}, robot: {robot}, referee: {judge}')
                + ('' if ok_k else tr('  ← 判断が本当の配置と違う', '  <- the judgement differs from the true layout')))
    if ref and ref.early:
        log('結果', tr('順番より先のタッチ (数えない): ', 'touches before their turn (not counted): ') + tr('、', ', ').join(tr(f'G{k} {t:.1f} 秒', f'G{k} {t:.1f} s') for k, t in ref.early))
    finished = nav.done in ('reached', 'no_goals')
    if real:
        ok = finished and not wrong
        log('結果', tr(f'結果（ロボットの判断）: {"完了" if ok else "未完了"}。実物には審判がないので、'
                     'ロボットが本当にゴールの棒に寄ったかは、人が見て確かめてください'
                     + ('' if finished else '。ロボットは終わりの判断をしなかった')
                     + ('。飛ばしたゴールの判断が、置いた配置と違う' if wrong else ''),
                     f'Result (robot judgement): {"done" if ok else "not done"}. A real robot has no referee, '
                     'so check by eye that the robot really went to the goal poles'
                     + ('' if finished else '. The robot did not judge the task complete')
                     + ('. The robot judged a skipped goal differently from the placed layout' if wrong else '')))
        log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
        log.close()
        nav.destroy_node()
        rclpy.shutdown()
        return 0 if ok else 1
    ok = finished and ref.complete and not wrong
    log('結果', tr(f'結果（審判）: {"完了" if ok else "未完了"}  行けるゴール '
                     + (' → '.join(f'G{k}' for k in ref.order) or 'なし')
                     + f'、正しい順にタッチ {len(ref.touched)} / {len(ref.order)}'
                     + ('' if finished else '、ロボットは終わりの判断をしなかった')
                     + ('、飛ばしたゴールの判断に誤りあり' if wrong else ''),
                     f'Result (referee): {"done" if ok else "not done"}  reachable goals '
                     + (' -> '.join(f'G{k}' for k in ref.order) or 'none')
                     + f', touched in the right order {len(ref.touched)} / {len(ref.order)}'
                     + ('' if finished else ', the robot did not judge the task complete')
                     + (', a skipped goal was misjudged' if wrong else '')))
    log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    log.close()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
