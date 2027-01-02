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
import itertools
import math
import os
import random
import sys
import threading
import time

# numpy の計算 (OpenBLAS) は、既定ではコアの数だけスレッドを立てて待つ。実物 (Raspberry Pi 5、4 コア) では SLAM と
# Nav2 の CPU を奪い、地図の位置が止まっては跳んだ (2026-12-31 今回の走行: 1 分の負荷の平均 11.2、前は 5.6〜7.9)
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'common'))
sys.path.insert(0, HERE)
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu  # noqa: E402
from std_msgs.msg import UInt16  # noqa: E402
from rclpy.node import Node  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

import flow  # noqa: E402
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
RES, N, OCC_TH, SIZE = gridmap.RES, gridmap.N, gridmap.OCC_TH, gridmap.SIZE

GOALS = (1, 2, 3)           # --count で 1〜3 に変わる
KNOWN = False               # --known: ゴールの座標をロボットのルールに渡す
AREA = 0.0                  # --area: 出発点からこの距離より遠い候補は、ゴールにしない [m]。0 は限りなし (所有者 2026-12-31: コースの外の
                            # 白い家電を G1 にした。コースは出発点から 1.3 m)
FLOW = False                # --flow: 探してタッチするまでを 1 本の流れで動かす (flow.py。実機・--mover nav2)
NAV = 'gridmap'             # --nav: gridmap / reactive
MOVER = 'self'              # --mover: self (自分で道をたどる) / nav2 (遠くへの移動を Nav2 に頼む。実機、navigators/nav2/bringup.launch.py を先に起動)
N2_NEAR = 0.10              # nav2: 向かう先がこの距離の中に入ったら、Nav2 を止めて自分で寄る [m]。0.45 では、見に行く所の最後の 0.45 m を
                            # このプログラムの地図で走り、紙の壁の端にぶつかって押した (2026-12-30 段階 2、所有者の報告)。ゴールへは n2_ring / n2_close
N2_RESEND = 0.15            # nav2: 行き先がこの距離より動いたら、Nav2 に頼み直す [m]
N2_FAIL_HOLD = 10.0
N2_RING_N = 16              # --mover nav2: 決めたゴールへは、まわり 360° のこの数の向きの点を Nav2 で計画し、道の短い向きから試す
N2_COLOR_T = 8.0            # 向きの点で、寄る前に色を測るのに使う時間の上限 [s] (白のゴール、色を測っていないとき)
N2_RING_R = 0.27            # その点のゴールの中心からの距離 [m] (段階 1 の touch_known.py と同じ)
N2_CLOSE_GAP = 0.20         # 向きの点から棒へまっすぐ寄り、LiDAR から棒までこの距離で止まる [m] (段階 1 と同じ。所有者「ちょうどいい」)
GAP_MIN, GAP_MAX = 0.24, 0.50 # nav2: Nav2 が通れないとき、まっすぐ通す隙間の幅 (壁の升目の中心どうし) [m] (所有者の指示 2026-12-30: 39 cm の隙間は、
                            # 手前で向きを合わせてから前進だけで通す。前進なら横は 14 cm でよい。2027-01-01: 一律で 10 cm に。0.28 → 0.24)
GAP_R = 1.3                 # ロボットからこの距離の中の隙間だけを探す [m]
GAP_PRE = 0.35              # 隙間の中心から手前のこの距離で向きを合わせる [m]
GAP_POST = 0.30             # 隙間の中心からこの距離だけ先へ出たら、通り抜けたとする [m]
GAP_SIDE = 0.10             # 通る間、LiDAR から横の物までこれより近ければやめる [m] (所有者 2027-01-01: 一律で 14 → 10 cm。flow.G_SIDE と同じ)
GAP_FRONT = 0.16            # 通る間、LiDAR から前の物までこれより近ければやめる [m]
GAP_V = 0.05                # 通る速さ [m/s]
GAP_T = 30.0                # 向きを合わせて通り抜けるのに使う時間の上限 [s]
GAP_PRE_T = 25.0            # 隙間の手前の点へ Nav2 で行くのに使う時間の上限 [s]
GAP_DETOUR = 0.50           # 隙間を通る道が、まっすぐより何 m まで長くてよいか (寄り道の隙間を選ばない)
GAP_PRE_TOL = 0.025         # 手前の点に着いたとみなす距離 [m] (横の空きに余裕がないため。Codex の見直し 2026-12-30)
GAP_SELF_PRE = 0.50         # 手前の点がこの距離以内で、まっすぐの間に物がなければ、Nav2 を使わずに自分で行く [m]
GAP_SKIP_LAT = 0.02         # 手前にいて中心線からこれ以内なら、Nav2 を使わずに向きを合わせる [m]
GAP_RETRY = 40.0            # やめた隙間は、この秒数は使わない [s]
N2_LASER_REACH = 0.45       # 寄るとき、LiDAR がこの距離以内の前 (N2_LASER_ANG 以内) に見る棒に合わせる [m]
N2_LASER_ANG = 1.2          # [rad]
N2_LASER_MATCH = 0.15       # その棒が、地図での向かう棒からこの距離以内のときだけ合わせる [m] (地図のずれは 15〜35 cm あったが、
                            # 位置の跳びを止めるようにしてからは小さい。所有者 2027-01-02: 30 cm 先の段ボールの端を G1 とした)
N2_LASER_AHEAD_MATCH = 0.15  # (0.50 から 0.15 に。所有者 2027-01-02) 地図で N2_LASER_MATCH を超えてずれても、車体の進む幅の中の、N2_CLOSE_GAP + 0.05 以内の細い物は、
                            # 向かう棒からこの距離までなら向かう棒とする [m]
                            # (2026-12-31 今回の走行: 確度 100% の G1 の棒が正面 16 cm にあったのに、地図のずれで「ゴールの外の物」とし、寄れずに外した)
WALK_POLE_MATCH = 0.05      # 寄る段で、直前に向かう棒として LiDAR で測った所からこの距離 [m] 以内の点は、その棒とする (所有者 2027-01-02)
N2_CLOSE_OWN = 0.08         # 寄るとき、向かう棒 (2・3 本は輪) からこの距離までの点は、その棒の点とみなす [m]
N2_CLOSE_T = 15.0           # 寄るのにかける時間の上限 [s]
N2_RING_KEEP = 0.40         # ゴールの位置がこの距離までしか動かなければ、同じゴールとして、だめだった向きを覚えておく [m]
N2_ARRIVE = 0.08            # 向きの点にこの距離まで来たら、あとはこのプログラムが寄ってタッチする [m]
                            # 1 つの向きで着けなければ、その向きと両隣を使わず、残りの向きへ回り込む。すべての向きで着けなければ、あきらめる
                            # (所有者の指示 2026-12-30「近寄れないとき、360°の方向から確認して、ダメなら断念する。同じ方向ばかりトライしている」)
N2_ALT_KEEP = 6.0           # Nav2 の計画で道があるかの答えを使い続ける秒数 [s]
N2_STALL = 3.0              # (8 → 3。所有者 2027-01-02: 前回の走行で Nav2 が 1 cm/s しか出さず、動かないまま待った) Nav2 に頼んでから、この秒数 0.05 m も動かず 0.3 rad も回らなければ、着けないとみなす (2026-12-30 段階 2: Nav2 が道を作れず 30〜50 秒待った)         # nav2: Nav2 が着けなかった行き先は、この秒数「道がない」とする (ほかの向き・ほかの所を選ばせる) [s]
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
LONE_R = 0.35               # 目印のまわりのこの範囲に、ほかの棒がないこと [m]。棒の間の 1.75 倍 (下限 0.20 m)。set_spacing で決める
                            # (3.8.0、所有者の判断 2026-12-28。前は 0.35 m に固定。実機の走行 w: 棒の間 0.10 m の G2 が箱から約 0.3 m で、一度も候補にならなかった)
MERGE = 0.20                # 別々のスキャンで見た目印を、同じ候補とみなす距離 [m]
RING = (0.20, 0.30)         # 目印の中心からこの距離の輪に、壁の升目がほとんどないこと (壁の端ではない) [m]
RING_MAX = 3
RING_N2 = (0.045, 0.105)    # Nav2 の地図 (升目 2.5 cm) で、候補の中心からこの間にある物の升目を数え、RING_N2_MAX を超えれば壁として
                            # 候補から外す [m] (所有者 2027-01-02: 壁の端の決まりをやめ、壁から 10.5 cm 以内の物は壁とする。4.5 cm より内は
                            # その棒自身。今回の走行の地図で、本物のゴール 1〜6 升 (G2・G3 は自分の棒が入る)、段ボールの壁の上 11〜13 升)
                            # 前: (0.13, 0.19) の輪で数え、壁の端として確度を 0.7 倍 (外さない)。ゴールは壁から 20 cm 以上離して置くため、20 cm より内側を見る。
                            # G2・G3 の自分の棒 (中心から約 10 cm) より外側 (所有者 2027-01-02。20〜30 cm の輪では、28〜30 cm に
                            # ダミーと壁の縁がある本物の G1 が壁の端になった。6 回の走行の地図で、12〜18 cm はゴール 4 と壁 4 が重なり、13〜19 cm は壁 4 以上・ゴール 3 以下)
RING_N2_FREE = 5            # 一度壁とした候補は、升目がこれ以下に減るまで壁のまま (所有者 2027-01-02: 升目 7〜9 で壁の判定が揺れ、
                            # 7 の一瞬に確度 80% でコンセントのそばの物を G1 に決めた)
RING_N2_MAX = 7             # 8 升以上なら壁 (所有者 2027-01-02)
N2_OCC = 65                 # Nav2 の地図で、この値以上の升目を壁とみなす
OBS_KEEP = 10               # 目印の位置は、新しい観測ほど重く見る。最初の 10 回 (スキャン約 2 秒分) は平均し、その後は新しい観測を 1/10 の重さで混ぜる。ロボットが思う自分の位置がずれても、目印を見直せば、その推定の位置がずれに付いてくる
GAP_END_R = 0.10            # 通った隙間の端からこの距離以内の候補は、壁の端とする [m] (白い紙の壁の端は、色でも G1 と分けられない。2027-01-01 今回の走行)
SAME_KIND_R = 0.5           # 同じ種類の候補がこの距離以内に 2 つあれば、同じゴール [m]。棒の間の 2.5 倍 (下限 0.25 m)。set_spacing で決める
                            # (3.8.0。前は 0.5 m に固定。2026-12-28 実機の走行 o: 棒の間 0.10 m で、G3 から 0.43 m の黒い G1 を「G3 の棒が隠れたもの」として外した)
POLE_CLEAR = 0.03           # 壁の向こうのゴール: 壁にしないのは、棒の輪 (markers.poles の半径) からこの距離までだけ [m]。
                            # 3.8.0 で 0.12 m の固定から変えた (実機の走行 au: 棒は中心から 0.06 m、壁は 0.10 m にあり、0.12 m では壁に穴があいた)
POLE_CLEAR_MIN = 0.05       # 実機: 棒のまわりで無視する範囲の下限 (1 本の棒の太さと位置の誤差) [m]
END_MARGIN = 0.02           # 実機: 道の終わりは、ゴールの中心から TOUCH_ROBOT よりこれだけ内側 [m]
FINAL_R = 0.70              # 実機: ゴールまでこれより近く、間に壁がなければ、いま見えている棒でゴールの位置を直す (最後の寄せ) [m]
FACE_MATCH = 0.30           # タッチの写真: ゴールの推定からこの距離以内の細い物の方を向く [m]
FINAL_MATCH = 0.15          # 最後の寄せ: ゴールの推定からこの距離以内の細い物を、ゴールの棒とみなす [m]
FINAL_SP_TOL = 0.04         # 最後の寄せ: 棒どうしの間が、棒の間 (markers.SPACING) とこれ以内なら、同じ目印の棒 [m]
FINAL_STEP = 0.03           # 最後の寄せ: となりの光との距離の差がこれ以下なら、同じ物 [m]
FINAL_EDGE = 0.05           # 最後の寄せ: 棒の両どなりの光は、これ以上奥 (棒は手前に浮いて見える) [m]
BODY_CLEAR = ROBOT_R + 0.02 # 実機: 道の終わりの升目は、壁の升目からこれだけ離れている (体が入る) [m]
SIGHT_GAP = 0.08            # タッチ: ゴールの向きのレーザーが、ゴールの中心よりこれ以上手前で当たれば、間に壁がある [m]
R_GOAL = 0.20               # 目指すゴールのまわりの、壁にしない範囲 [m] (塀の内側 0.275 m より内側)
KEEP_OUT = 0.40             # 順番がまだのゴールのまわりのこの範囲に入らない [m]
MARKER_BASE_R = 0.095       # 実物: ゴールの中心から目印の台の縁までの上限 [m] (--marker-reach で変える。1.10.0)。goalMarker 0.2.0 の G2 は台の中心から 28.9 mm ずれ、最も遠い縁まで 92.9 mm (1.9.2。前は台の半径の上限 0.09)
TOUCH_MARGIN = 0.03         # 実物: ロボットの体と目印の台の間に残す距離 [m]
MARKER_REACH_RANGE = (0.0, 0.30)   # --marker-reach に使える範囲 [m]
# ロボットが「タッチした」と判断する距離 [m]。Gazebo: 審判の 0.15 m より内側を狙う (目印は見た目だけで、ぶつからない)。
# 実物: 棒と台は本物なので、中心まで行くとぶつかる。体 (半径) が台に触れない手前で止まった所をタッチとする (1.8.0)
TOUCH_ROBOT = ROBOT_R + MARKER_BASE_R + TOUCH_MARGIN if nav_base.REAL else 0.06
POLE_SEEN_GAP = 0.12        # 実機のタッチ: ゴールの向きのレーザーが、ゴールの中心よりこれ以上奥まで届けば、そこに棒はない [m] (走行 cf)
POLE_ABSENT_T = 2.0         # 棒が見えないまま、この秒数たてば、その候補の確度を下げて選び直す [s]
TOUCH_PAUSE = 1.0           # タッチしたら、この秒数止まる [s]
FACE_TOL = math.radians(15) # 実機: タッチの前に、ゴールの向きとのずれがこれ以下になるまで、その場で回る (写真にゴールを写す)
FACE_SETTLE = 0.6           # 実機: 向いた後、カメラの画像が新しくなるまで止まる [s]
FACE_TIMEOUT = 8.0          # 実機: 向くのにこれより長くかかれば、向かずにタッチする [s]
REFINE_R = 0.30             # --known: 渡した座標からこの距離以内に、その本数の棒が見えたら、棒の位置に合わせる [m]
CAMERA = True               # --no-camera で False: カメラで色を確かめない
FIT_TIE = 0.05              # 色の当てはまる割合の差がこれ以内なら、LiDAR が棒に当たった列の内側の方を採る (2026-12-31)
CAM_MAX_AGE = 0.3           # これより古い画像は使わない (ロボットが回ると、写った位置がずれる) [s]
IMU_TOPIC = '/imu'          # 実機のジャイロ (向き)。出発点に戻ったとき、LiDAR の向きと比べる (flow.py の imu_check)
BATTERY_TOPIC = '/ros_robot_controller/battery'  # 実機の基板の電圧 [mV] (シミュレーションでは来ない: 何もしない)
BATTERY_STOP_MV = 6800     # この電圧を下回ったら、その場で止まる (所有者 2026-12-31: その場で止まる)。ロボットの警報音と同じ値
                           # (マニュアル 03: 6.8 V を下回るとブザーが鳴る。所有者 2027-01-01: 警報音の電圧に合わせて。それまでの 6.90 V は早すぎた)
BATTERY_WIN = 10.0         # 電圧は、この秒数の中央値で判定する [s] (2026-12-31: 30 s では、基板の警報 (6.85 V) が鳴っても
                           # 中央値 6.95 V で止まらなかった)
BATTERY_MIN_N = 3          # 判定に要る電圧の数
POSE_DEAD = 10.0           # 地図での位置 (TF) がこの秒数より古ければ、その場で止まり、走行をやめる [s] (所有者 2027-01-01:
                           # 走り始める前から SLAM が詰まり、位置が最大 87 秒遅れたまま走って、ゴールと壁にぶつかった。
                           # ほかの走行の遅れは最大 2 秒ほど)
CAM_RANGE = (0.4, 2.0)      # カメラから前へこの距離の目印だけ、色を見る [m]。近いほど、少しの位置のずれで棒から外れる (2026-12-27 実機)。
                            # 3.8.0 で 0.25 から 0.4: カメラから 0.22〜0.34 m では白い G2 の棒の深さが出ず、横の暗い所を「黒」と測った (2026-12-28 実機の走行 m。0.6〜0.8 m では白)
BASE_TOPIC = '/goal_bases'  # ゴールの台を Nav2 の地図へ渡す点の集まり (nav2_params.yaml の base_layer)
BASE_STEP = 0.02            # 台の円を埋める点の間 [m] (地図の升 2.5 cm より細かく)
BASE_Z = 0.05               # 点の高さ [m] (base_layer の高さの範囲の内)
MO_MOVED = 0.03            # 地図の直し (map -> odom) がこれだけ動くか、
MO_TURNED = math.radians(2.0)   # これだけ回ったら、Nav2 の近くの地図を消して台を描き直す (所有者 2027-01-02。前回の走行:
                           # 近くの地図は odom の座標で覚えるため、直しが動くと台の古い円が残り、何もない所で道ができなかった)
MO_CLEAR_MIN = 3.0         # 消す間を、これより短くしない [s]
BASE_MOVED = 0.05           # 前に渡した台がこれより動いた (またはなくなった) ら、Nav2 の地図を消して描き直す [m]
PLAN_AVOID_R = 0.15         # n2_plan_len の avoid: この距離まで近づく道は、その点を通るとする [m]
COLOR_NEAR_D = 0.9          # カメラからこの距離以内で COLOR_LOOKS 回測った候補は、これより遠くから測った色を数えない [m]
CAM_NEAR = 0.15             # カメラからこの距離から CAM_RANGE[0] までの棒も、色を測る [m] (2026-12-31 所有者: 近くても下がらず、近いなりの
                            # 基準で測る)。近いときは深さの画像を使わず (距離が出ない)、いま LiDAR が棒に当たっている列 (NEAR_TOL) だけで測る。
                            # 今回の走行: 本物の G1 から 0.3〜0.4 m の所に 150 秒いて、色を測れず、別の物を G1 とした
NEAR_TOL = 0.04             # 近いとき: LiDAR の距離が、棒の距離からこの差までの向きの列を、棒の列とする [m]
POLE_BAND = (0.10, 0.17)    # 色を見る、棒の床からの高さの範囲 (実物の棒は 0.178 m、台の上から) [m]。2026-12-31: 0.04〜0.15 から上げた
                            # (実機: 机のそばの白い G2 は、帯が画像で約 35 画素下に写り、棒の下の影と床を測って黒とした。上の方は白い)
POLE_STRIP = 0.006          # 色を見る、棒の真ん中の帯の半分の幅 [m] (棒の太さは約 0.02 m)
POLE_SLIDE = 0.03           # 色を見る帯を、写るはずの位置から左右にこの幅まで動かし、色がいちばんはっきりした所で測る [m]
                            # (3.8.0 で 0.015 から。走りながらだと、LiDAR から求めた棒の位置が 1.5〜2 cm ずれた。2026-12-28 実機の走行 h)
CAM_EDGE = 0.7             # 画像の中心から左右に、半分の幅のこの割合までの所だけ、色を測る
POLE_SLIDE_PX = 6           # 動かす幅の下限 [画素] (遠くても、向きの 1° ほどのずれを拾う)
DEPTH_TOL = 0.10            # 深さの画像で、棒の距離からこの差までの画素を棒とみなす [m]
DEPTH_SEARCH = 0.25         # 棒の距離を、LiDAR から求めた距離からこの差までの深さの中から、深さの画像で決め直す [m] (3.8.0)
DEPTH_COL = 0.25            # 帯の縦の、この割合以上の画素が棒の距離にある列を、棒の列とする (3.8.0)
DEPTH_BEHIND = 0.10         # 深さの画像の面が、いま LiDAR が棒の向きに測った距離よりこれ以上遠ければ、棒の後ろの物とみなす [m] (3.8.0)
DEPTH_OBS_R = 0.50          # 実物: 深度カメラで、ロボットの中心からこの距離までの低い障害物を見る (3.8.0。2026-12-29 所有者の依頼) [m]
DEPTH_OBS_LO = 0.05         # 床からこの高さより上で、レーザーより低い点を障害物とする [m]。実物で測った (2026-12-29、床に水平に置いて): 床は 0.20〜0.25 m 先だけ測れ、高さ 2.5 cm (最大 3.4 cm) に写る。その先のつやのある床は測れない
DEPTH_OBS_STEP = 4          # 深さの画像を、この画素おきに見る
DEPTH_OBS_PX = 4            # 1 枚の画像で、1 つの升に点がこの数以上あれば、その升に物が写ったとする
DEPTH_OBS_HITS = 3          # 続けてこの回数写った升を障害物とする。写らなくなれば 1 回ごとに 1 ずつ減らす
DEPTH_OBS_NEAR_WALL = 2     # レーザーの壁の升からこの升数 (10 cm) 以内の点は、その壁の一部として書かない
DEPTH_OBS_EVERY = 0.3       # [s]
DEPTH_OBS_FOV = math.radians(25)   # 写らなくなったかを調べる、正面からの角度 (横の画角 57° の半分より少し狭く)
DEPTH_MAX_DT = 0.25         # 色の画像とこの時間差までの深さの画像を使う [s]
COLOR_PIX = 0.4             # 帯の点のうち、この割合以上がその色なら、その色の棒 (1 回の見え方)
COLOR_LOOKS = 3             # 色で判断するのに要る、カメラで見た回数
COLOR_OK = 0.5              # 見た回数のうち、この割合以上がゴールの色なら「色が合う」
SURVEY_HOLD = 6.0           # タッチの前にほかの候補の色を見るとき、向いてから止まって見る秒数の上限 [s] (3.8.0)。色を判断できる回数
                            # (COLOR_LOOKS) を測れたら、すぐ次へ (2026-12-28 実機の走行 i: 3 秒では 2 回しか測れず、白に見えた本物の G1 に替えなかった)
SURVEY_MAX = 14.0           # 1 つの候補に使う秒数の上限 (回る時間を含む。半回転に約 5 秒) [s]
FEWER_FROM = {2: 15, 3: 15}  # 候補がこの回数以上その本数に見えた後は、少ない本数に見えても (棒が重なって隠れた)、
FEWER_W = 0.9               # その本数に 1 本足りないごとにこの重さ、前にその本数に見えてから少ない本数に見えるたびに
FEWER_DECAY = 0.99          # この倍ずつ軽くして、その本数の回数に足す (所有者 2026-12-31: 3 本が角度で 2 本に見えるのはあり得る。
                            # 2.8 本、2.7 本と徐々に減らすなど。G2 も同じ。その前の走行の G3: 3 本に 48 回、2 本に 139 回)
CHANCE_RATIO = 100          # 候補が少ない本数にこの倍以上見えていれば、多い本数はたまたま並んだものとする
DOMINANT_N = 30             # 輪の調べを通らない候補でも、その本数にこの回数以上、かつ同じ本数のほかのどの候補の
DOMINANT_RATIO = 10         # この倍以上見えていれば、候補にする (3.8.0、所有者の判断 2026-12-28。実機の走行 s: 家具のそばの本物の G2 は
                            # 2 本に 1694 回見えたが輪の調べを通らず、2 本に 4 回しか見えなかった家具の下の物を G2 としてタッチした)
SURVEY_ENOUGH = 0.4         # 決めた候補がゴールの色と確かめられ、色の近さ (帯の点のその色への近さ) がこれ以上なら、ほかの候補を見るのをやめてタッチしに行く
                            # (3.8.0、所有者の依頼 2026-12-28。実機の走行 r: 本物の黒い棒 0.45、椅子のキャスター 0.17。見回りをくり返して 23 秒長くかかった)
SURVEY_MIN_N = 20           # 見回りで見に行くのは、その本数にこの回数以上見えたほかの候補だけ (3.8.0、所有者の判断 2026-12-28。実機の走行 v: 候補 9 個を見て回った)
LOOK_BACK_T = 5.0           # 色を測るために、タッチの前に下がる時間 [s]
LOOK_BACK_V = 0.06          # そのときの速さ [m/s] (0.3 m 下がる。カメラは 0.5 m から色を見る)
HUNT_NEAR = 0.6             # 確度で決めるとき、ゴールまでこの距離の中では、色を確かめるための探索をしない [m]
SWEEP_T = 90.0              # 実機・Nav2・位置を教えないとき: 最初にゴールに近づかずに全体を見て回る時間の上限 [s] (所有者の承認 2026-12-30)
HUNT_MAX = 60.0             # 見回った候補がどれもゴールの色に見えないとき、タッチの前に見ていない所を探し続ける時間の上限 [s]
                            # (3.8.0、所有者の判断。走行 ae: 本物の白い G1 が壁の向こうで 4 回しか見えず、見えた候補から選んだ)
SURVEY_GOAL_MAX = 30.0      # 1 つのゴールの見回りに使う時間の合計の上限 [s]。超えたら、そのときの候補にタッチしに行く (同。走行 v: G1 だけで 108 秒)
GLANCE_R = 1.0              # 探している間に、色を測っていない候補がこの距離まで来たら、その場で向いて色を測る [m] (3.8.0、所有者の指摘
                            # 2026-12-30「G1 に近寄ってから、なにもしないで離れていった」: 本物の G1 から 0.3 m を通ったが、壁の端として確度が低く、色を測らずに離れた)
GLANCE_N_MAX = 3            # 1 つのゴールで、その場で向いて色を測る回数の上限 (2026-12-30 段階 2: 遠くの測れない候補 5 個に 55 秒使った)
GLANCE_NEAR = 0.15          # これより近い候補も見る。CAM_NEAR より近ければ、向いたまま下がってから測る (2026-12-30 段階 2: 本物の G1
                            # らしい候補が 0.2 m にあったが、近すぎるとして色を測らず、壁の端の疑いのまま確度 0.3 にとどまった)
GLANCE_MIN_N = 10           # その本数にこの回数以上見えた候補だけ
SURVEY_N_MAX = 3            # タッチの前に色を見に行く候補の数の上限 (近い順。2026-12-30 段階 2: 7 個を見て 63 秒使った)
SURVEY_TRIES = 2            # 色を判断できる回数を測れなかった候補を、見に行く回数の上限
COLOR_NEVER_LOOKS = 20      # カメラでこの回数以上見て、
COLOR_NEVER_SHARE = 0.05    # ゴールの色に見えた割合がこれ未満なら、その色ではない (走行 ck: 白に 272 回中 0 回) (黒は除く)
COLOR_MARGIN = 0.15         # 同じゴールの候補どうしで、色の近さ (0〜1) がこれ以上違えば、近い方を選ぶ (3.8.0)
HUE_CENTER = {'red': 0.0, 'yellow': 55.0, 'green': 120.0, 'blue': 225.0}   # 色の近さで使う、色合いの中心 [°]
WHITE_V = 0.6              # この明るさより明るい、色の薄い点を白とする (2026-12-31: 0.45 も試したが、灰色の背景 (0.47) まで白になった)
WARM_HUE = (20.0, 70.0)     # 電灯で黄色っぽく写る白の色合いの範囲 [°] (2026-12-28 実機: 白い棒が色合い 37〜51°、鮮やかさ 0.29〜0.62 に写った)
WARM_S_MAX = 0.65           # この色合いでは、鮮やかさがこれ未満の明るい点も白とする (床や段ボールは 0.85〜0.96)
WARM_S = (0.3, 0.9)         # 白の近さで、この色合いの鮮やかさをこの範囲で 0〜1 に読み替える (電灯の黄色みを差し引く)
STALL_MIN_TIME = 20.0        # ゴールとした候補へ向かい始めてから、これより短い間の地図の作り直しは、その候補の失敗に数えない (3.8.0。2026-12-29 実機の走行 be: 前の目標で 45 秒動けなかった作り直しを、14 秒前に選んだ本物の G1 の失敗に数えて外した)
STALL_COLOR_PROMOTE = 3     # ほかのどの候補よりゴールの色に近い候補は、地図をこの回数作り直しても近づけないときに外す (3.8.0。同じ走行 be)
NEAR_FAIL_R = 0.30           # 地図を作り直しても近づけずに外した候補から、この距離の中の候補は後回しにする (3.8.0。走行 be)
STALL_PROMOTE = 1           # 見つけたゴールへ向かう間に、近づけずに地図を作り直した回数がこれに達し、同じ本数のほかの候補があれば、ほかの候補に繰り上げる (3.8.0 で 2 から 1。2026-12-28 実機: 近づけない G1 に 90 秒使った)
NARROW_STALL_GIVE_UP = 3    # 狭い道を試した後、同じゴールへ向かう間に近づけずに地図をこの回数作り直したら、そのゴールをあきらめる (3.8.0。2026-12-29 Gazebo の回帰: 位置を知っていて柵に囲まれた G2 に 900 秒まで押し当たった)
HIDE_HALF = 0.03            # 色を見る前に、棒の中心から左右この幅の向きにレーザーで手前のものがないかを確かめる [m]
POLE_SCAN_W = 0.12          # 色を測る前に、LiDAR で棒の距離に続く面の幅を測り、これより広ければ壁として色を測らない [m] (所有者 2027-01-02:
                            # 壁とゴールの棒の区別は LiDAR で。黒い G1 ダミーのそばの白い段ボールの壁の端を、ダミーの色として白 0.80 と測った)
POLE_SCAN_STEP = 0.03       # 面が続くとみなす、隣り合う光線の距離の差 [m]
HIDE_MARGIN = 0.06          # 棒よりこれ以上手前に何かあれば、棒は隠れているとして色を数えない [m]
CAM_TURN_MAX = 0.15         # これより速く回っている間 (rad/s) は、カメラで色を数えない
CAM_TURN_DT = 0.2           # 回る速さを、画像を撮った時刻の前のこの時間 (s) の向きの差で測る
LOOSE_CLEAR = 0.01           # 実物: 道がないときは、台の縁からロボットの縁までをここまで縮める [m] (3.8.0。2026-12-29 実機の走行 bf: G1 への左回りの道は G3 の台の横 1.5 cm を通る)
BASE_CLEAR = 0.03            # 実物: 棒の形の候補の台の縁から、ロボットの縁までこれだけ離して通る [m]
CAM_DEBUG = None            # --camera-debug: カメラで色を見た画像を保存するフォルダー
CAM_DEBUG_MAX = 400         # 保存する画像の数の上限
RECOUNT_SEEN = 50           # 全域を調べてもゴールがないとき、その本数に見えていなくても、合わせてこの回数以上見えた候補は
                            # 近づいて数え直す (壁で棒が隠れたゴール。3.8.0、所有者の判断 2026-12-28。実機の走行 aj: 黒い G3 は
                            # 1 本に 200 回、2 本に 41 回見えたが、3 本には一度も見えず、飛ばした)
TOUCHED_NEAR_R = 0.5        # 確度で決めるとき、タッチしたゴールからこの距離の中の物は、数え直しに行かない [m] (走行 cc: G2 から 0.39 m の、2 本に 552 回見えた物を数え直しに行った。G2 の棒ではない (所有者)。家具の脚、または位置のずれで別に記録した G2。G3 は G2 のそばに置かれない)
RECOUNT_K_WEIGHT = 20       # 確度で決めるとき、数え直す候補の順: 合わせて見えた回数 + その本数に見えた回数 × これ
RECOUNT_OFTEN_MAX = 3       # その数え直しは、1 つのゴールにこの数まで
COMMIT_N = 15               # 実機: 今の順番のゴールの候補は、その本数にこの回数以上見えたか、色を確かめたか、近い (COMMIT_NEAR) ときだけ向かう。
                            # それまでは見ていない所を先に見て回る (3.8.0。2026-12-29 所有者の依頼「もっと全体を見渡す」。実機の走行 bp: 1 本に 5 回
                            # しか見えない 2.2 m 先の物などに約 210 秒使い、本物の G1 の側へ回り込まずに時間切れ)
COMMIT_NEAR_CONF = 0.5      # 実機・確度で決めるとき: COMMIT_NEAR の中でも、確度がこれより低い候補には向かわず、見に行く所を見て回る
                            # (3.8.0。2026-12-29 実機の走行 cl: 確度 22% の黒いダミーに向かい、色を見る見回りに約 60 秒使った)
APPROACH_FAILS = 2          # 実機・確度で決めるとき: 決めたゴールのそばで、同じ向きから近づけず下がったのがこの回数になったら、ほかの向きから回り込む
APPROACH_NEAR = 1.0         # 上の数え方をする、ゴールからの距離 [m]
COMMIT_NEAR = 0.8           # この距離の中の候補は、少なく見えても向かう (近くで確かめる方が速い) [m]
# 確度で決める (3.8.0、所有者の案 2026-12-29: 候補を外さず、確度を下げる。確度が CONF_SURE 以上ならその場で決め、より高い
# 候補が出たら訂正する。全域を調べても CONF_SURE に届かなければいちばん高いもの、CONF_NONE 以下しかなければ、そのゴールはない。
# タッチの後でも訂正し、G1 からタッチをやり直す)。実機だけ (CONF_MODE が None のとき)。Gazebo は今までの決まりのまま
END_BEEP_ON = 1.0           # 終わったときのブザーの長さ [s]
END_BEEP_FREQ = 1000        # 終わったときのブザーの高さ [Hz] (タッチのときより低い)
CONF_MODE = None            # None: 実機だけ確度で決める / True・False: 常に (テスト用)
CONF_SURE = 0.80            # この確度以上の候補は、その場で今のゴールと決める
CONF_COLOR_UNCHECKED = 0.79   # カメラがあるとき、ゴールの色と確かめていない候補 (色の状態が 'ok' でない) の確度の上限。CONF_SURE に届かない
                              # ため、色を確かめるまで、見つけた場で決めない (所有者 2027-01-02: 今回の走行で、白いダミーを、黒に見えたのが
                              # 3 回中 0 回のまま確度 89% の G3 と決めた。ただし色では候補を落とさない (暗い部屋では色が薄れる) ため、
                              # タッチの下限 CONF_TOUCH_MIN より上には上がれる)
CONF_TOUCH_MIN = 0.40       # 実機・確度で決めるとき: これより低い確度の候補にはタッチしない (2026-12-30 段階 2: 確度 27%・色を測らずに段ボール箱の前でタッチした)
CONF_NONE = 0.20            # 全域を調べても、この確度以下の候補しかなければ、そのゴールはないとする
CONF_SWITCH = 0.10          # 決めた候補より、この差以上高い候補が出たら替える (行ったり来たりしないための差。走行 bv: 0.05 では 0.3〜0.4 の候補の間で 6 回替えた)
CONF_UNCHECKED = 0.79       # 本数を別の向きから確かめていない候補の確度の上限 (CONF_SURE に届かない)。G1 は 2 本でない、G2 は 3 本でないと確かめるまで (所有者 2026-12-29: G2 の 2 本は 1 本に見える)
CONF_HOLD = 20.0            # 決めてからこの秒数は、CONF_SURE に届かない候補には替えない [s]
CONF_RETOUCH = 0.10         # タッチした候補より、この差以上高く、CONF_SURE 以上の候補が出たら訂正し、G1 からやり直す
CONF_REDO_MAX = 2           # G1 からやり直す回数の上限 (時間切れを防ぐ)
CONF_N0 = 60.0              # 見えた回数の効き方: 1 - exp(-回数 / CONF_N0)。60 回で 0.63、180 回で 0.95
CONF_COLOR = ((0.40, 1.0), (0.15, 0.85), (0.05, 0.55), (-1.0, 0.35))   # 色の近さ → 掛ける数 (白など)
CONF_COLOR_BLACK = ((0.40, 1.0), (0.15, 0.9), (0.05, 0.75), (-1.0, 0.6))  # 黒は影や家具の脚と見分けにくいため、弱く効かせる
CONF_SURE_COLOR_GAIN = 3.0  # ゴールの色とはっきり確かめた候補は、見えた回数がこの倍あるとみなす (白など。黒は除く)
CONF_WEAK_Q = 0.40          # 白などのゴール: 色の近さがこれより低い候補は、何度見えても CONF_WEAK_MAX までしか上げない
CONF_WEAK_MAX = 0.60        # (2026-12-30 段階 2: 白への近さ 0.31 の椅子の脚 (銀) が 1000 回見えて確度 0.79 になり、G1 と決めて時間切れ)
CONF_COLOR_NONE = 0.7       # 色をまだ測れていない候補に掛ける数
CONF_WALL = 0.7             # 壁の端とした候補に掛ける数 (外さない)
CONF_FAIL = 0.8             # 近づけずに外した所のそばの候補に掛ける数
CONF_PEN_R = 0.15           # 「違う」とした場所から、この距離の中の候補の確度を下げる [m] (G1 と黒いダミーは 0.4 m ほど離れる)。0.25 では、寄せで
                            # 7 cm 動いた本物の G1 (紙の壁の端から約 0.3 m) が入った (2026-12-30 段階 2)
CONF_REJECT = 0.4           # 「違う」とした理由 (行けない、数え直すと本数が違う、など) 1 つごとに掛ける数
CONF_COLOR_OUT = 0.5        # タッチの直前に色がはっきり違った候補に掛ける数
STRONG_N = 300              # 2 本・3 本の並びにこの回数以上見えた候補は、色の見回りをせず、地図の作り直し 1 回では外さない (3.8.0。走行 bt: 2 本に 1834 回見えた本物の G2 で色の見回りに 70 秒使い、1 回で外した)
STALL_STRONG_PROMOTE = 3    # STRONG_N の候補を外すまでの地図の作り直しの回数
END_STRONG_X = 5            # 少なく見えた候補より、この倍以上 (かつ COMMIT_N 回以上) 見えた壁の端の候補があれば、全域を調べた後もそちらを先にする
COMMIT_WAIT = 90.0          # 今の順番になってからこの秒数たったら、少なく見えた候補にも向かう (見て回り続けない) [s]
LAST_RESORT_N = 10          # 最後の手で使う、壁の端とした候補は、その本数にこの回数以上見えたものだけ (3.8.0。走行 aj: 3 本に
                            # 3 回しか見えなかった、壁の向こうの物を選んだ)
PEEK_STAND = 0.5            # 壁の裏をのぞく: まだ見ていない所の縁から、この距離以内の、通れる所に立つ [m]
PEEK_DWELL = 1.5            # 着いたら、この秒数止まって見る [s]
PEEK_TIMEOUT = 20.0 * nav_base.TIME_SCALE   # この秒数で着けなければ、そこはやめる [s]
PEEK_NOPATH = 5.0           # 道がない状態がこの秒数続けば、そこはやめる [s]
PEEK_POLE_R = 0.30          # 目印・候補の棒からこの距離以内の、見ていない所の縁は、のぞく先にしない (棒の影) [m]
PEEK_MAX = 5                # 1 つのゴールで、のぞきに行く所の数
                            # (3.8.0、所有者の案 2026-12-28「壁沿いを移動して、壁の裏を見る」。実機の走行 aj〜an: 壁の裏の G3 は、
                            # 壁のそばの升目が通れないため「境目」にならず、全域を調べ終えたとして近づかなかった)
RECOUNT_TIMEOUT_CONF = 45.0  # 確度で決めるとき、見直しに行く時間の上限 [s] (走行 bx: 125 秒、近づけないまま使った)
RECOUNT_TIMEOUT = 50.0 * nav_base.TIME_SCALE    # 色の合う候補を見直しに行って、この秒数で終わらなければやめる [s]
GAP_INFLATE = 3 * RES - 0.005   # 実機: 壁からの通らない距離の上限。升目 2 つ分で止まる最大の値で、0.30 m の間を 96%、0.33 m 以上を必ず通す
                                # (升目 3 つ分になる 0.15 m 以上では、0.36 m の間も 20% しか通らない。3.8.0。2026-12-29 所有者の依頼: 0.3 m の間は通る。
                                # 実機の走行 br: 箱と紙の壁の間 0.36 m を通らず、G1 へ行けなかった)。体の幅の半分 0.086 m なので、まっすぐ通れば左右に 6 cm 残る
NARROW_INFLATE = ROBOT_R + 0.02   # 地図を作り直しても道がないとき、壁からの通らない距離をここまで縮めて、狭い道を試す [m]
SIDES = 4                   # 確度で決めるとき: ゴールのまわりを、この数の向きに分け、すべての向きで近づけなかったときだけ「行けない」とする
CLOSE_SIDE_CLR = 0.03      # ゴールへ寄るとき、横か後ろの物は、車体の外形からこの距離 [m] まで近づいてよい (2027-01-02 所有者)
WALL_MIN_REAL = 0.14        # 実機: LiDAR (車体の中心) から壁までは、狭い道を試すときもこれより近づかない [m] (所有者の指示 2026-12-30: 16 cm、
                            # 前進・後進なら横は 14 cm でよい。このプログラムは前後と回転だけで動く)。2027-01-01 に横の空きを一律で
                            # 10 cm にしたとき、これは変えない: 向きに関係なく使う距離で、前の縁 10.6 cm・回るときの角 13.7 cm が当たる
SQUEEZE_INFLATE = nav_base.HALF_W + 0.015   # 実機: 狭い道を試すとき、壁からの通らない距離をここまで縮める (体の幅の半分 + 1.5 cm) [m]。
                            # 角を見る半径 (ROBOT_R) では、紙の壁と箱の間 (約 0.36 m) が地図の上で閉じた (2026-12-29 実機の走行 ci:
                            # 0.145 m では壁の裏の本物の G1 に行けず、0.10 m なら行けた)。壁に近い升目は重く (CLOSE_COST)、広い道があればそちら
                                  # (3.8.0、2026-12-28 実機の走行 ak: 壁のそばの G3 へは狭い道しかなく、「行けない」とした)
NOPATH_WAIT = 10.0          # gridmap: 位置の分かったゴールへの道がない状態がこの秒数続いたら、行けないと疑う [s]
VIEW_DIST = 1.0             # 目印からこの距離以内で見たときだけ、見た向きを数える (遠いと細い棒を見落とす) [m]
VIEW_SPAN = math.radians(30)  # 見た向きの広がりがこれ以上になってからタッチする (3 本の棒が隠れて見える向きは ±9°、60° ごと)
VIEW_START = 0.6            # 目印にこの距離まで近づいても向きが足りなければ、横へ回って見直す [m]
VIEW_STAND = 0.45           # 見直す位置の、目印からの距離 [m]
VIEW_TURN = math.radians(45)  # 見直す位置は、今の向きからこの角度だけ回った所
VIEW_TIMEOUT = 25.0 * nav_base.TIME_SCALE         # 見直す位置にこの秒数で着けなければ、反対側を試す。両方だめならそのまま進む [s]
VIEW_TIMEOUT_CONF = 15.0    # 確度で決めるとき (実機) の、見直す位置に着くまでの上限 [s] (走行 ch)
NONE_WAIT = 2.0             # 行き先の境目がない状態が、止まったままこの秒数続いたら (スキャン約 10 回)、調べ終えたとみなす [s]
SEARCH_R = explore.POLE_RANGE[1]  # 棒を探す距離の上限。地図はこれより遠く (3.4 m) まで書くので、この距離以内で見た所を別に記録する [m]
SEARCH_R_REAL = 1.2         # 実機: この距離以内で見た所だけを「探した」とする [m]。遠くからは、壁の陰や斜めの細い棒を見落とす
VIEW_COVER_R = 1.0          # 実機: 「見に行く所」から、この距離以内で、間に壁・低い物がない升目を「近くから見た」とする [m] (3.8.0)
VIEW_ARENA_R = 2.0          # 実機: 出発点からこの距離以内だけを見に行く [m]
VIEW_GAIN_MIN = 6           # 実機: まだ近くから見ていない升目が、この数より少なく見える所へは行かない
VIEW_HIST_STEP = 0.10       # 実機: この距離動くたびに、見た位置を記録する [m]
VIEW_EVERY = 3.0            # 実機: 見に行く所を選び直す間隔 [s] (Pi で 0.2 秒ほどかかるため)
VIEW_COV_FULL = 10.0        # 実機: 「近くから見た」をこの間隔で全部計算し直す (間は新しく見た位置だけ足す) [s]
VIEW_KEEP = 0.7             # 実機: 向かっている所の値打ちが、いちばん良い所のこの割合以上なら、向かう先を変えない
COMMIT_WAIT_REAL = 100.0    # 実機: 見に行く所が残っていても、今の順番になってからこの秒数たったら、少なく見えた候補にも向かう [s] (150 から: 所有者「G1 の検出に時間がかかった」2026-12-30)
                            # (2026-12-29 実機の走行 cf・cg: 紙の壁の裏の本物の G1 の辺りを 1.5 m 以上先から見ただけで「全域を探した」とし、
                            # 壁の端を G1 とした。所有者: 未確認の所に入って確かめる)
TIME_LIMIT = 900.0          # gridmap で、あきらめるまでの秒数 (シミュレーション時間)
BOARD_TOP = 3               # 確度表に出す、ゴールごとの候補の数
CAND_LOG_EVERY = 10.0       # 今の順番のゴールの候補を、ログに書く間隔 (3.8.0。走行 bq) [s]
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
    global LINK, GAP, SAME_KIND_R, LONE_R
    markers.SPACING = spacing
    LINK = 1.35 * spacing
    GAP = (0.65 * spacing, 1.35 * spacing)
    SAME_KIND_R = max(0.25, 2.5 * spacing)
    LONE_R = max(0.20, 1.75 * spacing)



def pct(f):
    """A confidence as a percentage for the log ('-' when unknown)."""
    return '  - ' if f is None else f'{f * 100:3.0f}%'


def conf_bar(f, width=10):
    """A confidence as a bar for the log, e.g. [######----]."""
    if f is None:
        return '[' + ' ' * width + ']'
    n = max(0, min(width, int(round(f * width))))
    return '[' + '#' * n + '-' * (width - n) + ']'


_LOS_CACHE = {}


def los_offsets(r):
    """Cell offsets (dy, dx) within r and, for each, the cells on the line to it (without both ends)."""
    key = round(r, 3)
    if key not in _LOS_CACHE:
        k = int(math.ceil(r / RES))
        off = np.array([(dy, dx) for dy in range(-k, k + 1) for dx in range(-k, k + 1)
                        if 0 < (dx * dx + dy * dy) * RES * RES <= r * r], int)
        ns = 2 * k
        t = (np.arange(1, ns) / ns)[None, :, None]
        line = np.rint(off[:, None, :] * t).astype(int)          # (n, ns-1, 2)
        _LOS_CACHE[key] = (off, line)
    return _LOS_CACHE[key]


def visible_from(wall, c, r):
    """(cells, seen): the cells within r of cell c, and whether nothing in wall lies between c and each."""
    off, line = los_offsets(r)
    n = wall.shape[0]
    tg = off + np.asarray(c)
    ln = line + np.asarray(c)
    ok = (tg >= 0).all(1) & (tg < n).all(1)
    lnc = np.clip(ln, 0, n - 1)
    blocked = wall[lnc[..., 0], lnc[..., 1]].any(1)
    return tg[ok], ~blocked[ok]


def gain_at(wall, U, c, r):
    """How many cells of U within r of cell c can be seen from c with nothing in wall between."""
    off, line = los_offsets(r)
    n = wall.shape[0]
    tg = off + np.asarray(c)
    ok = (tg >= 0).all(1) & (tg < n).all(1)
    ok[ok] = U[tg[ok, 0], tg[ok, 1]]
    if not ok.any():
        return 0
    lnc = np.clip(line[ok] + np.asarray(c), 0, n - 1)
    return int((~wall[lnc[..., 0], lnc[..., 1]].any(1)).sum())


def covered_map(wall, hist, r):
    """Cells seen from the recorded positions hist (cells) within r with nothing in wall between."""
    cov = np.zeros_like(wall)
    for c in hist:
        tg, seen = visible_from(wall, c, r)
        tg = tg[seen]
        cov[tg[:, 0], tg[:, 1]] = True
    return cov


def plan_viewpoint(wall, score, cov, robot, origin, narrow_r, failed, keep=None):
    """The place to go and look (3.8.0, real robot): the reachable free cell from which the most cells not yet
    seen from close by (VIEW_COVER_R, nothing in between, low objects included) can be seen, for the shortest
    path. cov: the cells already seen from close by (covered_map). Paths use the narrow way (narrow_r).
    Returns (point, gain, path_m) or None."""
    n = wall.shape[0]
    known = score != 0
    near_known = gridmap.GridNavigator._dilate(known, gridmap.GridNavigator._disk(0.3))
    yy, xx = np.mgrid[0:n, 0:n]
    ox, oy = gridmap.GridNavigator.cell(origin)[1], gridmap.GridNavigator.cell(origin)[0]
    arena = (yy - oy) ** 2 + (xx - ox) ** 2 <= (VIEW_ARENA_R / RES) ** 2
    U = (((score < 0) | (~known & near_known)) & ~wall & ~cov & arena)
    if U.sum() < VIEW_GAIN_MIN:
        return None
    blocked = gridmap.GridNavigator._dilate(wall, gridmap.GridNavigator._disk(narrow_r))
    st = gridmap.GridNavigator.cell(robot)
    k = int(narrow_r / RES)
    blocked[max(0, st[0] - k):st[0] + k + 1, max(0, st[1] - k):st[1] + k + 1] = False
    blocked |= ~arena
    bl = blocked.tolist()
    dist = {st: 0}
    front = [st]
    while front:
        nxt = []
        for c in front:
            d = dist[c] + 1
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                q = (c[0] + dy, c[1] + dx)
                if 0 <= q[0] < n and 0 <= q[1] < n and q not in dist and not bl[q[0]][q[1]]:
                    dist[q] = d
                    nxt.append(q)
        front = nxt
    free = (score < 0).tolist()
    kr = int(math.ceil(VIEW_COVER_R / RES))                 # 見える数の上限 (四角の中の数) で、見込みのない所を飛ばす (Pi で速く)
    ii = np.zeros((n + 1, n + 1), np.int32)
    ii[1:, 1:] = U.astype(np.int32).cumsum(0).cumsum(1)
    kc = gridmap.GridNavigator.cell(keep) if keep is not None else None
    order = []
    for c, d in dist.items():
        on_keep = c == kc
        if not on_keep and (c[0] % 2 or c[1] % 2):
            continue
        if not free[c[0]][c[1]]:
            continue
        y0, y1, x0, x1 = max(0, c[0] - kr), min(n, c[0] + kr + 1), max(0, c[1] - kr), min(n, c[1] + kr + 1)
        ub = int(ii[y1, x1] - ii[y0, x1] - ii[y1, x0] + ii[y0, x0])
        if ub < VIEW_GAIN_MIN:
            continue
        order.append((ub / (1.0 + 2.0 * d * RES), c, d, on_keep))
    order.sort(key=lambda o: -o[0])
    best, cur = None, None
    for ubv, c, d, on_keep in order:
        if best is not None and ubv <= best[0] and not on_keep:
            continue
        p = gridmap.GridNavigator.center(c)
        if math.hypot(p[0] - robot[0], p[1] - robot[1]) <= explore.FRONTIER_NEAR:
            continue
        if any(math.hypot(p[0] - f[0], p[1] - f[1]) <= 0.4 for f in failed):
            continue
        gain = gain_at(wall, U, c, VIEW_COVER_R)
        if gain < VIEW_GAIN_MIN:
            continue
        m = d * RES
        v = gain / (1.0 + 2.0 * m)
        if best is None or v > best[0]:
            best = (v, p, gain, m)
        if on_keep:
            cur = (v, keep, gain, m)
    if best is None:
        return None
    if cur is not None and cur[0] >= VIEW_KEEP * best[0]:
        best = cur
    return best[1], best[2], best[3]


NAV2_CMD_NODES = ('velocity_smoother', 'cmd_lift')   # --mover nav2 で、Nav2 の中で /controller/cmd_vel を送る部品 (navigators/nav2/bringup.launch.py)


def other_cmd_publishers(infos, mover):
    """ほかに速度を送っているものの数。--mover nav2 のときは、Nav2 の速度の部品を数えない。"""
    allow = NAV2_CMD_NODES if mover == 'nav2' else ()
    return sum(1 for i in infos if i.node_name not in allow)


POLE_W_MAX = 0.10           # 実機のタッチ: 目の前の物の幅がこれ (2 本・3 本は棒の輪の直径を足す) を超えれば、棒ではなく壁 [m]


def close_blocker(pts, front=None, side=None):
    """While moving in to a goal: the object (robot frame points, x forward) that should stop it, as (point, Japanese
    text, English text), or None. In front (ahead, within the body width + 2 cm): nearer than WALL_MIN_REAL + 2 cm to the
    LiDAR, as before. Beside or behind: nearer than CLOSE_SIDE_CLR to the body outline (2027-01-02 owner. 今回の走行:
    G1 のそばの黒いダミーか壁が、車体の中心から 14〜16 cm (車体の横からは約 6 cm) にあるだけで、寄り始める点に 3 回来て
    3 回とも止まり、G1 にタッチできなかった)."""
    front = WALL_MIN_REAL + 0.02 if front is None else front
    side = CLOSE_SIDE_CLR if side is None else side
    hx, hy = flow.BODY_HX, flow.BODY_HY
    worst = None
    for px, py in pts:
        if px > 0 and abs(py) <= hy + 0.02:
            d = math.hypot(px, py)
            if d < front:
                k = (0, d)
                txt = (f'前 {d:.2f} m（中心から）にある', f'{d:.2f} m ahead (from the centre)')
            else:
                continue
        else:
            clr = math.hypot(max(abs(px) - hx, 0.0), max(abs(py) - hy, 0.0))
            if clr < side:
                k = (1, clr)
                txt = (f'車体の横か後ろ {clr * 100:.1f} cm にある', f'{clr * 100:.1f} cm beside or behind the body')
            else:
                continue
        if worst is None or k < worst[0]:
            worst = (k, (px, py), txt)
    return None if worst is None else (worst[1], worst[2][0], worst[2][1])


def find_gap(wall_pts, robot, target, gmin=GAP_MIN, gmax=GAP_MAX, rmax=GAP_R, is_wall=None, detour=GAP_DETOUR, skip=()):
    """A narrow gap between two wall points (gmin..gmax apart, free between them) that separates robot and target:
    (centre, unit normal from the robot side to the target side, width), the one with the shortest way robot -> centre
    -> target (plus its width, so that the two nearest edges are taken), or None. wall_pts: (n, 2) array of wall-cell
    centres; is_wall(x, y) -> bool tells whether a point between the two is a wall. skip: centres (x, y) of gaps not to
    use (given up on); a gap whose centre is within 0.10 m of one is passed over and the next one taken."""
    P = np.asarray(wall_pts, float).reshape(-1, 2)
    R, T = np.asarray(robot, float), np.asarray(target, float)
    P = P[np.hypot(P[:, 0] - R[0], P[:, 1] - R[1]) <= rmax]
    if len(P) < 2:
        return None
    if len(P) > 600:
        P = P[np.linspace(0, len(P) - 1, 600).astype(int)]
    d = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
    i, j = np.nonzero(np.triu((d >= gmin) & (d <= gmax), 1))
    if len(i) == 0:
        return None
    A, B = P[i], P[j]
    ab = B - A
    cr = ab[:, 0] * (R[1] - A[:, 1]) - ab[:, 1] * (R[0] - A[:, 0])
    ct = ab[:, 0] * (T[1] - A[:, 1]) - ab[:, 1] * (T[0] - A[:, 0])
    C = (A + B) / 2
    via = np.hypot(C[:, 0] - R[0], C[:, 1] - R[1]) + np.hypot(T[0] - C[:, 0], T[1] - C[:, 1])
    ok = (cr * ct < 0) & (np.hypot(C[:, 0] - R[0], C[:, 1] - R[1]) <= rmax) & (via <= math.hypot(*(T - R)) + detour)
    if not ok.any():
        return None
    A, B, C, ab, cr, w = A[ok], B[ok], C[ok], ab[ok], cr[ok], d[i, j][ok]
    cost = np.hypot(C[:, 0] - R[0], C[:, 1] - R[1]) + np.hypot(T[0] - C[:, 0], T[1] - C[:, 1]) + 2.0 * w
    P0 = np.asarray(wall_pts, float).reshape(-1, 2)

    def near_wall(px, py):
        return bool((np.hypot(P0[:, 0] - px, P0[:, 1] - py) < 0.04).any())
    for q in np.argsort(cost)[:200]:
        if any(math.hypot(C[q][0] - a, C[q][1] - b) < 0.10 for a, b in skip):
            continue                                       # やめた隙間: 次の隙間を使う (3.8.0)
        if any((is_wall or near_wall)(*(A[q] + f * ab[q])) for f in (0.25, 0.4, 0.5, 0.6, 0.75)):
            continue                                       # 2 点の間に壁がある (同じ壁の上の 2 点など)
        if any((is_wall or near_wall)(*(R + f * (C[q] - R))) for f in np.arange(0.1, 0.85, 0.1)):
            continue                                       # ロボットから隙間までの間に壁がある (壁の向こうの狭い所)
        n = np.array([-ab[q][1], ab[q][0]]) / w[q]
        if np.dot(n, R - C[q]) > 0:
            n = -n                                         # ロボットの側から目指す側へ
        return (float(C[q][0]), float(C[q][1])), (float(n[0]), float(n[1])), float(w[q])
    return None


def wall_width(r, a, rmin, i, jump=0.04):
    """Width [m] of the object hit by scan beam i: the run of neighbouring beams whose range changes by less than
    jump from one to the next (an object farther behind, such as the wall behind a pole, is not counted)."""
    n = len(r)

    def ok(j):
        return np.isfinite(r[j]) and r[j] > rmin

    lo = hi = i
    while ok((lo - 1) % n) and abs(r[(lo - 1) % n] - r[lo % n]) < jump and (i - lo) < n // 4:
        lo -= 1
    while ok((hi + 1) % n) and abs(r[(hi + 1) % n] - r[hi % n]) < jump and (hi - i) < n // 4:
        hi += 1
    p = (r[lo % n] * math.cos(a[lo % n]), r[lo % n] * math.sin(a[lo % n]))
    q = (r[hi % n] * math.cos(a[hi % n]), r[hi % n] * math.sin(a[hi % n]))
    return math.hypot(p[0] - q[0], p[1] - q[1])


def map_origin(pm, pose):
    """The pose of this program's origin in the map frame, from the robot's map pose pm and its pose here."""
    c = math.cos(pm[2] - pose[2])
    s_ = math.sin(pm[2] - pose[2])
    return (pm[0] - (c * pose[0] - s_ * pose[1]), pm[1] - (s_ * pose[0] + c * pose[1]), pm[2] - pose[2])


def from_map_frame(pm, m0):
    """A map pose pm in this program's frame, whose origin is m0 in the map."""
    dx, dy = pm[0] - m0[0], pm[1] - m0[1]
    c, s_ = math.cos(m0[2]), math.sin(m0[2])
    return (c * dx + s_ * dy, -s_ * dx + c * dy, wrap(pm[2] - m0[2]))


def to_map_frame(q, pn, pm):
    """Point q in this program's frame to the Nav2 map frame, through the robot pose in both (pn, pm: x, y, yaw).
    The two frames drift apart slowly (laser odometry and SLAM), so the transform is taken at the robot each time."""
    dx, dy = q[0] - pn[0], q[1] - pn[1]
    c, s = math.cos(-pn[2]), math.sin(-pn[2])
    rx, ry = c * dx - s * dy, s * dx + c * dy
    c, s = math.cos(pm[2]), math.sin(pm[2])
    return pm[0] + c * rx - s * ry, pm[1] + s * rx + c * ry


class RunLog:
    """Write events to logs/<name>.log (and the terminal) and the pose to logs/<name>.csv."""

    def __init__(self, base):
        os.makedirs(os.path.dirname(base), exist_ok=True)
        self.path = base + '.log'
        self.csv_path = base + '.csv'
        self.f = open(self.path, 'w', encoding='utf-8')
        self.csv = open(self.csv_path, 'w', encoding='utf-8')
        self.csv.write(tr('時刻,経過秒,段階,推定x,推定y,推定向き度,本当のx,本当のy,目指す点x,目指す点y,'
                          '前へ言った速さ,回る言った速さ,空回り_言った距離,空回り_動いた距離,空回り_言った角度度,空回り_回った角度度,'
                          '空回りの印の点数,深度の障害物の升数,残りの道m,道なし,バッテリーmV,位置の古さs\n',
                          'time,elapsed_s,phase,est_x,est_y,est_yaw_deg,true_x,true_y,target_x,target_y,'
                          'v_cmd,w_cmd,slip_told_m,slip_moved_m,slip_told_deg,slip_turned_deg,'
                          'slip_marks,depth_cells,path_left_m,no_path,battery_mv,tf_age_s\n'))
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
        warm = (h >= WARM_HUE[0]) & (h < WARM_HUE[1]) & (s < WARM_S_MAX)
        return (v > WHITE_V) & ((s < 0.2) | warm)
    if name == 'red':
        return (s > 0.45) & (v > 0.25) & ((h < 15) | (h >= 345))
    if name == 'yellow':
        return (s >= WARM_S_MAX) & (v > 0.35) & (h >= 40) & (h < 70)   # 電灯で黄色っぽい白と分けるため、鮮やかさ 0.65 以上
    if name == 'green':
        return (s > 0.35) & (v > 0.25) & (h >= 80) & (h < 160)
    if name == 'blue':
        return (s > 0.35) & (v > 0.2) & (h >= 190) & (h < 260)
    return np.zeros(len(rgb), bool)


def color_near(name, rgb):
    """How close each pixel (N x 3, RGB 0..1) is to the colour name, 0..1. Not a pass/fail test: used only to
    rank candidates of the same goal, so it works also when the whole picture is darker or yellower (3.8.0)."""
    mx = rgb.max(axis=1)
    mn = rgb.min(axis=1)
    v = mx
    s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0.0)
    if name == 'black':
        return 1.0 - v
    r, g, b = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    d = np.maximum(mx - mn, 1e-6)
    h = np.where(mx == r, (g - b) / d % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 60.0
    if name == 'white':
        warm = (h >= WARM_HUE[0]) & (h < WARM_HUE[1])
        s = np.where(warm, np.clip((s - WARM_S[0]) / (WARM_S[1] - WARM_S[0]), 0, 1), s)   # 電灯の黄色みを差し引く
        return v * (1.0 - s)
    hd = np.abs((h - HUE_CENTER.get(name, 0.0) + 180.0) % 360.0 - 180.0)
    return np.clip(1.0 - hd / 60.0, 0, 1) * np.clip(s / 0.45, 0, 1) * np.clip(v / 0.3, 0, 1)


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
        self.near_sum = {}        # 色の名前 -> 見るたびの色の近さ (0〜1) の合計。looks で割ると平均 (3.8.0)
        self.near_looks = 0       # そのうち、カメラから COLOR_NEAR_D 以内で見た回数
        self.fewer = {1: 0, 2: 0, 3: 0}   # FEWER_FROM の後、少ない本数に見えた回数 (n には足さず、重さを付けて多い本数に足す)
        self.frac = 0.0           # その重さの、まだ 1 回に満たない端数
        self.since = 0            # 多い本数に最後に見えてから、少ない本数に見えた回数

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
        # 少ない本数に CHANCE_RATIO 倍以上見えた本数は、たまたま並んだもの (3.8.0。2026-12-28 実機の走行 t: 1 本に 2491 回、
        # 2 本に 3 回見えた白い 1 本の棒を、白への近さで G2 とした)
        return next((j for j in (3, 2, 1) if self.n[j] >= CONFIRM[j]
                     and all(self.n[i] < CHANCE_RATIO * self.n[j] for i in range(1, j))), None)

    def counts(self):
        s = ', '.join(f'{j}:{self.n[j]}' for j in (1, 2, 3) if self.n[j])
        f = ', '.join(f'{j}:{self.fewer[j]}' for j in (1, 2, 3) if self.fewer[j])
        return s + (f' (fewer {f})' if f else '')

    def observe(self, x, y, count):
        j = next((j for j in (3, 2) if self.n[j] >= FEWER_FROM[j]), None)
        if j is not None and count < j:              # 多い本数に十分見えた後: 少ない本数は棒が隠れたもの。重さを付けて足す
            self.fewer[count] += 1
            self.frac += FEWER_W ** (j - count) * FEWER_DECAY ** self.since
            self.since += 1
            while self.frac >= 1.0:
                self.n[j] += 1
                self.frac -= 1.0
            return
        if j is not None and count >= j:
            self.since = 0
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

    def pole_clear(self, k):
        """Radius around a goal with a wall between, inside which scan hits are its own poles (3.8.0)."""
        n = k if k else 1
        ring = markers.SPACING / (2 * math.sin(math.pi / n)) if n > 1 else 0.0
        return max(ring + POLE_CLEAR, POLE_CLEAR_MIN)

    def end_cells(self):
        """gridmap, real robot (and any goal with a wall between): plans end at any cell within TOUCH_ROBOT of the goal
        where the body fits (no wall cell within BODY_CLEAR) and from which the map shows no wall up to its poles, so
        the robot goes round a wall to the open side (3.8.0. Real run au: the plan ended at the goal itself, through
        a hole in the wall in front of it, and the robot stopped at the wall for 160 s). Otherwise None (plan to
        target_o())."""
        k = self.current()
        if (k is None or not (nav_base.REAL or k in self.behind_wall) or self.view_pt is not None or self.hunting
                or self.known(k) is None):
            return None
        g = self.known(k)
        wall = self.with_low(self.score >= OCC_TH)
        clear = self.pole_clear(k)
        reach = TOUCH_ROBOT - END_MARGIN
        cy, cx = self.cell(g)
        kk = int(math.ceil(reach / RES))
        bk = int(math.ceil(BODY_CLEAR / RES))
        body = [(dy, dx) for dy in range(-bk, bk + 1) for dx in range(-bk, bk + 1)
                if (dy * dy + dx * dx) * RES * RES <= BODY_CLEAR * BODY_CLEAR]
        ends = set()
        for jy in range(max(0, cy - kk), min(N, cy + kk + 1)):
            for jx in range(max(0, cx - kk), min(N, cx + kk + 1)):
                p = self.center((jy, jx))
                d = math.hypot(p[0] - g[0], p[1] - g[1])
                if d > reach or any(0 <= jy + dy < N and 0 <= jx + dx < N and wall[jy + dy, jx + dx] for dy, dx in body):
                    continue
                steps = max(1, int(math.ceil((d - clear) / (RES / 2))))
                seen = True
                for i in range(steps + 1):          # ゴールの棒の輪の手前まで、壁の升目がないこと
                    f = (d - clear) * i / steps / d if d > clear else 0.0
                    c = self.cell((p[0] + (g[0] - p[0]) * f, p[1] + (g[1] - p[1]) * f))
                    if wall[c]:
                        seen = False
                        break
                if seen:
                    ends.add((jy, jx))
        tried = getattr(self, 'side_tried', {}).get(self.side_key(k))
        if tried:
            ends = {e for e in ends if self.side_of(g, self.center(e)) not in tried}   # 近づけなかった向きは使わない
        return ends

    @staticmethod
    def side_of(g, p):
        """The side (0..SIDES-1) of goal g that point p is on: equal sectors of the full circle."""
        a = math.atan2(p[1] - g[1], p[0] - g[0])
        w = 2 * math.pi / SIDES
        return int(((a + math.pi + w / 2) % (2 * math.pi)) // w) % SIDES

    def side_key(self, k):
        c = self.by_kind.get(k)
        return (k, id(c)) if c is not None else None

    def try_other_side(self, k):
        """Before judging G{k} unreachable: remember the side the robot tried to approach from and, if a side not yet
        tried is left, go round to it instead (True). The owner's rule (2026-12-29): judge a goal unreachable only after
        trying to get round it from every direction, not from one (run cj: the real G2 was given up from one side)."""
        g = self.known(k)
        key = self.side_key(k)
        if g is None or key is None or self.pose is None:
            return False
        if not hasattr(self, 'side_tried'):
            self.side_tried = {}
        tried = self.side_tried.setdefault(key, set())
        me = self.side_of(g, self.pose)
        if me in tried:
            # 試した向きにいるまま、また近づけない (ほかの向きへの道もない): 残りの向きを 1 つずつ数え、必ず終わるようにする
            me = next(i for i in range(SIDES) if i not in tried) if len(tried) < SIDES else me
        tried.add(me)
        if len(tried) >= SIDES:
            self.log('到達不能', tr(f'G{k} {self.w(g)} には、{SIDES} つの向きのどこからも近づけませんでした',
                                  f'G{k} at {self.w(g)} could not be approached from any of the {SIDES} directions'))
            return False
        c = self.by_kind.get(k)
        if c is not None:
            self.stalls.pop(id(c), None)
        self.nopath_since = None
        self.anchor = None
        self.path = []
        names = tr('後ろ・右・前・左', 'back, right, front, left').split(tr('・', ', '))   # side_of の順 (出発のときの向きで)
        left = [names[i] if SIDES == 4 else str(i) for i in range(SIDES) if i not in tried]
        self.log('到達不能', tr(f'G{k} {self.w(g)} に、この向きからは近づけません。ほかの向き（{"・".join(left)}）から回り込みます'
                              f'（試した向き {len(tried)}/{SIDES}）',
                              f'Cannot get near G{k} at {self.w(g)} from this side. Going round to another side ({", ".join(left)}) '
                              f'(sides tried {len(tried)}/{SIDES})'))
        return True

    def note_failed_passage(self, why):
        """Real robot, confidence mode: when the robot near the goal decided for its turn backs up APPROACH_FAILS times
        from the same side, go round to another side at once (3.8.0; 2026-12-29 real run cl: confirmed G1 at 100% at
        100 s, then about 130 s of backing up in the narrow gap between the paper wall and the black decoy; the side
        was changed only after map rebuilds, every 45 s)."""
        r = super().note_failed_passage(why)
        if not (nav_base.REAL and self.conf_on()) or self.pose is None:
            return r
        k = self.current()
        g = self.known(k) if k is not None else None
        key = self.side_key(k) if k is not None else None
        if g is None or key is None or math.hypot(g[0] - self.pose[0], g[1] - self.pose[1]) > APPROACH_NEAR:
            return r
        if not hasattr(self, 'appr_fails'):
            self.appr_fails = {}
        sk = (key, self.side_of(g, self.pose))
        self.appr_fails[sk] = self.appr_fails.get(sk, 0) + 1
        if self.appr_fails[sk] >= APPROACH_FAILS:
            self.appr_fails[sk] = 0
            self.try_other_side(k)
        return r

    @property
    def MARKER_R(self):
        """Scan points within this of the goal being headed for are not obstacles (its poles). For a goal with a wall
        between (behind_wall), only pole_clear(k): with R_GOAL the wall near the goal was neither mapped nor stopped for,
        and the robot pushed it to the goal (3.8.0, 2026-12-28 real run as)."""
        k = self.current() if hasattr(self, 'stage') else None
        # 実機では、目印の台はレーザーに写らない (低い物)。棒の輪だけを無視する (3.8.0。実機の走行 av: G3 の 0.10 m 手前の
        # 壁を R_GOAL の内側として地図にも書かず、すぐ前の物でも止まらずにぶつかった)
        if k is not None and (nav_base.REAL or k in getattr(self, 'behind_wall', ())):
            return self.pole_clear(k)
        return R_GOAL

    @property
    def BASE_R(self):
        """Wheel slip within this of the goal is its base, not a low obstacle (gridmap.watch_slip)."""
        return max(self.MARKER_R, MARKER_BASE_R + 0.02) if nav_base.REAL else self.MARKER_R

    def __init__(self, goals_world, spawn, time_limit, log, true_pose):
        super().__init__(spawn, spawn, time_limit)           # 1 つのゴールのしくみは使わない
        self.goals_w = goals_world                          # 表示と審判のため。--known のときだけ、ルールにも渡す
        self.goals_o = {k: (g[0] - spawn[0], g[1] - spawn[1]) if g else None for k, g in goals_world.items()}
        self.given = dict(self.goals_o) if KNOWN else {}    # ロボットのルールに渡したゴールの座標 (odom)
        self.refined = {}                                   # --known: 棒に合わせた位置 (odom)
        self.log = log
        self.rejected = set()                               # 違うと分かった候補 (id)。もう番号を付けない
        self.rc_cand, self.rc_pt, self.rc_since, self.rc_done = None, None, None, set()   # 色の合う候補の本数の見直し
        self.rc_often = {}         # ゴールごとの、よく見えた候補に近づいて数え直した数 (3.8.0)
        self.sv_queue, self.sv_since, self.sv_done, self.sv_tries = None, None, set(), {}
        self.gl_state, self.gl_done = None, set()   # 探している間に、近くの候補の色を測る (glance)   # タッチの前に、ほかの候補の色を見る (3.8.0)
        self.hunt_used, self.hunt_last, self.hunting = {}, None, False   # 探し続けた時間の合計 [s]、最後の時刻、探し続けているか
        self.ring_off = set()      # 全域を調べてもなかったため、壁の端の調べを外したゴールの番号 (3.8.0)
        self.conf_pen = []         # 確度で決めるとき: 「違う」とした場所 (x, y, ゴール, 掛ける数) (3.8.0)
        self.redos = 0             # 確度で決めるとき: G1 からタッチをやり直した回数 (3.8.0)
        self.sv_used, self.sv_last = {}, None                # ゴールごとの見回りの時間の合計 [s] と、最後に見回った時刻
        self.stalls = {}                                    # 候補 (id) -> 向かう間に、近づけずに地図を作り直した回数
        self.beeper = nav_base.make_beeper(self)            # ロボットの設定の buzzer。無ければ None
        if MOVER == 'nav2':
            self.n2_setup()
        self.cam = nav_base.ROBOT.get('camera') if CAMERA else None   # ロボットの設定の camera。無ければ色を確かめない
        self.cam_on = self.cam is not None
        self.cam_img = None                                 # (画像 H x W x 3, 'rgb8' か 'bgr8')
        self.cam_t = None
        self.cam_K = None                                   # (fx, fy, cx, cy)
        self.cam_warned = False
        self.depth = None                                   # (深さ H x W [m]、0 は測れなかった画素, 撮った時刻)
        self.batt = []                                      # (時刻 [s, monotonic], 電圧 [mV])
        self.create_subscription(UInt16, BATTERY_TOPIC, self.on_battery, 10)
        self.imu_yaw = None                                 # ジャイロの向き [rad] (来なければ None のまま)
        self.imu_int, self.imu_t, self.imu_hist = 0.0, None, []   # 回る速さを足し上げた向き [rad]、その時刻、(時刻, 速さ)
        self.imu_stamp, self.imu_n = None, 0
        self.imu_gap, self.imu_lost = 0.0, 0.0      # 受け取りの最も長い間 [s]、足し上げなかった間の合計 [s]
        # ジャイロは別のノードと流れ (スレッド) で受け取る: このノードはカメラ・LiDAR の処理で忙しく、46 回/秒のジャイロを
        # 20 秒に 12 回しか受け取れず、足し上げた向きも抜けた (2027-01-01 今回の走行。ros2 topic hz /imu で 45.7 回/秒)
        try:
            from rclpy.executors import SingleThreadedExecutor
            self.imu_node = rclpy.create_node('goals_imu')
            self.imu_node.create_subscription(Imu, IMU_TOPIC, self.on_gyro, qos_profile_sensor_data)
            self.imu_exec = SingleThreadedExecutor()
            self.imu_exec.add_node(self.imu_node)
            self.imu_thread = threading.Thread(target=self.imu_exec.spin, daemon=True)
            self.imu_thread.start()
            import atexit
            atexit.register(self.stop_imu)                  # 流れを残したまま終わると、異常終了する (terminate called ...)
        except Exception as e:                              # noqa: BLE001  ジャイロがなくても走る
            self.get_logger().warn(f'imu thread: {e}')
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
            self.log('配置', tr('タッチしたと判断したら、ブザーをゴールの番号の回数鳴らします（G1 は 1 回、G2 は 2 回、G3 は 3 回）。'
                     f'終わったら、低い音を {END_BEEP_ON:.0f} 秒鳴らします',
                     'When the robot judges that it touched a goal, it sounds the buzzer as many times as the goal number (G1 once, G2 twice, G3 three times). '
                     f'When the run ends, it sounds a low tone for {END_BEEP_ON:.0f} s'))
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
        self.peek_done = np.zeros((N, N), bool)             # のぞき終えた所のまわり (3.8.0)
        self.peek_pt, self.peek_since, self.peek_at, self.peek_np, self.peek_n = None, None, None, None, {}
        self.nopath_since = None                            # 位置の分かったゴールへの道がなくなった時刻
        self.nopath_reset = set()                           # 道がないため地図を作り直したゴール
        self.narrow = set()                                 # 道がないため、壁からの距離を縮めて狭い道を試したゴール (3.8.0)
        self.face = {}                                      # ゴールの番号 -> [向き始めた時刻, 向き終えた時刻] (3.8.0)
        self.loose_keep = set()                             # 道がないため、ゴールと決まった候補の台だけを避けることにしたゴール (3.8.0)
        self.behind_wall = set()                            # タッチの距離で、間に壁があったゴール (3.8.0)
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

    # ---- Nav2 に移動を頼む / moving with Nav2 (--mover nav2, 3.8.0) -----------------------
    # 2026-12-30 所有者の判断: 移動は Nav2、見分け (棒の本数・色・確度・見に行く所) はこのプログラム。段階 1 (ゴールの位置を
    # 教えて Nav2 で回る) で、紙の壁の裏の袋小路への出入りを含め 3 つとも 300 秒以内にタッチできた (navigators/nav2/touch_known.py)
    def n2_setup(self):
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from tf2_ros import Buffer, TransformListener
        from nav2_msgs.action import ComputePathToPose
        self.n2_cls = NavigateToPose
        self.n2_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.n2_pcls = ComputePathToPose
        self.n2_pclient = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.ring = None
        self.n2_tf = Buffer()
        self.n2_tfl = TransformListener(self.n2_tf, self)
        self.n2_cmd_dist, self.n2_cmd_t = 0.0, None         # ロボットへの速さの指令どおりなら進んだはずの距離の合計 [m] (flow.stalled)
        from geometry_msgs.msg import Twist
        self.create_subscription(Twist, '/controller/cmd_vel', self.on_n2_cmd, 10)
        self.n2_grid = None                                 # Nav2 (SLAM) の地図: (壁の升目の bool 配列, 升目の大きさ, 原点 x, 原点 y)
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        self.create_subscription(OccupancyGrid, '/map', self.on_n2_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.n2_handle, self.n2_goal, self.n2_state, self.n2_token = None, None, None, None
        self.n2_fail_t, self.n2_fail_tgt, self.n2_sent = -1e9, None, 0
        from sensor_msgs.msg import PointCloud2
        from nav2_msgs.srv import ClearEntireCostmap
        self.base_pub = self.create_publisher(PointCloud2, BASE_TOPIC, 1)
        self.base_clear = [self.create_client(ClearEntireCostmap, n) for n in
                           ('/local_costmap/clear_entirely_local_costmap', '/global_costmap/clear_entirely_global_costmap')]
        self.base_last = []
        self.base_mo, self.base_mo_t = None, -1e9           # 近くの地図を最後に消したときの map -> odom と時刻

    def publish_bases(self, bases):
        """Give Nav2 the goal bases [(x, y, radius)] (this program's frame) as filled discs of points in the map frame,
        on BASE_TOPIC, so its costmaps treat them as not passable (2026-12-31 owner: the bases (goalMarker, 12 mm high) are
        too low for the LiDAR and the depth camera). When a base is gone or has moved, both costmaps are cleared first, so
        the old disc does not stay."""
        try:
            pm = self.n2_map_pose()
        except Exception:                                   # noqa: BLE001  地図がまだない
            return
        from sensor_msgs_py import point_cloud2
        from std_msgs.msg import Header
        cur = [(round(x, 2), round(y, 2), r) for x, y, r in bases]
        if any(min((math.hypot(a[0] - b[0], a[1] - b[1]) for b in cur), default=9.0) > BASE_MOVED for a in self.base_last):
            from nav2_msgs.srv import ClearEntireCostmap
            for cl in self.base_clear:
                if cl.service_is_ready():
                    cl.call_async(ClearEntireCostmap.Request())
            self.log('Nav2', tr('ゴールの台が動いたか、なくなったため、Nav2 の地図を消して描き直します',
                                'A goal base moved or is gone, so Nav2\'s costmaps are cleared and drawn again'))
        self.base_last = cur
        self.clear_on_shift(cur)
        pts = []
        for x, y, r in bases:
            mx, my = to_map_frame((x, y), self.pose, pm)
            n = int(r / BASE_STEP)
            for i in range(-n, n + 1):
                for j in range(-n, n + 1):
                    if math.hypot(i, j) * BASE_STEP <= r:
                        pts.append((mx + i * BASE_STEP, my + j * BASE_STEP, BASE_Z))
        h = Header()
        h.frame_id = 'map'
        h.stamp = self.get_clock().now().to_msg()
        self.base_pub.publish(point_cloud2.create_cloud_xyz32(h, pts))

    def clear_on_shift(self, cur):
        """Clear the local costmap when the map correction (map -> odom) has moved MO_MOVED or turned MO_TURNED since
        the last clear: the local costmap keeps the base discs in the odom frame, so a shifted correction leaves the old
        discs where no base is (2027-01-02 前回の走行: Nav2 made no path beside G3 with nothing there; 35% of the local
        obstacle cells had no wall in the map). The discs are published again at once."""
        try:
            tr_ = self.n2_tf.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:                                   # noqa: BLE001
            return
        q = tr_.transform.rotation
        mo = (tr_.transform.translation.x, tr_.transform.translation.y,
              math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if self.base_mo is None or not cur:
            self.base_mo = mo
            return
        dxy = math.hypot(mo[0] - self.base_mo[0], mo[1] - self.base_mo[1])
        dth = abs(nav_base.wrap(mo[2] - self.base_mo[2]))
        now = time.monotonic()
        if (dxy < MO_MOVED and dth < MO_TURNED) or now - self.base_mo_t < MO_CLEAR_MIN:
            return
        from nav2_msgs.srv import ClearEntireCostmap
        cl = self.base_clear[0]
        if not cl.service_is_ready():
            return
        cl.call_async(ClearEntireCostmap.Request())
        self.base_mo, self.base_mo_t = mo, now
        self.log('Nav2', tr(f'地図の直しが {dxy * 100:.0f} cm・{math.degrees(dth):.1f}° 動いたため、Nav2 の近くの地図を消して台を描き直します',
                            f'The map correction moved {dxy * 100:.0f} cm, {math.degrees(dth):.1f} deg: the local costmap is cleared and the bases drawn again'))

    def on_n2_cmd(self, m):
        now = time.monotonic()
        if self.n2_cmd_t is not None:
            self.n2_cmd_dist += math.hypot(m.linear.x, m.linear.y) * min(now - self.n2_cmd_t, 0.3)
        self.n2_cmd_t = now

    def on_n2_map(self, m):
        i = m.info
        g = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
        self.n2_grid = (g >= N2_OCC, i.resolution, i.origin.position.x, i.origin.position.y)

    def n2_ring_count(self, c):
        """Wall cells of the Nav2 map on the ring RING_N2 around c, or None without the map or the transform."""
        G = getattr(self, 'n2_grid', None)
        if G is None:
            return None
        try:
            q = to_map_frame((c.x, c.y), self.pose, self.n2_map_pose())
        except Exception:
            return None
        occ, res, ox, oy = G
        k = int(math.ceil(RING_N2[1] / res)) + 1
        cx, cy = int((q[0] - ox) // res), int((q[1] - oy) // res)
        y0, y1 = max(cy - k, 0), min(cy + k + 1, occ.shape[0])
        x0, x1 = max(cx - k, 0), min(cx + k + 1, occ.shape[1])
        if y0 >= y1 or x0 >= x1:
            return 0
        yy, xx = np.nonzero(occ[y0:y1, x0:x1])
        d = np.hypot(ox + (xx + x0 + .5) * res - q[0], oy + (yy + y0 + .5) * res - q[1])
        return int(((d >= RING_N2[0]) & (d <= RING_N2[1])).sum())

    def n2_map_pose(self):
        # map -> base_footprint をまとめて引く。map -> odom と odom -> base_footprint を別々に引いて合わせる版は、
        # odom 側の時刻が負荷で最大 1.4 秒遅れ、「地図での位置が古い」で 65 回止まり、隙間の前で合わせきれなかった
        # (2026-12-31 今回の走行。前の版に戻した)。止まったままにならないよう、古いときの止まり方は flow.py で限る
        tr_ = self.n2_tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        self.n2_tf_stamp = tr_.header.stamp
        q = tr_.transform.rotation
        return (tr_.transform.translation.x, tr_.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def n2_active(self):
        return getattr(self, 'n2_state', None) in ('sent', 'active')

    def n2_pose_msg(self, p, face=None):
        """PoseStamped in the map frame for p (this program's frame), facing face (or the way from the robot)."""
        pm = self.n2_map_pose()
        mx, my = to_map_frame(p, self.pose, pm)
        from geometry_msgs.msg import PoseStamped
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(mx), float(my)
        if face is not None:
            fx, fy = to_map_frame(face, self.pose, pm)
            yaw = math.atan2(fy - my, fx - mx)
        else:
            yaw = math.atan2(my - pm[1], mx - pm[0])
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return ps

    def n2_plan_len(self, p, cb, avoid=None):
        """Ask Nav2's planner for a path from the robot to p; cb(length or None). False if it could not be asked.
        avoid: points (this program's frame); a path passing within PLAN_AVOID_R of one counts as none (flow.py: a
        route that does not go back through a passed gap)."""
        try:
            ps = self.n2_pose_msg(p)
            av = [to_map_frame(q, self.pose, self.n2_map_pose()) for q in (avoid or [])]
        except Exception:                                   # noqa: BLE001  地図がまだない
            return False
        goal = self.n2_pcls.Goal()
        goal.goal, goal.use_start, goal.planner_id = ps, False, ''

        def on_result(r):
            res = r.result()
            pts = res.result.path.poses if (res is not None and res.status == 4) else []
            if av and any(math.hypot(q.pose.position.x - a[0], q.pose.position.y - a[1]) < PLAN_AVOID_R for q in pts for a in av):
                pts = []
            cb(sum(math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
                   for a, b in zip(pts, pts[1:])) if pts else None)

        def on_goal(f):
            h = f.result()
            if h is None or not h.accepted:
                cb(None)
                return
            h.get_result_async().add_done_callback(on_result)
        self.n2_pclient.send_goal_async(goal).add_done_callback(on_goal)
        return True

    def n2_send(self, p, face=None):
        """Ask Nav2 to drive to p (this program's frame). False when the map pose is not available yet."""
        try:
            ps = self.n2_pose_msg(p, face)
        except Exception:                                   # noqa: BLE001  地図がまだない
            return False
        self.n2_cancel()
        goal = self.n2_cls.Goal()
        goal.pose = ps
        tok = object()
        self.n2_token, self.n2_goal, self.n2_state = tok, p, 'sent'
        self.n2_sent += 1
        self.n2_client.send_goal_async(goal).add_done_callback(lambda f, tok=tok: self.n2_on_goal(f, tok))
        return True

    def n2_on_goal(self, f, tok):
        h = f.result()
        if tok is not self.n2_token:                        # 頼み直した後に届いた、前の頼み: 止める
            if h is not None and h.accepted:
                h.cancel_goal_async()
            return
        if h is None or not h.accepted:
            self.n2_state = 'failed'
            return
        self.n2_handle, self.n2_state = h, 'active'
        h.get_result_async().add_done_callback(lambda r, tok=tok: self.n2_on_result(r, tok))

    def n2_on_result(self, r, tok):
        if tok is not self.n2_token:
            return
        st = r.result().status                              # 4: 着いた、5: 止めた、6: あきらめた
        self.n2_state = 'done' if st == 4 else ('canceled' if st == 5 else 'failed')
        self.n2_handle = None

    def n2_cancel(self):
        if getattr(self, 'n2_handle', None) is not None:
            self.n2_handle.cancel_goal_async()
        self.n2_handle, self.n2_token, self.n2_goal = None, None, None
        if self.n2_active():
            self.n2_state = 'canceled'

    def send(self, v, w, ramp=True):
        """Any velocity this program sends itself takes over from Nav2 (--mover nav2)."""
        if MOVER == 'nav2' and self.n2_active():
            self.n2_cancel()
        super().send(v, w, ramp)

    def ring_ready(self, k):
        """--mover nav2: touch only after reaching one of the points all round the goal (n2_ring). Near the goal on
        the other side of a thin wall, the robot does not count as next to it (2026-12-30 stage 2: a touch from outside
        the paper wall, on the black decoy)."""
        if MOVER != 'nav2':
            return True
        R = getattr(self, 'ring', None)
        return R is not None and R['k'] == k and R['arrived'] and R.get('close_ok', False)   # 棒へまっすぐ寄り終えてから (n2_close)

    def n2_alt(self, tgt, t):
        """Whether Nav2's planner has a path to tgt: 'asking', 'none' or 'ok'. Answers are kept N2_ALT_KEEP s."""
        if not hasattr(self, '_n2_alt'):
            self._n2_alt = {}
        key = (round(tgt[0] / 0.05), round(tgt[1] / 0.05))
        e = self._n2_alt.get(key)
        if e is not None and (e[1] == 'asking' and t - e[0] <= 3.0 or e[1] != 'asking' and t - e[0] <= N2_ALT_KEEP):
            return e[1]
        self._n2_alt[key] = [t, 'asking']

        def got(length, key=key):
            self._n2_alt[key][1] = 'none' if length is None else 'ok'
        if not self.n2_plan_len(tgt, got):
            self._n2_alt[key][1] = 'none'
        return self._n2_alt[key][1]

    def advance(self, t, ds, odom_yaw):
        """--mover nav2: the pose is the SLAM pose (map -> base_footprint), taken relative to the map pose at the
        start, instead of dead reckoning; the dead reckoning drifted 0.5 m in a run and a goal seen early moved with it
        (2026-12-30 stage 2: G2 seen at (0.08, -0.45) was later counted at (0.41, 0.02)). Until the map pose is
        available, dead reckoning is used."""
        if MOVER != 'nav2' or not hasattr(self, 'n2_tf'):
            return super().advance(t, ds, odom_yaw)
        try:
            pm = self.n2_map_pose()
        except Exception:                                   # noqa: BLE001  地図がまだない
            return super().advance(t, ds, odom_yaw)
        if getattr(self, 'n2_m0', None) is None:
            # 地図の位置と、このプログラムの位置 (出発点が原点) の対応を、最初に一度だけ決める
            self.n2_m0 = map_origin(pm, self.pose)
        self.pose = from_map_frame(pm, self.n2_m0)
        try:                                                # TF の時刻の古さ (Codex のレビュー 2026-12-31: 古い TF を
            st = self.n2_tf_stamp                           # 新しい位置として使っていた)
            self.tf_age = max(0.0, self.get_clock().now().nanoseconds * 1e-9 - (st.sec + st.nanosec * 1e-9))
        except Exception:                                   # noqa: BLE001
            self.tf_age = 0.0
        if self.t0_sim is not None and self.done is None:
            self.path_len += abs(ds)
        self.pose_hist.append((t,) + self.pose)
        self.pose_wall = time.monotonic()

    def n2_stalled(self, t):
        """True when Nav2 has neither moved the robot 0.05 m nor turned it 0.3 rad for N2_STALL s."""
        x, y, yaw = self.pose
        pr = getattr(self, '_n2_prog', None)
        if pr is None or math.hypot(x - pr[0], y - pr[1]) > 0.05 or abs(nav_base.wrap(yaw - pr[2])) > 0.3:
            self._n2_prog = (x, y, yaw, t)
            return False
        return t - pr[3] > N2_STALL

    def n2_ring(self, t, new_scan, k, g):
        """--mover nav2, heading for the goal decided for G{k}: plan with Nav2 to N2_RING_N points all round it
        (N2_RING_R from its centre) and drive to the one with the shortest path. When Nav2 cannot get there, that
        direction and its two neighbours are not used again and the next is tried; when every direction failed, G{k}
        is given up (the owner's rule 2026-12-30). At the point, this program does the last part and the touch."""
        R = getattr(self, "ring", None)
        if R is not None and R['k'] == k and 0.0 < math.hypot(g[0] - R['g'][0], g[1] - R['g'][1]) <= N2_RING_KEEP:
            # 同じゴールの位置が少し動いた: 点を付け直し、だめだった向きは覚えたまま (2026-12-30 段階 2: 0.15 m 動くたびに
            # 16 の向きを最初から調べ直し、同じ向きを何度も試して時間を使い切った。所有者「同じようなところをうろうろ」)
            # 調べた道の長さも消さない: 寄せで位置が数 cm 動くたびに消すと、16 の向きを調べ終わらず、止まったままになる
            # (2026-12-30 段階 2: 本物の G1 の 0.45 m 手前で、150 秒止まったまま時間切れ)
            R['g'] = g
            R['pts'] = [(g[0] + N2_RING_R * math.cos(2 * math.pi * i / N2_RING_N),
                         g[1] + N2_RING_R * math.sin(2 * math.pi * i / N2_RING_N)) for i in range(N2_RING_N)]
        if R is None or R['k'] != k or math.hypot(g[0] - R['g'][0], g[1] - R['g'][1]) > N2_RING_KEEP:
            R = self.ring = {'k': k, 'g': g, 'failed': set(), 'len': {}, 'asking': None, 'cur': None, 'arrived': False,
                             'pts': [(g[0] + N2_RING_R * math.cos(2 * math.pi * i / N2_RING_N),
                                      g[1] + N2_RING_R * math.sin(2 * math.pi * i / N2_RING_N)) for i in range(N2_RING_N)]}
            if self.n2_active():
                self.n2_cancel()
            self.log('Nav2', tr(f'G{k} {self.w(g)} のまわり {N2_RING_N} の向きへの道を、Nav2 で調べます',
                              f'Checking with Nav2 the paths to {N2_RING_N} directions around G{k} at {self.w(g)}'))
        x, y, _ = self.pose
        if hasattr(self, 'anchor'):
            self.anchor = (x, y, t)                         # 向きを選んで動いている間は、このプログラムの「動けない」の判断をしない
        if R['arrived']:
            return self.n2_close(t, k, g, R)                # 向きの点に着いた: 棒へまっすぐ寄る
        if R['cur'] is not None:
            i = R['cur']
            p = R['pts'][i]
            if self.n2_state == 'done' or math.hypot(p[0] - x, p[1] - y) <= N2_ARRIVE:
                R['arrived'] = True
                if self.n2_active():
                    self.n2_cancel()
                R['close_t'] = t
                R['col_t'] = None
                self.log('Nav2', tr(f'G{k} の {i * 360 // N2_RING_N}° の向きの点に着きました。ここから寄ってタッチします',
                                  f'Reached the {i * 360 // N2_RING_N}° point of G{k}. Moving in to touch from here'))
                return self.n2_close(t, k, g, R)
            if self.n2_state == 'canceled' or not self.n2_active() and self.n2_state != 'failed':
                R['cur'], R['len'] = None, {}               # このプログラムが止めた (色を見るなど): 失敗とせず、調べ直す
                return
            failed = self.n2_state == 'failed' or self.n2_stalled(t)
            if not failed:
                return
            if self.n2_active():
                self.n2_cancel()
            if self.gap_start(p, t):
                self.n2_state = None
                R['cur'], R['len'] = None, {}                # 隙間を通ってから、向きを調べ直す
                return
            self._n2_prog = None
            for d in (-1, 0, 1):
                R['failed'].add((i + d) % N2_RING_N)
            R['cur'], R['len'] = None, {}
            self.log('Nav2', tr(f'G{k} の {i * 360 // N2_RING_N}° の向きからは近づけませんでした。その向きと両隣を除き、残りの向きを調べます'
                              f'（残り {N2_RING_N - len(R["failed"])} / {N2_RING_N}）',
                              f'Could not get near G{k} from {i * 360 // N2_RING_N}°. Leaving out that direction and its '
                              f'neighbours, and checking the others ({N2_RING_N - len(R["failed"])} / {N2_RING_N} left)'))
        left = [i for i in range(N2_RING_N) if i not in R['failed']]
        if not left and self.gap_start(g, t):
            R['failed'], R['len'] = set(), {}               # 隙間を通ってから、すべての向きを調べ直す
            return
        if not left:
            self.ring = None
            self.give_up(k, tr(f'まわり 360° の {N2_RING_N} の向きのどこからも近づけなかった',
                               f'could not get near it from any of {N2_RING_N} directions all round'))
            return
        super().send(0.0, 0.0)                              # 向きを調べる間は止まる
        if R['asking'] is not None:
            if t - R['asking'][1] > 3.0:                    # 計画の答えが来ない: 行けないものとする
                R['len'][R['asking'][0]] = None
                R['asking'] = None
            return
        todo = [i for i in left if i not in R['len']]
        if todo:
            i = todo[0]
            R['asking'] = (i, t)

            def got(length, i=i, R=R):
                R['len'][i] = length
                if R['asking'] is not None and R['asking'][0] == i:
                    R['asking'] = None
            if not self.n2_plan_len(R['pts'][i], got):
                R['asking'] = None
            return
        ok = [(R['len'][i], i) for i in left if R['len'].get(i) is not None]
        if not ok and self.gap_start(g, t):
            R['len'] = {}                                   # 隙間を通ってから、向きを調べ直す
            return
        if not ok:
            self.ring = None
            self.give_up(k, tr(f'まわり 360° の {N2_RING_N} の向きのどれにも、Nav2 で道を作れなかった',
                               f'Nav2 found no path to any of {N2_RING_N} directions all round'))
            return
        length, i = min(ok)
        if self.n2_send(R['pts'][i], face=g):
            R['cur'] = i
            self._n2_prog = None
            self.log('Nav2', tr(f'G{k} {self.w(g)} へ、{i * 360 // N2_RING_N}° の向きから近づきます（Nav2 の道 {length:.2f} m、'
                              f'調べた向き {len(left)} / {N2_RING_N}）',
                              f'Approaching G{k} at {self.w(g)} from {i * 360 // N2_RING_N}° (Nav2 path {length:.2f} m, '
                              f'directions checked {len(left)} / {N2_RING_N})'))

    def gap_start(self, tgt, t):
        """--mover nav2, real robot: Nav2 cannot get to tgt. If a narrow gap (GAP_MIN..GAP_MAX) on this program's map
        separates the robot from tgt, start passing it straight (gap_step) and return True (the owner's instruction
        2026-12-30: line up in front of the 39 cm gap and pass it moving forward only)."""
        if not nav_base.REAL or MOVER != 'nav2' or tgt is None or getattr(self, 'gp', None) is not None:
            return False
        if t - getattr(self, '_gap_search', -1e9) < 2.0:
            return False                                    # 探すのは 2 秒に 1 回まで
        self._gap_search = t
        x, y, _ = self.pose
        iy, ix = np.nonzero(self.score >= gridmap.OCC_TH)
        pts = np.c_[(ix + 0.5) * gridmap.RES - gridmap.SIZE, (iy + 0.5) * gridmap.RES - gridmap.SIZE]

        def is_wall(px, py):
            c = gridmap.GridNavigator.cell((px, py))
            return 0 <= c[0] < gridmap.N and 0 <= c[1] < gridmap.N and self.score[c] >= gridmap.OCC_TH
        g = find_gap(pts, (x, y), tgt, is_wall=is_wall)
        if g is None:
            return False
        (cx, cy), n, w = g
        if any(math.hypot(cx - a, cy - b) < 0.10 and t - tt < GAP_RETRY for a, b, tt in getattr(self, 'gap_tried', [])):
            return False
        self.gp = {'c': (cx, cy), 'n': n, 'w': w, 't': t, 'st': 'pre', 'sent': False, 'tgt': tgt}
        if self.n2_active():
            self.n2_cancel()
        self.log('Nav2', tr(f'Nav2 は {self.w(tgt)} へ着けません。手前の幅 {w:.2f} m の隙間 {self.w((cx, cy))} を、向きを合わせてから前進だけで通します',
                          f'Nav2 cannot get to {self.w(tgt)}. Passing the {w:.2f} m gap at {self.w((cx, cy))} in front of it, '
                          'lining up first and then moving forward only'))
        return True

    def line_clear(self, p, half=GAP_SIDE):
        """Whether no point of the latest scan lies within half of the straight line from the robot to p."""
        x, y, yaw = self.pose
        c, sn = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (p[0] - x) + sn * (p[1] - y), -sn * (p[0] - x) + c * (p[1] - y)
        L = math.hypot(lx, ly)
        if L < 1e-6:
            return True
        ux, uy = lx / L, ly / L
        try:
            pts = self.scan_points()
        except Exception:                                   # noqa: BLE001
            return False
        for px, py in pts:
            s_ = max(0.0, min(L, px * ux + py * uy))
            if math.hypot(px - s_ * ux, py - s_ * uy) < half:
                return False
        return True

    def gap_tried_near(self, tgt, t):
        """Whether a gap was given up within GAP_RETRY s (then a target with no path does not start another try at once)."""
        return any(t - tt < GAP_RETRY for _, _, tt in getattr(self, 'gap_tried', []))

    def gap_end(self, t, ok, why=''):
        G = self.gp
        self.gp = None
        super().send(0.0, 0.0)
        if not ok:
            if not hasattr(self, 'gap_tried'):
                self.gap_tried = []
            self.gap_tried.append((G['c'][0], G['c'][1], t))
        else:
            self.n2_fail_tgt = None                         # 向こうへ出た: 着けなかった覚えを消す
            R = getattr(self, 'ring', None)
            if R is not None:
                R.update(failed=set(), len={}, cur=None, arrived=False, close_ok=False)
        self.path = []
        self.log('Nav2', tr(f'隙間 {self.w(G["c"])} を通り抜けました' if ok else f'隙間 {self.w(G["c"])} を通るのをやめました（{why}）',
                          f'Passed the gap at {self.w(G["c"])}' if ok else f'Stopped passing the gap at {self.w(G["c"])} ({why})'))

    def gap_step(self, t):
        """One step of passing the gap: Nav2 to GAP_PRE in front of it, turn to face across it, then forward at GAP_V
        along its centre line, keeping GAP_SIDE at the sides and GAP_FRONT ahead. True while passing."""
        G = getattr(self, 'gp', None)
        if G is None:
            return False
        x, y, yaw = self.pose
        (cx, cy), (nx, ny) = G['c'], G['n']
        if hasattr(self, 'anchor'):
            self.anchor = (x, y, t)
        along = (x - cx) * nx + (y - cy) * ny
        lat = (x - cx) * -ny + (y - cy) * nx                # 中心線から左が正
        if along >= GAP_POST:
            self.gap_end(t, True)
            return True
        if G['st'] in ('pre', 'self') and t - G['t'] > GAP_PRE_T:   # 自分で行く間も同じ上限 (Codex の見直し: 上限がなかった)
            if self.n2_active():
                self.n2_cancel()
            self.gap_end(t, False, tr(f'{GAP_PRE_T:.0f} 秒で手前の点へ着けなかった', f'not at the point in front in {GAP_PRE_T:.0f} s'))
            return True
        if G['st'] != 'pre' and t - G.get('t_go', t) > GAP_T:
            self.gap_end(t, False, tr(f'{GAP_T:.0f} 秒で通れなかった', f'not through in {GAP_T:.0f} s'))
            return True
        if G['st'] == 'pre':
            pre = (cx - GAP_PRE * nx, cy - GAP_PRE * ny)
            if (math.hypot(pre[0] - x, pre[1] - y) <= GAP_PRE_TOL or -GAP_PRE - 0.15 <= along <= -0.12 and abs(lat) < GAP_SKIP_LAT):
                if self.n2_active():
                    self.n2_cancel()
                G['st'] = 'turn'
                G['t_go'] = t
            elif math.hypot(pre[0] - x, pre[1] - y) <= GAP_SELF_PRE and self.line_clear(pre):
                if self.n2_active():
                    self.n2_cancel()
                G['st'] = 'self'                            # 近くて間に物がない: 自分で手前の点へ (2026-12-30 段階 2: G1 の後、
                # 手前の点まで 0.14 m の所で、Nav2 が「出発点が壁の中」として断り続け、80 秒止まったまま G2 へ出られなかった)
            elif not G['sent']:
                G['sent'] = self.n2_send(pre, face=(cx, cy))
                self._n2_prog = None
                if not G['sent']:
                    self.gap_end(t, False, tr('手前の点へ Nav2 に頼めなかった', 'could not ask Nav2 for the point in front'))
                return True
            elif self.n2_state == 'failed' or self.n2_stalled(t):
                if self.n2_active():
                    self.n2_cancel()
                self.gap_end(t, False, tr('手前の点へ着けなかった', 'could not reach the point in front'))
                return True
            elif self.n2_state == 'done' or math.hypot(pre[0] - x, pre[1] - y) <= 0.08:
                if self.n2_active():
                    self.n2_cancel()
                if self.line_clear(pre):
                    G['st'] = 'self'                        # Nav2 は 6〜8 cm ずれて止まる: 残りを自分で詰める
                else:
                    self.gap_end(t, False, tr('手前の点のまわりに物がある', 'something around the point in front'))
                return True
            else:
                return True
        if G['st'] == 'self':
            pre = (cx - GAP_PRE * nx, cy - GAP_PRE * ny)
            dp = math.hypot(pre[0] - x, pre[1] - y)
            try:
                ahead = any(0.0 < px < GAP_FRONT and abs(py) < GAP_SIDE for px, py in self.scan_points())
            except Exception:                               # noqa: BLE001
                super().send(0.0, 0.0)                      # LiDAR を読めない: 止まって待つ (Codex の見直し: 物なしとして進んでいた)
                return True
            if ahead:
                self.gap_end(t, False, tr(f'手前の点へ行く途中、前の物が LiDAR から {GAP_FRONT * 100:.0f} cm より近い',
                                          f'on the way to the point in front, something ahead within {GAP_FRONT * 100:.0f} cm of the LiDAR'))
                return True
            if dp <= GAP_PRE_TOL:
                G['st'], G['t_go'] = 'turn', t
            else:
                err = nav_base.wrap(math.atan2(pre[1] - y, pre[0] - x) - yaw)
                if abs(err) > 0.12:
                    super().send(0.0, max(-0.5, min(0.5, 1.5 * err)))
                else:
                    super().send(min(GAP_V, 0.5 * dp + 0.02), max(-0.4, min(0.4, 1.5 * err)))
                return True
        head = math.atan2(ny, nx)
        if G['st'] == 'turn':
            err = nav_base.wrap(head - yaw)
            if abs(err) > 0.06:
                super().send(0.0, max(-0.5, min(0.5, 1.5 * err)))
                return True
            G['st'] = 'go'
        try:
            pts = self.scan_points()
        except Exception:                                   # noqa: BLE001
            super().send(0.0, 0.0)                          # LiDAR を読めない: 止まって待つ (Codex の見直し)
            return True
        if any(abs(px) <= 0.12 and abs(py) < GAP_SIDE for px, py in pts):
            self.gap_end(t, False, tr(f'横の物が LiDAR から {GAP_SIDE * 100:.0f} cm より近い', f'something at the side within {GAP_SIDE * 100:.0f} cm of the LiDAR'))
            return True
        if any(0.0 < px < GAP_FRONT and abs(py) < 0.12 for px, py in pts):
            self.gap_end(t, False, tr(f'前の物が LiDAR から {GAP_FRONT * 100:.0f} cm より近い', f'something ahead within {GAP_FRONT * 100:.0f} cm of the LiDAR'))
            return True
        want = head - max(-0.4, min(0.4, 2.5 * lat))        # 中心線へ戻る向き
        super().send(GAP_V, max(-0.4, min(0.4, 1.5 * nav_base.wrap(want - yaw))))
        return True

    def n2_look_color(self, t, k, aim, near, R):
        """At the ring point of a white goal whose colour the camera has not measured: facing the pole, back up to
        CAM_NEAR + 0.05 (unless something is behind) and hold still until the colour is measured, at most
        N2_COLOR_T s, once per ring point; the time does not count towards N2_CLOSE_T. True while doing so
        (2026-12-30 stage 2: the real G1 was 0.3 m away for 100 s, too close for the camera, so its colour was never
        measured; a white thing farther away rose above it and the robot turned away just before the touch)."""
        c = self.by_kind.get(k)
        if (not nav_base.REAL or not self.cam_on or markers.GOAL_COLORS[k] == 'black' or c is None
                or R.get('col_done') == R['cur'] or self.color_score(c, k) is not None):
            if R.get('col_t') is not None:
                R['col_t'] = None
                R['close_t'] = t
            return False
        if R.get('col_t') is None:
            R['col_t'] = t
            self.log('確認', tr(f'G{k} の色をまだ測っていないため、寄る前に、棒の方を向いたまま少し下がって色を測ります',
                              f'The colour of G{k} is not measured yet, so before moving in, backing up a little while facing the pole to measure it'))
        if t - R['col_t'] > N2_COLOR_T:
            R['col_done'], R['col_t'], R['close_t'] = R['cur'], None, t
            self.log('確認', tr(f'G{k} の色を {N2_COLOR_T:.0f} 秒で測れませんでした。このまま寄ります',
                              f'Could not measure the colour of G{k} in {N2_COLOR_T:.0f} s. Moving in as it is'))
            return False
        x, y, _ = self.pose
        d = near if near is not None else math.hypot(aim[0] - x, aim[1] - y)
        if d < CAM_NEAR + 0.05 and not nav_base.rear_blocked(self):
            super().send(-LOOK_BACK_V, 0.0)
        else:
            super().send(0.0, 0.0)
        return True

    def n2_close(self, t, k, g, R):
        """--mover nav2, at the ring point of G{k}: face the pole the laser sees there and drive straight to it until
        the LiDAR is N2_CLOSE_GAP from it, the way stage 1 does (touch_known.py); the touch rule then takes over. No
        planning on this program's map (2026-12-30 stage 2: at the G2 point the goal estimate moved 10 cm, the robot
        planned round the keep-out of the poles' bases, backed off for wheel slip and lost 60 s). When something other than
        the goal is in the way (close_blocker: ahead within WALL_MIN_REAL + 0.02 of the LiDAR, beside or behind within
        CLOSE_SIDE_CLR of the body), or the pole is not reached in N2_CLOSE_T s, this direction
        counts as failed."""
        x, y, yaw = self.pose
        i = R['cur']
        aim = self.face_aim(k, g)
        ring = markers.SPACING / (2 * math.sin(math.pi / k)) if k > 1 else 0.0
        near = None
        try:
            pts = [p for p in self.live_poles() if math.hypot(p[0] - g[0], p[1] - g[1]) <= FACE_MATCH + ring]
            if pts:
                near = min(math.hypot(p[0] - x, p[1] - y) for p in pts)
            # LiDAR が目の前に見る棒に合わせる: 地図での位置がずれると、向かう棒 (aim) が本物の棒から離れ、本物の棒を
            # 「ゴールの外の物」として寄れなくなる (2026-12-31 今回の走行: G1 の棒の 13 cm 手前、G3 の棒の 15 cm 手前で
            # 寄れないとし、G1 を行けないと判断、G3 では 100 秒くり返した)
            # 車体から見た点だけで決める (地図での位置と、スキャンの時刻の位置が食い違っても効くように)
            c, sn = math.cos(yaw), math.sin(yaw)
            P = np.asarray(self.scan_points(), float).reshape(-1, 2)
            own, q = N2_CLOSE_OWN, None
            if len(P):
                d = np.hypot(P[:, 0], P[:, 1])
                ang = np.abs(np.arctan2(P[:, 1], P[:, 0]))
                # 前の細い物のうち、地図での向かう棒に合うもので、向かう棒にいちばん近いもの。車体の進む幅の中のすぐ前の
                # 細い物は、地図が N2_LASER_AHEAD_MATCH までずれていても向かう棒とする (2026-12-31 g33: 確度 100% の G1 の棒が
                # 正面 16 cm にあったのに「ゴールの外の物」として寄れず、確度を下げた)。いちばん正面のものを選ぶと、正面の別の
                # 細い物へ進み、左前の本物の G1 の台を車体の角で 10 cm 押した (2026-12-31 g37。所有者の報告)
                if R.get('walk_pole') is not None:
                    # 細い棒と見分けられなくても (そばに壁やダミー)、直前に「向かう棒」として LiDAR で測った所から
                    # WALK_POLE_MATCH 以内の点は、その棒とする (所有者 2027-01-02。今回の走行: G1 の棒を「ゴールの外の物」とした)。
                    # 細い物を探すより先に見る (所有者 2027-01-02 次の走行: そばの別の細い物を G1 とし、G1 の棒を外の物として、最初の寄りでタッチしなかった)
                    wp = R['walk_pole']
                    if math.hypot(wp[0] - aim[0], wp[1] - aim[1]) > N2_LASER_MATCH + ring:
                        wp = R['walk_pole'] = None                  # 決めたゴールから離れた物は棒としない (所有者 2027-01-02)
                if R.get('walk_pole') is not None:
                    W_ = np.c_[x + c * P[:, 0] - sn * P[:, 1], y + sn * P[:, 0] + c * P[:, 1]]
                    m_ = np.flatnonzero(np.hypot(W_[:, 0] - wp[0], W_[:, 1] - wp[1]) <= WALK_POLE_MATCH)
                    if len(m_):
                        j = int(m_[np.argmin(d[m_])])
                        q = (float(P[j, 0]), float(P[j, 1]), float(W_[j, 0]), float(W_[j, 1]))
                        R['walk_pole'] = (q[2], q[3])
                        if not R.get('walk_pole_said'):
                            R['walk_pole_said'] = True
                            self.log('流れ', tr(f'G{k} の棒を、直前に LiDAR で測った所の物 ({math.hypot(q[0], q[1]):.2f} m) とします',
                                              f'Taking the object where the LiDAR just measured the G{k} pole ({math.hypot(q[0], q[1]):.2f} m) as the pole'))
                if q is None:
                    best = None
                    for j in np.flatnonzero((d <= N2_LASER_REACH) & (ang <= N2_LASER_ANG)):
                        if not flow.pole_like(P, j, 0.10 if k == 1 else 0.06):
                            continue
                        wx, wy = x + c * P[j, 0] - sn * P[j, 1], y + sn * P[j, 0] + c * P[j, 1]
                        off = math.hypot(wx - aim[0], wy - aim[1])
                        ahead = (P[j, 0] > 0 and abs(P[j, 1]) <= flow.BODY_HY + flow.BASE_R.get(k, 0.064)
                                 and d[j] <= N2_CLOSE_GAP + 0.05)       # 車体の進む幅の中のすぐ前 (このまま進むと当たる)
                        if not (off <= N2_LASER_MATCH + ring or (ahead and off <= N2_LASER_AHEAD_MATCH + ring)):
                            continue
                        # 1 本: 地図での向かう棒にいちばん近いもの。2・3 本: 輪のうち、いちばん近い棒 (どれに寄ってもよい)
                        key = (off, float(d[j])) if k == 1 else (float(d[j]), off)
                        if best is None or key < best[0]:
                            best = (key, (float(P[j, 0]), float(P[j, 1]), wx, wy))
                    if best is not None:
                        q = best[1]
            if q is not None:
                if k == 1:                                  # 1 本: 推定をその棒へ置き直す (2・3 本は、輪の中心がわからない)
                    R['aim_shift'] = (q[2] - aim[0], q[3] - aim[1])
                aim, near = (q[2], q[3]), math.hypot(q[0], q[1])
                own = N2_CLOSE_OWN + (markers.SPACING if k > 1 else 0.0)
                other = [(float(px), float(py)) for px, py in P if math.hypot(px - q[0], py - q[1]) > own]
            # ゴールの外の物: 向かう棒 (aim) から、棒の輪 + N2_CLOSE_OWN より遠い点。壁の端を棒と見たときは、壁の続きがこれに入り、
            # ぶつかる前に止まる (2026-12-30 段階 2: 紙の壁の端へ寄り、4 cm まで近づいてぶつかり、40 秒そこで止まった。所有者の報告)
            else:
                other = [(float(px), float(py)) for px, py in P
                         if math.hypot(x + c * px - sn * py - aim[0], y + sn * px + c * py - aim[1]) > ring + own]
        except Exception:                                   # noqa: BLE001
            super().send(0.0, 0.0)                          # LiDAR を読めない: 止まって待つ (Codex の見直し: 物なしとして寄っていた)
            return
        fail = None
        near_o = close_blocker(other)
        if near_o is not None:
            fail = tr(f'ゴールの外の物が {near_o[1]}', f'something other than the goal is {near_o[2]}')
        elif t - R.get('close_t', t) > N2_CLOSE_T:
            fail = tr(f'{N2_CLOSE_T:.0f} 秒で寄れなかった', f'could not move in within {N2_CLOSE_T:.0f} s')
        if fail is not None:
            super().send(0.0, 0.0)
            if i is not None:
                for d in (-1, 0, 1):
                    R['failed'].add((i + d) % N2_RING_N)
            R['cur'], R['arrived'], R['len'], R['close_ok'] = None, False, {}, False
            self.log('Nav2', tr(f'G{k} の {(i or 0) * 360 // N2_RING_N}° の向きからは寄れません（{fail}）。その向きと両隣を除き、ほかの向きを調べます',
                              f'Cannot move in to G{k} from {(i or 0) * 360 // N2_RING_N}° ({fail}). Leaving out that direction and '
                              'its neighbours, and checking the others'))
            return
        err = nav_base.wrap(math.atan2(aim[1] - y, aim[0] - x) - yaw)
        if abs(err) > 0.15:
            if flow.turn_sweep_hits(self, err, flow.BASE_R.get(k, 0.064)):
                # 回ると車体の角が棒や土台に当たる: 先にまっすぐ下がる。後ろに物があれば、この向きをやめる (所有者 2027-01-02。
                # 今回の走行: G1 の棒の 20 cm 手前でその場で回り、角が土台に入った)
                behind = P[(P[:, 0] < 0) & (np.abs(P[:, 1]) < 0.09)] if len(P) else P
                if len(behind) and -behind[:, 0].max() < 0.13:
                    super().send(0.0, 0.0)
                    if i is not None:
                        for d_ in (-1, 0, 1):
                            R['failed'].add((i + d_) % N2_RING_N)
                    R['cur'], R['arrived'], R['len'], R['close_ok'] = None, False, {}, False
                    self.log('Nav2', tr(f'G{k} の向きへ回ると棒や土台に当たり、後ろにも物があるため、この向きからは寄りません',
                                      f'Turning to G{k} would hit the pole or its base and there is something behind: not moving in from this direction'))
                    return
                if not R.get('close_back_said'):
                    R['close_back_said'] = True
                    self.log('流れ', tr(f'G{k} の棒へ向き直すと車体の角が棒や土台に当たるため、先にまっすぐ下がります',
                                      f'Turning to the G{k} pole would hit it or its base with a corner: backing straight off first'))
                super().send(-0.06, 0.0)
                return
            super().send(0.0, max(-0.5, min(0.5, 1.5 * err)))
            return
        if self.n2_look_color(t, k, aim, near, R):
            return
        if near is None:                                    # 棒が見えない: 地図の距離では着いたとせず、進まない
            super().send(0.0, 0.0)                          # (Codex のレビュー 2026-12-31)
            return
        if near <= N2_CLOSE_GAP:
            R['close_ok'] = True
            super().send(0.0, 0.0)                          # 着いた: タッチの決まりにまかせる
            return
        super().send(0.06, max(-0.3, min(0.3, 1.0 * err)))  # 0.04 m/s ではタイヤが回らない (2026-12-31 実物)

    def drive(self, t, new_scan):
        """--mover nav2: plan with this program's own map (it still chooses the side to approach from, keeps away from
        candidate bases and tries narrow ways), and ask Nav2 to drive to the end of the plan. Within N2_NEAR of the target,
        this program drives itself (the touch and the last part to a place to look). When Nav2 cannot get there, the
        target counts as having no path for N2_FAIL_HOLD, so the rules choose another side or place."""
        if MOVER != 'nav2':
            return super().drive(t, new_scan)
        if self.gap_step(t):
            return                                          # 隙間をまっすぐ通っている
        tgt = self.target_o()
        x, y, _ = self.pose
        k = self.current()
        g = self.known(k) if k is not None else None
        if (g is not None and tgt is not None and tgt == g and self.view_pt is None and not self.hunting
                and k not in self.touched):
            return self.n2_ring(t, new_scan, k, g)
        if getattr(self, "ring", None) is not None:         # ほかの所へ行く間: 試した向きは覚えたまま、着いたことは忘れる
            self.ring.update(cur=None, arrived=False, len={}, asking=None, close_ok=False)
        if tgt is None or math.hypot(tgt[0] - x, tgt[1] - y) <= N2_NEAR:
            if self.n2_active():
                self.n2_cancel()
            return super().drive(t, new_scan)
        moved = getattr(self, '_n2_tgt', None) is None or math.hypot(tgt[0] - self._n2_tgt[0], tgt[1] - self._n2_tgt[1]) > 0.3
        if moved or t - self.last_plan >= gridmap.REPLAN or not self.path:
            self._n2_tgt = tgt
            self.last_plan = t
            path = self.plan()
            self.plans += 1
            self.log_plan(t, path)
            self.no_path = path is None
            self.path = path or []
            self.publish_path()
        if self.no_path and not self.gap_tried_near(tgt, t) and self.gap_start(tgt, t):
            self.n2_state = None                            # 先に隙間を探す: Nav2 は 39 cm の隙間をまれにしか抜けない (2026-12-30 段階 2:
            return                                          # 見て回る間、隙間の向こうの所へ Nav2 に頼み、50 秒着けずに時間を使った)
        if self.no_path:
            # このプログラムの地図 (5 cm の升目) で道がなくても、Nav2 の地図 (2.5 cm) で道があれば、そこへ Nav2 に頼む
            # (2026-12-30 段階 2: G2 の後、境目を 10 個近く「道がない」として 1 秒であきらめ、G3 を「ない」とした)
            a = self.n2_alt(tgt, t)
            if a != 'none':
                self.no_path = False
                self.path = [(x, y), tgt]
                if a == 'asking':
                    super().send(0.0, 0.0)
                    return
        if self.n2_state == 'failed' or self.no_path and not self.gap_tried_near(tgt, t):
            if self.gap_start(tgt, t):
                self.n2_state = None
                return
        if self.n2_state == 'failed':
            self.n2_state = None
            self.n2_fail_t, self.n2_fail_tgt = t, tgt
            self.note_failed_passage(tr('Nav2 が着けなかった', 'Nav2 could not get there'))
            self.log('Nav2', tr(f'Nav2 が {self.w(tgt)} の方へ着けませんでした。{N2_FAIL_HOLD:.0f} 秒、道がないものとして扱います',
                              f'Nav2 could not get towards {self.w(tgt)}. Treating it as having no path for {N2_FAIL_HOLD:.0f} s'))
        fail_here = (t - self.n2_fail_t < N2_FAIL_HOLD and self.n2_fail_tgt is not None
                     and math.hypot(tgt[0] - self.n2_fail_tgt[0], tgt[1] - self.n2_fail_tgt[1]) <= 0.3)
        if fail_here:
            self.no_path = True
        if self.no_path or not self.path:
            if self.n2_active():
                self.n2_cancel()
            super().send(0.0, 0.0)
            return
        end = self.path[-1]
        if self.n2_active():
            pr = getattr(self, '_n2_prog', None)
            if pr is None or math.hypot(x - pr[0], y - pr[1]) > 0.05 or abs(nav_base.wrap(self.pose[2] - pr[2])) > 0.3:
                self._n2_prog = (x, y, self.pose[2], t)
            elif t - pr[3] > N2_STALL:
                self._n2_prog = None
                self.n2_cancel()
                self.n2_state = 'failed'                    # 次の周りで「着けなかった」として扱う
                self.log('Nav2', tr(f'Nav2 が {N2_STALL:.0f} 秒動かないため、頼みを取り消します', f'Nav2 has not moved for {N2_STALL:.0f} s, so cancelling the request'))
                return
        else:
            self._n2_prog = None
        if not self.n2_active() or self.n2_goal is None or math.hypot(end[0] - self.n2_goal[0], end[1] - self.n2_goal[1]) > N2_RESEND:
            if self.n2_send(end) and (moved or self.n2_sent <= 3):
                self.log('Nav2', tr(f'Nav2 に {self.w(end)} への移動を頼みました（向かう先 {self.w(tgt)}）',
                                  f'Asked Nav2 to drive to {self.w(end)} (heading for {self.w(tgt)})'), echo=False)
        if hasattr(self, 'anchor'):
            self.anchor = (x, y, t)                         # Nav2 が動かしている間は、このプログラムの「動けない」の判断をしない

    # ---- gridmap の差し替え / gridmap hooks -------------------------------------------
    def target_o(self):
        if self.view_pt is not None:
            return self.view_pt
        if self.hunting and self.frontier is not None:
            return self.frontier
        if self.hunting and self.peek_pt is not None:
            return self.peek_pt
        k = self.current()
        g = self.known(k) if k else None
        if g is None and self.rc_pt is not None:
            return self.rc_pt
        if g is None and self.peek_pt is not None:
            return self.peek_pt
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
        sr = SEARCH_R_REAL if nav_base.REAL else SEARCH_R
        reach = np.where(valid, np.minimum(r, sr), 0.0)
        ox = x + nav_base.SCAN_X * math.cos(yaw)
        oy = y + nav_base.SCAN_X * math.sin(yaw)
        ca, sa = np.cos(a + yaw), np.sin(a + yaw)
        d = np.arange(0, sr + RES, RES * 0.8, dtype=np.float32)[None, :]
        m = d <= reach[:, None]
        ix = ((ox + d * ca[:, None])[m] + gridmap.SIZE) / RES
        iy = ((oy + d * sa[:, None])[m] + gridmap.SIZE) / RES
        ix, iy = ix.astype(int), iy.astype(int)
        ok = (ix >= 0) & (ix < N) & (iy >= 0) & (iy < N)
        self.searched[iy[ok], ix[ok]] = True
        if nav_base.REAL:                                   # 見た位置を記録する (見に行く所を選ぶのに使う。3.8.0)
            h = getattr(self, 'view_hist', None)
            if h is None:
                h = self.view_hist = []
            if not h or math.hypot(ox - h[-1][0], oy - h[-1][1]) >= VIEW_HIST_STEP:
                h.append((ox, oy))

    def pick_frontier(self):
        """Real robot, confidence mode: the place to go and look (plan_viewpoint) in place of the nearest frontier
        (3.8.0; 2026-12-29 real runs ch-ck: the frontier search took the far side of the low paper wall as already
        seen and never went round it, and went back and forth over the same place). Otherwise the frontier."""
        if not (nav_base.REAL and self.conf_on()) or self.pose is None:
            return super().pick_frontier()
        now = self.now()
        if self.frontier is not None and now - getattr(self, 'view_t', -1e9) < VIEW_EVERY:
            return self.frontier
        self.view_t = now
        wall = self.with_low(self.score >= OCC_TH)
        hist = [self.cell(h) for h in getattr(self, 'view_hist', ())]
        cov = getattr(self, 'view_cov', None)
        if cov is None or now - getattr(self, 'view_cov_t', -1e9) >= VIEW_COV_FULL:
            cov = covered_map(wall, hist, VIEW_COVER_R)      # 後から見つけた低い壁の裏も、見ていない所に戻す
            self.view_cov_t = now
        else:
            cov = cov | covered_map(wall, hist[getattr(self, 'view_cov_n', 0):], VIEW_COVER_R)
        self.view_cov, self.view_cov_n = cov, len(hist)
        origin = getattr(self, 'start_xy', None) or self.pose[:2]
        r = plan_viewpoint(wall, self.score, cov, self.pose[:2], origin, self.narrow_r(), self.failed,
                           keep=self.frontier)
        if r is None:
            return None
        p, gain, m = r
        if self.frontier is None or math.hypot(p[0] - self.frontier[0], p[1] - self.frontier[1]) > 0.3:
            self.log('探索', tr(f'見に行く所 {self.w(p)}: まだ近くから見ていない升目 {gain} 個が見える（道のり {m:.1f} m）',
                              f'Place to go and look {self.w(p)}: {gain} cells not yet seen from close by are visible '
                              f'from there ({m:.1f} m away)'))
        return p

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
        self.note_narrow_stall()

    def note_narrow_stall(self):
        """After the narrow way was tried for the current goal, count map rebuilds made while heading for the same
        place; at NARROW_STALL_GIVE_UP, give up that goal (give_up still tries other candidates first). With --known,
        note_stall does nothing, and a narrow gap in a fence always gives a path, so nothing else ends the attempt
        (3.8.0; 2026-12-29 Gazebo regression, fence 2 with known positions: pushed at the fence until 900 s)."""
        k = self.current()
        pos = self.known(k) if k is not None else None
        if k is None or k not in self.narrow or pos is None:
            return
        if not hasattr(self, 'narrow_stalls'):
            self.narrow_stalls = {}                        # ゴール -> (数えた場所, 回数)。場所が NEAR_FAIL_R より動いたら数え直す
        last = self.narrow_stalls.get(k)
        n = last[1] + 1 if last and math.hypot(pos[0] - last[0][0], pos[1] - last[0][1]) < NEAR_FAIL_R else 1
        self.narrow_stalls[k] = (pos, n)
        if n >= NARROW_STALL_GIVE_UP:
            # ここは走る途中 (地図の作り直し) から呼ばれる。あきらめると次のゴールがなくなることがあるため、次の一歩の始めに行う
            # (2026-12-29 Gazebo の回帰: ここで G2 を飛ばし、続きの走る処理が目指す点なしで落ちた)
            self.give_up_next = (k, tr(f'狭い道を試しても近づけず、地図を {n} 回作り直した',
                                       f'could not get near it with the narrow way either, after rebuilding the map {n} times'))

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

    def watch_depth(self, t):
        """Real robot: low obstacles in the depth image (3.8.0, the owner's request 2026-12-29). Points within
        DEPTH_OBS_R, higher than DEPTH_OBS_LO above the floor and lower than the laser are counted per map cell; a cell
        seen in DEPTH_OBS_HITS pictures in a row is drawn on the map (with_low), and fades when no longer seen. The
        polished floor gives depth only 0.20-0.25 m ahead, at 2.5-3.4 cm (checked on the real robot), below DEPTH_OBS_LO. The base of the goal now
        approached is not drawn (the robot must go next to it)."""
        if not nav_base.REAL or self.depth is None or self.cam_K is None or self.pose is None:
            return
        d, stamp = self.depth
        if stamp == getattr(self, 'dobs_stamp', None) or t - getattr(self, 'dobs_t', -1e9) < DEPTH_OBS_EVERY:
            return
        self.dobs_stamp, self.dobs_t = stamp, t
        if not hasattr(self, 'dobs'):
            self.dobs = {}
        fx, fy, cx, cy = self.cam_K
        fx, fy = fx * self.cam.get('focal_scale', 1.0), fy * self.cam.get('focal_scale', 1.0)
        sub = d[::DEPTH_OBS_STEP, ::DEPTH_OBS_STEP]
        vv, uu = np.mgrid[0:d.shape[0]:DEPTH_OBS_STEP, 0:d.shape[1]:DEPTH_OBS_STEP]
        up = self.cam['z'] - (vv - cy) * sub / fy
        top = nav_base.ROBOT.get('lidar_height', 0.143) - 0.01
        fwd = sub + self.cam['x']
        left = -(uu - cx) * sub / fx + self.cam.get('y', 0.0)
        m = (sub > 0) & (fwd <= DEPTH_OBS_R) & (up >= DEPTH_OBS_LO) & (up <= top)
        x, y, yaw = self.pose_at(stamp) if getattr(self, 'pose_hist', None) else self.pose
        cs, sn = math.cos(yaw), math.sin(yaw)
        ox = x + cs * fwd[m] - sn * left[m]
        oy = y + sn * fwd[m] + cs * left[m]
        goal = self.known(self.current()) if self.current() is not None else None
        if goal is not None and ox.size:
            keep = np.hypot(ox - goal[0], oy - goal[1]) >= getattr(self, 'BASE_R', self.MARKER_R) + 0.02
            ox, oy = ox[keep], oy[keep]
        hit = set()
        if ox.size:
            jx = ((ox + SIZE) / RES).astype(int)
            jy = ((oy + SIZE) / RES).astype(int)
            cells, cnt = np.unique(np.stack([jy, jx], 1), axis=0, return_counts=True)
            hit = {(int(a), int(b)) for (a, b), n in zip(cells, cnt) if n >= DEPTH_OBS_PX and 0 <= a < N and 0 <= b < N}
            # レーザーに写っている物 (壁・棒) の一部は書かない: 壁はもう地図にあり、棒の台は keep_out が避ける。
            # 書くと避ける範囲が二重に広がり、通れる所をふさぐ (2026-12-29 実機の走行 bj: 黒いダミーの台と段ボールの下を書き、
            # 走行 bi で 40 秒で通れた G1 への道がなくなった)
            kw = DEPTH_OBS_NEAR_WALL
            sc = getattr(self, 'score', None)
            wall = sc >= OCC_TH if sc is not None else None
            bases = [(o.x, o.y) for o in self.cands3]
            def lidar_seen(c):
                a, b = c
                if wall is not None and wall[max(0, a - kw):a + kw + 1, max(0, b - kw):b + kw + 1].any():
                    return True
                px, py = b * RES - SIZE + RES / 2, a * RES - SIZE + RES / 2
                return any(math.hypot(px - bx, py - by) <= MARKER_BASE_R + 0.03 for bx, by in bases)
            hit = {c for c in hit if not lidar_seen(c)}
        for c in hit:
            self.dobs[c] = min(DEPTH_OBS_HITS + 2, self.dobs.get(c, 0) + 1)
        for c in list(self.dobs):
            if c in hit:
                continue
            px, py = c[1] * RES - SIZE + RES / 2, c[0] * RES - SIZE + RES / 2
            dx, dy = px - x, py - y
            f = cs * dx + sn * dy
            if 0.0 < f <= DEPTH_OBS_R and abs(math.atan2(-sn * dx + cs * dy, f)) <= DEPTH_OBS_FOV:
                self.dobs[c] -= 1                          # 見える所なのに写らない: 減らす
                if self.dobs[c] <= 0:
                    del self.dobs[c]
        cells = {c for c, n in self.dobs.items() if n >= DEPTH_OBS_HITS}
        if not hasattr(self, 'depth_logged'):
            self.depth_logged = set()
        if cells != getattr(self, 'depth_cells', set()):
            new = len(cells - getattr(self, 'depth_cells', set()))
            self.depth_cells = cells
            if new and t - getattr(self, 'dobs_log_t', -1e9) > 5.0:
                self.dobs_log_t = t
                pos = tr('・', ', ').join(self.w((c[1] * RES - SIZE + RES / 2, c[0] * RES - SIZE + RES / 2))
                                          for c in sorted(cells - self.depth_logged)[:6])
                self.log('地図', tr(f'深度カメラで、レーザーより低い物を {new} 升見つけ、地図に書きました: {pos}',
                                  f'The depth camera found {new} cells of objects lower than the laser; drawn on the map: {pos}'))
                self.depth_logged = set(cells)

    def block_sources_more(self, px, py, r):
        """Also the depth-camera cells, the pole-candidate bases and the goals whose turn has not come (keep_out)."""
        out = []
        for jy, jx in getattr(self, 'depth_cells', ()):
            qx, qy = jx * RES - SIZE + RES / 2, jy * RES - SIZE + RES / 2
            d = math.hypot(qx - px, qy - py)
            if d <= r:
                out.append((tr('深度カメラの低い物', 'depth-camera low object'), (qx, qy), d))
                break
        turn = self.current()
        kr = self.later_keep_r(turn)
        for q in self.later_goals(turn):
            d = math.hypot(q[0] - px, q[1] - py)
            if d <= kr + RES:
                out.append((tr('順番がまだのゴールを避ける範囲', 'keep-out of a later goal'), q, d))
        if nav_base.REAL:
            rb = ROBOT_R + MARKER_BASE_R + (LOOSE_CLEAR if turn in self.loose_keep else BASE_CLEAR)
            for c in self.cands3:
                d = math.hypot(c.x - px, c.y - py)
                if d <= rb + RES:
                    out.append((tr('棒の候補の台を避ける範囲', 'keep-out of a pole-candidate base'), (c.x, c.y), d))
        return out

    def with_low(self, wall):
        """Also the low obstacles seen by the depth camera (watch_depth)."""
        wall = super().with_low(wall)
        for jy, jx in getattr(self, 'depth_cells', ()):
            wall[jy, jx] = True
        return wall

    def on_cam_info(self, msg):
        if msg.k[0] > 0:
            self.cam_K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def look_color(self, c, pts):
        """If the poles pts (odom) are all in the camera view, look at the middle strip of each pole and count the colour seen."""
        if not self.cam_on or self.cam_img is None or self.cam_K is None or self.pose is None:
            return
        if self.now() - self.cam_t > CAM_MAX_AGE:
            return
        if getattr(self, 'tf_age', 0.0) > flow.POSE_STALE:
            # 地図での位置が古い: 棒を写す所がずれ、棒の横の背景を測る (2026-12-31 g38: 位置が 1〜3 秒古い間に、白い G2 の
            # 枠が棒の横の暗い家具に乗り、白への近さ 0.03 と測って、確度が上がらず G2 を見つけられなかった)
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
        rr = None if getattr(self, 'scan', None) is None else np.asarray(self.scan.ranges, np.float32)
        if self.depth is not None and stamp is not None and abs(self.depth[1] - stamp) <= DEPTH_MAX_DT \
                and self.depth[0].shape[:2] == img.shape[:2]:
            dep = self.depth[0]
        cs, sn = math.cos(yaw), math.sin(yaw)
        names, boxes, near, diag = [], [], {}, []
        fmax = 0.0
        for px, py in pts:
            dx, dy = px - x, py - y
            fwd = cs * dx + sn * dy - self.cam['x']
            left = -sn * dx + cs * dy - self.cam.get('y', 0.0)
            if not CAM_NEAR <= fwd <= CAM_RANGE[1]:
                return                                     # 目印の全部が写っていない
            close = fwd < CAM_RANGE[0]                     # 近い: 深さを使わず、LiDAR の列だけで測る
            fmax = max(fmax, fwd)
            if self.hidden(dx * cs + dy * sn, -dx * sn + dy * cs):
                return                                     # 手前のものに隠れている: 色はそのものの色
            u = int(round(cx - fx * left / fwd))
            hw = max(1, int(fx * POLE_STRIP / fwd))
            v0 = max(0, int(cy + fy * (self.cam['z'] - POLE_BAND[1]) / fwd))
            v1 = min(h - 1, int(cy + fy * (self.cam['z'] - POLE_BAND[0]) / fwd))
            sl = max(POLE_SLIDE_PX, int(fx * POLE_SLIDE / fwd))
            if u - sl - hw < 0 or u + sl + hw >= w or v1 - v0 < 3:
                return
            if abs(u - cx) > CAM_EDGE * cx:
                return                                     # 画像の端: 写るはずの位置が棒からずれる (2026-12-31 実機: 右端の白い G2 の
                # 帯が棒の右 約 20 画素の暗い所に乗り、白への近さ 0.06 と測った)
            lr = self.scan_at(dx * cs + dy * sn, -dx * sn + dy * cs)    # いま LiDAR が棒の向きに測った距離 (無ければ None)
            if close and lr is None:
                return                                     # 近いときは、LiDAR で棒の列を決められなければ測らない
            if lr is not None and self.scan_width(dx * cs + dy * sn, -dx * sn + dy * cs, lr) > POLE_SCAN_W:
                return                                     # 棒の距離に当たったのは幅の広い面 (壁): 色は壁の色
            # 写るはずの位置のまわり (±sl) を見て、帯の幅で色がいちばんはっきりした所の色にする
            # (2026-12-27 実機: 走りながらだと、焦点距離を直した後も 1〜2° ずれて、棒の横を測ることがあった)
            area = img[v0:v1 + 1, u - sl - hw:u + sl + hw + 1].astype(np.float32) / 255.0
            if enc == 'bgr8':
                area = area[:, :, ::-1]
            rows, cols = area.shape[:2]
            ker = np.ones(2 * hw + 1) / (2 * hw + 1)
            use = np.ones((rows, cols), bool)
            if dep is not None and not close:
                # 深さで棒と背景を分ける: 棒の距離にある画素 (白などの棒)。無ければ、距離の出ない画素 (黒い棒は赤外線を返さない)。
                # 距離の違う背景は使わない (2026-12-27 実機: 白い棒の横の暗い背景を「黒」と測った)
                d = dep[v0:v1 + 1, u - sl - hw:u + sl + hw + 1]
                # 棒の距離は、深さの画像で決め直す: LiDAR から求めた距離に近い列のうち、いちばん手前の列の距離 (3.8.0)。
                # 走りながらだと LiDAR から求めた位置が数 cm〜十数 cm ずれ、棒の画素が照合から外れた (2026-12-28 実機の走行 h)
                ok = d > 0
                cnt = ok.sum(axis=0)
                med = np.array([np.median(d[ok[:, j], j]) if cnt[j] else 0.0 for j in range(d.shape[1])])
                near_cols = (cnt >= DEPTH_COL * d.shape[0]) & (np.abs(med - fwd) < DEPTH_SEARCH)
                d0 = float(med[near_cols].min()) if near_cols.any() else fwd
                at = np.abs(d - d0) < DEPTH_TOL                    # 深さはカメラから前への距離
                # 棒の距離の画素が縦に DEPTH_COL 以上ある列を棒の列とし、その列の、棒の距離の画素と距離の出ない画素を使う
                # (3.8.0)。深さの画像は床に近いほど写らず、白い棒も上の方しか距離が出ない。前は「棒の距離の画素が帯の
                # 半分未満なら、距離の出ない画素だけ」としたため、白い棒を外して横の暗い所を測った (2026-12-28 実機)。
                # 棒の列が無ければ、黒い棒として、距離の出ない画素を使う
                col = at.mean(axis=0) >= DEPTH_COL
                # 深さの面が、いま LiDAR が棒の向きに測った距離よりはっきり遠ければ、棒の後ろの壁や箱 (3.8.0)。
                # 白い紙を巻いた棒は深さが出ず、後ろ 0.2 m の箱を棒の距離とし、箱の列を測った (2026-12-28 実機の走行 ab)。
                # 棒のあいだに見える箱は細い帯になるため、幅では分けられない。LiDAR には白い棒も写る
                if col.any() and lr is not None and d0 > fwd + (lr - math.hypot(fwd + self.cam['x'] - nav_base.SCAN_X, left)) + DEPTH_BEHIND:
                    col[:] = False
                use = ((at | (d <= 0)) & col[None, :]) if col.any() else (d <= 0)
                if CAM_DEBUG:
                    diag.append({'fwd': fwd, 'd0': d0, 'lidar': -1.0 if lr is None else lr, 'x0': u - sl - hw,
                                 'cols': np.flatnonzero(col) + u - sl - hw,
                                 'near_cols': np.flatnonzero(near_cols) + u - sl - hw, 'med': med})
            okcol = np.convolve(use.mean(axis=0), ker, mode='valid')     # 帯の位置ごとの、使える画素の割合
            if lr is not None:
                # 帯は、LiDAR が棒の距離に当たっている向きの列だけに置く (3.8.0)。黒い棒も、その後ろの遠い壁も深さが出ず、
                # 帯が黒い G3 の棒のあいだの白い壁に乗って「白」と測った (2026-12-28 実機の走行 ae)
                sc = self.scan
                xs = u - sl + np.arange(len(okcol))
                ang = np.arctan2((cx - xs) * fwd / fx + self.cam.get('y', 0.0), fwd + self.cam['x'] - nav_base.SCAN_X)
                idx = np.round((ang - sc.angle_min) / sc.angle_increment).astype(int)
                hit = np.zeros(len(xs), bool)
                for o in (-1, 0, 1):
                    r_ = rr[(idx + o) % len(rr)]
                    hit |= np.isfinite(r_) & (np.abs(r_ - lr) < (NEAR_TOL if close else DEPTH_TOL))
                if not hit.any():
                    return
                okcol = np.where(hit, okcol, 0.0)
            # 色の名前は決まった順に回す (3.8.0。set の順は起動ごとに変わり、白と黒が同じだけ当てはまったとき、
            # 結果が起動ごとに変わった: 試験 8-32 が、通ったり落ちたりした)
            cnames = list(dict.fromkeys(markers.GOAL_COLORS[k] for k in GOALS))
            fit = {}                                                     # 色ごとの、当てはまる割合のいちばん高い所と列
            for name in cnames:
                m = color_mask(name, area.reshape(-1, 3)).reshape(rows, cols) & use
                share = np.convolve(m.sum(axis=0) / rows, ker, mode='valid') / np.maximum(okcol, 1e-6)
                share[okcol < 0.5] = 0.0                                 # 帯の半分以上が棒の画素の所だけ
                i = int(np.argmax(share))
                fit[name] = (float(share[i]), u - sl + i)
            # 帯の位置: どれかのゴールの色が当てはまる割合のいちばん高い所 (同じなら、棒が見えるはずの所に近い方)。当てはまる
            # 所がなければ、棒が見えるはずの所。色の近さは、すべての色をこの 1 つの位置で測る。まわりとは比べない (2026-12-31
            # 所有者: まわりより目立つ度合いでは、白い壁の前の白い棒・黒い物の前の黒い棒を測れない。実機の走行で、白い紙の壁の
            # 前の白い G1 が目立ち具合 0.05 になり、G1 に決められなかった)。色ごとに帯を動かすと、棒の横の背景を測ってしまう
            top_f = max(f for f, _ in fit.values())
            bad = np.flatnonzero(okcol < 0.5)
            inner = [int(np.abs(bad - i).min()) if len(bad) else len(okcol) for i in range(len(okcol))]   # 棒の列の端からの距離
            best = (min((n for n in cnames if fit[n][0] >= top_f - FIT_TIE),
                        key=lambda n: (-inner[fit[n][1] - (u - sl)], abs(fit[n][1] - u))) if top_f > 0 else None)
            if best is not None:
                best_f, best_u = fit[best]
            else:                                                        # どの色も当てはまらない: 棒の列のいちばん内側
                best_f, best_u = 0.0, u - sl + max(range(len(okcol)), key=lambda i: (inner[i], -abs(i - sl)))
            i_at = best_u - (u - sl)
            for name in cnames:
                q = (color_near(name, area.reshape(-1, 3)).reshape(rows, cols) * use).sum(axis=0) / rows
                q = np.convolve(q, ker, mode='valid') / np.maximum(okcol, 1e-6)
                qa = float(np.clip(q[i_at], 0.0, 1.0)) if 0 <= i_at < len(q) and okcol[i_at] >= 0.5 else 0.0
                near[name] = near.get(name, 0.0) + qa / len(pts)
            names.append(best if best_f >= COLOR_PIX else None)
            boxes.append((best_u - hw, v0, best_u + hw, v1, best, best_f, u - sl - hw, u + sl + hw))
        if fmax > COLOR_NEAR_D and getattr(c, 'near_looks', 0) >= COLOR_LOOKS:
            return                                     # 近くで十分に測った色を、遠くから測った色で変えない (2026-12-31 所有者:
            # 近くで上がった G2 の確度を、遠くで下げるのはおかしい。今回の走行: 0.7 m で白 0.38 の G2 が、1.3〜1.8 m から測って 0.13 に下がった)
        if fmax <= COLOR_NEAR_D:
            c.near_looks = getattr(c, 'near_looks', 0) + 1
        c.looks += 1
        for name, q in near.items():
            c.near_sum[name] = c.near_sum.get(name, 0.0) + q
        if CAM_DEBUG:
            self.save_look(img, enc, c, boxes, dep, diag)
        top = max(set(names), key=names.count)
        if top is not None and names.count(top) * 2 > len(names):
            c.seen_col[top] = c.seen_col.get(top, 0) + 1

    def dump_candidates(self):
        """At the end, write every candidate to the log file only (not the terminal): position, sightings per pole
        count, the goal it was taken as, camera views and colour closeness. To find out afterwards why a marker was
        missed or mistaken (3.8.0; 2026-12-28 real robot: the real G2 was first logged only after the wrong G2 was touched)."""
        if KNOWN:
            return
        for i, c in enumerate(self.cands3, 1):
            kind = ('-' if c.kind is None else tr('別の目印の一部', 'part of another marker') if c.kind == -1 else f'G{c.kind}')
            if id(c) in self.rejected:
                kind += tr('（使わないと決めた）', ' (rejected)')
            near = ', '.join(f'{n} {c.near_sum[n] / c.looks:.2f}' for n in sorted(c.near_sum)) if c.looks else '-'
            self.log('候補', tr(f'一覧 {i}: {self.w((c.x, c.y))}、本数ごとの見えた回数 {c.counts()}、ゴール {kind}、'
                     f'カメラで見た回数 {c.looks}、色の近さ {near}',
                     f'list {i}: {self.w((c.x, c.y))}, sightings per pole count {c.counts()}, goal {kind}, '
                     f'camera views {c.looks}, colour closeness {near}'), echo=False)

    def glance(self, k, t):
        """While searching for G{k}: when a candidate seen as k poles whose colour the camera has not measured comes within
        GLANCE_R, stop, turn to it and measure its colour once (3.8.0, the owner's remark 2026-12-30: the robot passed
        0.3 m from the real G1, which was taken as a wall end, and drove away without looking). (Since 2027-01-02 the colour no longer
        lifts a wall-end doubt: walls and poles are told apart by the LiDAR.) Black goals are skipped: the colour does not tell them from furniture legs."""
        if KNOWN or not nav_base.REAL or not self.cam_on or self.pose is None or markers.GOAL_COLORS[k] == 'black':
            self.gl_state = None   # 実物だけ (Gazebo の走り方は変えない)
            return False
        x, y, yaw = self.pose
        if not hasattr(self, 'gl_done'):
            self.gl_state, self.gl_done = None, set()
        if self.gl_state is None:
            near = [c for c in self.cands3 if id(c) not in self.rejected and c.top() == k and c.n.get(k, 0) >= GLANCE_MIN_N
                    and self.color_score(c, k) is None and (k, id(c)) not in self.gl_done
                    and GLANCE_NEAR <= math.hypot(c.x - x, c.y - y) <= GLANCE_R]   # 0.4〜0.5 m も見る (2026-12-30 段階 2: 本物の G1 が
                                                            # 0.4〜0.5 m に 50 秒あったが、0.5 m より近いとして色を測らず、G1 と決めるまで 150 秒かかった)
            if not near or sum(1 for kk, _ in self.gl_done if kk == k) >= GLANCE_N_MAX:
                return False
            c = min(near, key=lambda o: math.hypot(o.x - x, o.y - y))
            self.gl_done.add((k, id(c)))
            self.gl_state = [c, t, None]
            self.log('確認', tr(f'色を測っていない G{k} の候補 {self.w((c.x, c.y))} が {math.hypot(c.x - x, c.y - y):.1f} m にあるため、その場で向いて色を測ります',
                     f'A G{k} candidate whose colour is not measured is {math.hypot(c.x - x, c.y - y):.1f} m away at '
                     f'{self.w((c.x, c.y))}, so turning to it to measure the colour'))
        c, since, held = self.gl_state
        q = self.color_score(c, k)
        if q is not None or id(c) in self.rejected or t - since > SURVEY_MAX or held is not None and t - held > SURVEY_HOLD:
            self.gl_state = None
            self.path = []
            self.log('確認', tr(f'候補 {self.w((c.x, c.y))} の色: ' + ('測れませんでした' if q is None else f'{markers.COLOR_JA[markers.GOAL_COLORS[k]]}への近さ {q:.2f}'),
                     f'Colour of the candidate at {self.w((c.x, c.y))}: ' + ('could not be measured' if q is None
                     else f'closeness to {markers.GOAL_COLORS[k]} {q:.2f}')))
            return False
        if hasattr(self, 'anchor'):
            self.anchor = (x, y, t)                         # 止まって見ている間は「動けない」と数えない
        err = nav_base.wrap(math.atan2(c.y - y, c.x - x) - yaw)
        if abs(err) > 0.12 and held is None:
            self.send(0.0, max(-0.6, min(0.6, 1.5 * err)))
            return True
        if (held is None and math.hypot(c.x - x, c.y - y) < CAM_NEAR + 0.05 and t - since < SURVEY_MAX
                and not nav_base.rear_blocked(self)):
            self.send(-LOOK_BACK_V, 0.0)                    # 近すぎてカメラで色を測れない: 向いたまま下がる
            return True
        if held is None:
            self.gl_state[2] = t
        self.send(0.0, 0.0)                                 # 止まって見る (回っている間は色を数えない)
        return True

    def survey(self, k, t):
        """Before going to touch G{k}: turn on the spot to look with the camera at the other candidates with k poles that
        have not been colour-checked (within the camera range), one by one, whatever the colour of the candidate taken as G{k}. classify() then switches to a clearly closer colour. True while doing so.
        (3.8.0, the owner's approval 2026-12-28: the real G1, seen 225 times as one pole, was never in the camera
        view, and a dark object under a shelf was touched as G1.)"""
        c = self.by_kind.get(k)
        if KNOWN or not self.cam_on or c is None or self.pose is None:
            return False
        spent = self.sv_used.get(k, 0.0) >= SURVEY_GOAL_MAX
        # 確度で決めるとき: 見回りの時間を使い切っても、決めた候補そのものは一度向いて見る (走行 ca: 本物の G1 を 0.5 m から
        # 30 秒見られる所にいたが、見回りの時間を黒いダミーなどに使い切っていて向かず、色を測らないまま「近づけない」と外した)
        own = spent and self.conf_on()
        if (self.color_sure(c, k) or self.strong(c, k) or spent and not own
                or self.conf_on() and markers.GOAL_COLORS[k] == 'black'):   # 黒は色で見分けにくい (走行 bz: 18 秒使った)
            self.sv_queue = None                            # 十分に確かな候補 / 見回りの時間を使い切った: タッチしに行く
            return False
        if self.sv_queue is None:
            # 決めた候補の色によらず、カメラでまだ色を測れていない同じ本数の候補は、タッチの前にすべて見る (3.8.0、所有者の
            # 判断 2026-12-28。実機の走行 q: 椅子のキャスターと影が黒への近さ 0.82 で「黒」と確かめられ、本物の黒い G1 を 1 回しか見なかった)
            # 見る候補は、そのたびに選び直す (後から見つかった候補も見る)。一度見に行った候補は、もう見に行かない
            # (実機の走行 h、2026-12-28: G1 と決めた 0.5 s には本物の G1 がまだ候補でなく、3.8 s に候補になったが、見に行かなかった)
            x, y, _ = self.pose
            # 決めた候補そのものも、色を測れていなければ見る (3.8.0。実機の走行 v: 色を一度も測らずに白い 1 本の棒を黒い G1 としてタッチした)。
            # ほかの候補は、その本数に SURVEY_MIN_N 回以上見えたものだけ
            # 壁のそばの候補 (まわりの輪の調べを通らない) は、色を見に行かない: 色では候補に戻さない (所有者 2027-01-02。
            # 壁とゴールの棒は LiDAR で見分ける。ゴールは壁から 20 cm 以上離して置く)
            side = []
            q = [o for o in ([c] if own else [c] + [a for a in self.alternatives(k, c) if a.n.get(k, 0) >= SURVEY_MIN_N] + side)
                 if self.color_score(o, k) is None and (k, id(o)) not in self.sv_done
                 and CAM_NEAR + 0.1 <= math.hypot(o.x - x, o.y - y) <= CAM_RANGE[1]]
            if not q:
                return False
            for o in q:                                     # 見に行った回数を数え、上限で済みにする
                n = self.sv_tries.get((k, id(o)), 0) + 1
                self.sv_tries[(k, id(o))] = n
                if n >= SURVEY_TRIES:
                    self.sv_done.add((k, id(o)))
            q.sort(key=lambda o: math.hypot(o.x - x, o.y - y))
            if c in q:                                      # 決めた候補を先に、ほかは近い順に、合わせて SURVEY_N_MAX 個まで
                q.remove(c)
                q.insert(0, c)
            q = q[:SURVEY_N_MAX]
            self.sv_queue, self.sv_since, self.sv_held = q, t, None
            self.log('確認', tr(f'G{k} とした候補 {self.w((c.x, c.y))} はカメラで{markers.COLOR_JA[markers.GOAL_COLORS[k]]}と確かめられていないため、'
                     f'タッチの前に、カメラでまだ色を測れていない同じ本数の候補 {len(q)} 個' + ('（この候補を含む）' if c in q else '') + 'を、その場で向いて見ます',
                     f'The candidate taken as G{k} at {self.w((c.x, c.y))} has not been confirmed {markers.GOAL_COLORS[k]} by the camera, '
                     f'so before touching, the robot turns on the spot to look at {len(q)} candidate{"s" if len(q) != 1 else ""} '
                     f'with the same number of poles whose colour the camera has not yet measured' + (' (including this one)' if c in q else '')))
        while self.sv_queue:
            o = self.sv_queue[0]
            if self.color_score(o, k) is not None or id(o) in self.rejected or t - self.sv_since > SURVEY_MAX:
                self.sv_queue.pop(0)                        # 色を測れた / 使えない / 時間切れ: 次へ
                self.sv_since, self.sv_held = t, None
                continue
            x, y, yaw = self.pose
            err = nav_base.wrap(math.atan2(o.y - y, o.x - x) - yaw)
            if hasattr(self, 'anchor'):
                # 自分で止まって見ている間は、「動けない」と数えない (2026-12-28 実機の走行 j: 見回りの時間で
                # 「45 秒で 0.5 m 動けない」となって地図を作り直し、数え終えた本物の G2 を「近づけない」として外した)
                self.anchor = (x, y, t)
            if self.sv_last is not None and 0.0 < t - self.sv_last < 1.0:
                self.sv_used[k] = self.sv_used.get(k, 0.0) + (t - self.sv_last)
            self.sv_last = t
            if abs(err) > 0.12 and self.sv_held is None:
                self.send(0.0, max(-0.6, min(0.6, 1.5 * err)))
                return True
            if self.sv_held is None:
                self.sv_held = t
            if t - self.sv_held > SURVEY_HOLD:
                self.sv_queue.pop(0)
                self.sv_since, self.sv_held = t, None
                continue
            self.send(0.0, 0.0)                             # 止まって見る (回っている間は色を数えない)
            return True
        self.sv_queue = None
        cur = self.by_kind.get(k)
        self.log('確認', tr(f'ほかの候補の色を見終えました。G{k} は {self.w((cur.x, cur.y))}' if cur else f'ほかの候補の色を見終えました',
                 f'Finished looking at the colours of the other candidates. G{k} is at {self.w((cur.x, cur.y))}' if cur
                 else 'Finished looking at the colours of the other candidates'))
        self.path = []
        return False

    def sweeping(self, k, t):
        """Real robot with --mover nav2, positions not given: for the first SWEEP_T s, look round the whole area first
        and only record the candidates, then touch G1, G2, G3 in order (3.8.0, the owner's approval 2026-12-30: in 14 runs
        the robot went for a nearby look-alike, such as a wall end or a box corner, as soon as it saw one, and ran out of
        time before looking beyond the gap between the walls). True while looking round."""
        if KNOWN or not nav_base.REAL or MOVER != 'nav2' or getattr(self, 'sweep_done', False):
            return False
        el = self.el()
        if el < SWEEP_T and not self.explored_all:
            if not getattr(self, 'sweep_on', False):
                self.sweep_on = True
                self.log('探索', tr(f'まず {SWEEP_T:.0f} 秒まで、ゴールに近づかずに全体を見て回り、候補を記録します',
                                  f'First looking round the whole area for up to {SWEEP_T:.0f} s without going near the goals, '
                                  'recording the candidates'))
            self.hunting = True                             # 行き先は見ていない所 (target_o)
            return True
        self.sweep_done = True
        self.hunting = False
        for kk in GOALS:
            self.hunt_used[kk] = HUNT_MAX                  # 見て回った後は、タッチの前に探しに戻らない
        self.frontier = None
        self.path = []
        if self.n2_active():
            self.n2_cancel()
        self.classify()
        self.log('探索', tr(f'見て回るのを終えました（{el:.0f} 秒、' + ('全域を見た' if self.explored_all else '時間') + '）。'
                          f'G1 から順にタッチしに行きます',
                          f'Finished looking round ({el:.0f} s, ' + ('whole area seen' if self.explored_all else 'time') + '). '
                          'Going to touch the goals from G1'))
        return False

    def hunt(self, k, t):
        """True while, before touching G{k}, the robot goes on searching unexplored space because no candidate with k
        poles looks like the goal colour (3.8.0, the owner's decision 2026-12-28: in run ae the real white G1 was seen only
        4 times, behind a wall, and a candidate that only seemed white was touched). At most HUNT_MAX s per goal; it stops
        as soon as a candidate looks like the colour, a new candidate is seen often enough to be looked at, or the whole
        area has been searched."""
        c = self.by_kind.get(k)
        near = (c is not None and self.pose is not None
                and math.hypot(c.x - self.pose[0], c.y - self.pose[1]) <= HUNT_NEAR)
        if near and nav_base.REAL and MOVER == 'nav2' and not KNOWN:
            # 実機・Nav2: 色を測れていない候補や、まわりの向きから Nav2 で近づけなかった候補のそばでは、探すのをやめない
            # (2026-12-30 段階 2: 青い箱の角・紙の壁の端を G1 の候補とし、そのそばで探索をやめて、近づけない点を 48 回試した。
            # 壁と壁の間の向こうを見に行かず、本物の G1 を見つけられなかった。所有者の承認「進めて」)
            R = getattr(self, 'ring', None)
            if self.color_score(c, k) is None or R is not None and R['k'] == k and R['failed']:
                near = False
        stop = (KNOWN or not self.cam_on or NAV != 'gridmap' or c is None or self.explored_all or self.strong(c, k)
                # 確度で決めるとき: ゴールのすぐそばまで来たら探しに戻らない。黒は影や家具の脚と見分けにくく、色を確かめる
                # ために探し回らない (走行 bz: G3 のすぐそばで地図を作り直し、色を確かめるための探索に戻って時間切れ)
                or self.conf_on() and (near or markers.GOAL_COLORS[k] == 'black')
                or self.hunt_used.get(k, 0.0) >= HUNT_MAX
                or any(self.color_sure(o, k) for o in [c] + self.alternatives(k, c))
                or any(o.n.get(k, 0) >= SURVEY_MIN_N and self.color_score(o, k) is None and (k, id(o)) not in self.sv_done
                       and self.pose is not None
                       and CAM_NEAR + 0.1 <= math.hypot(o.x - self.pose[0], o.y - self.pose[1]) <= CAM_RANGE[1]
                       for o in self.alternatives(k, c)))
        if stop:
            if self.hunting:
                self.log('確認', tr(f'見ていない所を探すのをやめ、G{k} へ向かいます', f'Stopping the search of unexplored space and heading for G{k}'))
                self.path = []
                if self.peek_pt is not None:
                    self.end_peek()
            self.hunting = False
            return False
        if not self.hunting:
            used = self.hunt_used.get(k, 0.0)
            self.log('確認', tr(f'G{k} の候補は、どれもカメラで{markers.COLOR_JA[markers.GOAL_COLORS[k]]}と確かめられないため、タッチの前に、'
                     f'見ていない所をあと {HUNT_MAX - used:.0f} 秒まで探します',
                     f'None of the candidates for G{k} was confirmed {markers.GOAL_COLORS[k]} by the camera, so before touching, '
                     f'the robot searches unexplored space for up to {HUNT_MAX - used:.0f} s more'))
            self.path = []
        if self.hunt_last is not None and 0.0 < t - self.hunt_last < 1.0:
            self.hunt_used[k] = self.hunt_used.get(k, 0.0) + (t - self.hunt_last)
        self.hunt_last = t
        self.hunting = True
        return True

    def touch_photo(self, k):
        """Save the latest camera picture next to the log when G{k} is touched (3.8.0, the owner's request), so that
        a person can check afterwards what the robot touched. Returns the file name, or None."""
        if not self.cam_on or self.cam_img is None:
            return None
        base = getattr(self.log, 'path', '')
        if not base.endswith('.log'):
            return None
        try:
            import cv2
        except ImportError:
            return None
        img, enc = self.cam_img
        out = (img if enc == 'bgr8' else img[:, :, ::-1]).copy()   # 写しに描く: 元の画像は色を測るのに使う (3.8.0)
        cv2.putText(out, f'G{k} touch {self.el():.1f} s', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        path = f'{base[:-4]}_G{k}_touch_{self.el():05.1f}s.jpg'
        try:
            cv2.imwrite(path, out)
        except Exception:
            return None
        return os.path.basename(path)

    def save_look(self, img, enc, c, boxes, dep=None, diag=()):
        """--camera-debug: save the picture of one look, with the measured strips and the colour found.
        Also saves the depth image and, per pole, the distances and the columns taken as the pole (green line),
        in a .npz of the same name (3.8.0; to find why a white pole was measured beside it)."""
        n = getattr(self, '_debug_n', 0)
        if n >= CAM_DEBUG_MAX:
            return
        self._debug_n = n + 1
        try:
            import cv2
        except ImportError:
            return
        out = (img if enc == 'bgr8' else img[:, :, ::-1]).copy()   # 写しに描く: 元の画像は色を測るのに使う (3.8.0)
        for x0, y0, x1, y1, best, f, a0, a1 in boxes:
            cv2.rectangle(out, (a0, y0), (a1, y1), (0, 200, 255), 1)          # 探した範囲 / searched
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 0, 255), 1)            # 色を決めた帯 / strip used
            cv2.putText(out, f'{best or "-"} {f:.2f}', (max(0, x0 - 20), max(10, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        for (x0, y0, x1, y1, *_), dg in zip(boxes, diag):
            for xc in dg['cols']:
                cv2.line(out, (int(xc), max(0, y0 - 2)), (int(xc), max(0, y0 - 2)), (0, 255, 0), 2)   # 棒と見た列 / pole columns
        os.makedirs(CAM_DEBUG, exist_ok=True)
        num = self.cands3.index(c) + 1 if c in self.cands3 else 0
        base = os.path.join(CAM_DEBUG, f'{self.el():07.1f}s_cand{num:03d}_{c.top() or 0}_at{c.x:+.2f}{c.y:+.2f}')
        cv2.imwrite(base + '.jpg', out)
        if dep is not None:
            extra = {f'p{i}_{k}': np.asarray(v) for i, dg in enumerate(diag) for k, v in dg.items()}
            np.savez_compressed(base + '.npz', depth_mm=np.clip(dep * 1000.0, 0, 65535).astype(np.uint16), **extra)

    def scan_at(self, rx, ry):
        """The nearest latest-scan range near the pole at (rx, ry) (robot frame), within DEPTH_SEARCH of its distance
        and HIDE_HALF either side of its direction, or None (3.8.0)."""
        s = getattr(self, 'scan', None)
        if s is None:
            return None
        lx = rx - nav_base.SCAN_X
        d = math.hypot(lx, ry)
        if d < 1e-3:
            return None
        a0 = math.atan2(ry, lx)
        half = math.atan2(HIDE_HALF, d)
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        diff = np.abs((a - a0 + math.pi) % (2 * math.pi) - math.pi)
        m = (diff <= half) & np.isfinite(r) & (r > s.range_min) & (np.abs(r - d) < DEPTH_SEARCH)
        return float(r[m].min()) if m.any() else None

    def scan_width(self, rx, ry, lr):
        """Width [m] of the surface the latest scan sees at range lr in the direction of (rx, ry) (robot frame):
        the neighbouring rays whose ranges change by less than POLE_SCAN_STEP from ray to ray. A pole is narrow,
        a wall is wide (owner 2027-01-02)."""
        s = getattr(self, 'scan', None)
        if s is None:
            return 0.0
        r = np.asarray(s.ranges, np.float32)
        n = len(r)
        a0 = math.atan2(ry, rx - nav_base.SCAN_X)
        half = math.atan2(HIDE_HALF, max(lr, 1e-3))
        a = s.angle_min + np.arange(n) * s.angle_increment
        diff = np.abs((a - a0 + math.pi) % (2 * math.pi) - math.pi)
        m = (diff <= half) & np.isfinite(r) & (np.abs(r - lr) < POLE_SCAN_STEP)
        if not m.any():
            return 0.0
        i0 = int(np.flatnonzero(m)[np.argmin(diff[m])])
        k = 1
        for step in (1, -1):
            i = i0
            while k < n:
                j = (i + step) % n
                if not (np.isfinite(r[j]) and abs(float(r[j]) - float(r[i])) < POLE_SCAN_STEP):
                    break
                i, k = j, k + 1
        return (k - 1) * s.angle_increment * lr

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
        """'ok' / 'unknown': whether candidate c clearly looked like the colour of G{k} in the camera.
        A candidate is never dropped or put off for its colour (3.8.0, the owner's view: in a dark room colours
        fade): the colour only orders several candidates of one goal."""
        if not self.cam_on or c.looks < COLOR_LOOKS:
            return 'unknown'
        return 'ok' if c.seen_col.get(markers.GOAL_COLORS[k], 0) >= COLOR_OK * c.looks else 'unknown'

    def much_more_seen(self, c, other, k):
        """True if c was seen as k poles at least DOMINANT_N times and DOMINANT_RATIO times as often as other (3.8.0)."""
        n = c.n.get(k, 0)
        return n >= DOMINANT_N and n >= DOMINANT_RATIO * other.n.get(k, 0)

    def wrong_color_at_touch(self, k, goal):
        """Just before touching G{k}: the candidate clearly does not have the goal colour, and another candidate of
        G{k} may (not colour-checked yet, or clearly closer). Then it is not touched: it is put aside like a candidate
        dropped for its colour, and the next one is tried (3.8.0. 2026-12-29 real run bh: the white G1 was touched on
        a black pole that looked white in 0 of 7 views, while the real white G1 stood 0.2 m away; the redo of G1 and G2
        used the time left for G3). With no other candidate it is still touched (a dark room fades colours).
        The colour is measured again in the picture taken now, facing the goal from close by; only if that also
        clearly differs (3.8.0, real run bi: the average of earlier, far and oblique looks gave the real white G2
        closeness 0.01, and it was not touched). If the picture now gives no measurement, it is touched."""
        c = self.by_kind.get(k)
        if c is None or k in self.touched:
            return False
        col = markers.GOAL_COLORS[k]
        pts = []
        if getattr(self, 'scan', None) is not None:
            pts = [p for p in self.live_poles() if math.hypot(p[0] - goal[0], p[1] - goal[1]) <= FINAL_MATCH]
        l0, s0 = c.looks, c.near_sum.get(col, 0.0)
        q_before = self.color_score(c, k)
        self.look_color(c, pts or [goal])
        if self.conf_on() and col != 'black':
            # 確度で決めるとき: いま測れた色、測れなければそれまでに測った色が、はっきり違えばタッチしない。ほかの候補が
            # なくても (確度が CONF_NONE を下回れば「ない」になる。走行 bw・bx: 白に 3 回中 0 回の黒いダミーにタッチした)
            q = (c.near_sum.get(col, 0.0) - s0) / (c.looks - l0) if c.looks > l0 else q_before
            if self.color_never(c, k):
                q = min(q if q is not None else 0.0, 0.0)  # 何度も見て一度もゴールの色に見えなかった (走行 ck)
            if q is None or q >= COLOR_MARGIN:
                return False
            if not hasattr(self, 'color_out'):
                self.color_out = {}
            self.color_out.setdefault(k, set()).add(id(c))
            self.pen_add(c, k, CONF_COLOR_OUT)
            c.kind = None
            self.drop_kind(c, k, f'タッチの直前に、{markers.COLOR_JA[col]}への近さが {q:.2f} と、はっきり違いました。タッチせず、'
                           f'確度を {self.conf(c, k):.2f} に下げます',
                           f'clearly did not look {col} just before the touch (closeness {q:.2f}). It is not touched, and its '
                           f'confidence is lowered to {self.conf(c, k):.2f}')
            self.classify()
            return True
        if c.looks == l0:
            return False                                   # いまの画像で測れない: タッチする
        q = (c.near_sum.get(col, 0.0) - s0) / (c.looks - l0)
        if q >= COLOR_MARGIN:
            return False                                   # 近くで向いて見ると、ゴールの色に近い
        if not hasattr(self, 'color_out'):
            self.color_out = {}
        out = self.color_out.setdefault(k, set())
        def better(o):
            qo = self.color_score(o, k)
            return qo is None or qo >= q + COLOR_MARGIN
        others = [o for o in self.cands3 if o is not c and id(o) not in self.rejected and id(o) not in out
                  and o.top() == k and o.n.get(k, 0) >= LAST_RESORT_N and better(o)]
        if not others:
            return False
        out.add(id(c))
        if self.conf_on():                                 # 確度も下げる: 同じ候補をすぐまた選ばない (走行 by と同じ形)
            self.pen_add(c, k, CONF_COLOR_OUT)
        c.kind = None
        self.drop_kind(c, k, f'タッチの直前に、{markers.COLOR_JA[col]}への近さが {q:.2f} と、はっきり違いました。'
                       f'ほかに G{k} になりうる候補が {len(others)} 個あるため、タッチせずにそちらを先に試します',
                       f'clearly did not look {col} just before the touch (closeness {q:.2f}). There are {len(others)} other '
                       f'possible candidates for G{k}, so it is not touched and those are tried first')
        self.classify()
        if self.by_kind.get(k) is None:
            self.last_resort(k)
        return True

    def color_sure(self, c, k):
        """True if candidate c looked the colour of G{k} and is close enough to it (SURVEY_ENOUGH): sure enough to touch
        without looking at the other candidates (3.8.0, the owner's request 2026-12-28)."""
        q = self.color_score(c, k)
        return self.color_state(c, k) == 'ok' and q is not None and q >= SURVEY_ENOUGH

    def color_score(self, c, k):
        """Average closeness (0..1) of candidate c to the colour of G{k}, or None if not seen often enough."""
        if not self.cam_on or c.looks < COLOR_LOOKS:
            return None
        return c.near_sum.get(markers.GOAL_COLORS[k], 0.0) / c.looks

    def color_never(self, c, k):
        """True if the camera looked at c COLOR_NEVER_LOOKS times or more and it looked the colour of G{k} (not black) in
        less than COLOR_NEVER_SHARE of them: clearly not that colour, whatever the closeness says (2026-12-29 real run ck:
        a white cloth on an appliance looked white in 0 of 272 views, closeness 0.17, and was touched as G2 at 59%)."""
        name = markers.GOAL_COLORS[k]
        if name == 'black' or not self.cam_on or c.looks < COLOR_NEVER_LOOKS:
            return False
        return c.seen_col.get(name, 0) < COLOR_NEVER_SHARE * c.looks

    def color_note(self, c, k):
        """Text for the log: the colour check of candidate c as G{k}."""
        if not self.cam_on:
            return '', ''
        name = markers.GOAL_COLORS[k]
        n = c.seen_col.get(name, 0)
        if c.looks < COLOR_LOOKS:
            return (f'。色はカメラで確かめられなかった（{c.looks} 回しか写らなかった）',
                    f'; the colour could not be checked with the camera (seen only {c.looks} times)')
        q = self.color_score(c, k)
        return (f'。色: {markers.COLOR_JA[name]}に見えたのは、カメラで {c.looks} 回見たうち {n} 回、{markers.COLOR_JA[name]}への近さ {q:.2f}',
                f'; colour: looked {name} in {n} of {c.looks} camera views, closeness to {name} {q:.2f}')

    def closer_color(self, c, other, k):
        """True if candidate c is clearly closer to the colour of G{k} than other, the candidate now taken as G{k},
        and other may still be replaced (not colour-checked ok while c is not). Also when the two are close together:
        candidates of one marker look the same colour, so a clear difference means two different things. Also after
        G{k} was touched: drop_kind cancels the touch and the robot goes back to G{k} (as when a touched marker is
        recounted with more poles; the owner, 2026-12-28)."""
        if self.color_state(other, k) == 'ok' and self.color_state(c, k) != 'ok':
            return False
        a, b = self.color_score(c, k), self.color_score(other, k)
        if b is None:
            # 今の候補はカメラで色を確かめられていない (遠い・写らない): c がゴールの色と確かめられていれば替える。
            # タッチした後は、確かめていない色を理由に取り消さない (3.8.0。2026-12-28 実機: 色を確かめていない遠くの
            # G1 に 90 秒向かい続け、白に 9/11 回見えた本物を後回しにした)
            # 確かめたというだけでなく、色に十分近いこと (3.8.0。実機の走行 t: 黒への近さ 0.09 の物に替えた)
            return k not in self.touched and self.color_sure(c, k)
        return a is not None and a > b + COLOR_MARGIN

    # ---- 違うと分かった候補と、繰り上げ / rejecting a candidate and promoting the next ------------
    def alternatives(self, k, c):
        """Other candidates that may become G{k} when c is rejected: seen often enough as k poles, not part of another marker."""
        out = getattr(self, 'color_out', {}).get(k, set())
        return [o for o in self.cands3 if o is not c and id(o) not in self.rejected and id(o) not in out
                and o.kind is None and o.top() == k and self.free_or_vouched(o, k)]

    def reject(self, c, k, ja, en):
        """The marker c taken for G{k} is wrong: never use it again. classify() then promotes the next candidate.
        Confidence mode: it is not dropped for good; its confidence for G{k} is lowered (CONF_REJECT)."""
        if self.conf_on():
            self.pen_add(c, k, CONF_REJECT)
            if c.kind == k:
                c.kind = None
            self.nopath_since = None
            self.nopath_reset.discard(k)
            self.drop_kind(c, k, ja + tr(f'（確度を {self.conf(c, k):.2f} に下げます）', ''),
                           en + f' (confidence lowered to {self.conf(c, k):.2f})')
            self.classify()
            return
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
        if self.el() - getattr(self, 'kind_since', {}).get(id(c), -1e9) < STALL_MIN_TIME:
            return                                         # 選んだばかり: この作り直しは前の目標のもの
        self.stalls[id(c)] = self.stalls.get(id(c), 0) + 1
        alts = self.alternatives(k, c)
        need = STALL_PROMOTE
        if alts and all(self.closer_color(c, o, k) for o in alts):
            need = STALL_COLOR_PROMOTE                     # 色ではっきり勝っている候補は、すぐには外さない
        if self.strong(c, k):
            need = max(need, STALL_STRONG_PROMOTE)         # 2 本・3 本にとても多く見えた候補も、すぐには外さない (走行 bt)
        if self.stalls[id(c)] >= need and alts:
            if (NAV == 'gridmap' and k not in self.narrow and getattr(self, 'inflate_r', gridmap.INFLATE) > self.narrow_r() + 1e-9
                    and c.n.get(k, 0) > max(o.n.get(k, 0) for o in self.alternatives(k, c))):
                # ほかのどの候補よりよく見えた候補は、替える前に狭い道を試す (3.8.0。2026-12-28 実機の走行 at: 3 本に 28 回見えた
                # 壁の向こうの本物の G3 を、地図の作り直し 1 回で外し、14 回の椅子のキャスターを G3 とした)
                self.narrow.add(k)
                old_r = getattr(self, 'inflate_r', gridmap.INFLATE)
                self.set_inflate(self.narrow_r())
                self.log('到達不能', tr(f'G{k} {self.w((c.x, c.y))} に近づけません。ほかの候補に替える前に、壁から離れる距離を '
                             f'{old_r:.2f} m から {self.narrow_r():.2f} m に縮めて、狭い道を探します',
                             f'Cannot get near G{k} at {self.w((c.x, c.y))}. Before switching to another candidate, searching for a narrow '
                             f'way with the distance kept from walls reduced from {old_r:.2f} m to {self.narrow_r():.2f} m'))
                return
            if self.conf_on() and self.try_other_side(k):
                return                                     # 一方向からだけで「近づけない」としない (所有者の決まり 2026-12-29)
            n = self.stalls[id(c)]
            # 近づけなかった所を覚え、そのそばの候補は後回しにする (3.8.0。2026-12-29 実機の走行 be: 上の壁の出っ張り 3 つに
            # 次々に向かい、壁の右側で同じことを繰り返した)
            if not hasattr(self, 'failed_at'):
                self.failed_at = []
            self.failed_at.append((c.x, c.y))
            if id(c) in getattr(self, 'final_origin', {}):
                self.failed_at.append(self.final_origin[id(c)])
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
        # 目印の棒の間 (GAP の下限) より近い 2 つの棒は、重なって見えた 1 本としてまとめる (3.8.0)。2 本が見る向きに
        # ほぼ一直線に並ぶと、奥の棒は端しか当たらず中心が近く測られ、前は「棒の間が狭すぎる」「すぐ近くにほかの棒」で
        # 2 本としても 1 本としても捨てていた。1 本の候補として残せば、向きが変わって 2 本に分かれれば G2 になる
        # (2026-12-28 実機: 真後ろの G2 を、走り始めてから 55 秒、一度も候補にしなかった)
        merged_hits = []
        for h in hits:
            j = next((i for i, m in enumerate(merged_hits) if math.hypot(h[0] - m[0], h[1] - m[1]) < GAP[0]), None)
            if j is None:
                merged_hits.append(h)
            else:
                m = merged_hits[j]
                merged_hits[j] = ((m[0] + h[0]) / 2, (m[1] + h[1]) / 2)
        hits = merged_hits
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

    def near_gap_end(self, c):
        """c is within GAP_END_R of an end of a gap the robot passed: the end of a paper wall, not a goal. White walls
        pass the colour check, so this holds whatever the colour (2027-01-01 owner: the robot touched the end of the
        gap's wall as G1, 5 cm from the end, seen 22 times, white 0.69)."""
        fl = getattr(self, 'flow', None)
        for e in (getattr(fl, 'good_gaps', None) or ()) if fl is not None else ():
            for q in [e.get('A'), e.get('B')] + list(e.get('ends', ())):
                if q is not None and math.hypot(c.x - float(q[0]), c.y - float(q[1])) < GAP_END_R:
                    return True
        return False

    def free_or_vouched(self, c, k):
        """ring_clear: no wall within RING of c, told by the LiDAR map, and nothing else: neither the colour nor how often
        it was seen overrides it (the owner's decision 2027-01-02). The camera's colour no longer vouches for a
        candidate that fails it (the owner's decision 2027-01-02: walls and goal poles are told apart by the LiDAR; a goal
        stands at least 20 cm from a wall. 前回の走行: the middle of a cardboard wall looked white (0.87), was vouched for by
        its colour and taken as G1 at 91%. The colour rule came from 2026-12-27, a white G2 beside a box)."""
        if self.near_gap_end(c):
            return False
        # 色 (はっきり違えば壁の端) も見えた回数 (ほかよりずっと多ければ候補) も使わない (所有者 2027-01-02: LiDAR だけで見分ける)
        return k in self.ring_off or self.ring_ok(c)

    def after_search(self, k, t, new_scan):
        """The whole area is searched and G{k} is not found. In order: look behind walls (peek), take a wall-side
        candidate (last_resort), go near often-seen candidates to count again (recount). False: nothing left, skip G{k}."""
        if self.rc_cand is None and self.peek(k, t, new_scan):
            return True
        return self.last_resort(k) or self.recount(k, t, new_scan, unsure=True)

    def pick_peek(self):
        """A place to look behind a wall: a free cell, reachable from the robot, within PEEK_STAND of the edge of
        unexplored space. The edge counts free cells too close to a wall to drive on (those make no frontier), so
        unexplored space behind a wall or in a narrow gap is found. The nearest by path, or None (3.8.0)."""
        unknown = self.unexplored()
        nu = np.zeros_like(unknown)
        nu[1:, :] |= unknown[:-1, :]
        nu[:-1, :] |= unknown[1:, :]
        nu[:, 1:] |= unknown[:, :-1]
        nu[:, :-1] |= unknown[:, 1:]
        edge = (self.score < 0) & nu & ~self.peek_done
        # 目印と候補の棒の影 (棒の裏の小さな見えない所) は、のぞく先にしない (3.8.0。実機の走行 ao: タッチした G2 の
        # そばの影へ行こうとして近づけず、220 秒くり返した)
        # 影のかたまりがほぼ棒のまわりに収まるときだけ外す。壁の影は棒のまわりの外まで続くので残す (実機の走行 bc: 壁の端の
        # 候補のまわりを消したため、G1 を隠す壁の裏をのぞかず、黒いダミーを G1 とした)
        poles = [self.known(j) for j in GOALS if self.known(j) is not None] + [(c.x, c.y) for c in self.cands3]
        r = int(math.ceil(PEEK_POLE_R / RES))
        outside = np.ones_like(edge)
        for px, py in poles:
            cy, cx = self.cell((px, py))
            outside[max(0, cy - r):cy + r + 1, max(0, cx - r):cx + r + 1] = False
        edge = self.parts_with(self.big_parts(edge, explore.FRONTIER_MIN), outside, explore.FRONTIER_MIN)
        if not edge.any():
            return None
        near = self._dilate(edge, self._disk(PEEK_STAND))
        blocked = self.blocked.copy()
        start = self.cell(self.pose)
        kk = int(gridmap.INFLATE / RES)
        blocked[max(0, start[0] - kk):start[0] + kk + 1, max(0, start[1] - kk):start[1] + kk + 1] = False
        bl, nl = blocked.tolist(), near.tolist()
        x, y, _ = self.pose
        origin = getattr(self, 'start_xy', None) if explore.SEARCH_FROM == 'start' else None
        best = None
        frontier, seen = [start], {start}
        while frontier:
            nxt = []
            for c in frontier:
                if nl[c[0]][c[1]] and not bl[c[0]][c[1]]:
                    p = self.center(c)
                    if math.hypot(p[0] - x, p[1] - y) > explore.FRONTIER_NEAR:
                        if origin is None:
                            return p
                        d0 = math.hypot(p[0] - origin[0], p[1] - origin[1])
                        if best is None or d0 < best[0]:
                            best = (d0, p)
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    q = (c[0] + dy, c[1] + dx)
                    if 0 <= q[0] < N and 0 <= q[1] < N and q not in seen and not bl[q[0]][q[1]]:
                        seen.add(q)
                        nxt.append(q)
            frontier = nxt
        return best[1] if best else None

    @staticmethod
    def parts_with(mask, inside, n):
        """mask without its connected parts (8 neighbours) that have fewer than n cells in inside."""
        out = np.zeros_like(mask)
        ml = mask.tolist()
        seen = set()
        for yy, xx in zip(*np.nonzero(mask)):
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
                        if (0 <= q[0] < mask.shape[0] and 0 <= q[1] < mask.shape[1] and q not in seen and ml[q[0]][q[1]]):
                            seen.add(q)
                            stack.append(q)
            if sum(1 for c in comp if inside[c]) >= n:
                for c in comp:
                    out[c] = True
        return out

    @staticmethod
    def big_parts(mask, n):
        """mask without its connected parts (8 neighbours) smaller than n cells."""
        out = np.zeros_like(mask)
        ml = mask.tolist()
        seen = set()
        for yy, xx in zip(*np.nonzero(mask)):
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
                        if 0 <= q[0] < N and 0 <= q[1] < N and q not in seen and ml[q[0]][q[1]]:
                            seen.add(q)
                            stack.append(q)
            if len(comp) >= n:
                for c in comp:
                    out[c] = True
        return out

    def end_peek(self):
        """Mark the place looked from as done (its edge cells within PEEK_STAND + 0.2 m are not picked again)."""
        cy, cx = self.cell(self.peek_pt)
        k = int(math.ceil((PEEK_STAND + 0.2) / RES))
        yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= (PEEK_STAND + 0.2) ** 2
        y0, x0 = cy - k, cx - k
        ys, xs, ye, xe = max(0, y0), max(0, x0), min(N, cy + k + 1), min(N, cx + k + 1)
        if ys < ye and xs < xe:
            self.peek_done[ys:ye, xs:xe] |= disk[ys - y0:ye - y0, xs - x0:xe - x0]
        self.peek_pt = self.peek_at = self.peek_np = None
        self.path = []

    def peek(self, k, t, new_scan):
        """gridmap: go along walls to places not yet seen from, to look behind walls (the owner's idea, 3.8.0).
        True while doing so."""
        if NAV != 'gridmap' or KNOWN:
            return False
        if self.peek_pt is not None:
            x, y, _ = self.pose
            why = None
            if math.hypot(self.peek_pt[0] - x, self.peek_pt[1] - y) < explore.FRONTIER_NEAR:
                if self.peek_at is None:
                    self.peek_at = t
                if t - self.peek_at >= PEEK_DWELL:
                    why = ('着いて見た', 'arrived and looked')
                else:
                    self.send(0.0, 0.0)
                    return True
            elif t - self.peek_since > PEEK_TIMEOUT:
                why = (f'{PEEK_TIMEOUT:.0f} 秒で着けなかった', f'could not get there in {PEEK_TIMEOUT:.0f} s')
            elif self.no_path:
                if self.peek_np is None:
                    self.peek_np = t
                elif t - self.peek_np > PEEK_NOPATH:
                    why = ('道がなかった', 'no path')
            else:
                self.peek_np = None
            if why is None:
                self.move_to(t, new_scan)
                return True
            self.log('確認', tr(f'{self.w(self.peek_pt)} からのぞくのを終えました（{why[0]}）',
                     f'Finished looking from {self.w(self.peek_pt)} ({why[1]})'), echo=False)
            self.end_peek()
            self.explored_all, self.none_since = False, None   # のぞいて新しく見えた所に境目があれば、ふつうに探しに行く
            return False
        if self.peek_n.get(k, 0) >= PEEK_MAX:
            return False
        p = self.pick_peek()
        if p is None:
            return False
        self.peek_n[k] = self.peek_n.get(k, 0) + 1
        self.peek_pt, self.peek_since, self.peek_at, self.peek_np = p, t, None, None
        self.path = []
        self.log('確認', tr(f'見ていない所の境目がないため、G{k} を探しに、壁で見えない所をのぞきに壁沿いの {self.w(p)} へ行きます'
                          f'（{self.peek_n[k]}/{PEEK_MAX}）',
                          f'No frontier is left, so to search for G{k} the robot goes along the walls to {self.w(p)} to look into places '
                          f'hidden by walls ({self.peek_n[k]}/{PEEK_MAX})'))
        self.move_to(t, new_scan)
        return True

    def last_resort(self, k):
        """The whole area is searched and G{k} is not found: as a last resort, stop rejecting the candidates for G{k}
        that only failed the wall-end check (3.8.0, the owner's choice 2026-12-28. Real run ai: the black G3 stood
        0.2-0.3 m from a wall, was taken as the end of a wall, and was skipped). The usual checks still apply
        (counting the poles from another direction near it). True when a candidate became G{k}."""
        if k in self.ring_off or self.conf_on():
            return False                                   # 確度で決めるときは、壁の端も確度を下げるだけで候補に入っている
        out = getattr(self, 'color_out', {}).get(k, ())   # 色がはっきり違った候補は、最後の手にも使わない
        cs = [c for c in self.cands3 if id(c) not in self.rejected and id(c) not in out and c.kind is None and c.top() == k
              and (c.n.get(k, 0) >= LAST_RESORT_N or id(c) in self.rc_done) and not self.free_or_vouched(c, k)]   # 近づいて数え直したものは回数を問わない
        if not cs:
            return False
        self.ring_off.add(k)
        def order(o):
            # ゴールの色と確かめた物、色をまだ見ていない物、色がはっきり違う物の順 (3.8.0。走行 be・bf: 壁の端の黒い物が
            # 1 本に 958〜1935 回見え、色を見ていない本物の白い G1 (70 回) より先になった)
            q = self.color_score(o, k)
            col = 0 if self.color_sure(o, k) else (2 if q is not None and q < COLOR_MARGIN else 1)
            return (col, -o.n.get(k, 0))
        c = min(cs, key=order)
        self.log('確認', tr(f'全域を調べても G{k} がないため、最後の手として、まわりに壁があり壁の端とした候補も G{k} の候補にします'
                          f'（{len(cs)} 個。{k} 本にいちばん多く見えたのは {self.w((c.x, c.y))}、{c.n.get(k, 0)} 回）',
                          f'G{k} was not found in the whole area, so as a last resort the candidates taken as the end of a wall '
                          f'also become candidates for G{k} ({len(cs)}; the one seen most often as {k} poles is at '
                          f'{self.w((c.x, c.y))}, {c.n.get(k, 0)} times)'))
        self.classify()
        return self.by_kind.get(k) is not None

    def ring_ok(self, c):
        """ring_clear, remembered once it fails: walls do not go away, but a rebuilt map has none for a while
        (3.8.0. 2026-12-28 real run am: right after the map was cleared, an object behind a wall, seen as 3 poles,
        passed the ring check and became G3).
        A confirmed goal (decided, or sure at FLOW_SURE) is not checked (owner 2027-01-02: run g95, the real G3 looked
        like a wall only when close, and lost its confidence just before the touch)."""
        if getattr(c, 'confirmed', False):
            return True
        if getattr(c, 'walled', False):
            return False
        if getattr(self, 'n2_tf', None) is not None:
            n = self.n2_ring_count(c)
            if n is None:
                return True                                 # Nav2 の地図がまだない: 前の調べ方 (5 cm・20〜30 cm) では決めず、覚えもしない
                # (所有者 2027-01-02: 本物の G3 が壁の端とされ 70% で止まった。Nav2 の地図の輪には壁が 0 升だった)
            # Nav2 の地図では、そのたびに数える (覚えきらない: 地図のゆらぎで本物のゴールを外したままにしない)。ただし一度壁と
            # したら、RING_N2_FREE 以下に減るまで壁のまま (揺れない)
            was = getattr(c, 'wall_ok_logged', None) is False
            ok = n <= (RING_N2_FREE if was else RING_N2_MAX)
            if ok != getattr(c, 'wall_ok_logged', None):
                c.wall_ok_logged = ok
                if not ok:
                    self.log('候補', tr(f'候補 {self.w((c.x, c.y))} を壁として外します（中心から {RING_N2[0] * 100:.1f}〜{RING_N2[1] * 100:.1f} cm に物の升目 {n}）',
                                      f'Candidate {self.w((c.x, c.y))} is taken as a wall and left out ({n} cells {RING_N2[0] * 100:.1f} to {RING_N2[1] * 100:.1f} cm from its centre)'))
            return ok
        if self.ring_clear(c):
            return True
        c.walled = True
        n = self.n2_ring_count(c)
        self.log('候補', tr(f'候補 {self.w((c.x, c.y))} を壁の端とします（まわり {RING_N2[0] * 100:.0f}〜{RING_N2[1] * 100:.0f} cm に壁の升目 {n}）'
                          if n is not None else f'候補 {self.w((c.x, c.y))} を壁の端とします（このプログラムの地図の輪）',
                          f'Candidate {self.w((c.x, c.y))} is taken as a wall end (' + (f'{n} wall cells {RING_N2[0] * 100:.0f} to {RING_N2[1] * 100:.0f} cm around it)'
                                                                                        if n is not None else "this program's map ring)")))
        return False

    def ring_clear(self, c):
        """Few wall cells on a ring around c: a marker standing free, not the end of a wall.
        Without a map (reactive) this cannot be checked; the views from VIEW_SPAN apart are used instead."""
        if NAV == 'reactive':
            return True
        n = self.n2_ring_count(c)
        if n is not None:
            return n <= RING_N2_MAX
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

    def forget_marks(self):
        """Map rebuilt: the depth-camera low objects go too (they are found again if still there. Run bs)."""
        n = len(getattr(self, 'depth_cells', ()) or ())
        self.dobs, self.depth_cells = {}, set()
        return n

    def conf_on(self):
        """True when goals are chosen by confidence (the real robot, or CONF_MODE set)."""
        if KNOWN:
            return False
        return nav_base.REAL if CONF_MODE is None else bool(CONF_MODE)

    def conf(self, c, k):
        """Confidence (0..1) that candidate c is G{k}. Every clue raises or lowers it; none drops a candidate
        (3.8.0, the owner's proposal 2026-12-29). Clues: how often c was seen as k poles; how often it was seen with
        more poles than k (fewer is usual, a pole hidden behind another); the colour seen by the camera; walls around
        it; and the reasons it was taken as wrong before (cannot be reached, counted differently up close)."""
        n = c.n.get(k, 0)
        if n <= 0:
            return 0.0
        more = sum(v for j, v in c.n.items() if j > k)
        # すぐそばの候補が、より多い本数に見えていれば、同じ目印を少なく見たもの (ゴールどうしは離れて置く。走行 bv:
        # 本物の G2 を 1 本に 170 回見た候補を確度 0.80 の G1 とし、タッチ済みの本物の G1 から、やり直した)
        more += sum(v for o in self.cands3 if o is not c and math.hypot(o.x - c.x, o.y - c.y) < SAME_KIND_R
                    for j, v in o.n.items() if j > k)
        # カメラでゴールの色とはっきり確かめた候補は、少なく見えていても確度を上げる (所有者 2026-12-29「一発の判断力が弱い」。
        # 走行 ca: 本物の G1 は 1 本に 88 回しか見えず、確度 0.38 のまま外した)
        n0 = CONF_N0 / CONF_SURE_COLOR_GAIN if markers.GOAL_COLORS[k] != 'black' and self.color_sure(c, k) else CONF_N0
        f = (1.0 - math.exp(-n / n0)) * (n / (n + more)) ** 2
        q = self.color_score(c, k)
        if self.color_never(c, k):
            q = -1.0                                       # 何度も見て一度もゴールの色に見えなかった: いちばん低い色の数
        if q is None:
            f *= CONF_COLOR_NONE
        else:
            for lo, m in (CONF_COLOR_BLACK if markers.GOAL_COLORS[k] == 'black' else CONF_COLOR):
                if q >= lo:
                    f *= m
                    break
            if markers.GOAL_COLORS[k] != 'black' and q < CONF_WEAK_Q:
                f = min(f, CONF_WEAK_MAX)                  # 色がはっきりしない物は、見えた回数だけでは決めない
        if not self.free_or_vouched(c, k):
            if getattr(self, 'n2_tf', None) is not None:
                return 0.0                                 # 壁 (壁から 10.5 cm 以内、通った隙間の端): 候補から外す (所有者 2027-01-02)
            f *= CONF_WALL
        if any(math.hypot(c.x - fx, c.y - fy) < NEAR_FAIL_R for fx, fy in getattr(self, 'failed_at', ())):
            f *= CONF_FAIL
        if id(c) in getattr(self, 'color_out', {}).get(k, ()):
            f *= CONF_COLOR_OUT
        for px, py, pk, m in getattr(self, 'conf_pen', ()):
            if pk == k and math.hypot(c.x - px, c.y - py) < CONF_PEN_R:
                f *= m                                     # その場所で「違う」とした理由ごと (候補が作り直されても残る)
        if not self.count_checked(c, k):
            f = min(f, CONF_UNCHECKED)
        if self.cam_on and self.color_state(c, k) != 'ok':
            f = min(f, CONF_COLOR_UNCHECKED)               # 色を確かめるまで、見つけた場では決めない (タッチはできる)
        return f

    def count_checked(self, c, k):
        """The pole count of c was checked from directions VIEW_SPAN apart and is still k: it is not a marker with more
        poles seen with one hidden. Not needed for the largest goal (no marker has more poles)."""
        if k >= max(GOALS):
            return True
        return c.span() >= VIEW_SPAN and c.top() == k

    def pen_add(self, c, k, m):
        """Lower the confidence for G{k} at the place of c by m. Kept by place, not by candidate: after the map is
        rebuilt, a new candidate is made at the same place (run ca 2026-12-29: an unreachable place far off came back
        as a new candidate with full confidence four times and took 150 s)."""
        if not hasattr(self, 'conf_pen'):
            self.conf_pen = []
        self.conf_pen.append((c.x, c.y, k, m))

    def conf_admit(self, k, c, f):
        """Whether candidate c with confidence f may now be taken as G{k}. Later goals: above CONF_NONE (only to
        remember the place and keep away from it). The goal whose turn it is: CONF_SURE or more; or, once the whole
        area is searched, COMMIT_WAIT has passed or it is within COMMIT_NEAR, above CONF_NONE."""
        if f <= CONF_NONE:
            return False
        turn = self.current()
        if turn is None or k != turn:
            return True
        if f >= CONF_SURE or getattr(self, 'explored_all', False):
            return True
        st = getattr(self, 'stage_t', None)
        if st is None or self.now() - st >= (COMMIT_WAIT_REAL if nav_base.REAL else COMMIT_WAIT):
            return True
        if nav_base.REAL and f < COMMIT_NEAR_CONF:
            return False                                   # 低い確度の候補には近くても向かわない (所有者の決まり: 80% で決める)
        return self.pose is not None and math.hypot(c.x - self.pose[0], c.y - self.pose[1]) <= COMMIT_NEAR

    def classify_conf(self):
        """Choose the candidate for each goal by confidence (3.8.0, the owner's proposal 2026-12-29). Candidates
        are handed out highest confidence first; one candidate is one goal, and candidates within SAME_KIND_R of a
        chosen one are the same marker. The candidate already chosen keeps its place unless another is higher by
        CONF_SWITCH (CONF_RETOUCH and at least CONF_SURE once touched: then the touches are redone from G1)."""
        if not hasattr(self, 'redos'):
            self.redos = 0
        pairs = []
        held = {id(self.by_kind[j]): j for j in GOALS if self.by_kind.get(j) is not None
                and (j in self.touched or j in self.missing or j in self.unreachable)}
        for k in GOALS:
            cur = self.by_kind.get(k)
            done = k in self.touched or k in self.missing or k in self.unreachable
            gap = CONF_RETOUCH if done else CONF_SWITCH
            txy = getattr(self, 'touched_xy', {})
            for c in self.cands3:
                if c.n.get(k, 0) < 3 or held.get(id(c), k) != k:
                    continue                               # タッチした候補は、ほかのゴールにしない
                if self.out_of_area(c):
                    continue                               # コースの外 (--area)
                if FLOW and any(j != k and math.hypot(c.x - p[0], c.y - p[1]) < SAME_KIND_R for j, p in txy.items()):
                    continue                               # タッチした目印のそばの候補も (2026-12-31: G1 にタッチした所から
                    # 8 cm の候補を G2 にした)
                f = self.conf(c, k)
                if f <= 0.0:
                    continue
                # 決めた候補の上乗せ (行ったり来たりしない差) は、CONF_SURE 以上の間 (とタッチした後) だけ。CONF_SURE を割れば、
                # 上の候補に差によらず替える (所有者 2027-01-02 今回の走行: 決めた白いダミーが 63% に下がっても、本物の G3 の
                # 70% との差が 0.07 で替えず、ダミーにタッチした)
                keep = c is cur and (done or f >= CONF_SURE)
                # CONF_SURE に届かない候補どうしでは、色を確かめた候補を先にする (所有者 2027-01-02)
                tier = 2 if f >= CONF_SURE else (1 if self.cam_on and self.color_state(c, k) == 'ok' else 0)
                pairs.append((tier, f + (gap if keep else 0.0), f, k, c))
        pairs.sort(key=lambda p: (-p[0], -p[1]))
        pick, used = {}, []
        for _, _, f, k, c in pairs:
            if k in pick or any(c is o or math.hypot(c.x - o.x, c.y - o.y) < SAME_KIND_R for o in used):
                continue
            pick[k] = (c, f)
            used.append(c)
        for k in GOALS:
            cur = self.by_kind.get(k)
            new, f = pick.get(k, (None, 0.0))
            if new is cur:
                continue
            done = k in self.touched or k in self.missing or k in self.unreachable
            if new is None:
                if cur is not None and not done:
                    cur.kind = None
                    self.drop_kind(cur, k, f'確度が {self.conf(cur, k):.2f} に下がった、または別のゴールの候補になりました',
                                   f'dropped to confidence {self.conf(cur, k):.2f}, or became the candidate of another goal')
                continue
            if not self.conf_admit(k, new, f):
                continue
            if done and FLOW:
                continue                                   # 流れ (--flow) では、タッチしたゴールを替えない (2026-12-31: G1 に
                # タッチした後、コースの外の白っぽい物 (所有者: 何もない) が 79% になり、G1 からやり直して時間切れ)
            if done and (self.redos >= CONF_REDO_MAX or f < CONF_SURE and not self.beats_touch(k, new, f)):
                continue                                   # タッチした (飛ばした) ゴールは、十分に確かなときだけ訂正する
            fo = self.conf(cur, k) if cur is not None else None
            Rg = getattr(self, 'ring', None)
            if (cur is not None and not done and Rg is not None and Rg['k'] == k and Rg['arrived']
                    and math.hypot(cur.x - Rg['g'][0], cur.y - Rg['g'][1]) <= N2_RING_KEEP
                    and (self.color_score(cur, k) is None or self.color_sure(cur, k))):
                continue                                   # 向きの点に着いて寄っている: 色が違うと分かるまで替えない (2026-12-30 段階 2:
                # 本物の G1 の 0.3 m 手前で、1 m 先の白っぽい物 (確度 94%) に替え、タッチできずに時間切れ)
            if (cur is not None and not done and f < CONF_SURE
                    and self.el() - getattr(self, 'kind_since', {}).get(id(cur), -1e9) < CONF_HOLD):
                continue                                   # 決めたばかり: 確かでない候補には、まだ替えない
            if cur is not None:
                if self.by_kind.get(k) is cur:
                    del self.by_kind[k]
                if cur.kind == k:
                    cur.kind = None
            new.kind = k
            self.by_kind[k] = new
            if not hasattr(self, 'kind_since'):
                self.kind_since = {}
            self.kind_since[id(new)] = self.el()
            turn = self.current()
            seen = tr(f'{k} 本に {new.n.get(k, 0)} 回見えた、確度 {f:.2f}', f'seen as {k} poles {new.n.get(k, 0)} times, confidence {f:.2f}')
            note = ''
            if turn is not None and k > turn:
                note = tr('。順番がまだなので、位置を覚えて近づきません', '. Not its turn yet, so saving its position and not going near it')
            if cur is None and not done:
                self.log('発見', tr(f'G{k}（{markers.LABELS[k]}）を見つけました: 位置 {self.w((new.x, new.y))}、{seen}{note}',
                                  f'Found G{k} ({markers.LABELS[k]}): position {self.w((new.x, new.y))}, {seen}{note}'))
            else:
                old = tr(f'{self.w((cur.x, cur.y))}（確度 {fo:.2f}）', f'{self.w((cur.x, cur.y))} (confidence {fo:.2f})') if cur is not None else '-'
                self.log('繰り上げ', tr(f'G{k} を {old} から、より確かな {self.w((new.x, new.y))} に替えます（{seen}{note}）',
                                      f'G{k} changes from {old} to the more likely {self.w((new.x, new.y))} ({seen}{note})'))
            self.show_board(f'G{k} を決めた' if cur is None else f'G{k} を替えた',
                            f'G{k} decided' if cur is None else f'G{k} changed')
            if done:
                self.redo_from_start(k)
            elif turn == k:
                self.view_ok.discard(id(new))
                self.end_view()
                self.path = []

    def beats_touch(self, k, c, f):
        """G{k} was touched with a confidence below CONF_SURE, and candidate c (confidence f) is higher by CONF_SWITCH
        and the camera confirmed its colour (color_sure): worth redoing the touches even below CONF_SURE (run ce
        2026-12-29: G1 was touched at 36% (the black decoy); the real G1 reached 45% near the end, but a touched goal
        was corrected only at CONF_SURE)."""
        if k not in self.touched or markers.GOAL_COLORS[k] == 'black':
            return False
        f0 = getattr(self, 'touch_info', {}).get(k, (None, None))[0]
        return f0 is not None and f0 < CONF_SURE and f >= f0 + CONF_SWITCH and self.color_sure(c, k)

    def recheck_touched(self, t):
        """Confidence mode: a goal touched with a confidence below CONF_SURE (not black) has another candidate with a
        higher confidence (any amount: the camera decides) whose colour the camera has not measured, within the camera range: turn on the spot and look
        at it once (RECHECK_HOLD s), so classify_conf() can correct the touched goal (beats_touch). True while doing so.
        (Run ce 2026-12-29: the real G1 was seen 157 times on the way to G3, at 0.4 m, but never looked at.)"""
        if not self.conf_on() or not self.cam_on or self.pose is None or getattr(self, 'redos', 0) >= CONF_REDO_MAX:
            return False
        if not hasattr(self, 'tc_done'):
            self.tc_done, self.tc_cur = set(), None
        x, y, yaw = self.pose
        if self.tc_cur is None:
            info = getattr(self, 'touch_info', {})
            best = None
            for k in self.touched:
                f0 = info.get(k, (None, None))[0]
                tc = self.by_kind.get(k)
                if f0 is None or f0 >= CONF_SURE or markers.GOAL_COLORS[k] == 'black':
                    continue
                for o in self.cands3:
                    d = math.hypot(o.x - x, o.y - y)
                    if (o is tc or o.kind is not None or (k, id(o)) in self.tc_done or o.n.get(k, 0) < 3
                            or self.color_score(o, k) is not None or not CAM_NEAR + 0.1 <= d <= CAM_RANGE[1]
                            or self.conf(o, k) <= f0 or tc is not None and math.hypot(o.x - tc.x, o.y - tc.y) < SAME_KIND_R):
                        continue
                    if best is None or d < best[0]:
                        best = (d, k, o)
            if best is None:
                return False
            _, k, o = best
            self.tc_done.add((k, id(o)))
            self.tc_cur = (k, o, t, None)
            self.log('確認', tr(f'G{k} はタッチしたときの確度が {pct(info[k][0]).strip()} でした。より高い候補 {self.w((o.x, o.y))}'
                              f'（確度 {pct(self.conf(o, k)).strip()}、色 未測定）を、その場で向いてカメラで見ます',
                              f'G{k} was touched at confidence {pct(info[k][0]).strip()}. The robot turns on the spot to look with '
                              f'the camera at the higher candidate {self.w((o.x, o.y))} (confidence {pct(self.conf(o, k)).strip()}, '
                              'colour not measured)'))
        k, o, t0, held = self.tc_cur
        if hasattr(self, 'anchor'):
            self.anchor = (x, y, t)
        if self.color_score(o, k) is not None or t - t0 > SURVEY_MAX or held is not None and t - held > SURVEY_HOLD:
            q = self.color_score(o, k)
            self.log('確認', tr(f'候補 {self.w((o.x, o.y))} を見終えました（{markers.COLOR_JA[markers.GOAL_COLORS[k]]}らしさ '
                              f'{"-" if q is None else f"{q:.2f}"}、確度 {pct(self.conf(o, k)).strip()}）',
                              f'Finished looking at the candidate {self.w((o.x, o.y))} ({markers.GOAL_COLORS[k]} score '
                              f'{"-" if q is None else f"{q:.2f}"}, confidence {pct(self.conf(o, k)).strip()})'))
            self.tc_cur = None
            self.send(0.0, 0.0)
            self.path = []
            return False
        err = nav_base.wrap(math.atan2(o.y - y, o.x - x) - yaw)
        if abs(err) > 0.12 and held is None:
            self.send(0.0, max(-0.6, min(0.6, 1.5 * err)))
            return True
        if held is None:
            self.tc_cur = (k, o, t0, t)
        self.send(0.0, 0.0)                                 # 止まって見る
        return True

    def redo_from_start(self, k):
        """A goal already touched (or skipped) has a more likely candidate: remember it and redo the touches from G1
        in order (the owner's decision 2026-12-29: G1, then the new G{k}, then the rest)."""
        self.redos += 1
        self.missing.pop(k, None)
        self.unreachable.pop(k, None)
        self.touched.clear()
        self.stage = 0
        self.begin_stage(self.now())
        self.log('取り消し', tr(f'G{k} により確かな候補が見つかったため、G1 からタッチをやり直します（{self.redos}/{CONF_REDO_MAX} 回目）',
                              f'A more likely candidate for G{k} was found, so the touches are redone from G1 ({self.redos}/{CONF_REDO_MAX})'))

    def strong(self, c, k):
        """c was seen as k (2 or 3) poles side by side STRONG_N times or more: such a pattern is not a decoy, so the
        colour detours are skipped and one map rebuild does not drop it (3.8.0; run bt 2026-12-29). Not for one pole:
        in run bp a box was seen as one pole 582 times. The colour must have been measured and not be clearly different:
        in run bu a humidifier was seen as 2 poles 1064 times, its colour never measured, and touched as G2."""
        if c is None or k is None or k < 2 or c.n.get(k, 0) < STRONG_N:
            return False
        q = self.color_score(c, k)
        return q is not None and q >= COLOR_MARGIN

    def strong_end(self, c, m):
        """A wall-end candidate for G{m} (one last_resort would use) seen as m poles at least COMMIT_N times and
        END_STRONG_X times as often as c, or None."""
        if m in getattr(self, 'ring_off', ()):
            return None
        out = getattr(self, 'color_out', {}).get(m, ())
        need = max(COMMIT_N, END_STRONG_X * c.n.get(m, 0))
        best = None
        for o in self.cands3:
            if (o is c or id(o) in self.rejected or id(o) in out or o.kind is not None or o.top() != m
                    or o.n.get(m, 0) < need or self.free_or_vouched(o, m)):
                continue
            if best is None or o.n.get(m, 0) > best.n.get(m, 0):
                best = o
        return best

    def worth_going(self, c, m, quiet=False):
        """Real robot: whether candidate c may become the goal G{m} now. For the goal whose turn it is, a candidate
        seen as m poles fewer than COMMIT_N times, not colour-checked and farther than COMMIT_NEAR waits while
        unexplored space is left (for at most COMMIT_WAIT after the turn began): the robot looks around first and
        goes to the candidate seen best (3.8.0; run bp 2026-12-29)."""
        if not nav_base.REAL or KNOWN or m != self.current():
            return True
        if c.n.get(m, 0) >= COMMIT_N or self.color_sure(c, m):
            return True
        e = self.strong_end(c, m)
        st = getattr(self, 'stage_t', None)
        waited = st is None or self.now() - st >= (COMMIT_WAIT_REAL if nav_base.REAL else COMMIT_WAIT)
        if e is not None and (getattr(self, 'explored_all', False) or not waited):
            # 少なく見えた候補より、ずっと多く見えた壁の端の候補を先にする (最後の手 last_resort で選ばれる)。走行 bt: 全域を
            # 調べたとした 10.9 秒に、7 回の遠い候補へ向かい、壁の裏の本物の G1 (80 回、壁の端とした) へは 144 秒に向かった
            if not quiet:
                if not hasattr(self, 'end_first_logged'):
                    self.end_first_logged = set()
                if id(c) not in self.end_first_logged:
                    self.end_first_logged.add(id(c))
                    self.log('候補', tr(f'G{m} の候補 {self.w((c.x, c.y))} は {m} 本に {c.n.get(m, 0)} 回しか見えていないため、'
                                      f'{e.n.get(m, 0)} 回見えた壁の端の候補 {self.w((e.x, e.y))} を先にします',
                                      f'The G{m} candidate at {self.w((c.x, c.y))} was seen as {m} poles only {c.n.get(m, 0)} times, '
                                      f'so the wall-end candidate at {self.w((e.x, e.y))}, seen {e.n.get(m, 0)} times, comes first'))
            return False
        if getattr(self, 'explored_all', False):
            return True
        st = getattr(self, 'stage_t', None)
        if st is None or self.now() - st >= (COMMIT_WAIT_REAL if nav_base.REAL else COMMIT_WAIT):
            return True
        x, y = self.pose[0], self.pose[1]
        if math.hypot(c.x - x, c.y - y) <= COMMIT_NEAR:
            return True
        if quiet:
            return False
        if not hasattr(self, 'commit_wait_logged'):
            self.commit_wait_logged = set()
        if id(c) not in self.commit_wait_logged:
            self.commit_wait_logged.add(id(c))
            self.log('候補', tr(f'G{m} の候補 {self.w((c.x, c.y))} は {m} 本に {c.n.get(m, 0)} 回しか見えておらず、色も確かめていないため、'
                              f'先にまだ見ていない所を見て回ります（{COMMIT_N} 回見えるか、色を確かめるか、{COMMIT_NEAR} m まで近づいたら向かいます）',
                              f'The G{m} candidate at {self.w((c.x, c.y))} was seen as {m} poles only {c.n.get(m, 0)} times and is not colour-checked, '
                              f'so looking at unexplored places first (going to it once seen {COMMIT_N} times, colour-checked, or within {COMMIT_NEAR} m)'))
        return False

    def out_of_area(self, c):
        """True if candidate c is farther than AREA from the start (--area; 0: no limit)."""
        st = getattr(self, 'start_xy', None)
        return AREA > 0 and st is not None and math.hypot(c.x - st[0], c.y - st[1]) > AREA

    def classify(self):
        if KNOWN:
            self.refine()
            return
        if self.conf_on():
            self.classify_conf()
            return
        # 同じゴールの候補は、色の近い順に見る (色は補助: 色だけで外さない。2026-12-28 所有者の案)
        # 色を確かめていない候補は、確かめた候補の後。色の近さが同じなら、その本数に見えた回数の多い順 (3.8.0。前は見つけた順。
        # 実機の走行 s: 2 本に 4 回しか見えなかった物を、1694 回見えた本物の G2 より先に G2 とした)
        def rank(c):
            m = c.top()
            if m not in GOALS:
                return (2, 0, 0, 0.0, 0)
            q = self.color_score(c, m)
            near_fail = any(math.hypot(c.x - fx, c.y - fy) < NEAR_FAIL_R for fx, fy in getattr(self, 'failed_at', ()))
            # 色がはっきり違う物は、色をまだ見ていない物の後 (3.8.0。走行 bf)
            col = 0 if self.color_sure(c, m) else (2 if q is not None and q < COLOR_MARGIN else 1)
            return (1 if near_fail else 0, col, -q if q is not None else 0.0, -c.n.get(m, 0))
        for c in sorted(self.cands3, key=rank):
            if id(c) in self.rejected:
                continue                                   # 違うと分かった候補
            if self.out_of_area(c):
                continue                                   # コースの外 (--area)
            m = c.top()                                    # 決めるのに足りる回数見えた、いちばん多い本数
            if m is None or m not in GOALS:
                continue                                   # まだ決められない / --count より多い本数: このルールのゴールではない
            if c.kind is not None and c.kind >= m:
                continue
            if id(c) in getattr(self, 'color_out', {}).get(m, ()):
                continue                                   # 色がはっきり違った候補 (alternatives と同じ)
            if not self.free_or_vouched(c, m):
                continue
            if not self.worth_going(c, m):
                continue                                   # 少なく見えただけ: 先に見て回る (走行 bp)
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
            if other is not None and other is not c and m not in self.touched and self.color_score(other, m) is None \
                    and self.color_score(c, m) is None and self.much_more_seen(c, other, m):
                n_o, n_c = other.n.get(m, 0), c.n.get(m, 0)
                other.kind = None                          # 外すが、違うとは決めない: また候補になれる
                self.drop_kind(other, m, f'{m} 本に {n_o} 回しか見えておらず、別の候補 {self.w((c.x, c.y))} は {n_c} 回見えました。'
                               f'多く見えた方を G{m} にします',
                               f'was seen as {m} poles only {n_o} times, while another candidate at {self.w((c.x, c.y))} was seen {n_c} times. '
                               f'The one seen more often becomes G{m}')
                other = None
            if other is not None and other is not c and self.closer_color(c, other, m):
                col = markers.GOAL_COLORS[m]
                qo, qc = self.color_score(other, m), self.color_score(c, m)
                other.kind = None                          # 外すが、違うとは決めない: また候補になれる
                if qo is not None:
                    # 色がはっきり違った候補は、ほかの候補に替えるときに繰り上げない (3.8.0。2026-12-29 実機の走行 be: 白の G1 を
                    # 近づけないとして外した後、白に 31 回中 0 回だった黒いダミーを G1 に戻してタッチした)
                    if not hasattr(self, 'color_out'):
                        self.color_out = {}
                    self.color_out.setdefault(m, set()).add(id(other))
                if qo is None:
                    self.drop_kind(other, m, f'カメラで色を確かめられていないもので、別の候補 {self.w((c.x, c.y))} は{markers.COLOR_JA[col]}と確かめられました'
                                   f'（近さ {qc:.2f}）。確かめた方を G{m} にします',
                                   f'has not been colour-checked by the camera, while another candidate at {self.w((c.x, c.y))} was confirmed {col} '
                                   f'(closeness {qc:.2f}). The confirmed one becomes G{m}')
                else:
                    self.drop_kind(other, m, f'{markers.COLOR_JA[col]}への近さが {qo:.2f} で、別の候補 {self.w((c.x, c.y))} の {qc:.2f} より'
                                   f'{COLOR_MARGIN:.2f} 以上低いものでした。近い方を G{m} にします',
                                   f'has closeness to {col} {qo:.2f}, at least {COLOR_MARGIN:.2f} lower than {qc:.2f} of another candidate '
                                   f'at {self.w((c.x, c.y))}. The closer one becomes G{m}')
                other = None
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
            if not hasattr(self, 'kind_since'):
                self.kind_since = {}
            self.kind_since[id(c)] = self.el()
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
    def low_conf_touch(self, k):
        """Real robot, confidence mode: the candidate for G{k} is below CONF_TOUCH_MIN just before the touch. It is
        not touched and is put aside, and the search goes on (2026-12-30 stage 2: a touch at 27% with the colour never
        measured, in front of cardboard boxes)."""
        if KNOWN or not nav_base.REAL or not self.conf_on():
            return False
        c = self.by_kind.get(k)
        if c is None:
            return False
        f = self.conf(c, k)
        if f >= CONF_TOUCH_MIN:
            return False
        if markers.GOAL_COLORS[k] != 'black' and self.color_sure(c, k):
            return False                                    # カメラでゴールの色とはっきり確かめた: 確度が下がっていてもタッチする
            # (2026-12-30 段階 2: 白 0.77・確度 98% の本物の G1 が、寄せで位置が 7 cm 動き、そばの「2 本に見えた」場所の
            # 下げ (CONF_PEN_R) の中に入って 39% になり、タッチの直前に外した)
        self.send(0.0, 0.0)
        self.log('確認', tr(f'G{k} とした候補 {self.w((c.x, c.y))} の確度が {pct(f).strip()} で、タッチの下限 {pct(CONF_TOUCH_MIN).strip()} より低いため、タッチしません',
                          f'The candidate taken as G{k} at {self.w((c.x, c.y))} has confidence {pct(f).strip()}, below the '
                          f'{pct(CONF_TOUCH_MIN).strip()} needed to touch, so it is not touched'))
        self.reject(c, k, '確度がタッチの下限より低い', 'its confidence is below the minimum for a touch')
        return True

    def face_aim(self, k, goal):
        """Where to face for the touch photo: the centre of the thin objects in the latest scan within FACE_MATCH
        (plus the pole ring) of the goal estimate, else the estimate (2026-12-30 stage 2: the buzzer sounded next to
        G1, but the robot faced the estimate and the photo showed the black decoy)."""
        ring = markers.SPACING / (2 * math.sin(math.pi / k)) if k > 1 else 0.0
        try:
            pts = [p for p in self.live_poles() if math.hypot(p[0] - goal[0], p[1] - goal[1]) <= FACE_MATCH + ring]
        except Exception:                                   # noqa: BLE001
            pts = []
        if not pts:
            return goal
        if k == 1:
            return min(pts, key=lambda p: math.hypot(p[0] - goal[0], p[1] - goal[1]))[:2]
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    def face_goal(self, k, goal, t):
        """Real robot: before a touch, turn on the spot to face G{k} and stop until the camera picture is new, so the
        touch photo shows the goal (3.8.0, the owner's request after real run ba: G3 was reached but the robot faced
        away and the photo did not show it). True while turning or waiting."""
        if not nav_base.REAL:
            return False
        x, y, yaw = self.pose
        aim = self.face_aim(k, goal)
        b = wrap(math.atan2(aim[1] - y, aim[0] - x) - yaw)
        st = self.face.get(k)
        if st is not None and len(st) > 2 and t - st[2] > 2.0:
            st = None                                       # 前に向いたのは別の寄せの時: 向き直す (2026-12-30 段階 2: 24 秒前に向いた
                                                            # 扱いのまま、反対を向いてタッチした)
        if len(st or ()) > 2:
            st[2] = t
        if st is None:
            st = self.face[k] = [t, None, t]
            if abs(b) > FACE_TOL:
                self.log('タッチ', tr(f'G{k} のそばに来ました。写真に写すため、G{k} の方を向いてからタッチします（{math.degrees(b):+.0f}°）',
                                    f'Next to G{k}. Turning to face it before the touch, so the photo shows it ({math.degrees(b):+.0f}°)'))
        if t - st[0] > FACE_TIMEOUT:
            return False
        if abs(b) > FACE_TOL:
            st[1] = None
            self.send(0.0, math.copysign(min(0.6, max(0.25, 1.2 * abs(b))), b))
            return True
        if st[1] is None:
            st[1] = t
        if t - st[1] < FACE_SETTLE:
            self.send(0.0, 0.0)
            return True
        return False

    def live_poles(self):
        """Thin objects standing out in the latest scan (odom), as pole centres."""
        s = getattr(self, 'scan', None)
        if s is None:
            return []
        try:
            rx, ry, ryaw = self.pose_at(self.stamp_of(s))
        except Exception:
            rx, ry, ryaw = self.pose
        r = [v if s.range_min < v < 30.0 else math.inf for v in s.ranges]
        n, da = len(r), s.angle_increment
        # スキャンの継ぎ目をまたぐ物を 1 つにするため、物の切れ目から数え始める
        start = next((q for q in range(n) if r[q] == math.inf or abs(r[q] - r[q - 1]) > FINAL_STEP), None)
        if start is None:
            return []
        out, t = [], 0
        while t < n:
            i = (start + t) % n
            if r[i] == math.inf:
                t += 1
                continue
            m = 1
            while t + m < n and r[(i + m) % n] != math.inf and abs(r[(i + m) % n] - r[(i + m - 1) % n]) <= FINAL_STEP:
                m += 1
            run = [r[(i + q) % n] for q in range(m)]
            rm = min(run)
            left, right = r[(i - 1) % n], r[(i + m) % n]
            if rm * m * da <= explore.POLE_MAX_WIDTH and left > rm + FINAL_EDGE and right > rm + FINAL_EDGE:
                ang = s.angle_min + (i + (m - 1) / 2) * da
                d = sum(run) / m + 0.015                           # 棒の表面から中心へ
                px, py = nav_base.SCAN_X + d * math.cos(ang), d * math.sin(ang)
                out.append((rx + px * math.cos(ryaw) - py * math.sin(ryaw), ry + px * math.sin(ryaw) + py * math.cos(ryaw)))
            t += m
        return out

    def final_approach(self, k, goal):
        """Real robot, close to G{k}: find its poles in the latest scan and use the centre they give (3.8.0, the
        owner's choice after real run az: the robot touched about 0.25 m from the estimate, off the real G3). The map
        and the pose drift by several cm after map rebuilds and back-offs; the poles seen now are measured from the
        robot itself. Thin objects near the estimate are taken as poles only in a set whose gaps match the pole
        spacing, so the end of a wall next to the goal is not taken. Returns the goal to use."""
        if not nav_base.REAL or goal is None or getattr(self, 'scan', None) is None:
            return goal
        x, y = self.pose[0], self.pose[1]
        if math.hypot(goal[0] - x, goal[1] - y) > FINAL_R:
            return goal
        near = [p for p in self.live_poles() if math.hypot(p[0] - goal[0], p[1] - goal[1]) <= FINAL_MATCH]
        need = 1 if k == 1 else 2
        best = None
        for m in range(min(k, len(near)), need - 1, -1):
            for comb in itertools.combinations(near, m):
                if any(abs(math.hypot(a[0] - b[0], a[1] - b[1]) - markers.SPACING) > FINAL_SP_TOL
                       for a, b in itertools.combinations(comb, 2)):
                    continue
                score = sum(math.hypot(p[0] - goal[0], p[1] - goal[1]) for p in comb)
                if best is None or score < best[0]:
                    best = (score, comb)
            if best is not None:
                break
        if best is None:
            return goal
        comb = best[1]
        cx = sum(p[0] for p in comb) / len(comb)
        cy = sum(p[1] for p in comb) / len(comb)
        if len(comb) < k:
            # 見えない棒は、見えた棒の向こう側 (ロボットから遠い側) にある: 輪の中心は、見えた棒の中点より奥
            ring = markers.SPACING / (2 * math.sin(math.pi / k))
            a, b = comb[0], comb[1]
            half = math.hypot(a[0] - b[0], a[1] - b[1]) / 2
            off = math.sqrt(max(0.0, ring * ring - half * half))
            nx, ny = -(b[1] - a[1]), b[0] - a[0]
            ln = math.hypot(nx, ny) or 1.0
            nx, ny = nx / ln, ny / ln
            if nx * (cx - x) + ny * (cy - y) < 0:
                nx, ny = -nx, -ny
            cx, cy = cx + off * nx, cy + off * ny
        shift = math.hypot(cx - goal[0], cy - goal[1])
        c = self.by_kind.get(k)
        if c is not None:
            # 直す前の位置から FINAL_MATCH より離れない: 直すたびに少しずつずれ、隣の物を追いかけないように
            # (3.8.0。2026-12-29 実機の走行 be: 寄せを重ねて、G1 の目標が 50 cm 動いた)
            if not hasattr(self, 'final_origin'):
                self.final_origin = {}
            ox, oy = self.final_origin.setdefault(id(c), (goal[0], goal[1]))
            if math.hypot(cx - ox, cy - oy) > FINAL_MATCH:
                return goal
            c.x, c.y = cx, cy
        t = self.el()
        if shift > 0.03 and t - getattr(self, 'final_log_t', -1e9) > 2.0:
            self.final_log_t = t
            self.log('寄せ', tr(f'G{k} のそばで、いま見えている棒 {len(comb)} 本から位置を直しました: {self.w(goal)} から {self.w((cx, cy))}'
                               f'（{shift * 100:.0f} cm）',
                               f'Close to G{k}: corrected its position from the {len(comb)} poles seen now, from {self.w(goal)} to '
                               f'{self.w((cx, cy))} ({shift * 100:.0f} cm)'))
        return (cx, cy)

    def wall_between(self, k, goal):
        """Real robot: the laser toward G{k} hits something more than SIGHT_GAP short of its centre, so a wall stands
        between (3.8.0. 2026-12-28 real run ap: G3 was judged touched from 25 cm away, on the near side of a wall).
        The first time, the walls near G{k} are kept in the map (pole_clear) so the path goes round."""
        if not nav_base.REAL or getattr(self, 'scan', None) is None:
            return False
        rx, ry = self.to_robot(goal)
        lx = rx - nav_base.SCAN_X
        d = math.hypot(lx, ry)
        if d < 1e-3:
            return False
        s = self.scan
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        diff = np.abs((a - math.atan2(ry, lx) + math.pi) % (2 * math.pi) - math.pi)
        win = diff <= math.atan2(0.04, d)
        m = win & np.isfinite(r) & (r > s.range_min)
        # 近すぎて測れない (range_min 以下) 向きは、手前に物があるとみなす。一度間に壁があったゴールは、レーザーが
        # ゴールに届くと確かめられるまで、間に壁があるとみなす (3.8.0。実機の走行 as: 壁に 14 cm まで寄ると測れなくなり、
        # 2 秒後に壁の手前でタッチとした)
        near = win & np.isfinite(r) & (r <= s.range_min)
        if not near.any():
            if not m.any():
                return k in self.behind_wall
            if float(r[m].min()) >= d - SIGHT_GAP:
                return False
        hit = float(r[m].min()) if m.any() else float(s.range_min)
        if k not in self.behind_wall:
            self.behind_wall.add(k)
            self.path = []
            # 回り込みはここから始まる。それまでの「近づけない」の数えを消す (3.8.0。実機の走行 av: 間に壁があると分かった
            # 0.5 秒後の地図の作り直しで、本物の G3 を「2 回作り直しても近づけない」として外した)
            c = self.by_kind.get(k)
            if c is not None:
                self.stalls.pop(id(c), None)
            self.nopath_since = None
            self.anchor = None
            self.log('確認', tr(f'G{k} まで {math.hypot(rx, ry):.2f} m ですが、間に物があります（レーザーが {hit:.2f} m で当たる。'
                              f'G{k} の中心は {d:.2f} m）。タッチとせず、回り込みます',
                              f'G{k} is {math.hypot(rx, ry):.2f} m away, but something stands between (the laser hits at '
                              f'{hit:.2f} m; the centre of G{k} is at {d:.2f} m). Not a touch; going round'))
        return True

    def pole_absent(self, k, goal, t):
        """Real robot, about to touch G{k}: True if the laser toward the goal reaches more than POLE_SEEN_GAP beyond
        its centre, so no pole stands there (the robot stops and looks). After POLE_ABSENT_T s the candidate is
        rejected (its confidence lowered) so another is chosen (3.8.0; 2026-12-29 real run cf: G1 was touched from the
        other side of the paper wall; the photo showed empty floor straight ahead, the pole was off to the side)."""
        if KNOWN or not nav_base.REAL or getattr(self, 'scan', None) is None:
            return False
        rx, ry = self.to_robot(goal)
        lx = rx - nav_base.SCAN_X
        d = math.hypot(lx, ry)
        if d < 1e-3:
            return False
        s = self.scan
        r = np.asarray(s.ranges, np.float32)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        diff = np.abs((a - math.atan2(ry, lx) + math.pi) % (2 * math.pi) - math.pi)
        ring = markers.SPACING / (2 * math.sin(math.pi / k)) if k > 1 else 0.0   # 2 本・3 本は中心の向きが棒の間を抜ける
        win = diff <= math.atan2(ring + 0.06, d)
        if (win & np.isfinite(r) & (r <= s.range_min)).any():
            return False                                    # 近すぎて測れない向きがある: 棒があるとみなす
        m = win & np.isfinite(r) & (r > s.range_min)
        if m.any() and float(r[m].min()) <= d + POLE_SEEN_GAP:
            if not hasattr(self, 'absent_since'):
                self.absent_since = {}
            self.absent_since.pop(k, None)
            wide = wall_width(r, a, s.range_min, int(np.flatnonzero(m)[np.argmin(r[m])]))
            if wide > 2 * ring + POLE_W_MAX:
                # 目の前の物が、棒の幅より広い (壁): タッチしない (2026-12-30 段階 2: 紙の壁の外から、壁を G1 としてタッチした)
                c = self.by_kind.get(k)
                self.send(0.0, 0.0)
                self.log('確認', tr(f'G{k} の向きに見える物の幅が {wide:.2f} m あり、棒ではなく壁です。タッチしません',
                                  f'The object toward G{k} is {wide:.2f} m wide: a wall, not a pole. Not a touch'))
                if c is not None:
                    self.reject(c, k, 'タッチの前に、目の前の物が棒より広い (壁) とレーザーで分かった',
                                'the laser showed the object in front was wider than a pole (a wall) before the touch')
                return True
            return False
        if not hasattr(self, 'absent_since'):
            self.absent_since = {}
        since = self.absent_since.setdefault(k, t)
        reach = float(r[m].min()) if m.any() else float('inf')
        self.send(0.0, 0.0)
        if t - since < POLE_ABSENT_T:
            return True
        self.absent_since.pop(k, None)
        c = self.by_kind.get(k)
        far = tr('どこにも当たらない', 'hits nothing') if reach == float('inf') else tr(f'{reach:.2f} m まで届く', f'reaches {reach:.2f} m')
        self.log('確認', tr(f'G{k} の中心まで {d:.2f} m ですが、その向きのレーザーが{far}ため、そこに棒はありません。タッチしません',
                          f'The centre of G{k} is {d:.2f} m away, but the laser in that direction {far}, so no pole stands '
                          'there. Not a touch'))
        if c is not None:
            self.reject(c, k, 'タッチの前に、ゴールの距離に棒がレーザーで見えなかった',
                        'no pole was seen by the laser at the goal distance before the touch')
        self.path = []
        return True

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
            wall = self.with_low(self.score >= OCC_TH)      # 車輪の空回りで見つけた低い物も残す (3.8.0、Codex の指摘)
            self.blocked = self._dilate(wall, self.inflate_k)
            self.cost = self.make_cost(wall)

    def later_goals(self, turn):
        """Positions (odom) of goals whose turn has not come yet."""
        return [self.known(k) for k in GOALS if turn is not None and k > turn and self.known(k) is not None]

    def later_keep_r(self, turn):
        """How far the robot centre keeps from goals whose turn has not come yet. Gazebo: KEEP_OUT (the referee
        counts a touch). Real robot: only so far that the robot does not hit the marker base, and less when there is
        no path (3.8.0, real run bf: KEEP_OUT 0.40 around G3 closed the only way round the wall to G1; the owner
        judges the touches by the buzzer, and passing by is no touch)."""
        if not nav_base.REAL:
            return KEEP_OUT
        return ROBOT_R + MARKER_BASE_R + (LOOSE_CLEAR if turn in getattr(self, 'loose_keep', ()) else BASE_CLEAR)

    def keep_out(self, turn):
        """Goals whose turn has not come yet are no-go zones (touching them now does not count)."""
        kr = self.later_keep_r(turn)
        k_out = int(math.ceil(kr / RES))
        yy, xx = np.ogrid[-k_out:k_out + 1, -k_out:k_out + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= kr ** 2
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
        r = ROBOT_R + MARKER_BASE_R + (LOOSE_CLEAR if turn in self.loose_keep else BASE_CLEAR)
        k_b = int(math.ceil(r / RES))
        yy, xx = np.ogrid[-k_b:k_b + 1, -k_b:k_b + 1]
        disk = (yy * yy + xx * xx) * RES * RES <= r ** 2
        for c in self.cands3:
            if goal is not None and math.hypot(c.x - goal[0], c.y - goal[1]) < SAME_KIND_R:
                continue                                   # いま向かうゴール: 近づいてタッチする
            if self.view_pt is not None and c is self.by_kind.get(turn):
                continue
            if turn in self.loose_keep and c.kind is None:
                continue                                   # 道がないとき: ゴールと決まっていない候補は、台がない (家具の脚など) かもしれない
            if self.pose is not None and math.hypot(c.x - self.pose[0], c.y - self.pose[1]) < r:
                continue                                   # もう範囲の中にいる (出発点のすぐ前の目印など): 閉じ込めない
            cy, cx = self.cell((c.x, c.y))
            y0, x0 = cy - k_b, cx - k_b
            ys, xs = max(0, y0), max(0, x0)
            ye, xe = min(N, cy + k_b + 1), min(N, cx + k_b + 1)
            if ys < ye and xs < xe:
                self.blocked[ys:ye, xs:xe] |= disk[ys - y0:ye - y0, xs - x0:xe - x0]

    # ---- 毎回の処理 / every step --------------------------------------------------------
    def on_gyro(self, m):
        """The gyro, on its own thread (goals_imu). Not named on_imu: nav_base subscribes on_imu on the busy main node
        too, and the override there added every reading a second time, late and out of order (2027-01-01: the sum said
        -165° and +165° while the view said 0°; 81.6 readings a second arrived for 45 sent)."""
        now, wz = time.monotonic(), m.angular_velocity.z
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9    # 足し上げは、ジャイロが測った時刻の差で
        if self.imu_stamp is not None:
            d = st - self.imu_stamp if st > self.imu_stamp else now - (self.imu_t or now)
            self.imu_gap = max(self.imu_gap, d)
            if d >= 1.0:
                self.imu_lost += d                          # 1 秒以上届かなかった間は、回った量が分からない
        if self.imu_stamp is not None and 0.0 < st - self.imu_stamp < 1.0:
            self.imu_int += wz * (st - self.imu_stamp)
        elif st == 0.0 and self.imu_t is not None and 0.0 < now - self.imu_t < 1.0:
            self.imu_int += wz * (now - self.imu_t)         # 時刻が入っていないジャイロ
        self.imu_stamp, self.imu_t, self.imu_n = st, now, self.imu_n + 1
        self.imu_hist.append((now, wz))
        if len(self.imu_hist) > 50 and now - self.imu_hist[0][0] > 30.0:
            self.imu_hist = [h for h in self.imu_hist if now - h[0] <= 30.0]
        q = m.orientation
        if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return                                          # 向きを出さないジャイロ
        self.imu_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.imu_rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),   # 左右・前後の傾き [rad]
                       math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    def stop_imu(self):
        """Stop the gyro thread (before rclpy.shutdown): left running, the process aborted at exit."""
        ex = getattr(self, 'imu_exec', None)
        if ex is None:
            return
        self.imu_exec = None
        try:
            ex.shutdown(timeout_sec=1.0)
            self.imu_thread.join(1.0)
            self.imu_node.destroy_node()
        except Exception:                                   # noqa: BLE001
            pass

    def imu_mark(self):
        """Where the gyro's turn count stands now, with its bias: the mean turn rate over the last 20 s while the
        robot stood still (None if it moved or there are too few readings). The board's own heading (imu_yaw) drifted
        24° in 6 minutes (2027-01-01: the robot was back facing 12 o'clock, the owner saw)."""
        if self.imu_t is None:
            return None
        now = time.monotonic()
        w = np.array([h[1] for h in self.imu_hist if now - h[0] <= 20.0])
        sd = float(w.std()) if len(w) else None
        # 起動してすぐ出発するため、20 秒分はそろわない (2027-01-01 今回の走行: 測れなかった)。20 個あれば使う
        bias = float(w.mean()) if len(w) >= 20 and sd < 0.03 and abs(float(w.mean())) < 0.02 else None
        return {'int': self.imu_int, 't': now, 'bias': bias, 'n0': self.imu_n, 'lost0': self.imu_lost, 'n': len(w), 'sd': sd,
                'span': (now - min(h[0] for h in self.imu_hist)) if self.imu_hist else 0.0}

    def imu_turn(self, mark):
        """(turn since mark [rad], positive left, bias corrected; seconds since mark), or None."""
        if mark is None or self.imu_t is None:
            return None
        dt = time.monotonic() - mark['t']
        return self.imu_int - mark['int'] - (mark['bias'] or 0.0) * dt, dt

    def imu_stats(self, mark):
        """How well the gyro arrived since mark: readings, rate [Hz], longest gap [s], time not added up [s].
        2027-01-01: the sum said -165° while the view said 0°; a turn in place the same day summed +361.6° for +362.7°."""
        if mark is None or 'n0' not in mark:
            return None
        dt = max(1e-6, time.monotonic() - mark['t'])
        n = self.imu_n - mark['n0']
        return {'n': n, 'hz': n / dt, 'gap': self.imu_gap, 'lost': self.imu_lost - mark.get('lost0', 0.0)}

    def on_battery(self, m):
        now = time.monotonic()
        self.batt.append((now, int(m.data)))
        self.batt = [b for b in self.batt if now - b[0] <= BATTERY_WIN]

    def battery_low(self):
        """The median voltage over the last BATTERY_WIN s, when it is below BATTERY_STOP_MV and the samples cover
        most of the window; else None."""
        b = [v for tt, v in self.batt if time.monotonic() - tt <= BATTERY_WIN]
        if len(b) < BATTERY_MIN_N or time.monotonic() - self.batt[0][0] < BATTERY_WIN * 0.8:
            return None
        med = float(np.median(b))
        return med if med < BATTERY_STOP_MV else None

    def pose_dead(self):
        """How old the map position is, when the run has started and it is older than POSE_DEAD s; else None."""
        age = getattr(self, 'tf_age', 0.0) or 0.0
        if getattr(getattr(self, 'flow', None), 'sh', None) is not None:
            return None                                     # 出発点の景色合わせの間は、地図の位置を使わない (LiDAR の景色・ジャイロ・
            # LiDAR の動きで合わせる) ため、古くても走行を終わらせない (所有者 2027-01-02 今回の走行: 出発点へ戻ると SLAM が
            # 詰まり、仕上げの途中、約 2 cm のずれで走行を終えた)
        return age if self.t0_sim is not None and age > POSE_DEAD else None

    def step(self):
        if self.done or self.pose is None or self.scan is None:
            return
        dead = self.pose_dead()
        if dead is not None:                                # 位置が止まった: 古い位置で走らない (所有者 2027-01-01)
            if hasattr(self, 'n2_cancel'):
                self.n2_cancel()
            self.send(0, 0, ramp=False)
            self.done = 'pose_stale'
            self.log('停止', tr(f'地図での位置が {dead:.1f} 秒前のままです（{POSE_DEAD:.0f} 秒より古い）。'
                              f'SLAM が止まったか遅れているため、その場で止まり、走行をやめます',
                              f'The map position is {dead:.1f} s old (older than {POSE_DEAD:.0f} s). SLAM has stopped '
                              f'or fallen behind, so the robot stops here and ends the run'))
            return
        low = self.battery_low()
        if low is not None:                                 # バッテリー低下: その場で止まる (所有者 2026-12-31)
            if hasattr(self, 'n2_cancel'):
                self.n2_cancel()
            self.send(0, 0, ramp=False)
            self.done = 'low_battery'
            self.log('停止', tr(f'バッテリーが低下しました（{BATTERY_WIN:.0f} 秒の中央値 {low / 1000:.2f} V、'
                              f'{BATTERY_STOP_MV / 1000:.2f} V 未満）。その場で止まります',
                              f'Low battery ({low / 1000:.2f} V, the median over {BATTERY_WIN:.0f} s, below '
                              f'{BATTERY_STOP_MV / 1000:.2f} V). Stopping here'))
            return
        t = self.now()
        if t == 0.0:
            return
        if self.t0_sim is None:
            self.t0_sim, self.t0_wall = t, time.time()
            self.start_xy = self.pose[:2]                   # 出発点 (--search-from start で、見に行く順に使う)
            self.stage_t = t
            self.use_base_inflate()                         # 最初のゴールも、実機の壁からの距離にする (2026-12-29 実機の走行 bl: G1 だけ 0.215 m だった)
            self.r_best_t = t
            self.w_until = t + random.uniform(*WANDER_STRAIGHT)
            self.log('開始', tr('ロボットが動き始めました', 'The robot started moving'))
        self.publish_marker()
        el = t - self.t0_sim
        if el > self.time_limit and FLOW and getattr(self, 'flow', None) is not None and self.flow.time_up(t):
            if t - self.last_csv >= CSV_EVERY:              # 戻る間も、位置を記録する (2027-01-01: 300 秒で止まり、
                self.last_csv = t                           # 出発点で最後に向いた向きが残らなかった)
                self.write_csv(el)
            self.watch_depth(t)
            self.control(t, None)                           # --flow: 時間切れの後は、出発点へ戻る (HOME_T まで)
            return
        if el > self.time_limit:
            self.send(0, 0, ramp=False)
            self.done = 'timeout'
            self.log('停止', tr(f'{self.time_limit:.0f} 秒たっても終わらなかったため、止めました', f'Stopped: not finished within {self.time_limit:.0f} s'))
            return
        if t - self.last_print >= STATUS_EVERY:
            self.last_print = t
            self.log_status()
        if t - getattr(self, 'last_cand_log', -1e9) >= CAND_LOG_EVERY:
            self.show_board(f'{self.el():.0f} 秒の確度', f'confidence at {self.el():.0f} s')
            self.last_cand_log = t
            self.log_cands()
        if t - self.last_csv >= CSV_EVERY:
            self.last_csv = t
            self.write_csv(el)
        self.watch_depth(t)
        self.control(t, None)

    def cand_lines(self, k, top_n=6):
        """The candidates for G{k}, most often seen as k poles first: one short text each (3.8.0, run bq 2026-12-29:
        the record did not show why the real G1 and G3, seen near the places the owner gave, were not chosen)."""
        out = []
        x, y = self.pose[0], self.pose[1]
        fails = getattr(self, 'failed_at', ())
        on = self.conf_on()
        key = (lambda c: -self.conf(c, k)) if on else (lambda c: -c.n.get(k, 0))
        for c in sorted((c for c in self.cands3 if c.n.get(k, 0)), key=key)[:top_n]:
            q = self.color_score(c, k)
            st = [tr(f'確度 {self.conf(c, k):.2f}', f'conf {self.conf(c, k):.2f}')] if on else []
            if self.by_kind.get(k) is c:
                st.append(tr('ゴール', 'goal'))
            if id(c) in self.rejected:
                st.append(tr('違う', 'rejected'))
            if id(c) in getattr(self, 'color_out', {}).get(k, ()):
                st.append(tr('色が違う', 'wrong colour'))
            if c.kind not in (None, k):
                st.append(f'G{c.kind}' if c.kind and c.kind > 0 else tr('ほかの目印', 'other marker'))
            if c.top() != k:
                st.append(tr(f'本数 {c.top()}', f'count {c.top()}'))
            elif not self.free_or_vouched(c, k):
                st.append(tr('壁', 'wall'))
            elif nav_base.REAL and not on and not self.worth_going(c, k, quiet=True):
                st.append(tr('見て回り中', 'looking first'))
            if any(math.hypot(c.x - fx, c.y - fy) < NEAR_FAIL_R for fx, fy in fails):
                st.append(tr('失敗のそば', 'near a failure'))
            out.append(f'{self.w((c.x, c.y))} [{c.counts()}] {math.hypot(c.x - x, c.y - y):.1f}m '
                       f'{tr("色", "colour")} {"-" if q is None else f"{q:.2f}"}{" " + "/".join(st) if st else ""}')
        return out

    def show_board(self, why_ja, why_en):
        """Confidence mode: a framed block with the tag 確度表 / CONFIDENCE, shown in the terminal too: for every goal its
        state and its best candidates, one per line, with the confidence as a percentage and a bar. Written when a goal
        is decided or changed, at each touch and every CAND_LOG_EVERY (the owner's requests 2026-12-29: easy to follow
        live, not buried in other lines; the confidence of the candidates and of the touched goals easy to see)."""
        if not self.conf_on() or self.pose is None:
            return
        x, y = self.pose[0], self.pose[1]
        info = getattr(self, 'touch_info', {})
        line = '─' * 14
        self.log('確度表', f'┌{line} {self.el():.1f} {tr("秒", "s")}  {tr(why_ja, why_en)} {line}')
        for k in GOALS:
            chosen = self.by_kind.get(k)
            if k in self.touched:
                f, q = info.get(k, (None, None))
                state = tr(f'タッチ済み（{self.touched[k]:.1f} 秒、タッチしたときの確度 {pct(f)}）',
                           f'TOUCHED (at {self.touched[k]:.1f} s, confidence when touched {pct(f)})')
            elif k in self.missing:
                state = tr('無いと判断', 'judged MISSING')
            elif k in self.unreachable:
                state = tr('行けないと判断', 'judged UNREACHABLE')
            elif k == self.current():
                state = tr('>> 今の番 <<', '>> ITS TURN <<')
            else:
                state = tr('決めた', 'decided') if chosen is not None else tr('未定', 'not decided')
            self.log('確度表', f'│ G{k} ({markers.LABELS[k]})  {state}')
            cs = sorted((c for c in self.cands3 if c.n.get(k, 0) >= 3), key=lambda c: -self.conf(c, k))[:BOARD_TOP]
            if chosen is not None and chosen not in cs:
                cs = [chosen] + cs[:BOARD_TOP - 1]
            if not cs:
                self.log('確度表', '│      ' + tr('候補なし', 'no candidate'))
            for c in cs:
                f = self.conf(c, k)
                q = self.color_score(c, k)
                col = tr('色 未測定', 'colour not measured') if q is None else tr(
                    f'{markers.COLOR_JA[markers.GOAL_COLORS[k]]}らしさ {q:.2f}', f'{markers.GOAL_COLORS[k]} score {q:.2f}')
                self.log('確度表', f'│   {"★" if c is chosen else " "} {pct(f)} {conf_bar(f)} {self.w((c.x, c.y))}  '
                         + tr(f'{k} 本に {c.n.get(k, 0)} 回、{col}、ここから {math.hypot(c.x - x, c.y - y):.1f} m',
                              f'{k} poles x{c.n.get(k, 0)}, {col}, {math.hypot(c.x - x, c.y - y):.1f} m away'))
        self.log('確度表', '└' + '─' * 40 + tr(f'  （★ 選んだ候補、確度 {CONF_SURE:.0%} 以上で確定）',
                                                f'  (★ chosen; decided at {CONF_SURE:.0%} or more)'))

    def look_back(self, k, t):
        """Confidence mode, about to touch G{k} (not black) whose colour the camera never measured and whose
        confidence is below CONF_SURE: back up LOOK_BACK_T s once, so the pole is far enough for the camera
        (CAM_RANGE) and survey() looks at it before the touch (runs bw, cc 2026-12-29: from the touch distance the black
        decoy was at the edge of the picture, its colour was not measured, and it was touched as the white G1)."""
        c = self.by_kind.get(k)
        if (not self.conf_on() or c is None or not self.cam_on or markers.GOAL_COLORS[k] == 'black'
                or self.color_score(c, k) is not None or self.conf(c, k) >= CONF_SURE):
            return False
        if not hasattr(self, 'look_back_done'):
            self.look_back_done = set()
        if (k, id(c)) in self.look_back_done:
            return False
        self.look_back_done.add((k, id(c)))
        self.sv_done.discard((k, id(c)))
        self.sv_tries.pop((k, id(c)), None)
        self.sv_queue = None
        self.look_back_until = t + LOOK_BACK_T
        self.log('確認', tr(f'G{k} の色をカメラで一度も測れていないため（確度 {self.conf(c, k):.2f}）、タッチの前に少し下がって見ます',
                          f'The colour of G{k} was never measured by the camera (confidence {self.conf(c, k):.2f}), so the robot '
                          f'backs up a little and looks before the touch'))
        return True

    def summary(self, el, dist, ok):
        """At the end: a framed summary with the tag まとめ / SUMMARY, shown in the terminal too (the owner's request
        2026-12-29): the result and why, time, distance, and for each goal what the robot did, then the last board."""
        line = '━' * 14
        title = tr('まとめ', 'SUMMARY')
        self.log('まとめ', f'┏{line} {title} {line}')
        why = {'reached': tr('行けるゴールに順にタッチした', 'touched the reachable goals in order'),
               'no_goals': tr('タッチできるゴールがなかった', 'no goal could be touched'),
               'timeout': tr(f'{self.time_limit:.0f} 秒の時間切れ', f'time limit of {self.time_limit:.0f} s reached'),
               'interrupted': tr('中断した', 'interrupted'),
               'low_battery': tr('バッテリーが低下した', 'low battery'),
               'pose_stale': tr('地図での位置が新しくならなかった（SLAM の遅れ）', 'the map position stopped updating (SLAM fell behind)'),
               'error': tr('プログラムの誤りで止まった（ログの「エラー」を見てください）', 'stopped by a program error (see the ERROR lines in the log)')}.get(self.done, str(self.done))
        if not ok and self.done in ('reached', 'no_goals'):
            # 終わりの判断はしたが、置いた配置と違う (行けるはずのゴールを飛ばした)。理由を添える (走行 cg: 「失敗（行けるゴールに
            # 順にタッチした）」と出て、なぜ失敗か分からなかった)
            why += tr('。ただし、置いたゴールを「行けない・無い」と判断した', '; but a goal that was placed was judged unreachable or missing')
        self.log('まとめ', tr(f'┃ 結果: {"成功" if ok else "失敗"}（{why}）', f'┃ Result: {"SUCCESS" if ok else "FAILED"} ({why})'))
        self.log('まとめ', tr(f'┃ 時間 {el:.1f} 秒、走った距離 {dist:.2f} m、G1 からのやり直し {getattr(self, "redos", 0)} 回',
                            f'┃ time {el:.1f} s, distance {dist:.2f} m, redone from G1 {getattr(self, "redos", 0)} times'))
        info = getattr(self, 'touch_info', {})
        for k in GOALS:
            p = self.known(k)
            where = self.w(p) if p is not None else '-'
            if k in self.touched:
                f, q = info.get(k, (None, None))
                what = tr(f'タッチ {self.touched[k]:.1f} 秒', f'touched at {self.touched[k]:.1f} s')
                more = ((tr(f'、タッチしたときの確度 {pct(f).strip()} {conf_bar(f)}', f', confidence when touched {pct(f).strip()} {conf_bar(f)}') if f is not None else '')
                        + tr(f'、色 {"-" if q is None else f"{q:.2f}"}', f', colour {"-" if q is None else f"{q:.2f}"}'))
            elif k in self.missing:
                what, more = tr(f'無いと判断 {self.missing[k]:.1f} 秒', f'judged missing at {self.missing[k]:.1f} s'), ''
            elif k in self.unreachable:
                what, more = tr(f'行けないと判断 {self.unreachable[k]:.1f} 秒', f'judged unreachable at {self.unreachable[k]:.1f} s'), ''
            else:
                what, more = tr('タッチしていない', 'not touched'), ''
            self.log('まとめ', f'┃ G{k} ({markers.LABELS[k]}): {what}{more}' + tr(f'、位置 {where}', f', position {where}'))
        self.log('まとめ', '┗' + '━' * 40)
        self.show_board('終わったときの確度', 'confidence at the end')

    def log_cands(self):
        """Every STATUS_EVERY: the candidates for the goal whose turn it is (one line)."""
        k = self.current()
        if k is None or not self.cands3:
            return
        lines = self.cand_lines(k)
        if lines:
            self.log('候補', (tr(f'G{k} の候補（確度の高い順）: ', f'G{k} candidates (highest confidence first): ') if self.conf_on() else
                     tr(f'G{k} の候補（{k} 本に見えた回数の多い順）: ', f'G{k} candidates (most often seen as {k} poles first): '))
                     + '; '.join(lines), echo=False)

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
                      f(tg[0] + self.spawn[0]) if tg else '', f(tg[1] + self.spawn[1]) if tg else '']
                     + self.csv_more())

    def csv_more(self):
        """The finer decisions, for checking a run afterwards (3.8.0, the owner's request 2026-12-29)."""
        sl = getattr(self, 'slip_last', None)
        pl = self.path_left() if NAV == 'gridmap' and hasattr(self, 'path') else None
        return [f'{getattr(self, "v_out", 0.0):.3f}', f'{getattr(self, "w_out", 0.0):.3f}',
                f'{sl[0]:.3f}' if sl else '', f'{sl[1]:.3f}' if sl else '',
                f'{math.degrees(sl[2]):.0f}' if sl else '', f'{math.degrees(sl[3]):.0f}' if sl else '',
                str(len(getattr(self, 'low', ()))), str(len(getattr(self, 'depth_cells', ()))),
                f'{pl:.2f}' if pl is not None else '', '1' if getattr(self, 'no_path', False) else '0',
                str(self.batt[-1][1]) if getattr(self, 'batt', None) else '',   # 基板の電圧 (別の記録の道具を動かさない)
                f'{self.tf_age:.2f}' if hasattr(self, 'tf_age') else '']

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
        if FLOW:
            # --flow: 探してタッチするまでを 1 本の流れで動かす (flow.py。Codex の見直し 2026-12-30)
            if getattr(self, 'flow', None) is None:
                self.flow = flow.Flow(self, sys.modules[__name__])
            self.flow.step(t)
            return
        x, y, _ = self.pose
        lb = getattr(self, 'look_back_until', None)
        if lb is not None:
            if t < lb and not nav_base.rear_blocked(self):
                self.send(-LOOK_BACK_V, 0.0)                # 色を見るために下がる (look_back)
                if hasattr(self, 'anchor'):
                    self.anchor = (self.pose[0], self.pose[1], t)
                return
            self.look_back_until = None
            self.send(0.0, 0.0)
        gn = getattr(self, 'give_up_next', None)
        if gn is not None:
            self.give_up_next = None
            if gn[0] == self.current():
                self.give_up(*gn)
                if self.current() is None:
                    return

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
        if self.recheck_touched(t):
            return
        if KNOWN and self.given.get(k) is None:
            self.skip(k, tr('座標が渡されていない（置かれていない）', 'no coordinates passed (not placed)'))
            return
        goal = self.known(k)
        if NAV == 'gridmap':
            if goal is not None:
                self.clear_around(goal, self.pole_clear(k) if (nav_base.REAL or k in self.behind_wall) else R_GOAL)
            self.keep_out(k)
        elif t - self.stage_t > GIVE_UP:                    # reactive: このゴールに使う時間を過ぎた
            if goal is not None:
                self.give_up(k, tr(f'{GIVE_UP:.0f} 秒たってもタッチできなかった', f'not touched after {GIVE_UP:.0f} s'))
            else:
                self.skip(k, tr(f'{GIVE_UP:.0f} 秒探しても見つからなかった', f'not found after searching {GIVE_UP:.0f} s'))
            return

        if self.gap_step(t):
            return                                          # 隙間を通っている間は、色を見るための向き替えをしない (2026-12-30 段階 2:
            # 隙間の途中で 3 つの候補の色を見に回り、20 秒止まったまま隙間の時間切れになった)
        if self.sweeping(k, t):
            for kk in GOALS:
                if markers.GOAL_COLORS.get(kk) != 'black' and self.glance(kk, t):
                    return                                  # 見て回る間も、近くの色を測っていない候補は向いて色を測る
            self.seek_frontier(k, t, new_scan, hunting=True)
            return
        if goal is not None:
            if not self.hunting:
                # 探し続けている間は消さない: 境目が無いと分かるまでの待ち時間を数えるため (3.8.0。実機の走行 af: 毎回消して、
                # 境目が無いまま 60 秒止まっていた)
                self.none_since = None
            how = (tr('渡された座標', 'coordinates given') if KNOWN and k not in self.refined
               else tr('見つけた位置', 'position found') if not KNOWN else tr('棒に合わせた位置', 'position adjusted to the poles'))
            self.announce(('go', k), '目標', tr(f'G{k} へ向かいます: {how} {self.w(goal)}', f'Heading for G{k}: {how} {self.w(goal)}'))
            if self.survey(k, t):
                return
            if self.hunt(k, t):
                if self.glance(k, t):
                    return
                self.seek_frontier(k, t, new_scan, hunting=True)
                return
            if not self.checked(k, t):
                self.move_to(t, new_scan)
                if NAV == 'gridmap' and self.view_pt is None:
                    self.watch_no_path(k, t)                # 確かめに近づく途中でも、道がなければ「行けない」を疑う (3.8.0。
                                                            # 実機の走行 ar: 壁の向こうの G3 へ 240 秒、下がっては地図を作り直した)
                return
            goal = self.final_approach(k, goal)
            if math.hypot(goal[0] - x, goal[1] - y) < TOUCH_ROBOT and not self.wall_between(k, goal) and self.ring_ready(k):
                if self.face_goal(k, goal, t):
                    return                                  # タッチの前に、ゴールの方を向く
                if self.pole_absent(k, goal, t):
                    return                                  # ゴールの距離に棒が見えない: タッチしない
                if not KNOWN and self.wrong_color_at_touch(k, goal):
                    return                                  # 向いて撮った画像でも色がはっきり違う: ほかの候補を先に試す
                if self.look_back(k, t):
                    return                                  # 色を一度も測れていない: 下がって見てから
                if self.low_conf_touch(k):
                    return                                  # 確度が低すぎる: タッチせず、ほかを探す
                self.touched[k] = self.el()
                if not hasattr(self, 'touch_info'):
                    self.touch_info = {}
                tc = self.by_kind.get(k)
                self.touch_info[k] = (self.conf(tc, k) if (tc is not None and self.conf_on()) else None,
                                      self.color_score(tc, k) if tc is not None else None)
                self.show_board(f'G{k} にタッチ', f'G{k} touched')
                if self.beeper:
                    self.beeper(k)                          # G1 は 1 回、G2 は 2 回、G3 は 3 回
                photo = self.touch_photo(k)                 # カメラがあれば、タッチした時の画像を残す (3.8.0)
                basis = (tr('棒の位置で判断', 'based on the pole position') if (not KNOWN or k in self.refined) else tr('渡された座標で判断', 'based on the coordinates given'))
                if not KNOWN:
                    ja, en = self.color_note(self.by_kind[k], k)
                    basis += tr(ja, en)
                    if self.conf_on():
                        f = self.conf(self.by_kind[k], k)
                        basis += tr(f'。確度 {pct(f).strip()} {conf_bar(f)}', f'; confidence {pct(f).strip()} {conf_bar(f)}')
                self.log('タッチ', tr(f'■■■ G{k} にタッチしたと判断しました ■■■ ({basis}): 推定位置 {self.w((x, y))}、'
                     f'G{k} の位置 {self.w(goal)}' + (f'。写真: {photo}' if photo else ''),
                     f'■■■ The robot judged that it touched G{k} ■■■ ({basis}): estimated position {self.w((x, y))}, '
                     f'position of G{k} {self.w(goal)}' + (f'. Photo: {photo}' if photo else '')))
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
        if self.glance(k, t):
            return                                         # 近くの、色を測っていない候補を、その場で向いて見る
        if self.peek_pt is not None and self.peek(k, t, new_scan):
            return                                         # のぞきに行く途中は、地図を作り直しても (探し終えていなくても) 続け、時間で終える
        if self.explored_all:
            self.classify()                                # 見て回り終えた: 少なく見えた候補も使える (worth_going)
            if self.by_kind.get(k) is not None:
                return
            if not self.after_search(k, t, new_scan):
                self.skip(k, tr('全域を調べ終えた', 'searched the whole area'))
            return
        self.seek_frontier(k, t, new_scan)

    def seek_frontier(self, k, t, new_scan, hunting=False):
        """Drive to a frontier (the border of unexplored space). With hunting (3.8.0), the area being searched out
        ends the hunt instead of skipping G{k}.
        When no frontier is left, the places hidden by walls are looked at (peek) before the area counts as searched
        (3.8.0, the owner's request 2026-12-28: first check the places hidden by walls near the start point)."""
        if self.peek_pt is not None and self.peek(k, t, new_scan):
            return
        x, y, _ = self.pose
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
            if self.peek(k, t, new_scan):
                return                                     # 壁で見えない所を、のぞいてから「探し終えた」とする
            self.explored_all = True
            self.log('探索', tr('全域を調べ終えました（見ていない所の境目がありません）', 'Searched the whole area (no frontier bordering unexplored space left)'))
            if hunting:
                self.send(0.0, 0.0)
                return
            self.classify()                                # 見て回り終えた: 少なく見えた候補も使える (worth_going)
            if self.by_kind.get(k) is not None:
                return
            if not self.after_search(k, t, new_scan):
                self.skip(k, tr('全域を調べ終えた', 'searched the whole area'))
            return
        self.none_since = None
        self.drive(t, new_scan)
        if self.no_path and self.frontier is not None:     # 境目は、走る間に消えることがある (3.8.0。実機の走行 aw で落ちた)
            k = self.current()
            if nav_base.REAL and k is not None and k not in self.loose_keep:
                # 未確認の所への道は、候補の台のまわりの通らない範囲が閉じていることが多い。すぐにあきらめず、ゴールと決まった
                # 候補の台だけを避けて探し直す (2026-12-29 実機の走行 ch: 本物の G1 の辺りの境目を 0.4 秒と 116 秒であきらめ、
                # 「全域を探した」として、黒いダミーのそばを行き来した。所有者: 未知の領域を切り開く)
                self.loose_keep.add(k)
                self.path = []
                self.log('探索', tr(f'境目 {self.w(self.frontier)} への道がありません。候補の台のまわりの通らない範囲を、ゴールと決まった候補だけにして、道を探し直します',
                                  f'No path to the frontier {self.w(self.frontier)}. Keeping away only from the bases of candidates decided '
                                  'as goals, and searching for a path again'))
                return
            if (nav_base.REAL and k is not None and k not in self.narrow and NAV == 'gridmap'
                    and getattr(self, 'inflate_r', gridmap.INFLATE) > self.narrow_r() + 1e-9):
                # それでも道がなければ、狭い道を試す (走行 ci: 壁の裏の G1 の辺りへの境目は、0.145 m では閉じていた)
                self.narrow.add(k)
                old = getattr(self, 'inflate_r', gridmap.INFLATE)
                self.set_inflate(self.narrow_r())
                self.log('探索', tr(f'境目 {self.w(self.frontier)} への道がまだありません。狭い道かもしれないので、壁から離れる距離を '
                                  f'{old:.2f} m から {self.narrow_r():.2f} m に縮めて、道を探し直します',
                                  f'Still no path to the frontier {self.w(self.frontier)}. It may be a narrow way, so searching again with the '
                                  f'distance kept from walls reduced from {old:.2f} m to {self.narrow_r():.2f} m'))
                return
            self.log('探索', tr(f'境目 {self.w(self.frontier)} への道がないため、あきらめます', f'No path to the frontier {self.w(self.frontier)}, so abandoning it'), echo=False)
            self.failed.append(self.frontier)
            self.frontier = None

    def move_to(self, t, new_scan):
        if self.target_o() is None:
            # 向かう先がない: 決めたゴールを外した直後で、全域を調べ終えて境目もない。止まって、次の周期で
            # 探す・数え直す・飛ばすを決める (2026-12-28 実機: ここで drive が None を受けて止まった)
            self.send(0.0, 0.0)
            return
        if NAV == 'gridmap':
            self.drive(t, new_scan)
        else:
            self.steer(t, self.target_o())

    def dump_map(self, k, t):
        """Real robot: save the map next to the log when there is no path to a known G{k} (3.8.0, real run ax), so
        the cause can be checked afterwards. At most 2 per candidate and 8 per goal (3.8.0: real run be used all 3
        on the first candidates and saved none for the real G1)."""
        base = getattr(self.log, 'path', '')
        self.dumps = getattr(self, 'dumps', {})
        c = self.by_kind.get(k)
        key = (k, id(c) if c is not None else None)
        n, nk = self.dumps.get(key, 0), self.dumps.get(k, 0)
        if not nav_base.REAL or not base.endswith('.log') or n >= 2 or nk >= 8:
            return
        self.dumps[key] = n + 1
        self.dumps[k] = nk + 1
        ends = self.end_cells()
        g = self.known(k)
        path = f'{base[:-4]}_G{k}_nopath_{self.el():05.1f}s.npz'
        try:
            np.savez_compressed(path, score=self.score, low=np.array(self.low, float).reshape(-1, 2), avoid=np.array(getattr(self, "avoid", []), float).reshape(-1, 2),
                                pose=np.array(self.pose, float), goal=np.array(g if g is not None else (np.nan, np.nan), float),
                                ends=np.array(sorted(ends or ()), int).reshape(-1, 2), inflate_r=getattr(self, 'inflate_r', gridmap.INFLATE),
                                spawn=np.array(self.spawn[:2], float),
                                depth_cells=np.array(sorted(getattr(self, 'depth_cells', ())), int).reshape(-1, 2),
                                cands=np.array([(o.x, o.y) for o in self.cands3], float).reshape(-1, 2),
                                cand_n=np.array([(o.n.get(1, 0), o.n.get(2, 0), o.n.get(3, 0)) for o in self.cands3], int).reshape(-1, 3),
                                cand_kind=np.array([o.kind if o.kind is not None else 0 for o in self.cands3], int))
        except Exception:
            return
        self.log('記録', tr(f'G{k} への道がないときの地図を保存しました: {os.path.basename(path)}（タッチできる所 {len(ends or ())} 升目）',
                          f'Saved the map with no path to G{k}: {os.path.basename(path)} (touch places: {len(ends or ())} cells)'))

    def watch_no_path(self, k, t):
        """gridmap: no path to a known goal even with unseen cells free, for NOPATH_WAIT, twice -> unreachable."""
        if not self.no_path:
            self.nopath_since = None
            return
        if self.nopath_since is None:
            self.nopath_since = t
            self.dump_map(k, t)
            if nav_base.REAL and k not in self.loose_keep:
                # 候補の台のまわりの通らない範囲が、壁と合わせて道を閉じることがある (3.8.0。実機の走行 ay: G1 の台と、1 本に
                # 12 回見えただけの物のまわりの範囲が通り道を閉じ、G3 へ行けなかった)。ゴールと決まった候補の台だけを避ける
                self.loose_keep.add(k)
                self.log('道なし', tr(f'G{k} への道がありません。候補の台のまわりの通らない範囲を、ゴールと決まった候補だけにして、道を探し直します',
                                    f'No path to G{k}. Keeping away only from the bases of candidates decided as goals, and searching for a path again'))
            if (nav_base.REAL and NAV == 'gridmap' and k not in self.narrow
                    and getattr(self, 'inflate_r', gridmap.INFLATE) > self.narrow_r() + 1e-9):
                # 実物: 狭い道もすぐに試す。狭い道で入った所 (紙の壁の裏) から、次のゴールで壁からの距離が元に戻って出られなかった
                # (2026-12-29 実機の走行 ck: G1 の後、G2 への道がないまま 80 秒、壁の裏をさまよった)
                self.narrow.add(k)
                old_r = getattr(self, 'inflate_r', gridmap.INFLATE)
                self.set_inflate(self.narrow_r())
                self.log('道なし', tr(f'狭い道かもしれないので、壁から離れる距離を {old_r:.2f} m から {self.narrow_r():.2f} m に縮めて探し直します',
                                    f'It may be a narrow way, so the distance kept from walls is reduced from {old_r:.2f} m to {self.narrow_r():.2f} m'))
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
        if k not in self.narrow and getattr(self, 'inflate_r', gridmap.INFLATE) > self.narrow_r() + 1e-9:
            self.narrow.add(k)
            old_r = getattr(self, 'inflate_r', gridmap.INFLATE)
            self.set_inflate(self.narrow_r())
            self.log('到達不能', tr(f'地図を作り直しても G{k} への道がありません。狭い道かもしれないので、壁から離れる距離を '
                         f'{old_r:.2f} m から {self.narrow_r():.2f} m に縮めて、道を探し直します',
                         f'Still no path to G{k} after rebuilding the map. It may be a narrow way, so searching again with the distance '
                         f'kept from walls reduced from {old_r:.2f} m to {self.narrow_r():.2f} m'))
            return
        if self.conf_on() and self.try_other_side(k):
            return                                         # 一方向からだけで「行けない」としない (所有者の決まり 2026-12-29)
        self.give_up(k, tr(f'まだ見ていない所を通れるとしても、道がない状態が {NOPATH_WAIT:.0f} 秒続いた（地図を作り直しても同じ）。'
                         'まわりを壁で囲まれている',
                         f'no path for {NOPATH_WAIT:.0f} s even when unexplored space is treated as passable, also after rebuilding the map. '
                         'The goal is surrounded by walls'))

    # ---- 地図なしで動く / moving without a map -------------------------------------------
    def points(self, ignore=None):
        """Scan points (robot frame), plus a ring of points around goals whose turn has not come yet."""
        pts = self.scan_points(self.to_robot(ignore) if ignore is not None else None, R_GOAL)
        turn = self.current()
        ring = self.later_keep_r(turn) - (ROBOT_R if nav_base.REAL else 0.0)   # 実物: 点はロボットの縁から離す
        for p in self.later_goals(turn):
            for i in range(16):
                a = 2 * math.pi * i / 16
                pts.append(self.to_robot((p[0] + ring * math.cos(a), p[1] + ring * math.sin(a))))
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
        # その本数に少ししか見えていない候補は、最後のゴールでも近くで別の向きから確かめる (3.8.0。2026-12-28 実機の走行 aq:
        # 3 本に 3 回だけ見えた椅子のキャスターを、確かめずに G3 としてタッチした)
        weak = c.n.get(k, 0) < LAST_RESORT_N
        if (k == max(GOALS) and NAV == 'gridmap' and not (nav_base.REAL and weak)) or id(c) in self.view_ok:
            return True
        top = c.top()
        if top is not None and top > k:
            if self.conf_on():
                # 確度で決めるとき: 確度を下げる。外すだけでは、確度は変わらず、すぐまた選ばれる
                # (走行 by: 同じ候補を 6 ミリ秒ごとに外しては選び、668 回繰り返して時間切れ)
                self.reject(c, k, f'数えると {top} 本で、G{k} の本数より多い目印でした。タッチしません',
                            f'was counted as having {top} poles, more than G{k} has. It will not be touched')
                return False
            self.drop_kind(c, k, f'数えると {top} 本で、G{k} の本数より多い目印でした。タッチしません',
                           f'was counted as having {top} poles, more than G{k} has. It will not be touched')
            c.kind = None                                  # 本数で決め直す (classify)
            return False
        x, y, _ = self.pose
        # 色を確かめた候補は、少なく見えただけでは外さない (3.8.0。2026-12-29 実機の走行 bs: 紙の壁の陰の本物の G1 は白 0.51 と
        # 確かめたが、1 本に 8 回しか見えないとして外し、箱の角にタッチした)
        if c.span() >= VIEW_SPAN and nav_base.REAL and c.n.get(k, 0) < LAST_RESORT_N and not self.color_sure(c, k):
            n = c.n.get(k, 0)
            self.end_view()
            self.reject(c, k, f'近くで向きを変えて見ても、{k} 本に {n} 回しか見えないもの（本数ごとの回数 {c.counts()}）でした',
                        f'was seen as {k} pole{"s" if k != 1 else ""} only {n} time{"s" if n != 1 else ""} even from close by and from another '
                        f'direction (sightings per pole count {c.counts()})')
            return False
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
        # 確度で決めるとき (実機) は短く切り上げる: 着けない見直す位置に 60 秒以上使い、同じ所を行き来した (2026-12-29 実機の走行 ch)
        if t - self.view_since > (min(VIEW_TIMEOUT, VIEW_TIMEOUT_CONF) if self.conf_on() else VIEW_TIMEOUT):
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

    def pick_recount(self, k, unsure=False):
        """A candidate that may be G{k} with a pole hidden: seen with fewer poles than G{k}, but in the
        camera it looked the colour of G{k}. The nearest one not yet rechecked, or None.
        (2026-12-27, the owner's idea: a white single pole may be the white G2 seen with one pole hidden.)
        unsure (3.8.0): after the whole area was searched without finding G{k}, any candidate seen with k poles
        at least once but not often enough to decide, colour aside. 2026-12-28 real robot: in a small room the
        whole area was 'searched' from the start in 4 s, and G1 was skipped with eight such candidates left."""
        if KNOWN or not (self.cam_on or unsure):
            return None
        want = markers.GOAL_COLORS[k]
        x, y, _ = self.pose
        best = None
        for c in self.cands3:
            if id(c) in self.rejected or id(c) in self.rc_done or c.kind is not None:
                continue
            if (c.top() or 0) >= k:
                continue                                   # もう k 本以上と決まった: 本数の数え方 (classify) に任せる
            if self.conf_on() and any(self.by_kind.get(j) is not None and j in self.touched
                                      and math.hypot(c.x - self.by_kind[j].x, c.y - self.by_kind[j].y) < TOUCHED_NEAR_R for j in GOALS):
                continue                                   # タッチしたゴールのすぐそば: そのゴールの目印 (走行 bx: G2 の台を G3 として数え直しに行き 125 秒使った)
            often = False
            if unsure:
                if not c.n[k] or not self.ring_ok(c):
                    # k 本に一度も見えていない、または壁のそば: よく見えたものだけ近づいて数え直す (3.8.0。実機の走行 al・am:
                    # 本物の G3 は壁のそばで 3 本に 18 回、合わせて 480 回見えたが、輪の調べで外れ、別の物を先に見に行った)
                    if sum(c.n.values()) < RECOUNT_SEEN or self.rc_often.get(k, 0) >= RECOUNT_OFTEN_MAX:
                        continue
                    often = True
            elif c.looks < COLOR_LOOKS or c.seen_col.get(want, 0) < COLOR_OK * c.looks:
                continue
            if not often and not self.ring_ok(c):
                continue
            # 空いていて k 本に見えたものを先に、近い順。よく見えたものは、k 本に見えた回数、合わせた回数の多い順
            key = (often, (-c.n[k], -sum(c.n.values())) if often else (math.hypot(c.x - x, c.y - y), 0))
            if self.conf_on():
                # 確度で決めるとき: よく見えた候補から (走行 bw: 本物の G3 は箱の陰で 1 本に 756 回見えたが、
                # 近くの、合わせて 160 回の候補を先に見に行き、そこで 75 秒使った)
                key = (False, (-(sum(c.n.values()) + RECOUNT_K_WEIGHT * c.n[k]), 0))
            if best is None or key < best[0]:
                best = (key, c)
        return best[1] if best else None

    def recount(self, k, t, new_scan, unsure=False):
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
            elif t - self.rc_since > (lim := min(RECOUNT_TIMEOUT, RECOUNT_TIMEOUT_CONF) if self.conf_on() else RECOUNT_TIMEOUT):
                why = (f'{lim:.0f} 秒で見直せなかった', f'could not look again within {lim:.0f} s')
            if why is None:
                self.move_to(t, new_scan)
                return True
            self.rc_done.add(id(c))
            self.rc_cand = self.rc_pt = None
            self.path = []
            self.log('確認', tr(f'候補 {self.w((c.x, c.y))} の見直しを終えました: {why[0]}',
                     f'Finished looking again at the candidate at {self.w((c.x, c.y))}: {why[1]}'))
            return False
        c = self.pick_recount(k, unsure)
        if c is None:
            return False
        x, y, _ = self.pose
        base = math.atan2(y - c.y, x - c.x)
        p = None
        # 横 (±90°)、手前、それでも空いていなければ 30° おきに全周 (3.8.0。2026-12-28 実機の走行 al: 壁のそばの G3 では
        # 3 か所とも通れない升目で、近づかずに G3 を飛ばした)
        angs = [base + math.pi / 2, base - math.pi / 2, base] + [base + math.radians(d) for d in (30, -30, 60, -60, 120, -120, 150, -150, 180)]
        for a in angs:
            q = (c.x + VIEW_STAND * math.cos(a), c.y + VIEW_STAND * math.sin(a))
            cy, cx = self.cell(q)
            if 0 <= cy < N and 0 <= cx < N and not self.blocked[cy, cx]:
                p = q
                break
        if p is None:
            self.rc_done.add(id(c))
            self.log('確認', tr(f'候補 {self.w((c.x, c.y))} のまわり {VIEW_STAND:.2f} m に、見に行ける所がないため、数え直しません',
                     f'No free place {VIEW_STAND:.2f} m around the candidate at {self.w((c.x, c.y))}, so not counting it again'))
            return False
        self.rc_cand, self.rc_pt, self.rc_since = c, p, t
        self.path = []
        col = markers.GOAL_COLORS[k]
        if unsure and (not c.n[k] or not self.ring_ok(c)):
            self.rc_often[k] = self.rc_often.get(k, 0) + 1
            self.log('確認', tr(f'全域を調べても G{k} がないため、合わせて {sum(c.n.values())} 回見えた候補 '
                     f'{self.w((c.x, c.y))}（{c.counts()}）に近づき、{self.w(p)} から本数を数え直します（棒が壁などで隠れたかもしれない）',
                     f'G{k} was not found in the whole area, so going near the candidate at {self.w((c.x, c.y))}, '
                     f'seen {sum(c.n.values())} times in all ({c.counts()}), to count its poles again from {self.w(p)} '
                     f'(poles may have been hidden by a wall)'))
            self.move_to(t, new_scan)
            return True
        if unsure:
            self.log('確認', tr(f'全域を調べても G{k} を決められないため、{k} 本に {c.n[k]} 回だけ見えた候補 {self.w((c.x, c.y))} を、'
                     f'{self.w(p)} から見て数え直します（決めるには {CONFIRM[k]} 回）',
                     f'G{k} is not decided after searching the whole area, so counting again from {self.w(p)} the candidate at '
                     f'{self.w((c.x, c.y))}, seen as {k} pole{"s" if k != 1 else ""} only {c.n[k]} time{"s" if c.n[k] != 1 else ""} '
                     f'({CONFIRM[k]} are needed to decide)'))
            self.move_to(t, new_scan)
            return True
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

    def set_inflate(self, r):
        """Change the distance kept from walls and rebuild the blocked cells (3.8.0)."""
        self.inflate_r = r
        self.inflate_k = self._disk(r)
        wall = self.with_low(self.score >= OCC_TH)
        self.blocked = self._dilate(wall, self.inflate_k)
        if getattr(self, 'soft_k', None) is not None:
            self.cost = self.make_cost(wall)
        self.path = []

    @staticmethod
    def narrow_r():
        """The no-go distance from walls when trying a narrow way: SQUEEZE_INFLATE on the real robot, else NARROW_INFLATE."""
        return max(WALL_MIN_REAL, min(NARROW_INFLATE, SQUEEZE_INFLATE)) if nav_base.REAL else NARROW_INFLATE

    @staticmethod
    def base_inflate():
        """The no-go distance from walls at the start of each goal. Real robot: NARROW_INFLATE, with the cells within
        gridmap.INFLATE made costly (gridmap.CLOSE_COST), so a wide way is taken when there is one and a narrow way
        only when there is none (3.8.0. Real run aw: no path to G3 at INFLATE; trying the narrow way only after
        rebuilding the map and waiting took 60 s and more)."""
        return max(WALL_MIN_REAL, min(NARROW_INFLATE, GAP_INFLATE)) if nav_base.REAL else gridmap.INFLATE

    def use_base_inflate(self):
        """Keep the usual distance from walls for this robot (GAP_INFLATE on the real robot, from the first goal on)."""
        if NAV == 'gridmap' and getattr(self, 'inflate_r', gridmap.INFLATE) != self.base_inflate():
            self.set_inflate(self.base_inflate())

    def begin_stage(self, t):
        self.stage_t = t
        self.face = {}                                      # タッチし直すときも、もう一度ゴールの方を向く
        self.peek_pt = self.peek_at = self.peek_np = None
        self.use_base_inflate()                             # 狭い道を試したのは、そのゴールだけ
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
        pos = self.known(k)
        if not KNOWN and c is not None and self.alternatives(k, c):
            self.reject(c, k, f'行けないと判断したため（{why}）、使わないことにしました',
                        f'cannot be reached ({why}), so it is no longer used')
            return
        if not KNOWN and c is not None:
            # 飛ばす前に、壁の端とした候補も試す (見つからないときと同じ。3.8.0。2026-12-29 実機の走行 bf: 壁の裏の本物の
            # G1 は 1 本に 70 回見えたが、壁の端として候補に入らず、行けない候補だけを試して G1 を飛ばした)
            self.reject(c, k, f'行けないと判断したため（{why}）、使わないことにしました',
                        f'cannot be reached ({why}), so it is no longer used')
            if self.by_kind.get(k) is not None or self.last_resort(k):
                return
        self.unreachable[k] = self.el()
        where = self.w(pos) if pos is not None else ''
        self.log('到達不能', tr(f'G{k} {where} には行けないと判断しました（{why}）。G{k} を飛ばします', f'Judged that G{k} {where} cannot be reached ({why}). Skipping G{k}'))
        self.stage += 1
        self.begin_stage(self.now())

    def finish(self):
        self.send(0, 0, ramp=False)
        self.dump_candidates()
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
    global FLOW, AREA, GOALS, KNOWN, NAV, MOVER, WANDER, GIVE_UP, MARKER_BASE_R, TOUCH_ROBOT, CAMERA, CAM_DEBUG
    ap = argparse.ArgumentParser(description=tr('ゴールの数・置き方・座標を渡すか・動き方を選び、行けるゴールに G1→G2→G3 の順にタッチする', 'Choose the number of goals, the layout, whether to pass coordinates and the navigation strategy, and touch the reachable goals in the order G1->G2->G3'))
    ap.add_argument('--count', type=int, default=3, choices=(1, 2, 3), help=tr('ゴールの数 (G1〜GN)。省略時 3', 'number of goals (G1 to GN), default 3'))
    ap.add_argument('--all-present', action='store_true', help=tr('ゴールを必ず置く (省略時は、それぞれ 70%% の確率で置く)', 'always place every goal (default: each with a 70%% chance)'))
    ap.add_argument('--known', action='store_true', help=tr('置いたゴールの座標を、ロボットのルールに渡す', 'pass the coordinates of the placed goals to the rule'))
    ap.add_argument('--no-pole', action='store_true', help=tr('棒を置かず、床の円だけにする (--known のときだけ)', 'no poles, only circles on the floor (with --known only)'))
    ap.add_argument('--nav', choices=('gridmap', 'reactive'), default='gridmap', help=tr('動き方。省略時 gridmap', 'navigation strategy, default gridmap'))
    ap.add_argument('--mover', choices=('self', 'nav2'), default='self',
                    help=tr('移動のしかた。nav2: 遠くへの移動を Nav2 に頼む (実機。navigators/nav2/bringup.launch.py を先に起動)。省略時 self',
                            'how to move. nav2: ask Nav2 for longer moves (real robot; start navigators/nav2/bringup.launch.py first). Default self'))
    ap.add_argument('--wander', choices=('random', 'wall'), default='random',
                    help=tr('reactive で探すときの歩き回り方: random (ランダムに進む) / wall (壁に沿って進む)。省略時 random', 'how the robot wanders while searching with reactive: random (random walk) / wall (wall following), default random'))
    ap.add_argument('--search-from', choices=('robot', 'start'), default='robot',
                    help=tr('gridmap で、まだ見ていない所を見に行く順: robot (ロボットから近い順) / start (出発点から近い順)。省略時 robot',
                            'with gridmap, the order of visiting unexplored places: robot (nearest to the robot first) / start (nearest to the start point first), default robot'))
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
    ap.add_argument('--camera-debug', metavar='DIR', help=tr(f'カメラで色を見た画像を、測った所の枠をつけて DIR に保存する (最大 {CAM_DEBUG_MAX} 枚。深さの画像と使った距離も同じ名前の .npz に)',
                                                           f'save each picture the camera checked a colour in, with the measured strips drawn, to DIR (at most {CAM_DEBUG_MAX}; the depth image and the distances used go in a .npz of the same name)'))
    ap.add_argument('--world', choices=world_spec.names(), help=tr('世界 (省略時は、動いている世界を自動で判定)', 'world (default: detect the running world)'))
    ap.add_argument('--time-limit', type=float,
                    help=tr('あきらめるまでの秒数 (シミュレーション時間)。省略時は gridmap 900、reactive は ゴールの数 × --give-up + 300', 'seconds before giving up (simulation time); default 900 for gridmap, number of goals x --give-up + 300 for reactive'))
    ap.add_argument('--log-dir', default=os.path.join(HERE, 'logs'), help=tr('記録を書くフォルダー', 'folder for the records'))
    ap.add_argument('--log-name', help=tr('記録のファイル名 (拡張子なし)。省略時は始めた日時', 'record file name without extension (default: the start date and time)'))
    ap.add_argument('--flow', action='store_true',
                    help=tr('探してタッチするまでを 1 本の流れで動かす (実機、--mover nav2。flow.py)',
                            'run search to touch as one state machine (real robot, --mover nav2; flow.py)'))
    ap.add_argument('--area', type=float, default=0.0,
                    help=tr('出発点からこの距離 [m] より遠い候補は、ゴールにしない (0 は限りなし)',
                            'candidates farther than this from the start [m] are not taken as goals (0: no limit)'))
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
    FLOW = args.flow
    AREA = max(0.0, args.area)
    KNOWN, NAV, WANDER, GIVE_UP = args.known, args.nav, args.wander, args.give_up
    MOVER = args.mover
    explore.SEARCH_FROM = args.search_from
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
    if real:
        # 実物: ログの位置は、出発点を (0, 0)、出発のときの前を x、左を y にして書く (所有者の依頼 2026-12-29: Gazebo の部屋の
        # 中心を原点にした (-2.52, 1.35) のような値は、出発点からどこか分からなかった)。--g1 などの置いた位置も、出発点からの値
        spawn = (0.0, 0.0)

    rclpy.init()
    probe = Node('goals_probe')
    got = {}
    probe.create_subscription(Odometry, nav_base.TOPICS['odom'], lambda m: got.setdefault('odom', m), 10)
    t_end = time.time() + 20
    while 'odom' not in got and time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.5)
    infos = probe.get_publishers_info_by_topic(nav_base.TOPICS['cmd_vel'])
    t_end = time.time() + 6
    while other_cmd_publishers(infos, MOVER) > 0 and time.time() < t_end:
        # 起動したばかりの Nav2 の部品は、名前が分かるまで少しかかる (それまでは別の物に見える)。数秒待って数え直す
        # (2026-12-30 段階 2: Nav2 の起動の直後に「ほかに 1 個」として中止した)
        rclpy.spin_once(probe, timeout_sec=0.5)
        infos = probe.get_publishers_info_by_topic(nav_base.TOPICS['cmd_vel'])
    others = other_cmd_publishers(infos, MOVER)
    other_names = sorted({i.node_name for i in infos if MOVER != 'nav2' or i.node_name not in NAV2_CMD_NODES})
    if 'odom' not in got:
        print(tr(f'中止: {nav_base.TOPICS["odom"]} を受け取れませんでした。'
                 + ('ロボットを動かす部分 (bringup) を起動してください。' if real else 'ロボットのいる世界を起動してください。'),
                 f'Aborted: no messages received on {nav_base.TOPICS["odom"]}. '
                 + ('Start the robot bringup.' if real else 'Start a world with the robot in it.')))
        return 2
    if others > 0:
        print(tr(f'中止: ほかに {nav_base.TOPICS["cmd_vel"]} を送っているものがあります ({others} 個: {", ".join(other_names)})。'
                 + ('ロボットのアプリの自動起動などを止めてください (robots/README.md)。' if real else 'teleop_keyboard を止めてください。'),
                 f'Aborted: another publisher is sending on {nav_base.TOPICS["cmd_vel"]} ({others}: {", ".join(other_names)}). '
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
    except Exception:                                   # noqa: BLE001
        # プログラムの誤りで止まっても、ロボットを止め、終わりの音・まとめ・ログを残す (2026-12-29 実機の走行 cf: 216 秒で
        # 落ち、終わりの音もまとめも出ず、誤りの中身もログに残らなかった)
        nav.done = 'error'
        import traceback
        for ln in traceback.format_exc().rstrip().splitlines():
            log('エラー', ln)
    for _ in range(5):
        try:
            nav.send(0, 0, ramp=False)
        except Exception:                                   # noqa: BLE001  Ctrl+C の後は送れないことがある
            break
        time.sleep(0.05)
    if nav.beeper:
        # 終わったことを知らせる: 低い音を長く 1 回 (タッチの短い音と区別する。所有者の依頼 2026-12-29)
        nav.beeper(1, on_time=END_BEEP_ON, freq=END_BEEP_FREQ)
        time.sleep(0.3)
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
        nav.summary(el_wall, nav.path_len, ok)
        log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
        log.close()
        nav.stop_imu()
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
    nav.summary(el_sim, nav.path_len, ok)
    log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    log.close()
    nav.stop_imu()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
