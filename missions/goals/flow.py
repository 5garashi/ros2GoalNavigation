# ファイル名 / File: missions/goals/flow.py
# 概要 / Description: --flow: ゴールを探してタッチするまでを 1 本の流れ (状態を 1 つずつ) で動かす。棒の見つけ方は navigator.py のものを使う
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-31
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""--flow (real robot, --mover nav2): one state machine from search to touch, after the Codex review of 2026-12-30.

The perception of navigator.py (detect_pole, sort_hits, classify, the colour from the camera) runs as before; only
the decision of what to do and the motion are replaced, and only one state sends velocities at a time:

  look      turn once in place at the start, so that the LiDAR and the camera see all round
  explore   ask Nav2 to drive to places to look (pick_frontier) until the goal is decided
  approach  plan with Nav2 to N2_RING_N points round the goal at once, and drive to the nearest reachable one;
            when none is reachable, look for a narrow gap (find_gap) on the way and pass it (gap)
  gap       pass the gap straight (the same steps as navigators/nav2/gap_pass.py: measure the edges with the
            LiDAR, line up, face, move forward only, keep to the middle)
  close     at the ring point, face the pole and move in (navigator.n2_close)
  touch     the touch rules (face, the pole is there, colour), the beep and the photo
  leave     after the touch, go back out through the gaps passed to get there
  home      at the end (also after the time limit): back out through the gaps, Nav2 to the start, then line up on the
            start pose (SLAM map) and report how far off it is (the owner's request 2026-12-31)
"""
import collections
import heapq
import math
import time

import numpy as np

DOM_N = 500                # 2 本以上のゴールで、その本数にこの回数以上見え、
LAST_N = 300               # 残りのゴールが 1 つのときは、その本数にこの回数見え、ほかの DOM_RATIO 倍以上で、
LAST_CONF = 0.60           # 確度もこれ以上なら、色を測れていなくても決める (所有者 2027-01-01 了承)
DOM_RATIO = 1.7            # ほかの候補のこの倍以上なら、色によらず決める (所有者 2026-12-31: 暗い所で白が白に写らない)。
                           # 実機の 3 回の走行で、本物の G2 は 2 本に 1411〜1892 回、次に多い物はその 1/1.8〜1/2.9
FLOW_SURE = 0.70            # ゴールと決める確度 (白は色も確かめてから)
TOUCH_DROP = 0.30           # タッチの前に、確度がこれまでの最高からこれ以上下がり、FLOW_SURE より低く、ほかの候補が同じ以上なら、タッチしない
RING_RETRY = 1              # 確度が CONF_SURE 以上のゴールは、どの向きからも近づけなくても、向きをこの回数まで調べ直してから外す
LEAVE_PTS = 4              # タッチの後、隙間を戻らずに次のゴールへ行けるかを尋ねる、寄り始める点の数 (1 点 PLAN_WAIT 秒まで)
SEEN_SLACK = 0.5           # ゴールを確かめたときにいた側からの道が、一番短い道よりこれ [m] まで長くても、そちらから寄る
ZONE_R = 0.60               # Nav2 で着けなかった見に行く所から、この距離 [m] の中の見に行く所は、Nav2 に頼まない。隙間を探し、
ZONE_T = 90.0               # なければ後回しにする。この秒数で忘れる [s] (所有者 2027-01-01。今回の走行: 左奥の見に行く所へ
                            # Nav2 で 6 回向かい、どれも道ができず、1 回に約 8 秒、計約 60 秒を失った)
EXPLORE_T = 90.0            # ゴールを決めるまで探す時間。過ぎたら、そのとき一番の候補へ向かう [s]
FALL_N = 50                 # そのとき一番の候補へ向かうのは、その本数に見えた回数がこれ以上で、
FALL_COLOR = 0.5            # 白のゴールでは色の近さがこれ以上のときだけ (2026-12-31 今回の走行: 14 回しか見えていない白い紙の
                            # 壁の端を G1 としてタッチした。前々回: 色の近さ 0.25 の物へ 135 秒向かった)
SIDE_RANGE = (0.35, 1.3)    # 後のゴールの候補が、見通しのあるこの距離 [m] にあれば、
SIDE_T = 4.0                # 向いて止まり、この秒数まで見て確度を稼ぐ (所有者 2026-12-31: G1 のそばで G3 も見えていたはず。
SIDE_AGAIN = 60.0           # そのときに確度を稼いでおきたい)。同じ候補は、この秒数は見直さない [s]
SURE_KEEP = 0.40            # 一度 FLOW_SURE を超えた候補は、確度がこれ以上なら、下がってもそのゴールと決めたままにする
                            # (所有者 2026-12-31: 確度が閾値を超えたら最短でタッチしてほしい。G3 が 100% から 70% に下がった)
SWITCH_CONF = 0.90          # 向かっている候補より、確度がこれ以上で、
SWITCH_MARGIN = 0.15        # これだけ高い候補が現れたら、そちらへ替える
ESC_HITS = 3                # 車体のそばに物があって止まるのが ESC_WIN 秒にこの回数続いたら、その物から離れる
ESC_WIN = 5.0               # [s]
ESC_T = 2.0                 # 離れる時間の上限 [s]
ESC_V = 0.05                # 離れる速さ [m/s]
SLIP_T = 3.0                # 動けない (タイヤの空回り) を見る時間 [s]。この間ずっと、
SLIP_V = 0.04               # この速さ [m/s] 以上 (回るときは SLIP_W [rad/s] 以上) を送っているのに、
SLIP_W = 0.30
SLIP_FRAC = 0.8             # (送った回数のこの割合以上で)
SLIP_RATIO = 0.25           # 送った分のこの割合しか動いていなければ、動けないとみなす
SLIP_D = 0.02               # ただし動いた距離がこれ [m]・回った角がこれ [rad] 以上なら、動けている
SLIP_A = math.radians(5.0)
AWAY_R = 0.10               # 出発点へ Nav2 が道を引けないとき、車体からこの距離に物があれば、先に離れる [m]
HOME_RESCAN_D = 0.10        # 景色が合わず、出発点からまだこれより遠ければ、Nav2 で近づき直す [m]
HOME_RESCAN_N = 2           # その回数
UNSTICK_T = 1.5             # 動けないとき、動きを変える時間 [s] (所有者 2026-12-31: 戻るときサンダルに引っかかって動けなく
UNSTICK_V = 0.10            # なった。空回りしたら、戻る・逆回転など動きを変える)。速さ [m/s]
UNSTICK_W = 0.6             # 逆へ回る速さ [rad/s]
UNSTICK_WIN = 20.0          # この時間 [s] の中で続けて動けないときは、逆へ下がる → 横へずれる、を交互に
ESC_GAP = 0.04              # 離れる向きに、車体からこの距離までに物があれば離れない [m]
NO_DIAG = 0.4               # 前と横を一緒に送るとき、小さい方が大きい方のこの割合以上なら (斜め)、大きい方だけを送る
LIN_MIN = 0.06              # 自分で送る前後・横の速さの下限 [m/s] (2026-12-31 今回の走行: 隙間の前で 0.04 m/s を 9 秒送っても
                            # 1 mm も動かず、合わせる段が 3 回とも 15 秒で終わらなかった。0.066 m/s では動いた)
G_TURN_MIN = 0.18           # 隙間の前で回るときの、回る速さの下限 [rad/s] (2026-12-31: 0.12 では回らないことがあり、合わせる段が 15 秒で終わらなかった)
G_TURN_R = math.hypot(0.106, 0.0855) + 0.01   # 隙間の前で回るとき、LiDAR の点がこれより近ければ、先に離れる [m] (車体の角の円 13.6 cm + 1 cm)
G_SLIDE = 0.05              # 回るために、近い物から離れる距離の上限 [m]
G_SLIDE_T = 4.0             # その時間の上限 [s]
G_SLIDE_V = 0.04            # その速さ [m/s]
G_TURN_MOVE = 0.10          # 向きの差がこれより大きければ、先にその場で回って隙間へ向く [rad] (所有者 2027-01-01: 一発で隙間の
                            # 中央まで横移動して通過してほしい。前と横を一緒に動かすと、床のふくらみで空回りした)
G_SLIDE_TOL = 0.015         # 横へずれて中心線に乗るときの、横のずれの許し (LiDAR で隙間の両端が見えるとき) [m]
G_SLIDE_VMAX = 0.06         # そのときの横の速さの上限 [m/s]
G_WALL_BAND = 0.10          # 隙間の前の壁の点とみなす、地図で見た壁までの距離からの前後の幅 [m]
G_MID_R = 0.15              # LiDAR で見た隙間の真ん中が、地図で見た真ん中からこれ以上離れていれば使わない [m]
LOOK_W = 0.6                # 始めに回るときの速さ [rad/s]
LOOK_STEP = math.pi / 4     # 始めに回るとき、この角度ごとに止まる [rad] (回っている間はカメラで色を数えないため)
LOOK_HOLD = 1.2             # 止まって見る時間 [s]
LOOK_T = 30.0               # 始めに回る時間の上限 [s]
GLANCE_N = 2                # 色を測っていない候補のうち、確度の高いこの数を、向いて見る
GLANCE_CONF = 0.20          # この確度より低い候補は、向いて見ない
GLANCE_BUDGET = 25.0        # 1 つのゴールを探す間に、向いて見るのに使う時間の上限 [s]
DIRECT_MAX = 0.8            # 向かい始めに、向きの点がこの距離 [m] 以内で間に物がなければ、隙間を探さずにまっすぐ寄る
WALK_MAX = 0.35             # 向きの点への Nav2 の道がこれより短く、間に物がなければ、Nav2 を使わずに自分で寄る [m]
BACK_ANG = math.radians(60)  # 道の次の点が後ろのこの角度の中なら、回らずにバックで向かう (所有者 2027-01-02)
WALK_V = 0.18               # 自分で寄る速さの上限 [m/s] (所有者 2026-12-31: 全体的に速く動きたい。0.05 → 0.12 → 0.18)
WALK_POLE = 0.22            # 自分で寄るとき、向かうゴールの棒が LiDAR でこれより近ければ、着いたとして止まる [m]
# (車体の前 10.6 cm + 土台の半径 6.4 cm + 5 cm。2026-12-31 今回の走行: 地図での位置が 16 cm ずれていて、地図の上では
# 向きの点に着く前に G1 にぶつかった。棒の点は前の物の確かめから除いていたので、止まらなかった)
WALK_T = 12.0               # 自分で寄るのに使う時間の上限 [s]
GLANCE_T = 3.0              # 1 つの候補を向いて見る時間の上限 [s]
GLANCE_TURN_T = 4.0         # 向き終えるまでの時間の上限の下限 [s] (前は 10)
GLANCE_TURN_RATE = math.radians(15)   # 向き終えるまでの上限を、回る角度をこの速さで割った時間 + 1 秒に延ばす [rad/s] (所有者 2027-01-02:
                                      # 前回の走行で、本物の G1 へ 143° 向く途中、毎秒約 16° でしか回れず、7 秒で諦めた)
GLANCE_RETRY = 1            # 向き終える前に時間切れになった候補を、すぐ測り直す回数 (所有者 2027-01-02)
GLANCE_AGAIN = 30.0         # 同じ候補を、この秒数は見直さない [s]
SIGHT_NEAR = 0.12           # 見通しを調べるとき、ロボットのそばと (車体)、
SIGHT_FAR = 0.10            # 候補のそば (棒そのもの) の升目は数えない [m]
VIEW_R = (0.45, 0.6, 0.8)   # 見通しのない候補を見る所: 候補からこの距離の円の上 [m]
VIEW_N = 16                 # その円を、この数の向きに分ける
VIEW_CLEAR = 0.15           # 見る所の、壁から離れる距離 [m]
VIEW_MAX_D = 1.2            # 見に行くのは、ロボットからこの距離 [m] 以内で、
VIEW_MIN_N = 20             # その本数にこの回数以上見えた候補だけ (2026-12-31 今回の走行: 1.5 m 先・58 回の確かでない候補を
                            # 見に 3 回行こうとして、40 秒使った)
TRAIL_NEAR = 0.7            # 前に通れた隙間の向こうで動いた跡から、ゴールがこの距離 [m] 以内なら、その隙間を通って向かう
TRAIL_AWAY = 0.4            # ただし、いまロボットがその跡からこれ [m] 以内にいれば (向こう側にいる)、使わない
VIEW_TRIES = 3              # 1 つの候補を見に行くのは、この回数まで
GLANCE_RANGE = (0.25, 1.8)  # ロボットから、この距離の候補だけを見る [m]。近くても下がらずに測る (2026-12-31 所有者。navigator.CAM_NEAR)
GAP_W_MIN = 0.24            # 通る隙間の幅の下限 (地図の升目の中心どうし) [m]。横 10 cm (G_SIDE) と合わせる精度 2 cm (G_LAT) の
                            # 2 倍。地図の幅は実際より 2〜5 cm 狭い (いつもの 0.40 m が 0.354〜0.38 m) ため、余りは足さない。通れるかは
                            # 隙間の前で LiDAR で測って決める (所有者 2027-01-01: 幅 0.30 m は前進時は通れるように。それまでは 0.33)
PLAN_WAIT = 1.5             # 1 つの向きの道の計画を待つ時間 [s]。答えが来たらすぐ次を頼む (Nav2 の計画は、同時に頼むと前の頼みが取り消される)
N2_NOPROG_T = 12.0          # Nav2 で向きの点へ、この秒数 5 cm も近づかなければ、その向きは着けないとみなす [s]
STALL_TOLD = 0.06          # 「動かない」とみなすのは、Nav2 の速さの指令どおりならこれ以上進んだはずのときだけ [m] (所有者 2027-01-02:
                            # 動き出しや遅い指令の間に打ち切らない。今回の走行: G3 の 157° の向きは、指令の速さが上がる前の 3 秒で打ち切った)
STALL_RATIO = 0.4          # 指令どおりに進むはずの距離の、この割合も動いていなければ「動かない」
STALL_MAX_T = 12.0         # 指令によらず、この秒数 5 cm も動かず回りもしなければ「動かない」[s] (ほぼ 0 の指令が続くときに待ち続けない)
N2_NEAR_ARRIVE = 0.12      # Nav2 で向きの点のこの距離以内まで来て止まったら、着いたとみなし、残りはこのプログラムが寄る [m]
                            # (所有者 2027-01-02。今回の走行: G3 の 292° の向きの点の 8〜10 cm 手前で、近づかない帯の中で止まり、その向きをやめた)
STALL_T = 3.0               # Nav2 に頼んで、この秒数 5 cm も動かず 0.3 rad も回らなければ、着けないとみなす [s]
                           # (8 → 3。所有者 2027-01-02。前回の走行: Nav2 が 1 cm/s ほどしか出さず、動かないまま 1 向き 8〜12 秒 x 4 待った)
N2_BAND = 0.15             # Nav2 に向きの点を頼む前に、ロボットの中心から物 (LiDAR の点・ゴールの台の縁) までがこれより近く、
                           # 物が前の側にあれば、先にまっすぐ下がる [m] (所有者 2027-01-02。前回の走行: 中心から約 13 cm に台があり、
                           # Nav2 の近づかない帯の中で、どちらへも動かせなかった)
N2_BAND_BACK_T = 2.5       # そのときに下がる時間の上限 [s]
CRUMB_D = 0.05              # 通ってきた道: この距離ごとに、いた所を覚える [m]
ROUTE_LINK = 0.12           # 覚えた所どうしが、これより近ければ、つながっているとする (同じ所を 2 度通った) [m]
GAP_NARROW = 0.50           # この幅より狭い隙間は、斜めの直線や Nav2 では通らず、向きを合わせて前進だけで通る [m]
ROUTE_END_GAP = 0.25        # 通ってきた道の終わりにしない、前に通った隙間の中心からの距離 [m]
ROUTE_START = 0.30          # ロボットから、これより近い覚えた所から、道をたどり始める [m]
ROUTE_REACH = 0.70          # ゴールから、この距離以内で見通しのある覚えた所まで、道をたどる [m]
ROUTE_CLEAR = 0.11          # 道の途中を近道するとき、地図の壁から空ける距離 [m]
HOME_DIRECT = 0.60          # 通ってきた道で戻れないとき、出発点がこの距離以内で間に物がなければ、Nav2 を使わずにまっすぐ寄る [m]
                            # (所有者 2027-01-02: 前回の走行で、残り 45 cm を Nav2 が向きを何度も変えて 47 秒かかった)
HOME_ROUTE_REACH = 0.10     # 出発点へは、通ってきた道を出発点からこの距離まで、たどる [m]
ROUTE_ARRIVE = 0.05         # たどる点に、これより近づいたら着いたとする [m]
ROUTE_GAP_NEAR = 0.60       # 道が前に通った隙間を通るとき、隙間からこの距離まで来たら、向きを合わせて通る [m]
ROUTE_T0 = 15.0             # 道をたどる時間の上限: これに、道の長さを WALK_V で割った時間の 2 倍を足す [s]
POSE_STALE = 0.5            # 地図での位置 (TF) がこれより古ければ、自分で送る動きを止める [s]
POSE_FRESH = 3.0            # 待った後、位置がこの秒数続けて新しければ、次に古くなったときにまた待つ [s] (古さが 0.5 秒の前後を
                            # 行き来すると、待つのを 1 秒ごとにくり返し、動けなかった。2026-12-31 g37)
POSE_LAG = 1.0             # 待った後も、位置がこれより古ければ、POSE_MOVE 秒動いてから、また止まって待つ [s]
POSE_MOVE = 1.5            # (2027-01-02 所有者。今回の走行: 後半ずっと 1〜2 秒古い位置で向きを合わせ、左右に回り続けた。
                           # 止まったままでは SLAM が位置を新しくしないため、少し動いてから待つ)
POSE_JUMP = 0.08           # 自分で動かしている間、位置が 1 歩でこれ [m] より跳んだら、止まって待ち、隙間は測り直す
POSE_JUMP_HOLD = 1.5       # そのとき止まる時間 [s] (今回の走行: その場で回るだけで、位置が 15〜20 cm 跳んだ)
POSE_HOLD = 2.0             # 地図での位置が古いとき、止まって待つ時間の上限 [s] (待ち続けると動けなくなる)
MOVED = 0.15                # ゴールの位置がこれより動いたら、向きを調べ直す [m]
LEAVE_BACK = 0.15           # タッチの後、まっすぐ下がる距離の上限 [m]。実際は back_need で、その場で回れる最小の距離だけ下がる
BASE_R = {1: 0.064, 2: 0.093, 3: 0.064}   # ゴールの中心から台の縁まで [m] (goalMarker 0.2.2 docs/design.md: 台は G1〜G3 共通の
                            # 直径 128 mm・厚さ 12 mm で、LiDAR には写らない。G1・G3 は台の中心がゴールの中心。G2 はゴールの中心 (2 本の
                            # 真ん中) が台の中心から 28.9 mm ずれ、縁まで最大 92.9 mm。所有者 2026-12-31: ポールには土台がある)
BASE_MIN_N = 20             # この回数より多く棒に見えた候補は、まだゴールと決まっていなくても、土台があるものとして避ける
BASE_FOOT = 0.17            # Nav2 の車体の形の前の端 (nav2_params.yaml の footprint 0.16 m) に 1 cm を足した距離 [m]
TURN_MARGIN = 0.02          # その場で回るとき、車体の角が描く円と物との間に空ける距離 [m]
HOME_T = 120.0              # 終わった後 (時間切れを含む)、出発点へ戻るのに使う時間の上限 [s]
HOME_TOL = 0.02             # 出発点に合わせる位置のずれ [m] (10 秒で詰め切れなければ 0.03 まで)
SCAN_TOL = 0.005           # 出発点で見た景色に合わせる位置のずれ [m] (所有者 2026-12-31: 位置 1 cm・向き 0.5°。
                           # 2027-01-02: 0.5 cm に。3 cm/s で小さく動けるようになった。前回の走行: 右 0.9 cm で合ったとした)
SCAN_YAW = math.radians(0.5)  # 同じく向きのずれ [rad]
SCAN_T = 45.0              # 景色に合わせる時間の上限 [s]
SCAN_STALL = 10.0          # 出発点の近くで、一番よいずれがこの秒数続けて縮まなければ切り上げる [s] (所有者 2027-01-02)
PULSE_YAW = math.radians(8.0)  # 出発点で向きを合わせるとき、ずれがこれより小さければ、短く回って止まり、測り直す [rad]
PULSE_SETTLE = 0.6         # 回って止まってから測り直すまでの時間 [s] (地図の位置の遅れ 0.5 秒より長く)
                           # (2027-01-01 今回の走行: 下限の速さ 0.18 rad/s で回り続けて 0.5° に合わせようとし、右 5°・左 6° の
                           # 間を 45 秒行ったり来たりして合わせきれなかった。所有者が直す案を選んだ)。景色に合わせる段は、
                           # ずれによらず 0.5 秒までずつ回って止まる (2027-01-01 次の走行: 所有者が見て、11.5 時と 0.5 時の
                           # 間をうろうろした)
POLE_MATCH = 0.15          # ゴールの推定からこの距離 [m] 以内の細い物だけを、そのゴールの棒とみる (所有者 2027-01-02。今回の走行:
                           # 推定から 30 cm の段ボールの端を G1 とした。地図のずれは、位置の跳びを止めるようにしてから小さい)
SCAN_YAW_FIRST = math.radians(2.0)   # 出発点の近くで、向きのずれがこれより大きければ先に回る。これ以下なら先に位置を合わせ、
                           # 向きは最後に 1 回だけ回す (所有者 2027-01-02。今回の走行: 1 回に 1.0〜1.5° 回り、±1° を行き来して
                           # 位置に手を付けないまま 10 秒で切り上げた)
WALK_CLEAR = 0.22           # 自分で寄るとき、進む幅 (WALK_LANE) の中の物がこれより近ければ近づかない [m]。物の種類によらない
                            # (所有者 2027-01-02: 「前に細い物があるから止まる」をやめ、接近距離の決まり 1 つにする)。車体の前の端 0.106 +
                            # ゴールの台 (LiDAR より低く見えない) 0.093 + 余裕 0.02
WALK_FACE = 0.5            # 自分で寄るとき、ゴールの棒がこれより横 [rad] なら、進む前にその場で棒の方へ回る (約 29°)
WALK_BACK_T = 2.0          # まっすぐ寄る所で、回ると当たるときに先に下がる時間の上限 [s] (0.06 m/s で 12 cm)
SCAN_N = 3                 # 出発点の近くでは、止まってこの回数 (新しい LiDAR の回で) 測り、真ん中の値で決める
                           # (所有者 2027-01-02: 5 回では 1 回の合わせに約 1.3 秒かかった)
SCAN_LIN = 0.03            # 出発点の近くで短く動く速さ [m/s] と、
SCAN_TURN = 0.12           # 回る速さ [rad/s] (所有者 2027-01-02。出発点の平らな床で測った: 前後は 2 cm/s でも動き、回るのは
                           # 0.08 rad/s では回らず 0.10 rad/s から回った。これまでの 6 cm/s・0.18 rad/s では行き過ぎた)
SCAN_STEP = 0.5            # 出発点の近くで、位置のずれのこの割合ずつ動く (行き過ぎても小さく済む)
SCAN_HOLD_K = 2.0          # 短く前後・横に動く間、ジャイロで向きを保つ強さ [rad/s / rad] (横に 2〜3 cm 動くと 4〜5° 回った)
SCAN_MOVE_T = 2.0          # 短く動く 1 回の上限 [s]。ジャイロ・LiDAR の動きで、決めた量の SCAN_MOVE_DONE まで動いたら止める
SCAN_MOVE_DONE = 0.8       # (所有者 2027-01-02: 0.1 秒の回る指示では動かず、係数を上げると行き過ぎた)
SCAN_SETTLE = 0.3          # 短く動いて止まってから測り始めるまで [s]
SCAN_NEAR_YAW = math.radians(10.0)   # 向きのずれがこれ以下で、
SCAN_NEAR_D = 0.06         # 位置のずれもこれ以下なら「近い」: 止まって測り、短く動く (遠いうちは動きながら合わせる)
IMU_WARN = math.radians(5.0)   # 出発点に戻ったとき、ジャイロの向きと LiDAR の向きがこれ以上違えば、ログで知らせる [rad]
SCAN_RANGE = 3.0           # 景色に使う LiDAR の点の距離の上限 [m]
SCAN_OK_FRAC = 0.6         # 重なった点の割合がこれ以上で、
SCAN_FAR_FRAC = 0.45        # 出発点から SCAN_FAR_D より遠い間は、重なりがこれ以上、
SCAN_FAR_RMS = 0.03         # ずれがこれ以下でも近づき続ける (最後に合ったとするのは SCAN_OK_* だけ)
SCAN_FAR_D = 0.05           # (2026-12-31 前回の走行: 地図の位置が 20 cm ずれ、景色では正しく左 20 cm と出ていたが、
SCAN_BAD_T = 8.0            # 回ると重なりが 0.6 を少し下回り、3 秒でやめた。所有者: 15 cm ずれた) 合わないのを見合わせる時間 [s]
SCAN_OK_RMS = 0.02         # 重なった点のずれの二乗平均がこれ以下なら、合わせられたとする [m]
HOME_FAIL_GAP = 3.0        # 出発点へ頼み直して断られたのが、前の断りからこの秒数内なら、数えない [s]
HOME_N2_TRIES = 5          # 出発点へ Nav2 で頼み直す数 (2026-12-31: 2 回であきらめていた)
HOME_SCAN_R = 0.6          # Nav2 で着けなくても、出発点からこの距離以内なら、景色に合わせて戻る [m]
HOME_FINE_T = 25.0          # Nav2 で着いた後、自分で合わせる時間の上限 [s]

# 隙間を通る (navigators/nav2/gap_pass.py と同じ値。実機の試験 2026-12-31 で 6 回続けて通れた)
G_PRE = 0.40                # 隙間の中心から手前のこの距離で、向きを合わせる [m]
G_PRE_MIN = 0.20            # 手前の点を、隙間の中心からこれより近くには置かない (横へずれる間、車体の前が壁の線に入らない。回れる) [m]
TB_PRE = (0.18, 0.32)       # 隙間を戻るとき、入ってきた経路のうち、隙間の中心から手前この範囲で中心線の上の点を手前の点にする [m]
TB_LAT = 0.05               # その点の、中心線からの横のずれの上限 [m]
TB_ARRIVE = 0.04            # その点に着いたとみなす距離 [m]
TB_TURN = 0.35              # 向かう点の向きとのずれがこれより大きければ、その場で回ってから進む [rad]
TB_T0 = 8.0                 # その点へ行く時間の上限 = TB_T0 + 経路の長さ (3 m まで) を WALK_V の半分で割った時間 [s]
G_PRE_OUT = 0.28           # 袋の中から出るときの手前の点の距離 [m] (2026-12-31: 袋が狭く、0.40 の点に合わせきれず 75 秒かかった)
G_POST = 0.30               # 隙間の中心からこの距離だけ先へ出たら、通り抜けたとする [m]
G_V = 0.05                  # 通る速さ [m/s]
G_V_FAST = 0.10             # 空回りした (今回の通過、または前にこの隙間で) ときの通る速さ [m/s]。床のふくらみなどを勢いで越える
                            # (所有者 2027-01-01: 地形を知らなくても、タイヤの空回りや LiDAR からフィードバックして自動で調整してほしい)
G_MEMO_R = 0.12             # 空回りを覚えた隙間と同じとみなす、隙間の中心どうしの距離 [m]
SLIP_MEMO = []              # 空回りした隙間 [[中心 (x, y), 空回りの回数], ...] (この走行の間、覚えておく)
G_SIDE = 0.10               # LiDAR から横の物までの下限 [m]。前進で隙間を通るときと、前や後ろの物を調べる帯の幅 (所有者 2027-01-01:
                            # 分かりやすく一律で 14 → 10 cm。Nav2 の車体の形の横と同じ。車体の横の縁は 8.55 cm なので 1.45 cm 空く)
G_SIDE_XY = 0.16            # 横へ動くときの、横の物までの距離の下限 [m] (所有者: 横へは 16 cm)
G_BODY_X = 0.14             # 横へ動くとき、前後この範囲の物を見る [m]。空きではなく車体の長さ: 前の縁 10.6 cm に余りを足した
                            # (2027-01-01: 14 cm を一律で 10 cm にしたとき、これは変えない。10 cm では角の前の物を見落とす)
BASE_PAD = 0.02             # 隙間の片側がゴールの棒のとき、台の縁にさらに足す [m] (棒の位置の推定の誤差。base_trim)
G_MEM_R = 0.15              # 前に LiDAR で測った隙間を、中心がこの距離以内の隙間に使う [m] (prime_gap)
IMU_WAIT = 10.0             # 出発の前に、ジャイロを待つ秒数の上限 [s]
IMU_STILL = 4.0             # 出発の前に、止まったままジャイロを読む秒数 [s] (止まっているときの回る速さを測る)
# GAP_CANDS: 隙間を通る間は、まだゴールと決めていない候補の台を避けない。決めた・タッチしたゴールの台だけを避ける。
# 2027-01-01 今回の走行: 隙間の手前の斜めの壁から 10 cm の候補 (壁の形を棒と見誤った) を台として避け、床のふくらみの上で横へ
# ずれ続けてタイヤが空回りし、G3 への隙間を時間切れまでやり直した
G_NEAR_N = 3                # 通る間、横の物が G_SIDE より近いのが、続けてこの回数見えたら下がる (一瞬の点で下がらない)
G_SIDE_FLOOR = 0.13         # 隙間の手前で中心線へ寄せるときだけ、G_SIDE_XY より近くても、ゆっくりこの距離まで寄せる [m]
                            # (車体の横から 4.5 cm)。ここで止め、やめずに続ける (所有者 2027-01-01: 「右の物が 0.15 m。この隙間は
                            # やめます」が 1 回の走行で 2 回出て、G2・G3 へ行けなかった。寄せ直してから続ける案を所有者が選んだ)
G_DODGE_T = 3.0             # 通る間に横の物を横へずれて避ける時間の上限 (1 回) [s]
G_DODGE_N = 8               # 1 回通る間に横へずれて避ける回数の上限
G_REDO_MORE = 0.06          # 隙間の手前で、通る段が横へ直せるずれ [m] (これより大きくずれたときだけ手前の点へ戻る)
G_WHEEL_F = 0.09            # 車体の中心 (LiDAR の真下) から前輪の軸まで [m] (所有者が測った値。マニュアルに寸法がない)
G_WHEEL_R = 0.06            # 車体の中心から後輪の軸まで [m] (同じ)
G_COMMIT = G_WHEEL_F + 0.035   # 前輪の前の端 (軸 + 半径) が壁の線を越えたら、もう下がらない [m] (2027-01-01 所有者: 前輪は通過
                            # しているのに戻ることが何回かあった。地図の位置は数 cm 遅れる)
G_PASS_MARGIN = 0.03        # 通る間、ずれが「通れる幅 (隙間の幅の半分 - G_SIDE) - これ」の内なら、前進を止めずに向きを切って直す [m]
                            # (所有者 2027-01-02: 軸がずれていても前進すれば通過できそうなのに、あきらめてやり直している)
G_PASS_STEER = 0.20         # そのときの、中心線へ向きを切る角度の上限 [rad]
G_PRE_NEAR = G_COMMIT + 0.015   # 隙間の前で合わせるとき、いまの距離がこれ以上なら下がらずにその距離で横へ合わせる [m] (所有者 2027-01-02)
G_PASS_TOL = 0.02           # 通る間、真ん中からこれより横にずれていれば、前へ進まずに横だけへ直す [m]
G_CLEAR = 0.126             # 中心をこの距離越えれば、車体の後ろの端 (10.6 cm) も壁の線を 2 cm 越えている [m]
G_SLIP_FREE = 4             # 隙間の手前で合わせる間の空回りは、この回数まで、隙間をやり直す回数に数えない
G_PUSH_V = 0.12             # 通る途中で空回りしたとき、1 度だけ、この速さで押し切る [m/s] (隙間の床のふくらみ。2026-12-31 g39)
G_PUSH_T = 1.5              # その時間 [s]
G_PUSH_N = 6                # 通る途中で空回りしたとき、下がらずに押し切る回数の上限 (2027-01-01 所有者: まっすぐ進めばいい
                            # ところを後ろに戻ってやり直している。今回の走行: 越える前は 1 回だけで、2 回目に戻っていた)
G_ENDS_R = 0.45             # 通る間、前に見える隙間の両端を探す距離 [m]
G_ENDS_W = (0.30, 0.50)     # 両端とみなす間の幅 [m]
G_FRONT = 0.16              # 通る間、前の物までこれより近ければやめる [m]
G_LAT = 0.02                # 手前の点で、横のずれをこれ以内に合わせる [m] (5 秒で詰め切れなければ 0.04 まで)
G_YAW = 0.03                # 向きをこれ以内に合わせる [rad]
G_STEP_T = 30.0             # 1 つの段に使う時間の上限 [s]
G_NOPROG_T = 8.0            # 通る段で、この秒数のあいだ中心へ G_NOPROG_D も近づかなければ、その隙間をやめて来た向きへ下がって出る [s]
G_NOPROG_D = 0.03           # (所有者 2027-01-02: 配線とコンセントのある所を隙間として、30 秒押し続けて空回りした) [m]
G_SEE_T = 4.0               # 隙間の前で、LiDAR で両端が見えるまで前進する時間の上限 [s] (所有者 2027-01-02)
G_ALIGN_T = 15.0            # 手前の点に合わせる段の時間の上限 [s] (2026-12-31 所有者: 30 秒の打ち切りが 3 回で 90 秒を失った)
G_ALIGN_LAT = 0.08          # 手前の点に合わせるときの横のずれの許し [m] (真ん中は通る段で LiDAR に合わせて直す)
G_ALIGN_FWD = 0.08          # 手前の点に合わせるときの前後のずれの許し [m]
G_ALIGN_V = 0.12            # 手前の点まで 10 cm より遠いとき、前後に寄る速さの上限 [m/s]
G_TRIES = 2                 # 安全に関わらない失敗で、やり直す数
G_EDGE_R = 0.18             # 地図で見つけた端から、この距離以内の LiDAR の点を端とみなす [m]
G_MEAS_T = 1.5              # 止まって端を測る時間 [s]
BODY_HX, BODY_HY = 0.106, 0.0855  # 車体の半分の長さ・幅 (212 × 171 mm) [m]
INNER_M = 0.005            # 車体の内側にこれより深く入った LiDAR の点は、車体のそばの物としない [m]。ケーブル・テーブルの脚など
                           # LiDAR より低い物に引っかかると、車体の角に点が出る。Nav2 も避けようがなく、止めて頼み直すのを
                           # 0.1 秒ごとにくり返した (2027-01-01 今回の走行: 戻れずに止まった。所有者が見た)
INNER_GAP = 0.5            # 車体の内側の点の記録: この秒数見えなければ、続けて見えた一続きを 1 行に書く (note_inner)
INNER_MAX = 5.0            # 一続きがこの秒数より長ければ、途中でも 1 行に書く
AWAY_REPEAT = 3            # 近い物から離れるのが AWAY_WIN 秒にこの回数続いたら、一番空いている向きへ離れる
AWAY_WIN = 4.0             # [s]
WALK_LANE = BODY_HY + 0.064 + 0.01   # 自分で寄るときに見る進む幅の半分 [m]: 細い物 (棒。LiDAR より低い台があり得る) には車体の幅 + G1 の台
WALK_LANE_WALL = BODY_HY + 0.02      # 細い物でない物 (壁など) には、車体の幅 + 2 cm (所有者 2027-01-02 今回の走行: 段ボールの壁の端が
                                     # 前 12 cm・右 15 cm にあるだけで、G1 の方を向いたまま寄るのをやめ、回り道をした)
BODY_MARGIN = 0.02         # Nav2 で走る間、LiDAR の点が車体からこれより近ければ止める [m] (2026-12-31: 黒いダミーへ
                           # Nav2 で寄る途中、G1 にぶつかった)
G_BACK_T = 10.0            # 通る途中でやめたとき、まっすぐ下がる時間の上限 [s]
LEAVE_TRIES = 1            # 袋から出る隙間を、初めから測り直して通り直す数 (2026-12-31: 出る途中、横 12.4 cm でやめ、
                           # 出たことにして次へ進み、隙間の中に残ったまま時間切れ)。2 から 1 へ (所有者 2027-01-02 P2: 通り直しを
                           # 2 回して、残りの時間を使い切った。2 回目も通れなければ Nav2 で次へ)


def icp(P, Q, init=(0.0, 0.0, 0.0), iters=30):
    """Where the robot is in the frame of a reference scan: P are the LiDAR points now and Q the points saved at the
    start (both (n, 2), robot frame). Returns (x, y, yaw, rms, frac): the pose that lays P over Q, the root mean square
    distance of the matched points, and the share of points matched (2D point-to-point ICP, nearest neighbours)."""
    P = np.asarray(P, float).reshape(-1, 2)
    Q = np.asarray(Q, float).reshape(-1, 2)
    if len(P) < 20 or len(Q) < 20:
        return None
    x, y, th = init
    rms, frac = 9.0, 0.0
    for it in range(iters):
        c, s = math.cos(th), math.sin(th)
        T = np.c_[c * P[:, 0] - s * P[:, 1] + x, s * P[:, 0] + c * P[:, 1] + y]
        d2 = (T[:, None, 0] - Q[None, :, 0]) ** 2 + (T[:, None, 1] - Q[None, :, 1]) ** 2
        j = np.argmin(d2, axis=1)
        d = np.sqrt(d2[np.arange(len(T)), j])
        lim = 0.20 if it < 10 else 0.05
        m = d < lim
        frac = float(m.mean())
        if m.sum() < 10:
            return None
        rms = float(np.sqrt((d[m] ** 2).mean()))
        A, B = T[m], Q[j[m]]
        ca, cb = A.mean(axis=0), B.mean(axis=0)
        H = (A - ca).T @ (B - cb)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c2, s2 = math.cos(dth), math.sin(dth)
        R2 = np.array([[c2, -s2], [s2, c2]])
        tt = cb - R2 @ ca
        x, y = R2 @ np.array([x, y]) + tt
        th = wrap(th + dth)
        if abs(dth) < 1e-5 and np.hypot(*tt) < 1e-5:
            break
    return float(x), float(y), float(th), rms, frac


def thin(P, n=250):
    """At most n points, evenly picked (icp compares every pair: keeps it fast on the robot)."""
    P = np.asarray(P, float).reshape(-1, 2)
    return P if len(P) <= n else P[np.linspace(0, len(P) - 1, n).astype(int)]


class ScanHome:
    """Line up on the start by the view saved there (the owner's request 2026-12-31): match the LiDAR points now to
    the points saved at the start (icp), and move slowly until the robot is within SCAN_TOL and SCAN_YAW. Errors
    gathered while driving (wheel slip, map rebuilds) do not count. step(t): None while lining up, True when within the
    tolerance, False when it cannot (the view does not match, or SCAN_T)."""

    def __init__(self, nav, Q, init, log):
        self.nav, self.Q, self.est, self.log = nav, thin(Q), init, log
        self.t0 = self.t_bad = self.t_ok = None
        self.yaw_ok = False
        self.best = None
        self.best_t = None                                  # 一番よいずれが縮んだ時刻 (SCAN_STALL)
        self.icp_s = 0.0                                    # この回の照らし合わせにかかった時間 [s] (記録用)
        self.bad_said = False
        self.far_said = False

    def icp_(self, P, init):
        t0 = time.monotonic()
        r = icp(P, self.Q, init, iters=20)
        self.icp_s += time.monotonic() - t0
        return r

    def step(self, t):
        nav = self.nav
        if self.t0 is None:
            self.t0 = self.best_t = t
        A = getattr(self, 'act', None)
        if A is not None:                                   # 短く動いている間と、止まって待つ間は、照らし合わせない
            if 'stop' not in A:                             # (回りながら・進みながらの LiDAR の点はゆがむ)
                got = self.moved(A)
                if got is None and t < A['end'] - 1e-6:     # ジャイロ・LiDAR の動きが読めない: 決めた時間だけ動く
                    send_xy(nav, A['v'], self.hold(A), A['vy'], floor=SCAN_LIN)
                    return None
                if got is not None and got < SCAN_MOVE_DONE * A['goal'] and t < A['t0'] + SCAN_MOVE_T:
                    send_xy(nav, A['v'], self.hold(A), A['vy'], floor=SCAN_LIN)
                    return None
                A['stop'] = t
                A['got'] = got
            send_xy(nav, 0.0, 0.0)
            if t < A['stop'] + SCAN_SETTLE:
                return None
            if A['got'] is not None:
                u = '°' if A['kind'] == 'turn' else ' cm'
                f = math.degrees if A['kind'] == 'turn' else (lambda v: v * 100)
                self.note = (f"前の動き {f(A['got']):.1f}{u}／{f(A['goal']):.1f}{u}（{A['stop'] - A['t0']:.1f} 秒"
                             + ('、上限で止めた' if A['got'] < SCAN_MOVE_DONE * A['goal'] else '') + '）')
                self.last = None                            # 測って動いたため、時間の係数は学ばない
            self.act, self.meas = None, []
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            send_xy(nav, 0.0, 0.0)
            return None
        P = thin(P[np.hypot(P[:, 0], P[:, 1]) < SCAN_RANGE]) if len(P) else P
        r = self.icp_(P, self.est)

        def good(r):
            if r is None:
                return False
            if r[4] >= SCAN_OK_FRAC and r[3] <= SCAN_OK_RMS:
                return True
            return math.hypot(r[0], r[1]) > SCAN_FAR_D and r[4] >= SCAN_FAR_FRAC and r[3] <= SCAN_FAR_RMS
        if not good(r) and len(P):                          # 合わない: 少しずらした所と向きから照らし合わせ直す
            ex, ey, eth = self.est
            for dx, dy, dth in ((0.1, 0, 0), (-0.1, 0, 0), (0, 0.1, 0), (0, -0.1, 0), (0, 0, 0.1), (0, 0, -0.1),
                                (0.2, 0, 0), (-0.2, 0, 0), (0, 0.2, 0), (0, -0.2, 0)):
                r2 = self.icp_(P, (ex + dx, ey + dy, eth + dth))
                if good(r2) and (not good(r) or r2[4] > r[4]):
                    r = r2
        if not good(r):
            send_xy(nav, 0.0, 0.0)
            if not self.bad_said:                           # 合わない間は待つ。その始めを 1 行残す (2027-01-02 所有者: 記録を足す)
                self.bad_said = True
                self.log('戻る', f'景色合わせ {t - self.t0:.1f} 秒: 景色が合いません'
                         + (f'（重なり {r[4]:.2f}・ずれ {r[3] * 100:.1f} cm）' if r is not None else '') + '。合うまで止まって待ちます')
            self.t_bad = t if self.t_bad is None else self.t_bad
            if t - self.t_bad > SCAN_BAD_T:
                self.log('戻る', '出発点で見た景色と、いまの景色が合いません（まわりの物が動いた、など）')
                return False
            return None
        if self.t_bad is not None:
            self.log('戻る', f'景色合わせ {t - self.t0:.1f} 秒: 景色が合いました（{t - self.t_bad:.1f} 秒待った）')
        self.t_bad, self.bad_said = None, False
        x, y, th, rms, frac = r
        self.est = (x, y, th)
        if t - self.t0 > SCAN_T:
            send_xy(nav, 0.0, 0.0)
            return False
        c, s = math.cos(th), math.sin(th)                   # 出発点までを、いまの向きで見た前後・左右
        fwd, lft = c * -x + s * -y, -s * -x + c * -y
        far = abs(th) > SCAN_NEAR_YAW or math.hypot(fwd, lft) > SCAN_NEAR_D
        if far:                                             # 遠いうちは、これまでどおり動きながら合わせる
            self.meas = []
            if not self.far_said:
                self.far_said = True
                self.log('戻る', f'景色合わせ {t - self.t0:.1f} 秒: まだ遠い（前 {fwd * 100:+.1f} cm・左 {lft * 100:+.1f} cm・'
                         f'向き {math.degrees(-th):+.1f}°）。動きながら合わせます')
            if abs(th) > SCAN_NEAR_YAW / 2:                 # 細かい向きは、近くなってから止まって合わせる
                send_xy(nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.3, 1.0 * abs(th))), -th))
                return None
            vx = 0.0 if abs(fwd) <= 0.004 else math.copysign(max(0.02, min(0.04, 0.6 * abs(fwd))), fwd)
            vy = 0.0 if abs(lft) <= 0.004 else math.copysign(max(0.02, min(0.03, 0.6 * abs(lft))), lft)
            if self.blocked(P, vx, vy, fwd, lft):
                send_xy(nav, 0.0, 0.0)
                return False
            send_xy(nav, vx, 0.0, vy)
            return None
        # 近い: 止まったまま SCAN_N 回測り、真ん中の値で決める。決めたら、その分だけ短く動いて止まる
        # (2027-01-01 今回の走行: 最後の最後に前へ 4 cm 出て止まった。所有者が見た。1 回ごとの測りのばらつきで
        # 動き、下限の速さ 6 cm/s で行き過ぎた)
        send_xy(nav, 0.0, 0.0)
        self.far_said = False
        sid = id(nav.scan) if getattr(nav, 'scan', None) is not None else None
        if sid is not None and sid == getattr(self, 'scan_id', None):
            return None                                     # 同じ LiDAR の回を 2 度数えない
        self.scan_id = sid
        self.meas = getattr(self, 'meas', []) + [(x, y, th, rms, frac)]
        if len(self.meas) < SCAN_N:
            return None
        M = np.array(self.meas)
        self.meas = []
        x, y, th = float(np.median(M[:, 0])), float(np.median(M[:, 1])), float(np.median(M[:, 2]))
        rms, frac = float(np.median(M[:, 3])), float(np.median(M[:, 4]))
        self.est = (x, y, th)
        score = math.hypot(x, y) + abs(th) * 0.2
        if self.best is None or score < math.hypot(self.best[0], self.best[1]) + abs(self.best[2]) * 0.2 - 0.002:
            self.best, self.best_t = (x, y, th), t
        elif self.best is not None and score < math.hypot(self.best[0], self.best[1]) + abs(self.best[2]) * 0.2:
            self.best = (x, y, th)                          # 2 mm 未満の縮みは、切り上げの時計を戻さない
        self.learn(x, y, th)
        c, s = math.cos(th), math.sin(th)
        fwd, lft = c * -x + s * -y, -s * -x + c * -y
        head = (f'景色合わせ {t - self.t0:.1f} 秒: ずれ 前 {fwd * 100:+.1f} cm・左 {lft * 100:+.1f} cm・向き {math.degrees(-th):+.2f}°'
                f'（重なり {frac:.2f}・ずれ {rms * 100:.1f} cm、照らし合わせ {self.icp_s:.1f} 秒）')
        self.icp_s = 0.0
        if getattr(self, 'note', None):
            head += '、' + self.note
            self.note = None
        if t - self.best_t > SCAN_STALL:                    # 縮まない: 切り上げる (所有者 2027-01-02。前回の走行: 46 秒動かず)
            send_xy(nav, 0.0, 0.0)
            self.log('戻る', head + f'。{SCAN_STALL:.0f} 秒続けてずれが縮まないため、切り上げます')
            return False
        pos_ok = abs(fwd) <= SCAN_TOL and abs(lft) <= SCAN_TOL
        last_turn = abs(th) <= SCAN_YAW_FIRST
        if abs(th) > SCAN_YAW and (not last_turn or (pos_ok and not getattr(self, 'turned_last', False))):
            if last_turn:
                self.turned_last = True                     # 最後の 1 回
            k = getattr(self, 'k_turn', 1.0)
            dur = min(0.5, max(0.1, 0.9 * k * abs(th) / SCAN_TURN))
            self.act = self.start_act(t, 'turn', abs(th), dur, 0.0, 0.0, math.copysign(SCAN_TURN, -th))
            self.last = ('turn', th, SCAN_TURN * dur / k)
            self.log('戻る', head + f'。次: {math.degrees(-th):+.2f}° 回る（'
                     + ('ジャイロで測って止める' if self.act['m0'] is not None else f'{dur:.2f} 秒、係数 {k:.2f}') + '）')
            return None
        if pos_ok and frac >= SCAN_OK_FRAC and rms <= SCAN_OK_RMS:
            self.log('戻る', head + ('。合いました' if abs(th) <= SCAN_YAW else
                                    f'。位置は合いました。向きは最後の 1 回を回ったため、{math.degrees(SCAN_YAW):.1f}° に届かないまま終えます'))
            return True                                     # 止まって SCAN_N 回測った真ん中が合っている
        ax = abs(fwd) >= abs(lft)                           # 斜めに送らない: ずれの大きい方だけ
        d = SCAN_STEP * (abs(fwd) if ax else abs(lft))      # 残りの半分ずつ
        vx = math.copysign(SCAN_LIN, fwd) if ax else 0.0
        vy = 0.0 if ax else math.copysign(SCAN_LIN, lft)
        if self.blocked(P, vx, vy, fwd, lft):
            send_xy(nav, 0.0, 0.0)
            return False
        k = getattr(self, 'k_move', 1.0)
        dur = min(0.8, max(0.1, 0.8 * k * d / SCAN_LIN))
        self.act = self.start_act(t, 'move', d, dur, vx, vy, 0.0)
        self.last = ('fwd' if ax else 'lft', fwd if ax else lft, SCAN_LIN * dur / k)   # 学ぶのは、動く前のずれから縮んだ量
        self.log('戻る', head + f"。次: {'前' if ax else '左'} {math.copysign(d, fwd if ax else lft) * 100:+.1f} cm 動く（"
                 + ('LiDAR の動きで測って止める' if self.act['m0'] is not None else f'{dur:.2f} 秒、係数 {k:.2f}') + '）')
        return None

    def meter(self, kind):
        """What measures a short move now: the gyro's turn count (turn) or the position topic (/odom_rf2o, from the
        LiDAR; move). /odom is not used: on this robot its speed is the command itself, so it moves when the wheels do
        not. None when there is none."""
        nav = self.nav
        if kind == 'turn':
            it = getattr(nav, 'imu_t', None)
            return nav.imu_int if it is not None and time.monotonic() - it < 0.5 else None
        p = getattr(nav, 'pos_prev', None)
        return tuple(p) if p is not None else None

    def start_act(self, t, kind, goal, dur, v, vy, w):
        # 決めたその回から指示を送る (送らずに次の回で時間を見ると、0.1 秒の動きは一度も送られずに終わった)
        send_xy(self.nav, v, w, vy, floor=SCAN_LIN)
        return {'t0': t, 'end': t + dur, 'kind': kind, 'goal': goal, 'm0': self.meter(kind), 'v': v, 'vy': vy, 'w': w,
                'y0': self.meter('turn') if kind == 'move' else None}

    def hold(self, A):
        """The turn speed for the short move A: its own for a turn; for a move, against the turn the gyro has seen since
        it began (the heading is kept), or 0 without a gyro."""
        if A['kind'] != 'move' or A.get('y0') is None:
            return A['w']
        m = self.meter('turn')
        if m is None:
            return 0.0
        return max(-SCAN_TURN, min(SCAN_TURN, -SCAN_HOLD_K * (m - A['y0'])))

    def moved(self, A):
        """How far the short move A has gone by its meter, or None (no meter)."""
        if A['m0'] is None:
            return None
        m = self.meter(A['kind'])
        if m is None:
            return None
        if A['kind'] == 'turn':
            return abs(m - A['m0'])
        return math.hypot(m[0] - A['m0'][0], m[1] - A['m0'][1])

    def learn(self, x, y, th):
        """After a short move: how far it really went against the plan; the time per metre or radian follows."""
        L = getattr(self, 'last', None)
        if L is None:
            return
        self.last = None
        kind, e0, plan = L
        c, s = math.cos(th), math.sin(th)
        e1 = th if kind == 'turn' else ((c * -x + s * -y) if kind == 'fwd' else (-s * -x + c * -y))
        done = (e0 - e1) * math.copysign(1.0, e0) if kind == 'turn' else (e0 - e1) * math.copysign(1.0, e0)
        name = 'k_turn' if kind == 'turn' else 'k_move'
        k = getattr(self, name, 1.0)
        if done <= 0.2 * plan:
            k = min(3.0, k * 1.5)                           # ほとんど動かなかった (空回り)
        else:
            k = max(0.3, min(3.0, 0.5 * k + 0.5 * k * plan / done))
        setattr(self, name, k)

    def blocked(self, P, vx, vy, fwd, lft):
        if vx and len(P):
            zone = P[(np.sign(P[:, 0]) == np.sign(fwd)) & (np.abs(P[:, 1]) < G_SIDE)]
            if len(zone) and np.abs(zone[:, 0]).min() < G_FRONT:
                return True
        if vy and len(P):
            zone = P[(np.sign(P[:, 1]) == np.sign(lft)) & (np.abs(P[:, 0]) < G_BODY_X)]
            if len(zone) and np.abs(zone[:, 1]).min() < G_SIDE_XY:
                return True
        return False


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def outside_body(P):
    """The LiDAR points (robot frame) not deeper than INNER_M inside the body."""
    if not len(P):
        return P
    return P[~((np.abs(P[:, 0]) < BODY_HX - INNER_M) & (np.abs(P[:, 1]) < BODY_HY - INNER_M))]


def note_inner(nav, P, log, where):
    """Record the LiDAR points inside the body (dropped by outside_body): where they were, how many scans in a row, and
    the body's tilt meanwhile, one line per run of scans (INNER_GAP s without one ends it; INNER_MAX s gives a line
    too). Why they appear is not known yet (2027-01-01 owner: record it): the robot's own parts swinging into the
    LiDAR's plane, near-range errors at a wall's end, or the tilt over a bump."""
    now = time.monotonic()
    tr = getattr(nav, 'inner_tr', None)
    if tr is not None and (now - tr['last'] > INNER_GAP or tr['where'] != where or now - tr['t0'] > INNER_MAX):
        nav.inner_tr = None
        n, Q = tr['k'], np.array(tr['pts'])
        tilt = (f"傾き 最大 左右 {tr['roll']:.1f}°・前後 {tr['pitch']:.1f}°" if tr['roll'] is not None
                else '傾きは読めない')
        log('車体の内側の点', f"{tr['where']}: {n} 回続けて見えた（{tr['last'] - tr['t0']:.1f} 秒）。点 {tr['np']} 個、"
            f"前後 {Q[:, 0].min() * 100:+.1f}〜{Q[:, 0].max() * 100:+.1f} cm・左右 {Q[:, 1].min() * 100:+.1f}〜"
            f"{Q[:, 1].max() * 100:+.1f} cm（真ん中 {np.median(Q[:, 0]) * 100:+.1f}, {np.median(Q[:, 1]) * 100:+.1f} cm）。{tilt}")
        tr = None
    if not len(P):
        return
    I = P[(np.abs(P[:, 0]) < BODY_HX - INNER_M) & (np.abs(P[:, 1]) < BODY_HY - INNER_M)]
    if not len(I):
        return
    rp = getattr(nav, 'imu_rp', None)
    if tr is None:
        tr = nav.inner_tr = {'t0': now, 'where': where, 'k': 0, 'np': 0, 'pts': [], 'roll': None, 'pitch': None}
    tr['last'], tr['k'], tr['np'] = now, tr['k'] + 1, tr['np'] + len(I)
    if len(tr['pts']) < 200:
        tr['pts'].extend(I[:20].tolist())
    if rp is not None:
        tr['roll'] = max(tr['roll'] or 0.0, abs(math.degrees(rp[0])))
        tr['pitch'] = max(tr['pitch'] or 0.0, abs(math.degrees(rp[1])))


def open_dir(P, n=16, reach=0.40):
    """The unit direction (robot frame) with the most free room up to reach, by the LiDAR points P."""
    best, bd = None, -1.0
    for i in range(n):
        a = 2 * math.pi * i / n
        d = np.array([math.cos(a), math.sin(a)])
        if len(P):
            along = P @ d
            side = np.abs(P @ np.array([-d[1], d[0]]))
            hit = along[(along > 0) & (side < BODY_HY + 0.03)]
            free = float(hit.min()) if len(hit) else reach
        else:
            free = reach
        if free > bd:
            best, bd = d, free
    return best, bd


def turn_to(obj, nav, e, t, tol, cont=None, max_t=1.0):
    """Turn by e [rad] (positive: left) without overshooting. Above cont (PULSE_YAW by default): turn on, slower when
    near. Below it: turn at G_TURN_MIN for a short time worked out from e (at most max_t), stop, wait PULSE_SETTLE so
    that the pose catches up, and let the caller measure again; within tol after that, stop. The time per radian
    (obj.turn_k) is learned from how far the robot really turned: longer when it barely turned (wheel slip), shorter
    when it went past. True while a pulse or its settling is going on (the caller need not measure then)."""
    cont = PULSE_YAW if cont is None else cont
    p = getattr(obj, 'turn_p', None)
    if p is not None and t > p['end'] + PULSE_SETTLE + 1.0:
        p = obj.turn_p = None                               # 古い (その間、向きは合っていた)
    if p is not None and t < p['end']:
        send_xy(nav, 0.0, p['w'])
        return True
    if p is not None and t < p['end'] + PULSE_SETTLE:
        send_xy(nav, 0.0, 0.0)
        return True
    if p is not None:
        obj.turn_p = None
        k = p['k']
        turned = (p['e0'] - e) * math.copysign(1.0, p['e0'])  # 狙った向きへ実際に回った角度
        if turned <= 0.2 * p['plan']:
            k = min(3.0, k * 1.5)                           # ほとんど回らなかった (空回り)
        else:
            k = max(0.3, min(3.0, 0.5 * k + 0.5 * k * p['plan'] / turned))   # 回った割合に合わせる
        obj.turn_k = k
        if abs(e) <= tol:                                   # 止まって測り直したら合っていた
            send_xy(nav, 0.0, 0.0)
            return False
    if abs(e) > cont:
        send_xy(nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.3, 1.0 * abs(e))), e))
        return False
    k = getattr(obj, 'turn_k', 1.0)
    w = math.copysign(G_TURN_MIN, e)
    dur = min(max_t, max(0.1, 0.9 * k * abs(e) / G_TURN_MIN))   # 少し手前で止まるように (行き過ぎより、足りない方がよい)
    obj.turn_p = {'end': t + dur, 'w': w, 'e0': e, 'k': k, 'plan': G_TURN_MIN * dur / k}
    send_xy(nav, 0.0, w)
    return True


def send_xy(nav, v, w, vy=0.0, floor=None):
    """A velocity with a sideways part (the mecanum wheels). Nav2 is stopped first, as with nav.send."""
    if nav.n2_active():
        nav.n2_cancel()
    from geometry_msgs.msg import Twist, TwistStamped
    if abs(v) > 1e-4 and abs(vy) > 1e-4 and min(abs(v), abs(vy)) >= NO_DIAG * max(abs(v), abs(vy)):
        # 斜めに送らない: メカナムで斜めに進むと、対角の 2 輪だけが回り、床のふくらみで空回りする (2026-12-31 今回の走行:
        # 隙間の前で前と横を一緒に送り、50 秒ほとんど進まなかった。所有者の確認)。大きい方だけを送り、残りは次の指令で直す
        if abs(v) >= abs(vy):
            vy = 0.0
        else:
            v = 0.0
    sp = math.hypot(v, vy)
    lo = LIN_MIN if floor is None else floor                # floor: 平らな床で細かく動くとき (出発点の合わせ) の下限
    if 1e-4 < sp < lo:                                      # 遅すぎるとタイヤが回らない: 向きはそのまま、下限まで上げる
        v, vy = v * lo / sp, vy * lo / sp
    if nav.stamped:
        m = TwistStamped()
        m.header.stamp = nav.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        tw = m.twist
    else:
        m = tw = Twist()
    tw.linear.x, tw.linear.y, tw.angular.z = float(v), float(vy), float(w)
    nav.v_out, nav.w_out = v, w
    nav.pub.publish(m)
    h = getattr(nav, 'cmd_hist', None)                      # 送った速さ (動けないのを見つけるため)。Nav2 の分は
    if h is not None and getattr(nav, 'cmd_sub', None) is None and hasattr(nav, 'el'):   # Flow が聞いて足す
        h.append((nav.el(), float(v), float(vy), float(w)))


def nav2_bases_of(touched, tgt):
    """The bases Nav2 should not drive over: the touched goals and the goal being headed for, [(x, y, radius)]."""
    out = [(g[0], g[1], BASE_R.get(k, BASE_R[2])) for k, g in touched.items()]
    if tgt is not None:
        k, c = tgt
        if not any(math.hypot(c.x - x, c.y - y) < 0.05 for x, y, _ in out):
            out.append((c.x, c.y, BASE_R.get(k, BASE_R[2])))
    return out


def lane_blocked(P, reach=None, lane=None, lane_wall=None):
    """Whether an object lies ahead (+x of P) nearer than reach (WALK_CLEAR) in the lane of the body: within lane_wall
    (WALK_LANE_WALL) of the centre line for any object, within lane (WALK_LANE) for a thin one (a pole, whose base the
    LiDAR cannot see)."""
    reach = WALK_CLEAR if reach is None else reach
    lane = WALK_LANE if lane is None else lane
    lane_wall = WALK_LANE_WALL if lane_wall is None else lane_wall
    if not len(P):
        return False
    F = np.flatnonzero((P[:, 0] > 0) & (P[:, 0] < reach) & (np.abs(P[:, 1]) < lane))
    for i in F:
        if abs(P[i, 1]) < lane_wall or pole_like(P, i):
            return True
    return False


def move_blocked(P, a):
    """lane_blocked for moving in the direction a [rad] of the robot frame (the mecanum wheels move sideways too):
    the lane and the reach are those of the body seen along a."""
    ca, sa = math.cos(a), math.sin(a)
    Q = np.c_[ca * P[:, 0] + sa * P[:, 1], -sa * P[:, 0] + ca * P[:, 1]] if len(P) else P
    hw = abs(ca) * BODY_HY + abs(sa) * BODY_HX                  # 進む向きに見た車体の幅の半分
    fr = abs(ca) * BODY_HX + abs(sa) * BODY_HY                  # 進む向きに見た車体の前の端
    return lane_blocked(Q, WALK_CLEAR - BODY_HX + fr, hw + (WALK_LANE - BODY_HY), hw + (WALK_LANE_WALL - BODY_HY))


def pole_like(P, i, out=0.10):
    """Whether LiDAR point P[i] belongs to a pole standing alone: its points lie within 4 cm, and no point lies
    4 cm to out from it (the end of a wall has the wall going on there; for 2 or 3 poles, out is under the spacing). (2026-12-31 今回の走行: 隙間の紙の壁の端を
    G1 の棒と取り違えて止まり、そこから 160 秒うろうろした)"""
    dd = np.hypot(P[:, 0] - P[i, 0], P[:, 1] - P[i, 1])
    return int((dd < 0.04).sum()) <= 10 and not bool(((dd >= 0.04) & (dd < out)).any())


def front_pole(nav, reach):
    """(distance, point) of the nearest thin object (a pole: few LiDAR points around it) ahead of the robot, in the
    lane of the body widened by a goal base, within reach; or None. Robot frame only, so it holds when the map
    position is wrong. (2026-12-31: twice the map position stood still for 2 s while the robot drove on, then jumped
    16 to 35 cm; the robot hit G1 both times, as the goal's pole was found only through the map position.)"""
    try:
        P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
    except Exception:                                       # noqa: BLE001
        return None
    if not len(P):
        return None
    d = np.hypot(P[:, 0], P[:, 1])
    F = np.flatnonzero((P[:, 0] > 0) & (np.abs(P[:, 1]) < BODY_HY + BASE_R[1] + 0.01) & (d < reach))
    best = None
    for i in F:
        if pole_like(P, i):
            if best is None or d[i] < best[0]:
                best = (float(d[i]), P[i].copy())
    return best


def turn_blocked(nav):
    """Whether a LiDAR point lies inside the circle the body's corners sweep when turning on the spot (turn_r), or a
    goal base could: a point within turn_r + the base radius of a goal pole the robot is near is counted too, as the
    base is too low for the LiDAR. (2026-12-31: with the map position 16 cm off, the robot turned on the spot beside
    G1 and hit it; the base check used the goal's estimated place, which had moved under the robot.)"""
    try:
        P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
    except Exception:                                       # noqa: BLE001
        return True
    if not len(P):
        return True                                         # 点がない (見えない) ときは回らない (Codex のレビュー 2026-12-31)
    d = np.hypot(P[:, 0], P[:, 1])
    if float(d.min()) < turn_r():
        return True
    # 細い棒 (点が少なく、まわり 5 cm に壁の点が続かない) は、土台があるものとして見る
    for i in np.flatnonzero(d < turn_r() + BASE_R[1]):
        if pole_like(P, i):
            return True
    return False


def turn_sweep_hits(nav, ang, base_r=None):
    """Whether turning on the spot by ang [rad] (signed) brings the body into a LiDAR point: a thin object (a pole) is
    taken with a goal base round it (base_r, BASE_R[1] when None), other points with TURN_MARGIN / 2. Only the part of the
    circle the turn really sweeps counts (turn_blocked counts the whole circle): turning towards a pole on the front left
    is safe, turning away from it swings the front corner into its base (所有者 2027-01-02。今回の走行: G1 の棒の 20 cm
    手前で、棒と反対へ回り、角が土台に入った)."""
    try:
        P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
    except Exception:                                       # noqa: BLE001
        return True
    if not len(P):
        return True
    br = BASE_R[1] if base_r is None else base_r
    d = np.hypot(P[:, 0], P[:, 1])
    idx = np.flatnonzero(d < turn_r() + br + 0.02)
    if not len(idx):
        return False
    need = np.array([br + 0.01 if pole_like(P, i) else TURN_MARGIN / 2 for i in idx])
    Q = P[idx]
    n = max(2, int(abs(ang) / math.radians(5)) + 2)
    clr0 = None
    for th in np.linspace(0.0, ang, n):
        c, s = math.cos(th), math.sin(th)
        qx, qy = c * Q[:, 0] + s * Q[:, 1], -s * Q[:, 0] + c * Q[:, 1]      # 回った車体から見た点
        clr = np.hypot(np.maximum(np.abs(qx) - BODY_HX, 0), np.maximum(np.abs(qy) - BODY_HY, 0))
        if clr0 is None:
            clr0 = clr                                      # 回る前: すでに近い物は、回って近づくときだけ当たるとする
            continue
        if np.any((clr < need) & (clr < clr0 - 0.002)):
            return True
    return False


def turn_r():
    """Radius of the circle the body's corners sweep when turning on the spot, with TURN_MARGIN [m]."""
    return math.hypot(BODY_HX, BODY_HY) + TURN_MARGIN


def bases(nav, cands=True):
    """Where goal bases may be: (x, y, radius) for every located or touched goal and (cands) every candidate seen as
    poles more than BASE_MIN_N times (program frame). The bases are too low for the LiDAR."""
    out = []
    for k in (1, 2, 3):
        try:
            g = nav.known(k)
        except Exception:                                   # noqa: BLE001
            g = None
        if g is not None:
            out.append((g[0], g[1], BASE_R[k]))
    for k, g in getattr(nav, 'touched_xy', {}).items():
        out.append((g[0], g[1], BASE_R.get(k, BASE_R[2])))
    for c in (getattr(nav, 'cands3', []) if cands else []):
        if sum(c.n.values()) <= BASE_MIN_N:
            continue
        k = c.top() if hasattr(c, 'top') else None
        if k == 1:                                          # 1 本の候補は壁の端も多い: 白と測れたものだけ (壁の端で隙間の前を回れなくしない)
            try:
                q = nav.color_score(c, 1)
            except Exception:                               # noqa: BLE001
                q = None
            if q is None or q < FALL_COLOR:
                continue
        out.append((c.x, c.y, BASE_R.get(k, BASE_R[2])))
    return out


def base_block(nav, gp=None):
    """A base (x, y, radius) the corners would hit if the robot turned on the spot now, or None. gp: the GapPass being
    passed; then only the bases of located or touched goals count (GAP_CANDS)."""
    x, y, _ = nav.pose
    R = turn_r()
    for bx, by, r in bases(nav, cands=gp is None):
        if math.hypot(bx - x, by - y) < R + r:
            return (bx, by, r)
    return None


class GapPass:
    """Pass one narrow gap straight, step by step (called at the control rate). step(t) returns None while passing,
    True when through, False when given up. A and B are the ends, IN a point on the far side; all in the
    program's frame (nav.pose)."""

    def __init__(self, nav, A, B, IN, name, log, pre=None):
        self.nav, self.A, self.B, self.IN, self.name, self.log = nav, np.array(A), np.array(B), np.array(IN), name, log
        self.pre_d = G_PRE if pre is None else pre
        self.last = None
        self.tries = 0
        self.redo = 0                                       # 通る途中のやり直しの回数は、段をまたいで数える (Codex のレビュー
        self.start('measure', None)                         # 2026-12-31: start() で 0 に戻り、2 回までの決まりが効かなかった)

    def start(self, st, t):
        self.st, self.t_st = st, t
        self.meas, self.aligned = [], False
        self.see_t = None                                   # 両端が見えるまで前進を始めた時刻 (align)
        self.prog_a, self.prog_t = None, None               # 通る段で、中心へ近づいた所と時刻 (G_NOPROG_T)
        self.t_prog, self.last_err, self.bx, self.by = t, (9.0, 9.0), 0.0, 0.0
        self.min_side, self.max_lat = 9.0, 0.0
        if st == 'pass':
            self.cross_lat = None                           # 中心線を越えたときの横のずれ (P1)
        self.dodge_t, self.dodges = None, 0
        self.through, self.pushed, self.push_t = None, 0, None   # 空回りで押し切るのは、1 回の通過で 1 度
        self.detour_said, self.detour = False, None
        if st not in ('align', 'face'):                     # 横の物が近く、中心線へ寄せるのを止めた (G_SIDE_FLOOR)。向きを
            self.side_stop, self.side_said = False, False   # 合わせ直す間は保つ (保たないと、合わせる↔向く をくり返す)

    def pts(self):
        """Scan points (robot frame, from the robot centre) and the same in the program frame, or None."""
        try:
            P = np.asarray(self.nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001  LiDAR を読めない
            return None
        x, y, th = self.nav.pose
        c, s = math.cos(th), math.sin(th)
        M = np.c_[x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]]
        return P, M

    def measure(self, M):
        ea = M[np.hypot(M[:, 0] - self.A[0], M[:, 1] - self.A[1]) <= G_EDGE_R]
        eb = M[np.hypot(M[:, 0] - self.B[0], M[:, 1] - self.B[1]) <= G_EDGE_R]
        if not len(ea) or not len(eb):
            return None
        dd = np.hypot(ea[:, None, 0] - eb[None, :, 0], ea[:, None, 1] - eb[None, :, 1])
        i, j = np.unravel_index(np.argmin(dd), dd.shape)
        pa, pb = ea[i], eb[j]
        ab = pb - pa
        w = float(np.hypot(*ab))
        if w < 1e-6:
            return None
        n = np.array([-ab[1], ab[0]]) / w
        C = (pa + pb) / 2
        if np.dot(n, self.IN - C) < 0:
            n = -n
        return C, n, w

    def slipped_here(self):
        """The wheels slipped in this gap before (SLIP_MEMO), in this run."""
        C = getattr(self, 'C', None)
        return C is not None and any(math.hypot(C[0] - m[0][0], C[1] - m[0][1]) < G_MEMO_R for m in SLIP_MEMO)

    def remember_slip(self):
        """Note in SLIP_MEMO that the wheels slipped in this gap (the next pass of it goes at G_V_FAST from the start)."""
        C = getattr(self, 'C', None)
        if C is None:
            return
        for m in SLIP_MEMO:
            if math.hypot(C[0] - m[0][0], C[1] - m[0][1]) < G_MEMO_R:
                m[1] += 1
                return
        SLIP_MEMO.append([(float(C[0]), float(C[1])), 1])
        self.log('隙間', f'{self.name}: この隙間でタイヤが空回りしたことを覚えます。次からは始めから勢いをつけて通ります')

    def stuck_forward(self, t):
        """The wheels slipped while going forward in the pass stage. 'through' if the centre is already G_CLEAR past the line
        (the rear end is past too, so the gap counts as passed); 'push' (G_PUSH_V for G_PUSH_T s) once before the front
        wheels cross the line, up to G_PUSH_N times after; otherwise None (the usual back-and-retry). (2026-12-31 owner, run g39: the robot slipped on the floor bump in the gap and redid the
        gap 9 times, even when nearly through.)"""
        if self.st != 'pass':
            return None
        x, y, _ = self.nav.pose
        n = self.n
        along = (x - self.C[0]) * n[0] + (y - self.C[1]) * n[1]
        if along >= G_CLEAR:
            self.through = '、タイヤが空回りした'
            return 'through'
        # 前輪が壁の線を越えていれば、前へ進み切る (所有者 2026-12-31: 前進しているなら前輪こえたらでよい)
        if getattr(self, 'pushed', 0) < G_PUSH_N:
            self.pushed, self.push_t = getattr(self, 'pushed', 0) + 1, t
            self.remember_slip()
            self.fast = True                                # この通過の残りは、勢いをつけて通る
            self.log('隙間', f'{self.name}: 中心の {-along * 100:.0f} cm 手前でタイヤが空回りしました。下がらずに、'
                     f'{G_PUSH_T:.1f} 秒、{G_PUSH_V * 100:.0f} cm/s に上げて押し切ります')
            return 'push'
        return None

    def fail(self, why, safe_retry):
        send_xy(self.nav, 0.0, 0.0)
        if safe_retry and self.tries < G_TRIES:
            self.tries += 1
            self.log('隙間', f'{self.name}: {why}。測るところから、やり直します（{self.tries}/{G_TRIES} 回目）')
            self.start('measure', None)
            return None
        self.log('隙間', f'{self.name}: {why}。この隙間はやめます')
        return False

    def clear_turn(self, P, rng, t):
        """Before turning on the spot: None if nothing the LiDAR sees is within the circle the body's corners sweep
        (G_TURN_R). Otherwise slide straight away from the near points (at most G_SLIDE, G_SLIDE_T s), returning 'move'
        while sliding, or the reason to give up. (2026-12-31 owner: in the last run the robot refused to turn 3 times with
        something 15-16 cm away, though the corners sweep only 13.6 cm, and ran out of time before G2.)"""
        if not len(rng) or rng.min() >= G_TURN_R:
            self.slide = None
            return None
        S = getattr(self, 'slide', None)
        x, y, _ = self.nav.pose
        if S is None:
            S = self.slide = {'t': t, 'p0': (x, y)}
        if math.hypot(x - S['p0'][0], y - S['p0'][1]) > G_SLIDE or t - S['t'] > G_SLIDE_T:
            return f'回る前に、まわりの物が {rng.min():.3f} m。{G_SLIDE * 100:.0f} cm 離れても、車体の角が描く円 ({G_TURN_R * 100:.1f} cm) から出ない'
        near = P[rng < G_TURN_R + 0.05]
        v = -(near / np.maximum(np.hypot(near[:, 0], near[:, 1]), 1e-6)[:, None]).sum(axis=0)
        if np.hypot(*v) < 1e-6:
            return f'回る前に、まわりの物が {rng.min():.3f} m。離れる向きがない'
        d = v / np.hypot(*v)
        ahead = P[P @ d > 0]
        box = ahead[(np.abs(ahead[:, 0]) < BODY_HX + ESC_GAP) & (np.abs(ahead[:, 1]) < BODY_HY + ESC_GAP)] if len(ahead) else ahead
        if len(box):
            return f'回る前に、まわりの物が {rng.min():.3f} m。離れる向きにも物がある'
        send_xy(self.nav, G_SLIDE_V * d[0], 0.0, G_SLIDE_V * d[1])
        return 'move'

    def with_bases(self, P, exact=False):
        """The LiDAR points P (robot frame) with the edges of the goal bases near the robot added (the LiDAR cannot see
        the 12 mm bases), and their distances. So clear_turn slides away from a base too, instead of the gap being given
        up (2026-12-31 今回の走行: G1 の袋の入口で「回ると土台に当たる」とやめ、袋へ入るのに 150 秒かかった)."""
        x, y, th = self.nav.pose
        c, s = math.cos(th), math.sin(th)
        Q = []
        for bx, by, r in bases(self.nav, cands=False):    # 通る間は、決めた・タッチしたゴールの台だけ (GAP_CANDS)
            if math.hypot(bx - x, by - y) > 0.5:
                continue
            for a in np.linspace(0.0, 2 * math.pi, 16, endpoint=False):
                rr = r if exact else r + max(0.0, turn_r() - G_TURN_R) + 0.005   # base_block と同じ余裕で (exact: 台の縁そのもの)
                dx, dy = bx + rr * math.cos(a) - x, by + rr * math.sin(a) - y
                Q.append((c * dx + s * dy, -s * dx + c * dy))
        P2 = np.vstack([P, np.asarray(Q, float)]) if Q else P
        return P2, np.hypot(P2[:, 0], P2[:, 1])

    def lat_allow(self):
        """The sideways error allowed at the point before the gap: half the room the side clearance leaves, between G_LAT
        and 4 cm (2026-12-31 owner: start passing within half the allowance, not only within 2 cm)."""
        w = getattr(self, 'w', None)
        return G_LAT if w is None else max(G_LAT, min(0.04, (w / 2 - G_SIDE) / 2))

    def base_trim(self, C, n, w):
        """The gap without the base of a located or touched goal at one of its ends: the LiDAR sees the pole but not
        the base (2027-01-01: the robot took the 0.30 m between the G1 pole and the wall for a gap, and lined up for 31 s;
        with the base, about 0.25 m is left). Returns the centre and width of the free part."""
        C = np.asarray(C, float)
        u = np.array([n[1], -n[0]], float)
        lo, hi, why = -w / 2, w / 2, []
        for bx, by, r in bases(self.nav, cands=False):
            v = np.array([bx, by]) - C
            d, sc = float(np.dot(v, n)), float(np.dot(v, u))
            r += BASE_PAD
            if abs(d) >= r:
                continue
            half = math.sqrt(r * r - d * d)
            if sc + half <= lo or sc - half >= hi:
                continue
            if sc < 0:
                lo = max(lo, sc + half)
            else:
                hi = min(hi, sc - half)
            why.append(f'({bx:.2f}, {by:.2f})')
        if not why:
            return C, w
        w2 = max(0.0, hi - lo)
        self.log('隙間', f'{self.name}: 片側がゴールの棒 {"・".join(why)} です。LiDAR に写らない台の縁と、棒の位置の誤差 {BASE_PAD * 100:.0f} cm を差し引くと、'
                 f'幅 {w:.3f} → {w2:.3f} m')
        return C + u * (lo + hi) / 2, w2

    def step(self, t):
        if self.t_st is None:
            self.t_st, self.t_prog = t, t
        R = self.pts()
        if R is None or self.nav.pose is None:
            send_xy(self.nav, 0.0, 0.0)                     # 読めない: 止まって待つ
            return None if t - self.t_st <= G_STEP_T else self.fail('位置か LiDAR を読めない', False)
        P, M = R
        x, y, th = self.nav.pose
        rng = np.hypot(P[:, 0], P[:, 1])
        if self.st == 'measure':
            send_xy(self.nav, 0.0, 0.0)
            g = self.measure(M)
            if g is not None:
                self.meas.append(g)
            if t - self.t_st < G_MEAS_T:
                return None
            if self.meas:
                C = np.median([g[0] for g in self.meas], axis=0)
                n = np.median([g[1] for g in self.meas], axis=0)
                n = n / np.hypot(*n)
                w = float(np.median([g[2] for g in self.meas]))
                self.from_lidar = True
                if self.last is not None:
                    dA = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(n, self.last[1]))))))
                    if float(np.hypot(*(C - self.last[0]))) > 0.10 or dA > 20.0:
                        self.log('隙間', f'{self.name}: 測った隙間が前と違いすぎるため、前に測った隙間を使います')
                        C, n, w = self.last
                        self.from_lidar = getattr(self, 'lidar_last', False)
            elif self.last is not None:
                C, n, w = self.last
                self.from_lidar = getattr(self, 'lidar_last', False)
                self.log('隙間', f'{self.name}: 両端が LiDAR で見えないため、前に測った隙間を使います')
            else:
                self.from_lidar = False
                ab = self.B - self.A
                w = float(np.hypot(*ab))
                n = np.array([-ab[1], ab[0]]) / w
                C = (self.A + self.B) / 2
                if np.dot(n, self.IN - C) < 0:
                    n = -n
                self.log('隙間', f'{self.name}: 両端が LiDAR で見えないため、地図で見つけた両端を使います')
            C, w = self.base_trim(C, n, w)
            if w / 2 - G_SIDE < G_LAT:                  # 許せるずれが手前で合わせる精度より小さい: 合わせ直しをくり返す
                self.too_narrow = True
                return self.fail(f'隙間が狭すぎます（幅 {w:.3f} m。中心のずれの許しが ±{max(0.0, w / 2 - G_SIDE) * 100:.1f} cm で、'
                                 f'{G_LAT * 100:.0f} cm より小さい）', False)
            self.C, self.n, self.w = C, n, w
            self.lidar_last = getattr(self, 'from_lidar', False)
            if not getattr(self, 'fast', False) and self.slipped_here() and not getattr(self, 'fast_said', False):
                self.fast, self.fast_said = True, True
                self.log('隙間', f'{self.name}: 前にこの隙間でタイヤが空回りしたため、勢いをつけて {G_V_FAST * 100:.0f} cm/s で通ります')
            self.last = (C, n, w)
            # 手前の点は、いまの距離のまま中心線の上に置く: 前後に動かず、横へずれるだけで中心線に乗る (所有者 2027-01-01:
            # 戻るのではなく、横に動いて隙間の中心まで移動して一発で決められないか。今回の走行: 40 cm の手前の点へ前後に
            # 動く間に床のふくらみで 5 回空回りし、56 秒かかった)
            d_now = -((x - C[0]) * n[0] + (y - C[1]) * n[1])
            # 下がらない: 近くても G_PRE_NEAR まではいまの距離のまま、横へ動いて LiDAR で測った真ん中に合わせる (所有者 2027-01-02:
            # 後ろに下がるのをやめて、隙間に対して横の動きと LiDAR で道を見つける。前回の走行: 手前の点へ下がっては進むをくり返した)
            self.pre = C - min(self.pre_d, max(G_PRE_NEAR, d_now)) * n   # 遠ければ、これまでどおり G_PRE まで寄る
            self.log('隙間', f'{self.name}: 幅 {w:.3f} m。手前の点まで {math.hypot(self.pre[0] - x, self.pre[1] - y) * 100:.0f} cm。'
                     f'横 {G_SIDE * 100:.0f} cm ずつ離れると、中心のずれの許しは ±{(w / 2 - G_SIDE) * 100:.1f} cm')
            along0 = (x - C[0]) * n[0] + (y - C[1]) * n[1]
            e0 = wrap(math.atan2(n[1], n[0]) - th)
            if along0 >= -G_COMMIT and abs(e0) < 0.5:
                # 前輪がもう壁の線を越えている: 手前の点へ戻らず、前へ進み切る (所有者 2026-12-31: 半分は通過しているのに
                # 戻った。今回の走行: 中心を 12 cm 越えてから測り直し、45 cm 後ろの手前の点へ戻ろうとして、隙間をやめた)
                self.log('隙間', f'{self.name}: 前輪がもう壁の線を越えています（中心から {along0 * 100:+.0f} cm）。戻らずに、前へ進み切ります')
                self.start('pass', t)
                return None
            if along0 >= G_CLEAR:
                send_xy(self.nav, 0.0, 0.0)
                self.log('隙間', f'■ {self.name}: 車体はもう隙間を越えています（中心から {along0 * 100:+.0f} cm）。通り抜けたとします')
                return True
            self.start('align', t)
            return None
        lim = G_ALIGN_T if self.st == 'align' else G_STEP_T
        if t - self.t_st > lim:
            return self.fail(f'{self.st} の段が {lim:.0f} 秒で終わらない', self.st in ('align', 'face'))
        n, pre = self.n, self.pre
        if self.st == 'align':
            e = wrap(math.atan2(n[1], n[0]) - th)
            if abs(e) > G_TURN_MOVE:
                # 大きくずれているときだけ、その場で回る。G_TURN_MOVE 以内なら、回りながら寄る (向きは face の段で合わせる)
                self.aligned = False
                r = self.clear_turn(*self.with_bases(P), t)
                if r == 'move':
                    return None
                if r is not None:
                    return self.fail(r, False)
                b = base_block(self.nav, self)
                if b is not None:
                    return self.fail(f'回ると、車体の角がゴールの土台 ({b[0]:.2f}, {b[1]:.2f}) に当たる', False)
                send_xy(self.nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.4, 1.2 * abs(e))), e))
                return None
            self.aligned = True
            dx, dy = pre[0] - x, pre[1] - y
            fwd = dx * math.cos(th) + dy * math.sin(th)
            lft = -dx * math.sin(th) + dy * math.cos(th)
            # 手前の点はおおよそでよい: 真ん中は通る段で LiDAR に合わせて横へ直す。地図の位置で 4〜5 cm に合わせようとすると、
            # 位置が遅れて (0.5 秒) 行き過ぎをくり返し、15 秒で終わらなかった (2026-12-31 今回と前回の走行で 5 回)
            ends = self.lidar_mid(P, x, y, th)              # 横のずれは LiDAR で測った隙間の両端 (壁の切れ目) だけで測る
            if ends is None:
                # 両端が見えない: 横へは動かず、見えるまで隙間の方へ前進する。地図の位置では測らない (所有者 2027-01-02。
                # 今回の走行: 横へ動く間、車輪は指令どおり 55 cm 動いたとし、SLAM がそれを前後の向きに直して、地図の位置が
                # 40 cm 後ろへ動いた。その位置で横のずれを測って合わず、15 秒の打ち切りになった)
                if getattr(self, 'see_t', None) is None:
                    self.see_t = t
                    self.log('隙間', f'{self.name}: LiDAR で隙間の両端が見えません。横へは動かず、見えるまで前進します')
                Pf = self.with_bases(P, exact=True)[0]
                front = Pf[(Pf[:, 0] > 0) & (np.abs(Pf[:, 1]) < BODY_HY + 0.02)] if len(Pf) else Pf
                if (len(front) and front[:, 0].min() < G_FRONT + 0.04) or t - self.see_t > G_SEE_T:
                    send_xy(self.nav, 0.0, 0.0)
                    self.log('隙間', f'{self.name}: 両端が見えないまま、向きを合わせて通る段へ進みます（通る段で横の壁に合わせます）')
                    self.start('face', t)
                    return None
                send_xy(self.nav, LIN_MIN, 1.0 * e, 0.0)
                return None
            self.see_t = None
            if (abs(ends) <= G_SLIDE_TOL or self.side_stop) and fwd <= G_ALIGN_FWD:
                send_xy(self.nav, 0.0, 0.0)
                self.start('face', t)
                return None
            if t - self.t_prog > 2.0:                       # 2 秒で 5 mm も縮まなければ、速さを上げる
                self.bx = min(0.03, self.bx + 0.01) if abs(fwd) > 0.01 and abs(fwd) > self.last_err[0] - 0.005 else 0.0
                self.by = min(0.03, self.by + 0.01) if abs(lft) > 0.01 and abs(lft) > self.last_err[1] - 0.005 else 0.0
                self.t_prog, self.last_err = t, (abs(fwd), abs(lft))
            # 手前の点より遠いときだけ前へ寄る。下がらない (所有者 2027-01-02)
            vmax = G_ALIGN_V if fwd > 0.10 else 0.04 + self.bx
            vx = 0.0 if fwd <= 0.005 else max(0.02 + self.bx, min(vmax, 0.6 * fwd))
            vy = 0.0 if abs(lft) <= 0.005 else math.copysign(max(0.02 + self.by, min(0.03 + self.by, 0.6 * abs(lft))), lft)
            # 先に横だけへずれて、隙間の中心線に乗る (前後には動かさない)。横のずれは、隙間の両端が LiDAR で見えればそれで測る
            # (地図の位置は遅れる)。乗ったら、前後のずれが大きいときだけ前後へ動く (所有者 2027-01-01: 一発で隙間の中央まで
            # 横移動して通過してほしい。今回の走行: 中心線から 30 cm 横から、前と横を一緒に送り、空回りして行ったり来たりした)
            lat_e = ends
            if getattr(self, 'detour', None) is not None:
                pass                                        # 前の物を横へ回り込んでいる間は、これまでどおり
            elif not self.side_stop and abs(lat_e) > (G_SLIDE_TOL if ends is not None else G_ALIGN_LAT / 2):
                vx = 0.0
                vy = math.copysign(max(LIN_MIN, min(G_SLIDE_VMAX + self.by, 0.8 * abs(lat_e))), lat_e)
                lft = lat_e
            else:
                vy = 0.0
            # 横へずれる向きと前の物は、ゴールの台の縁も入れて決める: LiDAR は台を見ない (2026-12-31 g38: 隙間の手前で
            # テーブルの脚を避けて横へずれ、G2 の台に当たった。所有者の報告)
            P = self.with_bases(P, exact=True)[0]
            if vx:
                zone = P[(np.sign(P[:, 0]) == np.sign(fwd)) & (np.abs(P[:, 1]) < G_SIDE)]
                if len(zone) and np.abs(zone[:, 0]).min() < G_FRONT:
                    # 前 (後ろ) に物: 横が空いていれば、やめずに横へずれて回り込む (2026-12-31 今回の走行: タッチしたばかりの
                    # G1 が 13 cm 前にあり、隙間の手前の点へ進めずに 3 回やめた。所有者: 横方向に迂回するような恰好で)
                    sd = self.side_free(P, lft, zone, getattr(self, 'detour', None))   # 決めた向きは保つ
                    if sd is None:
                        return self.fail(f'合わせる途中、{"前" if fwd > 0 else "後ろ"}の物が {np.abs(zone[:, 0]).min():.2f} m', False)
                    if not getattr(self, 'detour_said', False):
                        self.detour_said = True
                        self.log('隙間', f'{self.name}: 合わせる途中、{"前" if fwd > 0 else "後ろ"}の物が '
                                 f'{np.abs(zone[:, 0]).min():.2f} m。横へずれて回り込みます')
                    self.detour = sd
                    send_xy(self.nav, 0.0, 0.0, sd * G_SLIDE_V)
                    return None
            if getattr(self, 'detour', None) is not None:     # 回り込んでいる: 物を通り過ぎるまで、物の側へは戻らない
                box = P[(P[:, 0] > -(BODY_HX + 0.04)) & (P[:, 0] < 0.35) & (np.abs(P[:, 1]) < G_SIDE + 0.03)]
                if not len(box):
                    self.detour = None
                elif vy and np.sign(vy) == -self.detour:
                    vy = 0.0
            if vy:
                zone = P[(np.sign(P[:, 1]) == np.sign(lft)) & (np.abs(P[:, 0]) < BODY_HX + 0.01)]   # 車体の横だけ
                # (前の棒を「右の物 0.00 m」とした。今回の走行: タッチしたばかりの G1 が 13 cm 前にあった)
                near = np.abs(zone[:, 1]).min() if len(zone) else 9.0
                if near < G_SIDE_XY:
                    # やめずに、ゆっくり G_SIDE_FLOOR まで寄せる。そこまで来たら横へは動かさず、いまの横の位置で続ける
                    # (通る段が LiDAR で真ん中へ直す)
                    side = "左" if lft > 0 else "右"
                    if near <= G_SIDE_FLOOR:
                        if not self.side_stop:
                            self.log('隙間', f'{self.name}: 合わせる途中、{side}の物が {near:.2f} m。横へはここまでにして、続けます')
                        self.side_stop = True
                        vy = 0.0
                    else:
                        if not self.side_said:
                            self.side_said = True
                            self.log('隙間', f'{self.name}: 合わせる途中、{side}の物が {near:.2f} m。やめずに、'
                                     f'{G_SIDE_FLOOR * 100:.0f} cm までゆっくり寄せます')
                        vy = math.copysign(min(abs(vy), LIN_MIN), vy)
            send_xy(self.nav, vx, 1.0 * e, vy)
            return None
        if self.st == 'face':
            e = wrap(math.atan2(n[1], n[0]) - th)
            if abs(e) <= G_YAW:
                send_xy(self.nav, 0.0, 0.0)
                lft = -(pre[0] - x) * math.sin(th) + (pre[1] - y) * math.cos(th)
                ends = self.lidar_mid(P, x, y, th)
                if not self.side_stop and ends is not None and abs(ends) > G_SLIDE_TOL + 0.02:   # 見えないときは地図で測らない
                    self.start('align', t)                  # 回る間にずれた: 合わせ直す
                    return None
                self.log('隙間', f'{self.name}: 手前の点から {math.hypot(pre[0] - x, pre[1] - y) * 100:.1f} cm、'
                         f'向きの差 {math.degrees(e):.1f}° で通り始めます')
                self.start('pass', t)
                return None
            r = self.clear_turn(*self.with_bases(P), t)
            if r == 'move':
                return None
            if r is not None:
                return self.fail(r, False)
            b = base_block(self.nav, self)
            if b is not None:
                return self.fail(f'回ると、車体の角がゴールの土台 ({b[0]:.2f}, {b[1]:.2f}) に当たる', False)
            send_xy(self.nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.4, 1.2 * abs(e))), e))
            return None
        if self.st == 'back':
            C = self.C
            along = (x - C[0]) * n[0] + (y - C[1]) * n[1]
            rear = P[(P[:, 0] < 0) & (np.abs(P[:, 1]) < 0.10)]
            if along <= -(G_PRE - 0.05) or t - self.t_st > G_BACK_T or (len(rear) and -rear[:, 0].max() < G_FRONT):
                send_xy(self.nav, 0.0, 0.0)
                if getattr(self, 'give_up', None):
                    return self.fail(self.give_up, False)
                self.start('measure', t)
                return None
            he = wrap(math.atan2(n[1], n[0]) - th)
            send_xy(self.nav, -G_V, max(-0.3, min(0.3, 1.2 * he)))
            return None
        # pass
        C, w = self.C, self.w
        along = (x - C[0]) * n[0] + (y - C[1]) * n[1]
        lat = -(x - C[0]) * n[1] + (y - C[1]) * n[0]
        self.max_lat = max(self.max_lat, abs(lat))
        if getattr(self, 'cross_lat', None) is None and along >= 0.0:
            self.cross_lat = lat
        cl = getattr(self, 'cross_lat', None)
        if cl is not None and abs(cl) > w / 2 and (along >= G_POST or getattr(self, 'through', None) is not None):
            # 隙間の外を越えた: 通った隙間として覚えない (所有者 2027-01-02 P1: 地図だけの隙間を、横 68 cm の所で越えて
            # 「通り抜けました」とし、タッチの後にその隙間を戻ろうとして時間切れ)
            send_xy(self.nav, 0.0, 0.0)
            self.outside = True
            self.log('隙間', f'■ {self.name}: 隙間の外（中心線から {cl * 100:+.0f} cm、幅 {w * 100:.0f} cm）で線を越えました。'
                     f'通った隙間としては覚えません（{t - self.t_st:.1f} 秒）')
            return True
        if getattr(self, 'through', None) is not None:      # 中心を越えてから止まった: 通り抜けたとする (stuck_forward)
            send_xy(self.nav, 0.0, 0.0)
            self.log('隙間', f'■ {self.name}: 中心から {along * 100:.0f} cm 先まで来て{self.through}ため、通り抜けたとします'
                     f'（{t - self.t_st:.1f} 秒）')
            return True
        pt = getattr(self, 'push_t', None)
        if pt is not None and t - pt < G_PUSH_T:            # 空回りした所を、速さを上げて押し切る
            he = wrap(math.atan2(n[1], n[0]) - th)
            send_xy(self.nav, G_PUSH_V, max(-0.3, min(0.3, 1.2 * he)))
            return None
        if along >= G_POST:
            send_xy(self.nav, 0.0, 0.0)
            self.log('隙間', f'■ {self.name}: 通り抜けました（{t - self.t_st:.1f} 秒、横の物まで最小 {self.min_side * 100:.1f} cm、'
                     f'中心線からのずれ最大 {self.max_lat * 100:.1f} cm）')
            return True
        # 進めない: G_NOPROG_T 秒、中心へ G_NOPROG_D も近づかなければ、押し続けずにやめ、来た向きへ下がって出る (所有者 2027-01-02)
        if self.prog_t is None or along > self.prog_a + G_NOPROG_D:
            self.prog_a, self.prog_t = along, t
        elif t - self.prog_t > G_NOPROG_T:
            send_xy(self.nav, 0.0, 0.0)
            self.give_up = f'{G_NOPROG_T:.0f} 秒、中心へ {G_NOPROG_D * 100:.0f} cm も近づけない'
            self.log('隙間', f'{self.name}: {self.give_up}。押し続けずに、来た向きへ下がってから、この隙間はやめます')
            self.start('back', t)
            return None
        # 車体の中の点は除く (2027-01-01 今回の走行: 所有者は「ほぼ真ん中で当たりそうではなかった」が、床のふくらみの所で
        # 横の物 6.0〜7.7 cm (車体の半幅 8.55 cm より内側) と出て、下がってやり直し、隙間をやめた)
        note_inner(self.nav, P, self.log, f'{self.name}（隙間を通る）')
        P = outside_body(P)
        side = self.with_bases(P, exact=True)[0]          # ゴールの台の縁も横の物とする (横へずれて台に当たらない。g38)
        side = side[np.abs(side[:, 0]) <= 0.12]
        left, right = side[side[:, 1] > 0], side[side[:, 1] < 0]
        dl = float(left[:, 1].min()) if len(left) else 9.0
        dr = float(-right[:, 1].max()) if len(right) else 9.0
        self.min_side = min(self.min_side, dl, dr)
        # 横の物に近づいた: 反対側に横 16 cm (G_SIDE_XY) 空いていれば、下がらずに、止まって横へずれて避けてから進み直す
        # (所有者 2026-12-31: もどってやりなおすのではなく、ぶつかりそうになったら横方向に迂回するような恰好で通過する。
        # 今回の走行: G2 から G3 へ、横 12.7〜13.7 cm で下がってやり直すのを何回もくり返した)
        near_d, far_d = min(dl, dr), max(dl, dr)
        # 前輪が壁の線を越えた後は、横の物が近くても止まらず、真ん中へ寄せながら前へ進み切る
        # (所有者 2026-12-31: 前進しているなら前輪こえたらでよいのでは)
        committed = along >= -G_COMMIT               # 横の物がどれだけ近くても、下がらない (紙の壁。所有者 2026-12-31)
        if (committed and near_d < G_SIDE and far_d - (G_SIDE - near_d) < G_SIDE_XY
                and not getattr(self, 'commit_log', False)):
            self.commit_log = True
            self.log('隙間', f'{self.name}: 前輪が壁の線を越えています。横の物が LiDAR から {near_d * 100:.1f} cm ですが、下がらずに前へ進み切ります')
        if near_d < G_SIDE and far_d - (G_SIDE - near_d) >= G_SIDE_XY:   # 反対側が空いていれば、越えた後も横へずれて避ける
            c0 = getattr(self, 'dodge_t', None)
            if c0 is None:
                self.dodge_t = c0 = t
                self.dodges = getattr(self, 'dodges', 0) + 1
                self.log('隙間', f'{self.name}: 横の物が LiDAR から {near_d * 100:.1f} cm。下がらずに、反対側へ横にずれて避けます'
                         f'（{self.dodges} 回目）')
            if t - c0 <= G_DODGE_T and self.dodges <= G_DODGE_N:
                he = wrap(math.atan2(n[1], n[0]) - th)
                send_xy(self.nav, 0.0, max(-0.3, min(0.3, 1.2 * he)), G_SLIDE_V if dl > dr else -G_SLIDE_V)
                return None
        elif near_d >= G_SIDE:
            self.dodge_t = None
        # 前の物: 越えた後は、車体の幅の中の物だけ (横の壁の端を前の物としない)
        fw = BODY_HY if committed else 0.10
        ahead = P[(P[:, 0] > 0) & (np.abs(P[:, 1]) < fw)]
        # 横の物が近いのは、続けて G_NEAR_N 回見えたときだけ (一瞬の点で下がらない)
        self.near_n = getattr(self, 'near_n', 0) + 1 if (min(dl, dr) < G_SIDE and not committed) else 0
        if self.near_n >= G_NEAR_N and not (len(ahead) and ahead[:, 0].min() < G_FRONT):
            # 横の物が近く、反対側へずれる余地もない: 下がらずに、向きを反対側へ切って前へ進む (所有者 2027-01-02: 下がらない)
            if not getattr(self, 'side_go_log', False):
                self.side_go_log = True
                self.log('隙間', f'{self.name}: 横の物が LiDAR から {min(dl, dr) * 100:.1f} cm。下がらずに、反対側へ向きを切って前へ進みます')
            self.near_n = 0
            he = wrap(math.atan2(n[1], n[0]) + (G_PASS_STEER if dl > dr else -G_PASS_STEER) / 2 - th)
            send_xy(self.nav, G_V, max(-0.3, min(0.3, 1.2 * he)), 0.0)
            return None
        if len(ahead) and ahead[:, 0].min() < G_FRONT:
            self.near_n = 0
            why = (f'横の物が LiDAR から {min(dl, dr) * 100:.1f} cm' if min(dl, dr) < G_SIDE and not committed
                   else f'前の物が {ahead[:, 0].min():.2f} m')
            send_xy(self.nav, 0.0, 0.0)
            if self.tries < G_TRIES:                        # 止まってから、来た向きへまっすぐ下がり、測り直す
                self.tries += 1                             # (2026-12-31: やめたまま隙間の中に残った)
                self.log('隙間', f'{self.name}: {why}。止まって、隙間の手前までまっすぐ下がり、測り直します'
                         f'（{self.tries}/{G_TRIES} 回目）')
            else:
                self.give_up = why                          # やめるときも、隙間の手前まで下がってから
                self.log('隙間', f'{self.name}: {why}。隙間の手前までまっすぐ下がってから、やめます')
            self.start('back', t)
            return None
        # 真ん中からのずれは LiDAR で測る: 横に壁があれば左右の近さ、まだなければ前に見える隙間の両端の真ん中。地図の位置は
        # 使わない (2026-12-31 今回の走行: 地図の位置で真ん中に合わせて入り、横の壁まで 12.7〜13.7 cm になって 3 回止まった。
        # 地図の位置は、合わせている 10 秒ほどの間に数 cm 動く)
        ends = None if (dl < 0.30 and dr < 0.30) else self.ends_ahead(P)
        if dl < 0.30 and dr < 0.30:
            off = (dl - dr) / 2
        else:
            off = ends if ends is not None else -lat
        lat_l = lat if (ends is None and not (dl < 0.30 and dr < 0.30)) else -off   # できれば LiDAR で測ったずれ
        # 手前で大きくずれたときだけ戻る (横へ直せる分 G_REDO_MORE を足す)
        if -0.20 < along < -G_COMMIT and abs(lat_l) > max(0.0, w / 2 - G_SIDE) + G_REDO_MORE and self.redo < 2:
            self.redo += 1
            redo = self.redo
            send_xy(self.nav, 0.0, 0.0)
            self.pre = C + along * n                        # 下がらず、いまの距離のまま横へ合わせる (所有者 2027-01-02)
            self.log('隙間', f'{self.name}: 隙間の手前で中心線から {lat_l * 100:+.1f} cm ずれたため、下がらずに横へ合わせ直します（{redo} 回目）')
            self.start('align', t)
            return None
        he = wrap(math.atan2(n[1], n[0]) - th)
        # 向きは回して保ち、ずれは横へ動いて直す (メカナム。回して直すと、車体の前後が横に振れる)。真ん中から G_PASS_TOL より
        # ずれていれば、前へは進まず横だけへ直してから進む (前と横を一緒に送ると、斜めを送らない決まり (NO_DIAG) で横が
        # 消え、壁へ寄って横へ避けるのをくり返した。2027-01-01 今回の走行)
        if abs(off) > max(G_PASS_TOL, w / 2 - G_SIDE - G_PASS_MARGIN):
            send_xy(self.nav, 0.0, max(-0.3, min(0.3, 1.2 * he)),
                    math.copysign(max(LIN_MIN, min(G_SLIDE_VMAX, 1.2 * abs(off))), off))
            return None
        # 通れる幅の内: 前進を止めず、向きを中心線の方へ少し切って直す (所有者 2027-01-02: ずれても前進する)
        if abs(off) > G_PASS_TOL:
            he = wrap(math.atan2(n[1], n[0]) + max(-G_PASS_STEER, min(G_PASS_STEER, 2.0 * off)) - th)
        send_xy(self.nav, G_V_FAST if getattr(self, 'fast', False) else G_V, max(-0.3, min(0.3, 1.2 * he)), 0.0)
        return None

    @staticmethod
    def side_free(P, lft, zone, keep=None):
        """The side (+1 left, -1 right) to slide to round the objects in zone (ahead or behind): the side of lft if it is
        G_SIDE_XY clear beside the body, else the other if that is; None if neither."""
        def free(sg):
            S = P[(np.sign(P[:, 1]) == sg) & (np.abs(P[:, 0]) < BODY_HX + 0.01)]
            return not len(S) or float(np.abs(S[:, 1]).min()) >= G_SIDE_XY
        zy = float(np.mean(zone[:, 1])) if len(zone) else 0.0
        first = keep if keep is not None else (
            (1.0 if lft > 0 else -1.0) if abs(lft) > 0.02 else (-1.0 if zy > 0 else 1.0))   # 物の反対側から
        for sg in (first, -first):
            if free(sg):
                return sg
        return None

    @staticmethod
    def ends_ahead(P):
        """The sideways offset (left +) of the middle between the two ends of the gap ahead, as the LiDAR sees them (the
        point of each side nearest the centre line, 2 to G_ENDS_R ahead), when they are G_ENDS_W apart; else None."""
        A = P[(P[:, 0] > 0.02) & (P[:, 0] < G_ENDS_R)] if len(P) else P
        L, Rr = A[A[:, 1] > 0], A[A[:, 1] < 0]
        if not len(L) or not len(Rr):
            return None
        yl, yr = float(L[:, 1].min()), float(Rr[:, 1].max())
        if not (G_ENDS_W[0] <= yl - yr <= G_ENDS_W[1]):
            return None
        return (yl + yr) / 2

    def lidar_mid(self, P, x, y, th):
        """The sideways offset of the gap's middle as the LiDAR sees it: ends_ahead, else wall_gap_mid; None if neither."""
        m = self.ends_ahead(P)
        if m is not None:
            return m
        dx, dy = self.C[0] - x, self.C[1] - y
        return self.wall_gap_mid(P, dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th))

    @staticmethod
    def wall_gap_mid(P, cx, cy):
        """The sideways offset (left +) of the middle of the opening in the wall ahead, measured with the LiDAR, also when
        the robot is far to one side of the gap (both ends on the same side, where ends_ahead gives None). (cx, cy) is
        the gap centre in the robot frame from the map: the wall points are those about cx ahead; the opening is the
        space between two neighbouring wall points that is G_ENDS_W wide and nearest cy (within G_MID_R). Else None.
        (2027-01-01 owner: measure the centre with the LiDAR while sliding sideways, as the wheels slip.)"""
        if not len(P) or cx < 0.10:
            return None
        S = P[(np.abs(P[:, 0] - cx) < G_WALL_BAND) & (P[:, 0] > 0.05)]
        if len(S) < 2:
            return None
        ys = np.sort(S[:, 1])
        dy = np.diff(ys)
        mids = [(ys[i] + ys[i + 1]) / 2 for i in range(len(dy)) if G_ENDS_W[0] <= dy[i] <= G_ENDS_W[1]]
        if not mids:
            return None
        m = min(mids, key=lambda v: abs(v - cy))
        return float(m) if abs(m - cy) < G_MID_R else None


class Flow:
    """The state machine. nav is the GoalsNavigator, M the navigator module (its constants and helpers)."""

    def __init__(self, nav, M):
        self.nav, self.M = nav, M
        self.st, self.t_st = 'look', None
        self.R = None                                       # 向きの点 (approach / close)
        self.gp = None                                      # 通っている隙間 (GapPass)
        self.gap_meas = []                                  # 通れた隙間を LiDAR で測った値 {'C', 'n', 'w'} (prime_gap)
        self.passed = []                                    # このゴールへ来るのに通った隙間 (A, B, 向こう側の点) の順
        self.gap_tried = []                                 # やめた隙間 (中心, 時刻)
        self.gap_narrow = []                                # 狭すぎてやめた隙間の中心。この走行の間は使わない
        self.n2_fail_zone = []                              # Nav2 で着けなかった見に行く所 (所, 時刻)
        self.zone_skipped = []                              # その近くのため後回しにした見に行く所
        self.t_explore = None
        self.n2_prog = None
        self.view = None
        self.home_map = None                                # 出発点 (SLAM の地図の座標 x, y, 向き)
        self.homing = False                                 # 出発点へ戻っている
        self.home_done = False
        self.pose_hist = collections.deque(maxlen=600)      # (時刻, x, y, 向き): 動けないのを見つけるため
        nav.cmd_hist = collections.deque(maxlen=600)        # (時刻, 前, 左, 回る): /controller/cmd_vel に送られた速さ
        if hasattr(nav, 'create_subscription') and hasattr(nav.pub, 'topic_name'):
            from geometry_msgs.msg import Twist, TwistStamped

            def cmd_cb(m):
                tw = m.twist if nav.stamped else m
                nav.cmd_hist.append((nav.el(), float(tw.linear.x), float(tw.linear.y), float(tw.angular.z)))
            nav.cmd_sub = nav.create_subscription(TwistStamped if nav.stamped else Twist, nav.pub.topic_name, cmd_cb, 20)

    def log(self, tag, text):
        self.nav.log(tag, text)

    def go(self, st, t, why=''):
        if st != self.st:
            self.log('流れ', f'{self.st} → {st}' + (f'（{why}）' if why else ''))
        self.st, self.t_st = st, t

    # ---- 判断 -------------------------------------------------------------------------
    def dominant(self, k, n_min=None):
        """For a goal of 2 poles or more: the candidate seen as k poles at least DOM_N times and DOM_RATIO times as
        often as any other (candidates of the same marker, within SAME_KIND_R, aside), or None. Taken without the
        colour (2026-12-31: the white G2 stood in the shade by a desk and looked tan, closeness to white 0.02, though seen
        as 2 poles 1384 times; the owner chose to decide by the pole count then). Not for G1: wall ends look like 1 pole."""
        nav, M = self.nav, self.M
        if k < 2:
            return None
        txy = getattr(nav, 'touched_xy', {})
        rej = getattr(nav, 'rejected', set())
        cs = [c for c in nav.cands3 if c.n.get(k, 0) > 0 and not nav.out_of_area(c) and id(c) not in rej
              and not any(math.hypot(c.x - p[0], c.y - p[1]) < M.SAME_KIND_R for p in txy.values())]
        if not cs:
            return None
        col = M.markers.GOAL_COLORS.get(k)
        if col != 'black':                                  # はっきり黒い物は、白いゴールにしない (G3 の 2 本など)
            cs = [c for c in cs if not (c.looks >= M.COLOR_LOOKS and c.seen_col.get('black', 0) >= M.COLOR_OK * c.looks)]
            if not cs:
                return None
        best = max(cs, key=lambda c: c.n.get(k, 0))
        nb = best.n.get(k, 0)
        rest = [c.n.get(k, 0) for c in cs if math.hypot(c.x - best.x, c.y - best.y) >= M.SAME_KIND_R]
        if nb >= (DOM_N if n_min is None else n_min) and all(nb >= DOM_RATIO * r for r in rest):
            return best
        return None

    def decided(self, k):
        """The candidate for G{k} when it is sure enough to go for it, else None."""
        nav, M = self.nav, self.M
        dm = self.dominant(k)
        if dm is not None and not (nav.by_kind.get(k) is dm and getattr(self, 'tgt_c', None) is dm):
            if nav.by_kind.get(k) is not dm:
                self.log('流れ', f'G{k} の候補 {nav.w((dm.x, dm.y))} は {k} 本に {dm.n.get(k, 0)} 回見え、ほかの {DOM_RATIO:.0f} 倍以上'
                         f'のため、色によらず G{k} にします')
            nav.by_kind[k] = dm
            dm.kind = k
            return dm
        if dm is not None:
            return dm
        goals, touched = getattr(M, 'GOALS', ()), getattr(nav, 'touched', {})
        if goals and all(g in touched for g in goals if g != k):  # 残りはこのゴールだけ: 早めに向かう (2027-01-01 今回の走行:
            lc = self.dominant(k, LAST_N)                   # G3 は 70%・490 回で色を測れず、決めきれずに反対側を 90 秒探した)
            if lc is not None and (not nav.conf_on() or nav.conf(lc, k) >= LAST_CONF):
                if nav.by_kind.get(k) is not lc or not getattr(self, 'last_said', False):
                    self.last_said = True
                    self.log('流れ', f'残りは G{k} だけです。候補 {nav.w((lc.x, lc.y))} は {k} 本に {lc.n.get(k, 0)} 回見え、'
                             f'確度 {nav.conf(lc, k) if nav.conf_on() else 1.0:.0%}・ほかの {DOM_RATIO:.1f} 倍以上のため、G{k} に決めて向かいます')
                nav.by_kind[k] = lc
                lc.kind = k
                return lc
        c = nav.by_kind.get(k)
        if c is None:
            return None
        f = nav.conf(c, k) if nav.conf_on() else 1.0
        colour_ok = (M.markers.GOAL_COLORS.get(k) == 'black' or nav.color_state(c, k) == 'ok' or not nav.cam_on)
        # 色が合う割合 (画素の色) で決める。まわりより目立つ度合いは使わない (2026-12-31: 白い G1 は白い紙の壁の前にあり、
        # 目立ち具合 0.05 で、決められずに時間切れ。所有者: 色の判定が厳しすぎる)
        # 見えた回数が少ない候補では決めない (2026-12-31 今回の走行: 1 本に 31 回・白 0.44 の物を確度 70% で G1 に決め、
        # 206 回見えていた本物の G1 の色を測っている途中で、そちらへ向かった)
        if f >= FLOW_SURE and colour_ok and c.n.get(k, 0) >= FALL_N:
            return c
        sc = getattr(self, 'sure', {}).get(k)               # 前に一度、確かになった候補
        if sc is not None and sc in nav.cands3 and id(sc) not in getattr(nav, 'rejected', set()) and \
                (not nav.conf_on() or nav.conf(sc, k) >= SURE_KEEP):
            nav.by_kind[k] = sc
            return sc
        return None

    def note_sure(self):
        """Remember, for every goal not touched yet, the candidate that has reached FLOW_SURE (seen FALL_N times, colour
        fit), so that it is gone for straight away when its turn comes, even if its confidence drops a little by then."""
        nav, M = self.nav, self.M
        if not nav.conf_on():
            return
        if not hasattr(self, 'sure'):
            self.sure = {}
        if not hasattr(self, 'peak'):
            self.peak = {}                                  # (k, id(c)) → その候補の G{k} の確度の、これまでの最高
        for k in M.GOALS[nav.stage:]:
            if k in nav.touched:
                continue
            for c in nav.cands3:
                if c.n.get(k, 0):
                    key = (k, id(c))
                    self.peak[key] = max(self.peak.get(key, 0.0), nav.conf(c, k))
                if c.n.get(k, 0) < FALL_N or nav.conf(c, k) < FLOW_SURE:
                    continue
                if not (M.markers.GOAL_COLORS.get(k) == 'black' or not nav.cam_on or nav.color_state(c, k) == 'ok'):
                    continue
                old = self.sure.get(k)
                if old is c or (old is not None and old in nav.cands3 and nav.conf(old, k) >= nav.conf(c, k)):
                    continue
                self.sure[k] = c
                c.confirmed = True                          # 確定したゴールは、壁の判定をしない (所有者 2027-01-02)
                if not hasattr(self, 'seen_from'):
                    self.seen_from = {}
                self.seen_from[k] = (float(nav.pose[0]), float(nav.pose[1]))   # 確かめたときにいた所 (その側から寄る候補)
                self.log('流れ', f'G{k} の候補 {nav.w((c.x, c.y))} の確度が {nav.conf(c, k):.0%} になりました。'
                         f'G{k} の番になったら、まっすぐ向かいます')

    def band_back(self, t, R):
        """Before asking Nav2 for a ring point: when something (a LiDAR point or a goal base's edge) is within N2_BAND of
        the robot's centre on the front side, back straight off (at most N2_BAND_BACK_T s; not when something is close
        behind). Inside Nav2's keep-away band its controller gave 1 cm/s, which does not turn the wheels (2027-01-02).
        True while backing."""
        nav = self.nav
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            return False
        x, y, yaw = nav.pose
        c, s = math.cos(yaw), math.sin(yaw)
        near = [(float(np.hypot(px, py)), px) for px, py in P] if len(P) else []
        for bx, by, br in bases(nav):
            dx, dy = bx - x, by - y
            near.append((math.hypot(dx, dy) - br, c * dx + s * dy))
        if not near:
            return False
        d, fx = min(near)
        if d >= N2_BAND or fx <= 0.0:
            R['band_t'] = None
            return False
        behind = P[(P[:, 0] < 0) & (np.abs(P[:, 1]) < 0.09)] if len(P) else P
        if len(behind) and -behind[:, 0].max() < 0.13:
            return False
        if R.get('band_t') is None:
            R['band_t'] = t
            self.log('流れ', f'物まで {d * 100:.0f} cm と、Nav2 の近づかない帯の中です。Nav2 に頼む前に、まっすぐ下がります')
        if t - R['band_t'] > N2_BAND_BACK_T:
            return False
        send_xy(nav, -LIN_MIN, 0.0)
        return True

    def stalled(self, t):
        """Nav2 has not moved the robot: for STALL_T s it moved less than STALL_RATIO of what its velocity commands
        asked (and they asked at least STALL_TOLD), or for STALL_MAX_T s it moved 0.05 m and turned 0.3 rad in no way.
        Without the commands (not recorded), STALL_T s without moving. (Owner 2027-01-02: a slow start or slow commands,
        which the wheels follow slowly, are not a stall.)"""
        x, y, yaw = self.nav.pose
        cmd = getattr(self.nav, 'n2_cmd_dist', None)
        pr = self.n2_prog
        if pr is None or math.hypot(x - pr[0], y - pr[1]) > 0.05 or abs(wrap(yaw - pr[2])) > 0.3:
            self.n2_prog = (x, y, yaw, t, cmd)
            return False
        still = t - pr[3]
        if cmd is None or len(pr) < 5 or pr[4] is None:
            return still > STALL_T
        told = cmd - pr[4]
        moved = math.hypot(x - pr[0], y - pr[1])
        return (still > STALL_T and told >= STALL_TOLD and moved < STALL_RATIO * told) or still > STALL_MAX_T

    @staticmethod
    def imu_ready(nav):
        """The gyro has arrived and been read for IMU_STILL s (at least 20 readings) while standing still."""
        if getattr(nav, 'imu_t', None) is None:
            return False
        h = getattr(nav, 'imu_hist', None)
        if h is None:
            return True                                     # 足し上げの記録がないジャイロ: 届いていればよい
        return len(h) >= 20 and h[-1][0] - h[0][0] >= IMU_STILL

    # ---- 1 歩 ------------------------------------------------------------------------
    def step(self, t):
        nav = self.nav
        if self.home_map is None and hasattr(nav, 'imu_mark') and not self.imu_ready(nav):
            # ジャイロが届き、止まったまま IMU_STILL 秒読むまで出発しない (IMU_WAIT 秒まで)。止まっているときの回る速さ (ずれ)
            # を測り、戻ったときに差し引く。2027-01-01 今回の走行: 出発した 0.9 秒にはまだ 1 つも届かず「ジャイロを読めない」。
            # 次の走行: 届いてすぐ出発し、ずれを測れず、ジャイロと景色が 18° 違った (所有者: 進めて)
            w0 = getattr(self, 'imu_wait0', None)
            if w0 is None:
                self.imu_wait0 = w0 = t
            if t - w0 < IMU_WAIT:
                send_xy(nav, 0.0, 0.0)
                return
            if not getattr(self, 'imu_wait_said', False):
                self.imu_wait_said = True
                self.log('流れ', f'ジャイロを {IMU_WAIT:.0f} 秒待っても、止まったまま {IMU_STILL:.0f} 秒読めません。'
                         f'このまま出発します')
        if self.home_map is None:
            try:
                self.home_map = nav.n2_map_pose()
                self.imu0 = nav.imu_mark() if hasattr(nav, 'imu_mark') else None   # 出発したときのジャイロ (戻ったときに比べる)
                try:                                        # 出発点で見た景色 (戻ったときに合わせる)
                    Q = np.asarray(nav.scan_points(), float).reshape(-1, 2)
                    self.start_scan = Q[np.hypot(Q[:, 0], Q[:, 1]) < SCAN_RANGE] if len(Q) >= 20 else None
                except Exception:                           # noqa: BLE001
                    self.start_scan = None
                self.log('流れ', f'出発点を覚えました（地図の座標 ({self.home_map[0]:.3f}, {self.home_map[1]:.3f})、'
                         f'向き {math.degrees(self.home_map[2]):.1f}°）')
            except Exception:                               # noqa: BLE001  地図がまだない
                send_xy(nav, 0.0, 0.0)
                return
        k = nav.current()
        tc = getattr(self, 'tgt_c', None)
        if tc is not None and k is not None and k == getattr(self, 'tgt_k', None) and self.st in ('approach', 'close', 'touch', 'gap') \
                and not self.homing:                        # 出発点へ戻る間は替えない (所有者 2027-01-02 今回の走行: 時間切れで戻る途中、
            # 隙間の前で本物の G1 の確度が 100% になり、G1 へ寄ってタッチした)
            better = self.better_than(tc, k) if self.st in ('approach', 'gap') else None
            if better is not None:                          # ずっと確かな候補が現れた: そちらへ替える (2026-12-31 今回の走行:
                self.log('流れ', f'G{k} の候補 {nav.w((better.x, better.y))} の確度が {nav.conf(better, k):.0%} になり、'   # 向かっていた
                         f'向かっている {nav.w((tc.x, tc.y))}（{nav.conf(tc, k):.0%}）より確かなため、替えます')   # 70% の物を替えず、
                nav.by_kind[k], self.tgt_c, self.R = better, better, None                                  # 本物の G1 が 97% に
                if self.gp is not None:                                                                   # なってもタッチ
                    self.gp = None                                                                        # しなかった)
                    send_xy(nav, 0.0, 0.0)
                    self.go('approach', t, '確かな候補へ替えた')
                elif self.st != 'approach':
                    self.go('approach', t, '確かな候補へ替えた')
            elif tc in nav.cands3:
                nav.by_kind[k] = tc                         # 向かい始めた候補を変えない (2026-12-31: 15 cm 離れた 2 つの間で
            else:                                           # 何度も入れ替わり、そのたびに向きを調べ直した)
                self.tgt_c = None
        if k is None and not self.homing:
            self.start_home(t, f'課題を終えました（{nav.el():.1f} 秒）')
        if self.home_done:
            if nav.current() is None:
                nav.finish()
            return
        if getattr(self, 'sh', None) is None and (self.stale_wait(t) or self.jump_wait(t)):
            # 出発点の景色合わせ (ScanHome) の間は待たない: 出発点の景色と今の景色を直接比べ、地図の位置を使わない。地図 (SLAM)
            # は 5 cm 動くか少し回るまで位置を新しくしないため、数 cm ずつ直す間は古いままになる (所有者 2027-01-02。今回の走行:
            # 景色合わせの 46 秒の間に 11 回、1 回約 2 秒止まった)
            send_xy(nav, 0.0, 0.0)
            return
        if self.t_st is None:
            self.t_st = t
        if t - getattr(self, 'sure_t', -9.0) >= 1.0:
            self.sure_t = t
            self.note_sure()
        e = getattr(self, 'in_gap', None)
        if e is not None and t - getattr(self, 'trail_t', -9.0) >= 0.5:
            self.trail_t = t                                # 前に通った隙間の向こうで、動いた跡
            if len(e['trail']) < 600:
                e['trail'].append((float(nav.pose[0]), float(nav.pose[1])))
        cr = getattr(self, 'crumbs', None)
        if cr is None:
            cr = self.crumbs = []
        px, py = float(nav.pose[0]), float(nav.pose[1])     # 通ってきた道 (確定したゴールへは、この道を近道しながらたどる)
        if len(cr) < 4000 and (not cr or math.hypot(px - cr[-1][0], py - cr[-1][1]) >= CRUMB_D):
            cr.append((px, py))
        if hasattr(nav, 'base_pub') and t - getattr(self, 'base_t', -9.0) >= 1.0:
            self.base_t = t
            nav.publish_bases(self.nav2_bases(k))
        if getattr(self, 'esc', None) is not None and self.escape(t):
            return
        if self.st not in ('look', 'touch'):
            r = self.stuck(t)
            if r is not None:
                self.unstick(t, *r)
                return
        if self.st in ('explore', 'approach', 'home') and nav.n2_active() and self.body_hit(t):
            return
        getattr(self, 's_' + self.st)(t, k)

    def away_from_near(self, t):
        """If the LiDAR sees something within AWAY_R of the body, start moving straight away from the nearest point
        (self.esc, UNSTICK_T s) and return True."""
        nav = self.nav
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            return False
        note_inner(self.nav, P, self.log, '近い物から離れる')
        P = outside_body(P)
        near = P[(np.abs(P[:, 0]) < BODY_HX + AWAY_R) & (np.abs(P[:, 1]) < BODY_HY + AWAY_R)] if len(P) else P
        if not len(near):
            return False
        q = near[np.argmin(np.hypot(near[:, 0], near[:, 1]))]
        hs = [h for h in getattr(self, 'away_t', []) if t - h < AWAY_WIN] + [t]
        self.away_t = hs
        if len(hs) >= AWAY_REPEAT:                          # 同じ所でくり返している: 一番空いている向きへ、長めに離れる
            self.away_t = []
            d, room = open_dir(P)
            self.esc = {'t': t, 'd': d, 'v': LIN_MIN, 'T': 2 * UNSTICK_T}
            self.log('戻る', f'近い物から離れるのを {AWAY_WIN:.0f} 秒に {AWAY_REPEAT} 回くり返したため、一番空いている向き'
                     f'（前 {d[0]:+.2f}・左 {d[1]:+.2f}、{room * 100:.0f} cm 空き）へ離れます')
            return True
        self.esc = {'t': t, 'd': -q / max(1e-6, float(np.hypot(*q))), 'v': LIN_MIN, 'T': UNSTICK_T}
        self.log('戻る', f'近い物（前 {q[0] * 100:+.0f} cm・左 {q[1] * 100:+.0f} cm）から反対へ離れてから、Nav2 に頼み直します')
        return True

    def escape(self, t):
        """Move straight away from the thing beside the body (self.esc), at most ESC_T s or until that way is blocked.
        True while moving."""
        nav, E = self.nav, self.esc
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            P = np.zeros((0, 2))
        if t - E['t'] > E.get('T', ESC_T):
            self.esc = None
            send_xy(nav, 0.0, 0.0)
            return False
        if 'w' in E:                                        # 逆へ回る
            send_xy(nav, 0.0, E['w'])
            return True
        d = E['d']
        note_inner(self.nav, P, self.log, '抜け出す')
        P = outside_body(P)
        ahead = P[P @ d > 0] if len(P) else P
        box = ahead[(np.abs(ahead[:, 0]) < BODY_HX + ESC_GAP) & (np.abs(ahead[:, 1]) < BODY_HY + ESC_GAP)] if len(ahead) else ahead
        if len(box):
            self.esc = None
            send_xy(nav, 0.0, 0.0)
            return False
        v = E.get('v', ESC_V)
        send_xy(nav, v * d[0], 0.0, v * d[1])
        return True

    def stuck(self, t):
        """Wheels turning but the robot not moving: for SLIP_T s the commands asked for at least SLIP_V (or SLIP_W
        turning) and the pose (scan matching, so a slipping wheel does not move it) changed by under SLIP_RATIO of that.
        ('lin', unit direction asked) or ('rot', sign of the turn asked), or None."""
        nav = self.nav
        x, y, th = nav.pose
        ph = self.pose_hist
        if getattr(nav, 'tf_age', 0.0) > POSE_STALE:        # 位置が古い: 動いたかを見られない (2026-12-31 g38: 位置が 1 秒
            ph.clear()                                      # 古い間に、下がっているのに「動けない」として、動きを変えた)
            return None
        ph.append((t, x, y, th))
        while ph and ph[0][0] < t - SLIP_T - 1.0:
            ph.popleft()
        if not ph or t - ph[0][0] < SLIP_T:
            return None
        p0 = next(p for p in ph if p[0] >= t - SLIP_T - 1e-6)
        # 送った速さの記録は、走り始めからの秒 (nav.el()) で残る。t は時計の時刻のため、そろえてから比べる
        # (2026-12-31 今回の走行: そろえずに比べ、記録が 1 つもないとして、実機では一度も動けないと見つけなかった。
        # 隙間の前で 50 秒、タイヤが空回りした。所有者の確認)
        off = t - nav.el() if hasattr(nav, 'el') else 0.0
        C = [(c[0] + off,) + tuple(c[1:]) for c in getattr(nav, 'cmd_hist', ()) if c[0] + off >= p0[0]]
        if len(C) < 5 or C[-1][0] < t - 0.5:
            return None
        C = np.asarray(C, float)
        span = t - p0[0]
        sp, w = np.hypot(C[:, 1], C[:, 2]), C[:, 3]
        moved, turned = math.hypot(x - p0[1], y - p0[2]), abs(wrap(th - p0[3]))
        if (sp >= SLIP_V).mean() >= SLIP_FRAC and moved < max(SLIP_D, SLIP_RATIO * float(sp.mean()) * span):
            d = C[:, 1:3].mean(axis=0)
            nd = float(np.hypot(*d))
            if nd > 1e-6:
                return 'lin', d / nd, moved, span
        if (np.abs(w) >= SLIP_W).mean() >= SLIP_FRAC and turned < max(SLIP_A, SLIP_RATIO * float(np.abs(w).mean()) * span):
            return 'rot', (1.0 if w.mean() > 0 else -1.0), turned, span
        return None

    def unstick(self, t, kind, d, moved, span):
        """Change the motion when the robot cannot move (2026-12-31 owner: on the way back it caught on a sandal and
        stayed there). Straight: back the opposite way, the next time slide sideways (the side with more room), and so
        on. Turning: turn the other way. Nav2's goal or the gap pass is stopped, to be planned or measured again."""
        nav = self.nav
        if self.gp is not None and kind == 'lin' and self.gp.st == 'pass' and d[0] > 0.5 and hasattr(self.gp, 'stuck_forward'):
            how = self.gp.stuck_forward(t)                  # 隙間を通る途中: 押し切る、または通り抜けたとする
            if how is not None:
                self.pose_hist.clear()
                return
        if self.gp is not None and kind == 'lin' and self.gp.st != 'back':
            # 隙間の前と中の空回り: 下がったり横へ逃げたり、手前の点へ戻って測り直したりせず (行ったり来たりになる)、速さを
            # 上げて続ける (所有者 2027-01-01: 行ったり来たりする。2027-01-02: 後ろに下がるのをやめて)。段の時間の上限は残る
            self.gp.slips = getattr(self.gp, 'slips', 0) + 1
            self.gp.bx, self.gp.by = min(0.05, self.gp.bx + 0.02), min(0.05, self.gp.by + 0.02)
            self.gp.remember_slip()                         # 隙間の前の床も滑る: 通るときは勢いをつける
            self.gp.fast = True
            self.log('流れ', f'隙間で、タイヤが空回りしました（前 {d[0]:+.2f}・左 {d[1]:+.2f}、{moved * 100:.1f} cm）。'
                     f'下がらずに、速さを上げて続けます（{self.gp.slips} 回目）')
            self.pose_hist.clear()
            return
        if self.gp is not None and kind == 'lin' and d[0] > 0.5 and hasattr(self.gp, 'stuck_forward'):
            how = self.gp.stuck_forward(t)                  # 隙間を通る途中: 押し切る、または通り抜けたとする
            if how is not None:
                self.pose_hist.clear()
                return
        hs = [h for h in getattr(self, 'stk_t', []) if t - h < UNSTICK_WIN] + [t]
        self.stk_t = hs
        if nav.n2_active():
            nav.n2_cancel()
            nav.n2_state = 'failed'
        send_xy(nav, 0.0, 0.0)
        near_b = None
        if kind == 'lin' and nav.pose is not None:
            x0, y0, th0 = nav.pose
            # 隙間を通っている間 (gap の段のほか、タッチした後に通ってきた隙間を戻る leave・home の段も)。2027-01-01 今回の
            # 走行: G1 から隙間を戻る途中、候補の台 (-1.25, 0.49) から離れる動きを 3 回くり返し、この隙間をやめた
            in_gap = getattr(self, 'gp', None) is not None
            for bx, by, r in bases(nav, cands=not in_gap):  # LiDAR はゴールの台を見ない (隙間では GAP_CANDS)
                if math.hypot(bx - x0, by - y0) < turn_r() + r + UNSTICK_V * UNSTICK_T:
                    if near_b is None or math.hypot(bx - x0, by - y0) < math.hypot(near_b[0] - x0, near_b[1] - y0):
                        near_b = (bx, by)
        if kind == 'lin' and near_b is not None:
            # ゴールの台のそば: 逆へ動く・横へずれると台を押す。台から離れる向きへだけ動く (2027-01-01 所有者: G2 にタッチした
            # あと G2 にぶつかり、少し押した。今回の走行: 下がる途中で空回りとし、1.5 秒横へずれて、台に前輪が当たった)
            vx_, vy_ = x0 - near_b[0], y0 - near_b[1]
            nn = max(1e-6, math.hypot(vx_, vy_))
            c0, s0 = math.cos(th0), math.sin(th0)
            e = np.array([(c0 * vx_ + s0 * vy_) / nn, (-s0 * vx_ + c0 * vy_) / nn])
            self.esc = {'t': t, 'd': e, 'v': UNSTICK_V, 'T': UNSTICK_T}
            self.log('流れ', f'動けません（{span:.1f} 秒、前 {d[0]:+.2f}・左 {d[1]:+.2f} の向きへ送っても {moved * 100:.1f} cm しか'
                     f'動いていない）。ゴールの台 ({near_b[0]:.2f}, {near_b[1]:.2f}) のそばのため、台から離れる向きへ '
                     f'{UNSTICK_T:.1f} 秒動きます（{len(hs)} 回目）')
        elif kind == 'lin':
            if len(hs) % 2 == 1:
                e, what = -d, '逆へ下がります'
            else:
                u = np.array([-d[1], d[0]])
                try:
                    P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
                except Exception:                           # noqa: BLE001
                    P = np.zeros((0, 2))
                def room(v):                                # その向きの側で、一番近い点までの距離
                    side = P[P @ v > 0] if len(P) else P
                    return float(np.hypot(side[:, 0], side[:, 1]).min()) if len(side) else 9.0
                e = u if room(u) >= room(-u) else -u
                what = '横へずれます'
            self.esc = {'t': t, 'd': e, 'v': UNSTICK_V, 'T': UNSTICK_T}
            self.log('流れ', f'動けません（{span:.1f} 秒、前 {d[0]:+.2f}・左 {d[1]:+.2f} の向きへ送っても {moved * 100:.1f} cm しか'
                     f'動いていない。タイヤの空回り）。{UNSTICK_T:.1f} 秒、{what}（{len(hs)} 回目）')
        else:
            self.esc = {'t': t, 'w': -d * UNSTICK_W, 'T': UNSTICK_T}
            self.log('流れ', f'回れません（{span:.1f} 秒、{math.degrees(moved):.1f}° しか回っていない。タイヤの空回り）。'
                     f'{UNSTICK_T:.1f} 秒、逆へ回ります（{len(hs)} 回目）')
        self.pose_hist.clear()
        if self.gp is not None and self.gp.st in ('measure', 'align', 'face') \
                and getattr(self.gp, 'slips', 0) < G_SLIP_FREE:
            # 手前で合わせる間の空回り (床のふくらみ): 隙間をやり直す回数に数えず、測るところから続ける
            # (2026-12-31 今回の走行: 合わせる間の空回りで回数を使い切り、隙間を何度もやめた)
            self.gp.slips = getattr(self.gp, 'slips', 0) + 1
            send_xy(nav, 0.0, 0.0)
            self.gp.start('measure', None)
        elif self.gp is not None:
            r = self.gp.fail('動けなくなった（タイヤの空回り）', True)
            if r is False:
                self.gp_forced = r

    def body_hit(self, t=None):
        """While Nav2 drives: a LiDAR point within BODY_MARGIN of the body stops Nav2, and the goal counts as
        failed (the caller then tries another direction or place). True when it stopped."""
        nav = self.nav
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            return False
        note_inner(self.nav, P, self.log, '車体のそばの物を調べる')
        P = outside_body(P)
        near = P[(np.abs(P[:, 0]) < BODY_HX + BODY_MARGIN) & (np.abs(P[:, 1]) < BODY_HY + BODY_MARGIN)] if len(P) else P
        if not len(near):
            return False
        q = near[np.argmin(np.hypot(near[:, 0], near[:, 1]))]
        nav.n2_cancel()
        nav.n2_state = 'failed'
        send_xy(nav, 0.0, 0.0)
        if t is not None:                                   # 何度も続くなら、その物から離れる (2026-12-31 今回の走行: G1 のそばで
            hs = [h for h in getattr(self, 'bh_t', []) if t - h < ESC_WIN] + [t]   # 1 秒に 5 回止まり、どこへも動けなかった)
            self.bh_t = hs
            if len(hs) >= ESC_HITS:
                self.bh_t = []
                self.esc = {'t': t, 'd': -q / max(1e-6, float(np.hypot(*q)))}
                self.log('流れ', f'車体のそばの物（前 {q[0] * 100:+.0f} cm・左 {q[1] * 100:+.0f} cm）から、反対へ離れます')
        self.log('流れ', f'Nav2 で走る間に、車体のそばに物があります（前 {q[0] * 100:+.0f} cm・左 {q[1] * 100:+.0f} cm）。'
                 f'止めて、ほかの道にします')
        return True

    def jump_wait(self, t):
        """Whether to stand still this step because the map position has just jumped (see POSE_JUMP). A gap being
        passed is measured again from the start (the ends were set from the old position)."""
        nav = self.nav
        p, pt = nav.pose[:2], getattr(self, 'jump_prev', None)
        self.jump_prev = (float(p[0]), float(p[1]), t)
        if t < getattr(self, 'jump_until', -1.0):
            return True
        if pt is None or t - pt[2] > 0.5 or (nav.n2_active() if hasattr(nav, 'n2_active') else False):
            return False                                    # Nav2 が走らせている間は、Nav2 が自分で位置を見る
        d = math.hypot(p[0] - pt[0], p[1] - pt[1])
        if d <= POSE_JUMP:
            return False
        self.jump_until = t + POSE_JUMP_HOLD
        self.log('流れ', f'地図での位置が 1 歩で {d * 100:.0f} cm 跳びました（いま {nav.tf_age if hasattr(nav, "tf_age") else 0:.1f} 秒前の位置）。'
                 f'{POSE_JUMP_HOLD:.1f} 秒止まって待ちます' + ('。隙間は測り直します' if self.gp is not None else ''))
        if self.gp is not None:
            self.gp.start('measure', None)
        return True

    def stale_wait(self, t):
        """Whether to stand still this step because the map position is old (see POSE_HOLD)."""
        nav = self.nav
        # 地図での位置が古い: 止まって待つ。ただし POSE_HOLD 秒まで (Codex のレビュー 2026-12-31: 位置が 2 秒止まってから
        # 15〜35 cm 跳び、その間に進んでぶつかった)。止まっていると SLAM は位置を新しくしない (5 cm 動くまでスキャンを
        # 使わない) ため、待ち続けると動けなくなる (2026-12-31 前回の走行: G1 の手前で 17 秒止まった)。待った後は、
        # 次に新しくなるまで止まらずに続ける (POSE_HOLD の間に跳びは出きる)
        # Nav2 が走らせている間は止めない: Nav2 は自分で位置を見る。止める指令は Nav2 を取り消し、着けないとされた
        # (2026-12-31 g37: 位置の古さが 0.5〜0.6 秒を行き来して止まるのを 65 秒くり返し、見に行く所へ 1 つも着けなかった)
        if nav.n2_active() if hasattr(nav, 'n2_active') else False:
            return False
        age = getattr(nav, 'tf_age', 0.0)
        if age <= POSE_STALE:                               # 新しい: POSE_FRESH 秒続けば、次に古くなったときにまた待つ
            if getattr(self, 'stale_on', False):
                fs = getattr(self, 'fresh_t', None)
                if fs is None:
                    self.fresh_t = t
                elif t - fs >= POSE_FRESH:
                    self.stale_on, self.stale_waived, self.fresh_t = False, False, None
                    self.lag_said = False
            return False
        self.fresh_t = None
        wt = getattr(self, 'stale_waived_t', None)
        if getattr(self, 'stale_waived', False) and age > POSE_LAG and wt is not None and t - wt >= POSE_MOVE:
            self.stale_waived, self.stale_on = False, False  # 動いても古いまま (POSE_LAG 秒より古い): また止まって待つ
            if not getattr(self, 'lag_said', False):
                self.lag_said = True
                self.log('流れ', f'地図での位置が {age:.1f} 秒前で、{POSE_LAG:.0f} 秒より古いままです。'
                         f'{POSE_MOVE:.1f} 秒動いては {POSE_HOLD:.0f} 秒止まって待つことを、新しくなるまでくり返します')
        if not getattr(self, 'stale_waived', False):
            if not getattr(self, 'stale_on', False):
                self.stale_on, self.stale_t = True, t
                self.log('流れ', f'地図での位置が {nav.tf_age:.1f} 秒前のままです。{POSE_HOLD:.0f} 秒まで止まって待ちます')
            if t - self.stale_t < POSE_HOLD:
                return True
            self.stale_waived, self.stale_waived_t = True, t
            if not getattr(self, 'lag_said', False):
                self.log('流れ', f'地図での位置が {POSE_HOLD:.0f} 秒待っても新しくなりません。止まらずに続けます')
        return False

    # ---- 出発点へ戻る -----------------------------------------------------------------
    def start_home(self, t, why):
        """Stop the task and go back to the start (through the gaps passed, if inside)."""
        nav = self.nav
        if self.homing:
            return
        self.homing, self.home_t0 = True, t
        self.home_sent, self.home_fails, self.fine_t = False, 0, None
        self.home_direct = None                             # 出発点へ、Nav2 を使わずにまっすぐ寄っている間
        if nav.n2_active():
            nav.n2_cancel()
        self.gp = None
        send_xy(nav, 0.0, 0.0)
        if self.passed:
            self.back0 = nav.pose[:2]
            self.go('leave', t, why + '。通ってきた隙間を戻ってから、出発点へ戻ります')
        else:
            self.go('home', t, why + '。出発点へ戻ります')

    def time_up(self, t):
        """The time limit passed: go home instead of stopping. True while still going home (within HOME_T)."""
        if self.home_done:
            return False
        if not self.homing:
            self.start_home(t, f'{self.nav.time_limit:.0f} 秒たっても終わらなかった')
            return True
        if self.st == 'leave':
            return t - self.home_t0 <= 2 * HOME_T           # 隙間を出る間 (戻る時間は、出てから数え直す)
        return t - self.home_t0 <= HOME_T

    def map_to_prog(self, qm):
        """A map point in this program's frame, through the robot pose in both."""
        nav = self.nav
        pm, pn = nav.n2_map_pose(), nav.pose
        dx, dy = qm[0] - pm[0], qm[1] - pm[1]
        c, s = math.cos(-pm[2]), math.sin(-pm[2])
        rx, ry = c * dx - s * dy, s * dx + c * dy
        c, s = math.cos(pn[2]), math.sin(pn[2])
        return pn[0] + c * rx - s * ry, pn[1] + s * rx + c * ry

    def home_err(self):
        """(forward, left, yaw) of the robot from the start, in the start's frame (SLAM map)."""
        x, y, th = self.nav.n2_map_pose()
        hx, hy, hth = self.home_map
        c, s = math.cos(hth), math.sin(hth)
        return c * (x - hx) + s * (y - hy), -s * (x - hx) + c * (y - hy), wrap(th - hth)

    def imu_check(self, a):
        """Log the turn since the start by the gyro (its turn rate added up, less the rate it showed while standing
        still before the start), beside the LiDAR's (the view at the start, the map), and warn when they differ by
        IMU_WARN or more: both LiDAR values can be wrong together (2027-01-01: the log said +0.3° and +0.4°, the owner
        saw the robot end facing 1 o'clock)."""
        m0 = getattr(self, 'imu0', None)
        r = self.nav.imu_turn(m0) if m0 is not None and hasattr(self.nav, 'imu_turn') else None
        if r is None:
            self.log('戻る', 'ジャイロを読めないため、LiDAR の向きと比べられません')
            return
        g, dt = wrap(r[0]), r[1]
        lid = [(n, v) for n, v in (('景色', getattr(self, 'scan_th', None)), ('地図', a)) if v is not None]
        bias = m0.get('bias')
        how = (f'止まっていたときの回る速さ {math.degrees(bias):+.3f}°/秒 を引いた' if bias is not None
               else f'出発する前に止まっていた間を測れず、ずれを引いていない（{m0.get("n")} 個・{m0.get("span", 0):.1f} 秒、'
                    f'ばらつき {math.degrees(m0["sd"]) if m0.get("sd") is not None else float("nan"):.2f}°/秒）')
        self.log('戻る', f'■ ジャイロで見た、出発したときからの向きの変化: {math.degrees(g):+.1f}°（{dt:.0f} 秒、{how}。'
                 + '・'.join(f'{n} {math.degrees(v):+.1f}°' for n, v in lid) + '）')
        st = self.nav.imu_stats(m0) if hasattr(self.nav, 'imu_stats') else None
        if st is not None:
            self.log('戻る', f'ジャイロの受け取り: {st["n"]} 回（{st["hz"]:.1f} 回/秒）、最も長い間 {st["gap"]:.2f} 秒、'
                     f'足し上げなかった間 {st["lost"]:.1f} 秒')
        if lid and abs(wrap(g - lid[0][1])) >= IMU_WARN:
            self.log('戻る', f'[注意] ジャイロと LiDAR（{lid[0][0]}）の向きが {math.degrees(abs(wrap(g - lid[0][1]))):.0f}° '
                     f'違います。どちらかが誤っています（ジャイロは時間とともに少しずつずれる）')

    def end_home(self, t, why=''):
        send_xy(self.nav, 0.0, 0.0)
        self.home_done = True
        try:
            f, l, a = self.home_err()
            self.log('戻る', f'■ 出発点からのずれ: 前 {f * 100:+.1f} cm・左 {l * 100:+.1f} cm、向き {math.degrees(a):+.1f}°'
                     + (f'（{why}）' if why else '') + f'。戻るのに {t - self.home_t0:.1f} 秒')
        except Exception:                                   # noqa: BLE001
            a = None
            self.log('戻る', '出発点からのずれを測れません（地図の位置を読めない）')
        self.imu_check(a)
        if self.nav.current() is None:
            self.nav.finish()

    def home_go_direct(self, t, f, l):
        """Drive straight to the start (f ahead, l left, robot frame): forward if it is ahead, backwards if it is
        behind (HOME: the way the robot backs along a route), else turn first. True while doing so; False (and
        home_direct dropped) when blocked or late, so the usual Nav2 way takes over. (Owner 2027-01-02.)"""
        nav, D = self.nav, self.home_direct
        d = math.hypot(f, l)

        def stop(why):
            send_xy(nav, 0.0, 0.0)
            self.home_direct = None
            self.log('戻る', f'まっすぐ寄るのをやめます（{why}）。Nav2 で戻ります')
            return False
        if t - D['t'] > D['T']:
            return stop(f'{D["T"]:.0f} 秒で着かない')
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            P = np.zeros((0, 2))
        ang = math.atan2(l, f)
        v = max(LIN_MIN, min(WALK_V, 0.8 * d))
        if abs(ang) <= TB_TURN:
            if len(P) and move_blocked(P, 0.0):
                return stop('前に物がある')
            send_xy(nav, v, 1.5 * ang)
            return True
        if abs(ang) >= math.pi - 0.6:
            if len(P) and move_blocked(P, math.pi):
                return stop('後ろに物がある')
            send_xy(nav, -v, 1.5 * wrap(ang - math.pi))
            return True
        if turn_sweep_hits(nav, ang):
            return stop('回ると車体の角が物に当たる')
        send_xy(nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.6, 1.2 * abs(ang))), ang))
        return True

    def s_home(self, t, k):
        nav = self.nav
        if t - self.home_t0 > HOME_T:
            return self.end_home(t, f'{HOME_T:.0f} 秒で戻りきれなかった')
        try:
            f, l, a = self.home_err()
        except Exception:                                   # noqa: BLE001
            send_xy(nav, 0.0, 0.0)
            return
        hb = getattr(self, 'home_back_t', None)
        if self.fine_t is None and hb is not None:          # 頼み直す前に、後ろが空いていれば 1.5 秒下がる
            if t - hb < 1.5 and not self.M.nav_base.rear_blocked(nav):
                send_xy(nav, -0.05, 0.0)
                return
            self.home_back_t = None
            send_xy(nav, 0.0, 0.0)
        if self.fine_t is None:                             # Nav2 で出発点の近くへ
            if math.hypot(f, l) <= 0.08:
                if nav.n2_active():
                    nav.n2_cancel()
                self.fine_t, self.fine_ok_yaw = t, False
                self.t_prog, self.last_err, self.bx, self.by = t, (9.0, 9.0), 0.0, 0.0
                return
            # 通ってきた道の寄り道を省いた一本道で戻る (所有者 2026-12-31: 戻りで、スゴイ無駄な動きをして、結局戻れなかった。
            # 前回の走行: Nav2 と、地図から見つけた幅 0.01〜0.04 m の隙間を 150 秒試した)
            HR = getattr(self, 'HR', None)
            if HR is None and not self.home_sent and not getattr(self, 'home_route_tried', False) \
                    and getattr(self, 'home_route_n', 0) < 4:
                self.home_route_tried = True
                self.home_route_n = getattr(self, 'home_route_n', 0) + 1
                s0 = self.map_to_prog(self.home_map[:2])
                rt, gx0 = self.plan_route(s0, HOME_ROUTE_REACH, home=True)   # 出発点のすぐそばまでたどる
                if rt is not None:
                    L = float(sum(np.hypot(*(rt[i + 1] - rt[i])) for i in range(len(rt) - 1)))
                    HR = self.HR = {'route': rt, 'rj': 0, 'route_t': t, 'route_T': ROUTE_T0 + 2.0 * L / WALK_V,
                                    'rgap': gx0, 'failed': set()}
                    self.home_gap_checked = True            # 地図から隙間を探さない (通ってきた隙間を使う)
                    self.log('戻る', f'通ってきた道の寄り道を省いた一本道 {L:.2f} m（{len(rt) - 1} 本の直線）で戻ります'
                             + (f'。途中で、前に通った隙間 {nav.w(tuple(HR["rgap"][1]["C"]))} を通る' if HR['rgap'] else ''))
                else:
                    self.log('戻る', f'通ってきた道で戻れません（{getattr(self, "route_why", None) or "理由は不明"}）')
                    s0 = self.map_to_prog(self.home_map[:2])
                    x0, y0, _ = nav.pose
                    if (math.hypot(f, l) <= HOME_DIRECT and self.seg_clear((x0, y0), s0)
                            and nav.line_clear(s0, half=BODY_HY + 0.01)):
                        self.home_direct = {'t': t, 'T': 4.0 + 2.0 * math.hypot(f, l) / WALK_V}
                        self.log('戻る', f'出発点は {math.hypot(f, l) * 100:.0f} cm 先で、間に物がないため、Nav2 を使わずにまっすぐ寄ります')
            if HR is not None and HR.get('route') is not None:
                return self.follow_route(t, None, self.map_to_prog(self.home_map[:2]), HR, home=True)
            if getattr(self, 'home_direct', None) is not None and not self.home_sent:
                if self.home_go_direct(t, f, l):
                    return
            if not self.home_sent and not getattr(self, 'home_gap_checked', False):
                # 出発点との間に狭い隙間があれば、Nav2 には任せずに自分で通る (2026-12-31 今回の走行: G1 側から出発点へ、
                # Nav2 は隙間で「進めない」を 5 回くり返し、前 -56 cm・左 +40 cm で止まった)
                self.home_gap_checked = True
                gp = self.find_gap(self.map_to_prog(self.home_map[:2]), t, '出発点')
                if gp is not None:
                    self.gp, self.gap_back = gp, 'home'
                    self.go('gap', t, '出発点との間に狭い隙間がある')
                    return
            if not self.home_sent:
                hx, hy, hth = self.home_map
                p = self.map_to_prog((hx, hy))
                q = self.map_to_prog((hx + math.cos(hth), hy + math.sin(hth)))
                if nav.n2_send(p, face=q):
                    self.home_sent, self.n2_prog = True, None
                    self.log('戻る', f'出発点へ Nav2 で戻ります（いま 前 {f * 100:+.0f} cm・左 {l * 100:+.0f} cm）')
                return
            if nav.n2_state == 'done':
                if math.hypot(f, l) <= 0.25:
                    self.fine_t, self.fine_ok_yaw = t, False
                    self.t_prog, self.last_err, self.bx, self.by = t, (9.0, 9.0), 0.0, 0.0
                else:
                    self.home_sent = False
                return
            if nav.n2_state == 'failed' or self.stalled(t):
                if nav.n2_active():
                    nav.n2_cancel()
                if t - getattr(self, 'home_fail_t', -9.0) < HOME_FAIL_GAP:
                    # 続けて断られた: 数えず、下がってから頼み直す (2026-12-31 今回の走行: G3 の棒のすぐ前から戻り始め、
                    # 車体のそばの棒で Nav2 が走り出すたびに止まり、5 回を 1.5 秒で使い切って戻れなかった)
                    self.home_back_t, self.home_sent = t, False
                    self.away_from_near(t)
                    return
                self.home_fail_t = t
                self.home_fails += 1
                if math.hypot(f, l) <= 0.30 and self.home_fails >= 2:   # 近くまで来ている: 自分で合わせる
                    self.fine_t, self.fine_ok_yaw = t, False
                    self.t_prog, self.last_err, self.bx, self.by = t, (9.0, 9.0), 0.0, 0.0
                    self.log('戻る', 'Nav2 では出発点へ着けないため、ここから自分で合わせます')
                    return
                if self.home_fails >= HOME_N2_TRIES:
                    if math.hypot(f, l) <= HOME_SCAN_R and getattr(self, 'start_scan', None) is not None:
                        self.fine_t = t                     # 出発点の景色が見える所: 景色に合わせて戻る
                        self.log('戻る', 'Nav2 では出発点へ着けないため、出発点で見た景色に合わせて戻ります')
                        return self.to_scan(t, f, l, a)
                    return self.end_home(t, 'Nav2 で出発点へ着けなかった')
                gp = (None if getattr(self, 'HR', None) is not None     # 通ってきた道を使ったら、地図からは探さない
                      else self.find_gap(self.map_to_prog(self.home_map[:2]), t, '出発点'))   # 近づいた所で隙間が見つかることがある
                if gp is not None:
                    self.home_sent = False
                    self.gp, self.gap_back = gp, 'home'
                    self.go('gap', t, '出発点との間に狭い隙間がある')
                    return
                if getattr(self, 'HR', None) is not None and getattr(self, 'home_route_n', 0) < 4:
                    self.HR, self.home_route_tried, self.home_sent = None, False, False   # ここから道を引き直す
                    self.log('戻る', 'Nav2 で着けないため、いる所から、通ってきた道を引き直します')
                    return
                if self.away_from_near(t):                  # 近い物から離れてから頼み直す (2026-12-31 今回の走行: 壁際で
                    self.home_sent = False                  # Nav2 が「いる所が通れない所の中」と 5 回断った)
                    return
                if self.home_fails >= 2:                    # 少し下がってから頼み直す (2026-12-31: 2 回で
                    self.home_back_t = t                    # あきらめ、出発点から 49 cm・向き 149° のまま止まった)
                self.home_sent = False
            return
        if getattr(self, 'sh', None) is not None:           # 出発点で見た景色に合わせる
            r = self.sh.step(t)
            if r is None:
                return
            x, y, th = self.sh.est if self.sh.est is not None else self.sh.best   # 止まったときの値 (2027-01-01: 合わせきれないとき一番よく
            self.scan_th = th                               # 合った値を出し、実物とのずれに気づけなかった)
            b = self.sh.best
            self.log('戻る', f'■ 出発点で見た景色からのずれ: 前 {x * 100:+.1f} cm・左 {y * 100:+.1f} cm、'
                     f'向き {math.degrees(th):+.1f}°' + ('' if r else '（合わせきれなかった' + (
                         f'。一番よく合ったのは 前 {b[0] * 100:+.1f} cm・左 {b[1] * 100:+.1f} cm、向き {math.degrees(b[2]):+.1f}°'
                         if b is not None else '') + '）'))
            self.sh = None
            ff, ll, _ = self.home_err()
            n = getattr(self, 'home_rescan', 0)
            if not r and math.hypot(ff, ll) > HOME_RESCAN_D and n < HOME_RESCAN_N and t - self.home_t0 < HOME_T - 30.0:
                # 景色が合わず、まだ遠い: あきらめずに Nav2 で近づき直してから合わせ直す (2026-12-31 今回の走行: 出発点から
                # 27・33 cm で合わせ始めて合わず、そのまま止まった)
                self.home_rescan = n + 1
                self.fine_t, self.home_sent, self.home_fails = None, False, 0
                self.log('戻る', f'出発点から {math.hypot(ff, ll) * 100:.0f} cm 離れているため、Nav2 で近づき直してから、'
                         f'景色に合わせ直します（{n + 1}/{HOME_RESCAN_N} 回目）')
                return
            return self.end_home(t)
        # 自分で合わせる: 先に向き、向きを保ったまま前後と横で
        if t - self.fine_t > HOME_FINE_T:
            return self.to_scan(t, f, l, a, f'{HOME_FINE_T:.0f} 秒で合わせきれなかった')
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            send_xy(nav, 0.0, 0.0)
            return
        tol = HOME_TOL if t - self.fine_t < 10.0 else HOME_TOL + 0.01
        if abs(a) > (2 * G_YAW if self.fine_ok_yaw else G_YAW):
            self.fine_ok_yaw = False
            if len(P) and np.hypot(P[:, 0], P[:, 1]).min() < G_FRONT:
                return self.end_home(t, 'まわりの物が近く、回れない')
            turn_to(self, nav, -a, t, G_YAW)                       # 行き過ぎないよう、近ければ短く回って止まり、測り直す
            return
        self.fine_ok_yaw = True
        fwd, lft = -f, -l                                   # 出発点の向きで見た、出発点までの前後・左右 (向きはほぼ同じ)
        if abs(fwd) <= tol and abs(lft) <= tol:
            if abs(a) <= G_YAW:
                return self.to_scan(t, f, l, a)
            return
        if t - self.t_prog > 2.0:
            self.bx = min(0.03, self.bx + 0.01) if abs(fwd) > 0.01 and abs(fwd) > self.last_err[0] - 0.005 else 0.0
            self.by = min(0.03, self.by + 0.01) if abs(lft) > 0.01 and abs(lft) > self.last_err[1] - 0.005 else 0.0
            self.t_prog, self.last_err = t, (abs(fwd), abs(lft))
        vx = 0.0 if abs(fwd) <= 0.005 else math.copysign(max(0.02 + self.bx, min(0.04 + self.bx, 0.6 * abs(fwd))), fwd)
        vy = 0.0 if abs(lft) <= 0.005 else math.copysign(max(0.02 + self.by, min(0.03 + self.by, 0.6 * abs(lft))), lft)
        if vx and len(P):
            zone = P[(np.sign(P[:, 0]) == np.sign(fwd)) & (np.abs(P[:, 1]) < G_SIDE)]
            if len(zone) and np.abs(zone[:, 0]).min() < G_FRONT:
                return self.end_home(t, '合わせる途中に物が近い')
        if vy and len(P):
            zone = P[(np.sign(P[:, 1]) == np.sign(lft)) & (np.abs(P[:, 0]) < G_BODY_X)]
            if len(zone) and np.abs(zone[:, 1]).min() < G_SIDE_XY:
                return self.end_home(t, '合わせる途中に横の物が近い')
        send_xy(nav, vx, -1.0 * a, vy)

    def to_scan(self, t, f, l, a, why=''):
        """After lining up on the map: line up on the view saved at the start, if there is one."""
        send_xy(self.nav, 0.0, 0.0)
        Q = getattr(self, 'start_scan', None)
        if Q is None:
            return self.end_home(t, why)
        self.log('戻る', '出発点で見た景色に合わせます（位置 1 cm・向き 0.5° まで）')
        self.sh = ScanHome(self.nav, Q, (f, l, a), self.log)
        self.home_t0 = max(self.home_t0, t - HOME_T + SCAN_T + 5.0)   # 合わせる時間を残す
        return None

    def s_look(self, t, k):
        nav = self.nav
        if not hasattr(self, 'look_yaw'):
            self.look_yaw, self.look_turned = nav.pose[2], 0.0
            self.log('流れ', '始めに、その場で 1 回りして、まわりを見ます')
        yaw = nav.pose[2]
        self.look_turned += abs(wrap(yaw - self.look_yaw))
        self.look_yaw = yaw
        try:
            near = min((math.hypot(px, py) for px, py in nav.scan_points()), default=9.0)
        except Exception:                                   # noqa: BLE001
            near = 0.0
        if self.look_turned >= 2 * math.pi or t - self.t_st > LOOK_T or near < G_FRONT:
            send_xy(nav, 0.0, 0.0)
            self.t_explore = t
            self.go('explore', t, '回り終えた' if self.look_turned >= 2 * math.pi else 'まわりが近いか時間切れ')
            return
        hold = getattr(self, 'look_hold', None)
        if hold is not None:                                # 止まって見る (回っている間はカメラで色を数えない)
            send_xy(nav, 0.0, 0.0)
            if t - hold < LOOK_HOLD:
                return
            self.look_hold, self.look_mark = None, self.look_turned
        if self.look_turned - getattr(self, 'look_mark', 0.0) >= LOOK_STEP:
            self.look_hold = t
            send_xy(nav, 0.0, 0.0)
            return
        send_xy(nav, 0.0, LOOK_W)

    def side_look(self, t, k):
        """While searching for G{k}: the best candidate of a later goal that is not sure yet (below FLOW_SURE), with a
        clear view and SIDE_RANGE away, is faced and watched still for up to SIDE_T s, so that its sightings add up now
        and it is ready when its turn comes. True while doing so."""
        nav, M = self.nav, self.M
        S = getattr(self, 'side', None)
        x, y, yaw = nav.pose
        if S is not None:
            c, k2 = S['c'], S['k']
            e = wrap(math.atan2(c.y - y, c.x - x) - yaw)
            if abs(e) < 0.08 and S.get('tf') is None:
                S['tf'] = t
            f = nav.conf(c, k2) if nav.conf_on() else 0.0
            if (c not in nav.cands3 or f >= FLOW_SURE or (S.get('tf') is not None and t - S['tf'] > SIDE_T)
                    or t - S['t'] > SIDE_T + max(3.0, S.get('e0', 0.0) / GLANCE_TURN_RATE + 1.0)):
                # 向き終えるまでの上限は、回る角度に合わせて延ばす (2027-01-02 水平展開: 色を測るために向くときと同じく、
                # 毎秒約 16° でしか回れず、3 秒では約 50° しか向けなかった)
                self.log('流れ', f'G{k2} の候補 {nav.w((c.x, c.y))} を見ました: 確度 {S["f0"]:.0%} → {f:.0%}'
                         f'（{k2} 本に {S["n0"]} → {c.n.get(k2, 0)} 回）')
                self.side = None
                send_xy(nav, 0.0, 0.0)
                return False
            send_xy(nav, 0.0, 0.0 if abs(e) < 0.08 else math.copysign(max(G_TURN_MIN, min(0.4, 1.2 * abs(e))), e))
            return True
        if not nav.conf_on() or base_block(nav) is not None or turn_blocked(nav):
            return False
        if not hasattr(self, 'side_done'):
            self.side_done = {}
        later = [kk for kk in M.GOALS[nav.stage + 1:] if kk not in nav.touched]
        for k2 in later:
            cs = sorted(nav.cands3, key=lambda c: -nav.conf(c, k2))[:1]
            for c in cs:
                f = nav.conf(c, k2)
                d = math.hypot(c.x - x, c.y - y)
                if (f < FLOW_SURE and c.n.get(k2, 0) > 0 and SIDE_RANGE[0] <= d <= SIDE_RANGE[1]
                        and t - self.side_done.get(id(c), -1e9) > SIDE_AGAIN and self.sight_ok((x, y), (c.x, c.y))):
                    if nav.n2_active():
                        return False                        # Nav2 の移動は取り消さない (所有者 2027-01-02。色を測るときと同じ)
                    self.view = None
                    self.side_done[id(c)] = t
                    self.side = {'c': c, 'k': k2, 't': t, 'f0': f, 'n0': c.n.get(k2, 0),
                                 'e0': abs(wrap(math.atan2(c.y - y, c.x - x) - yaw))}
                    self.log('流れ', f'後の G{k2} の候補 {nav.w((c.x, c.y))}（{d:.2f} m、確度 {f:.0%}）が見えるため、'
                             f'向いて {SIDE_T:.0f} 秒まで見て、確度を稼ぎます')
                    return True
        return False

    def better_than(self, tc, k):
        """A candidate for G{k} other than tc (the one being headed for) that is sure (SWITCH_CONF, seen FALL_N times,
        colour fit for a white goal) and SWITCH_MARGIN more likely than tc, or None."""
        nav = self.nav
        if not nav.conf_on():
            return None
        f0 = nav.conf(tc, k) if tc in nav.cands3 else 0.0
        best = None
        for c in nav.cands3:
            if c is tc or c.n.get(k, 0) < FALL_N:
                continue
            f = nav.conf(c, k)
            if f < SWITCH_CONF or f < f0 + SWITCH_MARGIN:
                continue
            if self.M.markers.GOAL_COLORS.get(k) != 'black' and nav.cam_on and nav.color_state(c, k) != 'ok':
                continue
            if best is None or f > nav.conf(best, k):
                best = c
        return best

    def low_at_touch(self, c, k):
        """True if the candidate c about to be touched as G{k} is below FLOW_SURE, has dropped by TOUCH_DROP or more
        from the highest confidence it had (with the confidence on), and another candidate for G{k} is now as high. A candidate decided by a rule that does not need
        FLOW_SURE (seen as k poles far more often than any other) is touched at the confidence it was decided at
        (2026-12-31 g38: G2 seen as 2 poles 1413 times was decided, then not touched at 42%, and time ran out)."""
        nav = self.nav
        if c is None or not getattr(nav, 'conf_on', lambda: False)():
            return False
        f = nav.conf(c, k)
        if f >= FLOW_SURE:
            return False
        pk = max(getattr(self, 'peak', {}).get((k, id(c)), 0.0), f)
        if pk - f < TOUCH_DROP:
            return False
        # 下がっても、ほかの候補がこの確度以上でなければタッチする (所有者 2027-01-02。前回の走行: G2 が 70% に下がったが
        # 一番高いままで、選び直して別の候補へ行き、約 70 秒を失った)
        rej = getattr(nav, 'rejected', set())
        return any(o is not c and o.n.get(k, 0) and id(o) not in rej and nav.conf(o, k) >= f
                   for o in getattr(nav, 'cands3', ()))

    def fall_ok(self, c, k):
        """After EXPLORE_T: may the robot head for the best candidate c for G{k} though it is not decided? Only if seen
        as k poles FALL_N times or more and, for a white goal, measured close to white (FALL_COLOR)."""
        q = self.nav.color_score(c, k)
        return c.n.get(k, 0) >= FALL_N and (self.M.markers.GOAL_COLORS.get(k) == 'black' or (q is not None and q >= FALL_COLOR))

    def s_explore(self, t, k):
        nav = self.nav
        if getattr(self, 'gl', None) is not None and self.glance(t, k):
            return                                          # 色を測っている途中: 測り終えてから決める
        if self.side_look(t, k):
            return                                          # 後のゴールの候補を、ついでに見ている
        c = self.decided(k)
        if c is None and t - self.t_explore > EXPLORE_T and nav.by_kind.get(k) is not None:
            if nav.color_score(nav.by_kind[k], k) is None and self.glance(t, k, only=nav.by_kind[k]):
                return                                      # 色を測っていない: 決める前に向いて見る (2026-12-31: 色を測らずに
                                                            # 黒いダミーを G1 に決め、寄れずに時間切れ)
            c = nav.by_kind.get(k)
            q = nav.color_score(c, k)
            if self.fall_ok(c, k):
                self.log('流れ', f'{EXPLORE_T:.0f} 秒探したため、いま一番の G{k} の候補 {nav.w((c.x, c.y))} へ向かいます')
            else:
                if not getattr(self, 'fall_said', None) == id(c):
                    self.fall_said = id(c)
                    self.log('流れ', f'{EXPLORE_T:.0f} 秒探しましたが、一番の G{k} の候補 {nav.w((c.x, c.y))} は確かでない'
                             f'（{k} 本に {c.n.get(k, 0)} 回、色の近さ {"-" if q is None else f"{q:.2f}"}）ため、探し続けます')
                c = None
        if c is None and self.glance(t, k):
            return
        if c is not None:
            if nav.n2_active():
                nav.n2_cancel()
            self.view = None
            self.tgt_c, self.tgt_k = c, k
            if not hasattr(self, 'seen_from'):
                self.seen_from = {}
            self.seen_from.setdefault(k, (float(nav.pose[0]), float(nav.pose[1])))
            c.confirmed = True                              # 確定したゴールは、壁の判定をしない (所有者 2027-01-02)
            self.go('approach', t, f'G{k} を {nav.w((c.x, c.y))} に決めた')
            return
        if t - nav.stage_t > self.M.GIVE_UP:
            nav.skip(k, f'{self.M.GIVE_UP:.0f} 秒探しても見つからなかった')
            self.go('explore', t)
            return
        x, y, _ = nav.pose
        if self.view is not None:
            p = self.view
            if nav.n2_state == 'done' or math.hypot(p[0] - x, p[1] - y) <= 0.10:
                self.view = None
                return
            if nav.n2_state == 'failed' or self.stalled(t):
                if nav.n2_active():
                    nav.n2_cancel()
                self.view = None
                gp = self.find_gap(p, t)                    # 隙間の向こうの所: 隙間を通ってから見る
                if gp is not None:
                    self.gp, self.gap_back = gp, 'explore'
                    self.go('gap', t, f'見に行く所 {nav.w(p)} との間に狭い隙間がある')
                    return
                nav.failed.append(p)
                self.n2_fail_zone.append((p, t))
                self.log('流れ', f'見に行く所 {nav.w(p)} へ着けません。ほかの所にします'
                         f'（{ZONE_R * 100:.0f} cm 以内の見に行く所も、{ZONE_T:.0f} 秒は Nav2 に頼まず、後回しにします）')
            return
        v = self.view_for(k)                                # 色を測りたい候補が壁の向こう: 見通しのある所へ行く
        if v is not None and nav.n2_send(v[0]):
            c, p = v[1], v[0]
            self.view, self.n2_prog = p, None
            self.view_tries[id(c)] = self.view_tries.get(id(c), 0) + 1
            self.view_c = c                                 # 着いたら、見る時間の上限によらず、この候補を向いて見る
            self.log('流れ', f'候補 {nav.w((c.x, c.y))} は、ここから壁にさえぎられて見えません。見通しのある所 {nav.w(p)}'
                     f'（候補から {math.hypot(p[0] - c.x, p[1] - c.y):.2f} m）へ、Nav2 で行ってから色を測ります'
                     f'（{self.view_tries[id(c)]}/{VIEW_TRIES} 回目）')
            return
        p = nav.pick_frontier()
        if p is None:
            if self.zone_skipped:
                self.zone_reset('ほかに見に行く所がない')
                return
            send_xy(nav, 0.0, LOOK_W)                       # 見に行く所がない: その場で回って見る
            return
        z = next((zp for zp, zt in self.n2_fail_zone if t - zt < ZONE_T and math.hypot(p[0] - zp[0], p[1] - zp[1]) < ZONE_R), None)
        if z is not None:                                   # Nav2 で着けなかった所の近く: Nav2 に頼まず、隙間を探すか後回し
            gp = self.known_gap(p, t, f'見に行く所 {nav.w(p)}') or self.find_gap(p, t, f'見に行く所 {nav.w(p)}')
            if gp is not None:
                self.gp, self.gap_back = gp, 'explore'
                self.go('gap', t, f'見に行く所 {nav.w(p)} との間に狭い隙間がある')
                return
            nav.failed.append(p)
            self.zone_skipped.append(p)
            nav.frontier = None                             # 見に行く所を選び直させる
            self.log('流れ', f'見に行く所 {nav.w(p)} は、Nav2 で着けなかった所 {nav.w(z)} の近くです。Nav2 には頼まず、後回しにします')
            return
        if not self.sight_ok((x, y), p):                    # 壁の向こうの見に行く所: 先に隙間を探して自分で通る (2026-12-31
            gp = self.known_gap(p, t, f'見に行く所 {nav.w(p)}') or self.find_gap(p, t, f'見に行く所 {nav.w(p)}')
            if gp is not None:                              # 今回の走行: G1 の袋の中へ Nav2 で 3 回向かって着けず、70 秒使った)
                self.gp, self.gap_back = gp, 'explore'
                self.go('gap', t, f'見に行く所 {nav.w(p)} との間に狭い隙間がある')
                return
        if nav.n2_send(p):
            self.view, self.n2_prog = p, None
            self.log('流れ', f'見に行く所 {nav.w(p)} へ、Nav2 で行きます')

    def zone_reset(self, why):
        """Forget the places Nav2 could not reach, and give back the look places put off near them (after passing a gap
        the far side can be reached; with no other place left, try them again)."""
        if not self.n2_fail_zone and not self.zone_skipped:
            return
        back = [p for p in self.zone_skipped if any(f is p for f in self.nav.failed)]
        self.nav.failed[:] = [f for f in self.nav.failed if not any(f is p for p in back)]
        if back:
            self.log('流れ', f'{why}ため、後回しにした見に行く所 {len(back)} 個を、また使います')
        self.n2_fail_zone, self.zone_skipped = [], []

    def blocked(self, p):
        """Whether the grid map has a wall cell at p (outside the map counts as a wall)."""
        G = self.M.gridmap
        cc = G.GridNavigator.cell(p)
        return not (0 <= cc[0] < G.N and 0 <= cc[1] < G.N) or self.nav.score[cc] >= G.OCC_TH

    def sight_ok(self, p, q):
        """Whether the grid map has no wall between p (the robot) and q (a candidate), leaving out SIGHT_NEAR at p and
        SIGHT_FAR at q. (2026-12-31 owner: measure the colour from a place with a clear view. The paper walls, 255 mm,
        are taller than the LiDAR and the camera, so a candidate behind one cannot be seen.)"""
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        step = self.M.gridmap.RES / 2
        s = SIGHT_NEAR
        while s < d - SIGHT_FAR:
            f = s / d
            if self.blocked((p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f)):
                return False
            s += step
        return True

    def view_for(self, k):
        """(place, candidate): for a white goal, the most likely candidates (as glance) whose colour is not measured and
        that the robot cannot see from here: the nearest place VIEW_R from the candidate, VIEW_CLEAR from the walls,
        with a clear view of it and not tried before. None if there is none."""
        nav, M = self.nav, self.M
        if not nav.cam_on or M.markers.GOAL_COLORS.get(k) == 'black':
            return None
        if not hasattr(self, 'view_tries'):
            self.view_tries, self.view_failed = {}, []
        x, y, _ = nav.pose
        cs = sorted(nav.cands3, key=lambda c: -(nav.conf(c, k) if nav.conf_on() else 0.0))[:GLANCE_N]
        cs = [c for c in cs if (not nav.conf_on() or nav.conf(c, k) >= GLANCE_CONF) and nav.color_score(c, k) is None
              and self.view_tries.get(id(c), 0) < VIEW_TRIES and math.hypot(c.x - x, c.y - y) <= VIEW_MAX_D
              and c.n.get(k, 0) >= VIEW_MIN_N and not self.sight_ok((x, y), (c.x, c.y))]
        res = self.M.gridmap.RES
        ring = [(dx, dy) for dx in np.arange(-VIEW_CLEAR, VIEW_CLEAR + 1e-9, res)
                for dy in np.arange(-VIEW_CLEAR, VIEW_CLEAR + 1e-9, res) if math.hypot(dx, dy) <= VIEW_CLEAR]
        for c in cs:
            best = None
            for r in VIEW_R:
                for i in range(VIEW_N):
                    a = 2 * math.pi * i / VIEW_N
                    p = (c.x + r * math.cos(a), c.y + r * math.sin(a))
                    if any(math.hypot(p[0] - f[0], p[1] - f[1]) < 0.10 for f in self.view_failed + list(nav.failed)):
                        continue
                    if any(self.blocked((p[0] + dx, p[1] + dy)) for dx, dy in ring):
                        continue
                    if not self.sight_ok(p, (c.x, c.y)):
                        continue
                    dd = math.hypot(p[0] - x, p[1] - y)
                    if best is None or dd < best[0]:
                        best = (dd, p)
            if best is not None:
                return best[1], c
        return None

    def glance(self, t, k, only=None):
        """While searching: face a candidate for G{k} whose colour is not measured yet (the GLANCE_N most likely ones,
        GLANCE_RANGE from the camera) and hold still until the colour is measured, at most GLANCE_T s. True while
        doing so. (2026-12-31 G1 run: the colour of no candidate was measured in 90 s, so none could be decided.)"""
        nav, M = self.nav, self.M
        if not nav.cam_on or M.markers.GOAL_COLORS.get(k) == 'black':
            return False
        x, y, yaw = nav.pose
        G = getattr(self, 'gl', None)
        if G is not None:
            if not hasattr(self, 'glanced'):
                self.glanced, self.glance_used = {}, {}
            if not hasattr(self, 'glance_retry'):
                self.glance_retry = {}
            c = G['c']
            e = wrap(math.atan2(c.y - y, c.x - x) - yaw)
            if abs(e) < 0.08 and G.get('tf') is None:
                G['tf'] = t                                 # 向き終えた: ここから GLANCE_T 待つ
            turn_T = max(GLANCE_TURN_T, G.get('e0', 0.0) / GLANCE_TURN_RATE + 1.0)
            late = (G.get('tf') is not None and t - G['tf'] > GLANCE_T) or t - G['t'] > GLANCE_T + turn_T
            if nav.color_score(c, k) is not None or late or c not in nav.cands3:
                ok = nav.color_score(c, k) is not None
                # 向き終える前の時間切れは「測れなかった」と数えず、すぐ測り直す (所有者 2027-01-02)
                retry = (not ok and c in nav.cands3 and G.get('tf') is None
                         and self.glance_retry.get(id(c), 0) < GLANCE_RETRY)
                self.log('流れ', f'候補 {nav.w((c.x, c.y))} の色: ' + ('測れました' if ok else
                         '向き終える前に時間切れです。すぐ測り直します' if retry else '測れませんでした'))
                self.gl = None
                if getattr(self, 'view_c', None) is c:
                    self.view_c = None
                if retry:
                    self.glance_retry[id(c)] = self.glance_retry.get(id(c), 0) + 1
                else:
                    self.glance_retry.pop(id(c), None)
                    self.glanced[id(c)] = t
                self.glance_used[k] = self.glance_used.get(k, 0.0) + (t - G['t'])
                return False
            # 回る速さに下限: 前は向きのずれが小さいと遅すぎてタイヤが回らず、向き終えないまま 13 秒の打ち切りを
            # 待っていた (2026-12-31 今回の走行: 色を測る 6 回で、1 回 7〜13 秒)
            send_xy(nav, 0.0, 0.0 if abs(e) < 0.08 else math.copysign(max(G_TURN_MIN, min(0.4, 1.2 * abs(e))), e))
            return True
        if not hasattr(self, 'glanced'):
            self.glanced, self.glance_used = {}, {}
        if not hasattr(self, 'glance_retry'):
            self.glance_retry = {}
        vc = getattr(self, 'view_c', None)
        if only is None and vc is not None and vc in nav.cands3 and nav.color_score(vc, k) is None and self.view is None:
            only = vc                                       # 見通しのある所へ来た: その候補を見る
        if only is not None:                                # 90 秒の後: 一番の候補そのものは、見る時間の上限によらず見る
            cs = [only]                                     # (2026-12-31 今回の走行: 本物の G1 が 1 本に 486 回見えていたが、
        else:                                               # 色を測っておらず、120 秒ほかを探した)
            if self.glance_used.get(k, 0.0) >= GLANCE_BUDGET:
                return False
            cs = sorted(nav.cands3, key=lambda c: -(nav.conf(c, k) if nav.conf_on() else 0.0))[:GLANCE_N]
            cs = [c for c in cs if not nav.conf_on() or nav.conf(c, k) >= GLANCE_CONF]
        if base_block(nav) is not None or turn_blocked(nav):   # 回ると車体の角がゴールの土台や物に当たる: 向いて見ない
            return False
        if nav.n2_active():
            # Nav2 で見に行く所へ向かっている間は、色を測るために止めない。着いてから測る (所有者 2027-01-02: 前回の走行で、
            # G1 の側へ向かい始めた Nav2 を、色を測る向きで取り消し、出発点のまわりで 125 秒過ごした)
            return False
        for c in cs:
            d = math.hypot(c.x - x, c.y - y)
            if (nav.color_score(c, k) is None and GLANCE_RANGE[0] <= d <= GLANCE_RANGE[1]
                    and t - self.glanced.get(id(c), -1e9) > GLANCE_AGAIN and self.sight_ok((x, y), (c.x, c.y))):
                if nav.n2_active():
                    nav.n2_cancel()
                self.view = None
                self.gl = {'c': c, 't': t, 'e0': abs(wrap(math.atan2(c.y - y, c.x - x) - yaw))}
                self.log('流れ', f'候補 {nav.w((c.x, c.y))}（{d:.2f} m）の色を、向いて測ります')
                return True
        return False

    # ---- 近づく ----------------------------------------------------------------------
    def new_ring(self, k, g):
        M = self.M
        self.R = {'k': k, 'g': g, 'failed': set(), 'len': {}, 'asked': None, 'cur': None, 'arrived': False,
                  'pts': [(g[0] + M.N2_RING_R * math.cos(2 * math.pi * i / M.N2_RING_N),
                           g[1] + M.N2_RING_R * math.sin(2 * math.pi * i / M.N2_RING_N)) for i in range(M.N2_RING_N)]}

    def s_approach(self, t, k):
        nav, M = self.nav, self.M
        g = nav.known(k)
        if g is None:
            self.go('explore', t, f'G{k} の候補がなくなった')
            return
        R = self.R
        if (R is not None and R['k'] == k and R['cur'] is not None and not R.get('walk') and nav.n2_active()
                and math.hypot(g[0] - R['g'][0], g[1] - R['g'][1]) > MOVED):
            # Nav2 で向かっている間にゴールの推定が動いた: 隙間を探し直さず、同じ向きの点を動かして向かい続ける
            # (2026-12-31 今回の走行: G2 へ Nav2 の道 0.42 m で向かっていたが、推定が動いて隙間を通るやり方に替え、120 秒使った)
            i = R['cur']
            self.new_ring(k, g)
            self.R['cur'], self.n2_prog = i, None
            nav.n2_send(self.R['pts'][i], face=g)
            self.log('流れ', f'G{k} の推定が {nav.w(g)} に動きました。Nav2 で、そのまま {i * 360 // M.N2_RING_N}° の向きから近づきます')
            return
        if R is None or R['k'] != k or math.hypot(g[0] - R['g'][0], g[1] - R['g'][1]) > MOVED:
            self.new_ring(k, g)
            R = self.R
            # 向きの点のどれかへ、まっすぐ (間に物がなく) DIRECT_MAX 以内で行けるなら、隙間を探さずに自分で寄る
            # (所有者 2026-12-31: 確度 100% の G2 へまっすぐ向かわず、隙間を通るやり方で 40 秒寄り道した)
            if self.try_direct(t, k, g, R):
                return
            # 明らかに開けた近道がなければ、通ってきた道を近道しながらたどる (所有者 2026-12-31: 確定ゴールに向かうときは、
            # 明らかに開けた近道以外は、通過してきた道を最適化して向かってほしい。前回の走行: G3 の位置が分かっていたのに、
            # Nav2 と別の隙間を試してさまよい、時間切れ)
            rt, gx0 = self.plan_route(g, ROUTE_REACH)
            if rt is not None:
                L0 = len(self.crumbs) * CRUMB_D
                L = float(sum(np.hypot(*(rt[i + 1] - rt[i])) for i in range(len(rt) - 1)))
                R.update(route=rt, rj=0, route_t=t, route_T=ROUTE_T0 + 2.0 * L / WALK_V, rgap=gx0)
                gx = R['rgap']
                self.log('流れ', f'G{k} へ、通ってきた道（約 {L0:.1f} m 動いた）の寄り道を省いた一本道 {L:.2f} m'
                         f'（{len(rt) - 1} 本の直線）でたどります'
                         + (f'。途中で、前に通った隙間 {nav.w(tuple(gx[1]["C"]))} を通る' if gx else ''))
                return
            # 先に隙間を探す: 間に狭い隙間があれば、Nav2 には任せずに自分で通る (Nav2 は 39 cm の隙間をまれにしか抜けない。
            # 2026-12-30 段階 2 の走行)
            gp = self.known_gap(g, t, f'G{k}')              # 壁の向こうのゴール: 前に通れた隙間があれば、そこを通る
            if gp is None:
                gp = self.find_gap(g, t)
            if gp is not None:
                self.gp, self.gap_back = gp, 'approach'
                self.go('gap', t, f'G{k} との間に狭い隙間がある')
                return
            self.log('流れ', f'G{k} {nav.w(g)} のまわり {M.N2_RING_N} の向きへの道を、Nav2 で調べます')
        x, y, _ = nav.pose
        if R.get('route') is not None:                     # 通ってきた道をたどっている
            return self.follow_route(t, k, g, R)
        if R.pop('route_quit', False):                      # 道をやめた: Nav2 の前に、間の狭い隙間を探す (Nav2 は狭い隙間で
            gp = self.known_gap(g, t, f'G{k}') or self.find_gap(g, t)   # 詰まり、壁に当たった。今回の走行)
            if gp is not None:
                self.gp, self.gap_back = gp, 'approach'
                self.go('gap', t, f'G{k} との間に狭い隙間がある')
                return
        if R['cur'] is not None and R.get('walk'):         # 近い向きの点へ、自分で寄っている
            return self.walk(t, k, g, R)
        if R['cur'] is not None:                            # 向きの点へ向かっている
            i = R['cur']
            p = R['pts'][i]
            if nav.n2_state == 'done' or math.hypot(p[0] - x, p[1] - y) <= M.N2_ARRIVE:
                if nav.n2_active():
                    nav.n2_cancel()
                R.update(arrived=True, close_t=t, col_t=None, close_ok=False)
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点に着きました。棒へ寄ります')
                self.go('close', t)
                return
            dp = math.hypot(p[0] - x, p[1] - y)             # 向きの点へ近づいているか (Nav2 は回ってはやり直し、
            if R.get('n2_best') is None or dp < R['n2_best'][0] - 0.05:   # 1 回 25〜35 秒かけて失敗した。今回の走行)
                R['n2_best'] = (dp, t)
            noprog = t - R['n2_best'][1] > N2_NOPROG_T
            if nav.n2_state == 'failed' or self.stalled(t) or noprog:
                if nav.n2_active():
                    nav.n2_cancel()
                R['n2_best'] = None
                if dp <= N2_NEAR_ARRIVE:                    # 向きの点のすぐそばで止まった: 着いたとみなす
                    R.update(arrived=True, close_t=t, col_t=None, close_ok=False)
                    self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点の {dp * 100:.0f} cm 手前で Nav2 が止まりました。'
                             f'着いたとみなし、棒へ寄ります')
                    self.go('close', t)
                    return
                for d in (-1, 0, 1):
                    R['failed'].add((i + d) % M.N2_RING_N)
                R['cur'], R['asked'], R['len'] = None, None, {}
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きへ着けません。その向きと両隣を除きます'
                         f'（残り {M.N2_RING_N - len(R["failed"])} / {M.N2_RING_N}）')
                gp = self.known_gap(g, t, f'G{k}') or self.find_gap(g, t)   # 近づいた所で、間の隙間が見つかることがある
                if gp is not None:
                    self.gp, self.gap_back = gp, 'approach'
                    self.go('gap', t, f'G{k} との間に狭い隙間がある')
            return
        left = [i for i in range(M.N2_RING_N) if i not in R['failed']]
        todo = [i for i in left if i not in R['len']]
        s = Flow.seen_dir(self, k, g)
        if s is not None:                                   # 確かめたときにいた側を先に尋ねる
            todo.sort(key=lambda i: 0 if ring_dist(i, s, M.N2_RING_N) <= 1 else 1)
        if todo:                                            # 1 つずつ、答えが来たらすぐ次を頼む
            send_xy(nav, 0.0, 0.0)
            a = R['asked']
            if a is not None and a[0] in todo:
                if t - a[1] <= PLAN_WAIT:
                    return
                R['len'][a[0]] = None                       # 答えが来ない: 行けないものとする
                todo.remove(a[0])
                if not todo:
                    R['asked'] = None
            if todo:
                i = todo[0]
                R['asked'] = (i, t)

                def got(length, i=i, R=R):
                    R['len'][i] = length
                if not nav.n2_plan_len(R['pts'][i], got):
                    R['len'][i] = None
                return
        ok = [(R['len'][i], i) for i in left if R['len'].get(i) is not None]
        if ok:
            length, i = min(ok)
            if s is not None:                               # 確かめたときにいた側に道があり、一番短い道より SEEN_SLACK までの
                sd = [(L, j) for L, j in ok if ring_dist(j, s, M.N2_RING_N) <= 1 and L <= length + SEEN_SLACK]   # 遠回りなら、そちら
                if sd and min(sd)[1] != i:
                    length, i = min(sd)
                    self.log('流れ', f'G{k} を確かめたときにいた側（{i * 360 // M.N2_RING_N}° の向き）から近づきます')
            if length <= WALK_MAX and nav.line_clear(R['pts'][i], half=0.10):
                R['cur'], R['walk'], R['walk_t'] = i, True, t
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点は {length:.2f} m 先で、間に物がないため、自分で寄ります')
                return
            if self.band_back(t, R):                         # 近づかない帯の中: 先に下がって帯の外に出る
                return
            if nav.n2_send(R['pts'][i], face=g):
                R['band_t'] = None
                R['cur'], self.n2_prog = i, None
                self.log('流れ', f'G{k} へ {i * 360 // M.N2_RING_N}° の向きから近づきます（Nav2 の道 {length:.2f} m、'
                         f'調べた向き {len(left)} / {M.N2_RING_N}）')
            return
        # どの向きへも道がない: 間の隙間を探して通る
        gp = self.known_gap(g, t, f'G{k}') or self.find_gap(g, t)
        if gp is not None:
            self.gp, self.gap_back = gp, 'approach'
            self.go('gap', t, f'G{k} へ Nav2 の道がないため、隙間を通る')
            return
        # 確度の高いゴールは、すぐに外さない: すべての向きをもう一度調べ直す (所有者 2026-12-31「一度確度100になったものを
        # 簡単に下げるのはよくない」。今回の走行: 確度 100% の G1 を、地図のずれで寄れずに 40% に下げ、そのまま見失った)
        c = nav.by_kind.get(k)
        if c is not None and nav.conf_on() and nav.conf(c, k) >= M.CONF_SURE and R.get('retry', 0) < RING_RETRY:
            R['retry'] = R.get('retry', 0) + 1
            R['failed'], R['len'], R['asked'] = set(), {}, None
            self.log('流れ', f'G{k} の確度は {nav.conf(c, k) * 100:.0f}% と高いため、外さずに、まわりの向きをもう一度すべて調べ直します'
                     f'（{R["retry"]}/{RING_RETRY} 回目）')
            return
        self.R = None
        nav.give_up(k, f'まわり 360° の {M.N2_RING_N} の向きのどれにも道がなく、通れる隙間もない')
        self.after_goal(t)

    def try_direct(self, t, k, g, R):
        """Walk straight to a ring point of G{k} within DIRECT_MAX when nothing is between (the latest scan, and the grid
        map): an obviously open shortcut. True if started."""
        nav, M = self.nav, self.M
        x0, y0, _ = nav.pose
        near = sorted((math.hypot(p[0] - x0, p[1] - y0), i) for i, p in enumerate(R['pts']) if i not in R['failed'])
        for d0, i in near:
            if d0 > DIRECT_MAX:
                break
            if nav.line_clear(R['pts'][i], half=0.10) and self.seg_clear((x0, y0), R['pts'][i], g, r=0.08) \
                    and self.seg_gap((x0, y0), R['pts'][i]) is None:
                R['cur'], R['walk'], R['walk_t'], R['walk_T'] = i, True, t, WALK_T + d0 / WALK_V
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点は {d0:.2f} m 先で、間に物がないため、'
                         f'まっすぐ寄ります')
                return True
        return False

    def seg_gap(self, p, q):
        """A narrow gap of the grid map (GAP_W_MIN to GAP_NARROW wide) that the straight line p-q goes through, as a
        good_gaps entry (A, B, C, n toward q), or None. Such a gap is passed only by a GapPass (facing it square, forward
        only), never on a slanted line (2026-12-31 今回の走行: G1 から G2 への通ってきた道の直線が、Nav2 で入った隙間を
        斜めに通ろうとし、続く Nav2 も隙間で 14 秒詰まって、G1 側の壁に当たった。所有者の報告)"""
        nav, M = self.nav, self.M
        G = M.gridmap
        iy, ix = np.nonzero(nav.score >= G.OCC_TH)
        if len(ix) < 2:
            return None
        pts = np.c_[(ix + 0.5) * G.RES - G.SIZE, (iy + 0.5) * G.RES - G.SIZE]

        def is_wall(px, py):
            cc = G.GridNavigator.cell((px, py))
            return 0 <= cc[0] < G.N and 0 <= cc[1] < G.N and nav.score[cc] >= G.OCC_TH
        p, q = np.asarray(p, float), np.asarray(q, float)
        L = float(np.hypot(*(q - p)))
        if L < 0.05:
            return None
        try:
            r = M.find_gap(pts, p, q, gmin=GAP_W_MIN, gmax=GAP_NARROW, rmax=L + 0.30, is_wall=is_wall, detour=0.10)
        except Exception:                                   # noqa: BLE001
            return None
        if r is None:
            return None
        (cx, cy), n, w = r
        C, n = np.array([cx, cy], float), np.asarray(n, float)
        u = np.array([-n[1], n[0]])
        A, B = C + u * w / 2, C - u * w / 2

        def side(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if not (side(A, B, p) * side(A, B, q) < 0 and side(p, q, A) * side(p, q, B) < 0):
            return None                                     # 直線は、その隙間を通らない
        return {'A': A, 'B': B, 'C': C, 'n': n, 'trail': []}

    def plan_route(self, g, reach, home=False):
        """The crumb route to g (crumb_route, then straighten). A narrow gap one of its straight lines goes through on
        the map is remembered (good_gaps), so the route keeps the two points beside it and passes it with a GapPass.
        (route, gap crossing as route_gap) or (None, None)."""
        self.route_why = None
        for _ in range(3):
            raw = self.crumb_route(g, reach=reach)
            if raw is None or len(raw) < 2:
                if raw is not None:
                    self.route_why = '道が 1 点しかない'
                return None, None
            rt = self.straighten(raw, None if home else g)
            if self.route_gap(rt) is not None:
                return rt, self.route_gap(rt)
            new = None
            for i in range(len(rt) - 1):
                new = self.seg_gap(rt[i], rt[i + 1])
                if new is not None:
                    break
            if new is None:
                return rt, None
            if not hasattr(self, 'good_gaps'):
                self.good_gaps = []
            if any(np.hypot(*(new['C'] - e['C'])) < 0.10 for e in self.good_gaps):
                return rt, None                             # 覚えているのに横切らない (向きの点が隙間の上): そのまま
            self.good_gaps.append(new)
            self.log('流れ', f'通ってきた道の直線が、幅 {np.hypot(*(new["B"] - new["A"])):.2f} m の隙間 '
                     f'{self.nav.w(tuple(new["C"]))} を通るため、その隙間は向きを合わせてから前進だけで通ります')
        self.route_why = '道の直線が新しい隙間を 3 回通り、道が決まらない'
        return None, None

    def seg_clear(self, p, q, g=None, r=ROUTE_CLEAR):
        """Whether no wall cell of the grid map lies within r of the segment p-q (cells within 0.15 m of the goal g,
        its poles, are left out)."""
        nav, G = self.nav, self.M.gridmap
        iy, ix = np.nonzero(nav.score >= G.OCC_TH)
        if len(ix) == 0:
            return True
        W = np.c_[(ix + 0.5) * G.RES - G.SIZE, (iy + 0.5) * G.RES - G.SIZE]
        if g is not None:
            W = W[np.hypot(W[:, 0] - g[0], W[:, 1] - g[1]) > 0.15]
        a, b = np.asarray(p, float), np.asarray(q, float)
        u = b - a
        L2 = float(u @ u)
        f = np.clip(((W - a) @ u) / L2, 0.0, 1.0) if L2 > 1e-12 else np.zeros(len(W))
        D = np.hypot(*(W - (a + f[:, None] * u)).T)
        return not len(D) or float(D.min()) >= r

    def crumb_route(self, g, reach=ROUTE_REACH):
        """The shortest way along the places the robot has been (crumbs: consecutive ones, and ones within ROUTE_LINK,
        are linked) from the crumb nearest the robot (within ROUTE_START) to a crumb within ROUTE_REACH of g with a clear
        view of it; a list of points, or None."""
        cr = getattr(self, 'crumbs', None)
        if not cr or len(cr) < 3:
            self.route_why = '通ってきた所の記録が 3 点より少ない'
            return None
        P = np.asarray(cr, float)
        x, y, _ = self.nav.pose
        dr = np.hypot(P[:, 0] - x, P[:, 1] - y)
        s0 = int(dr.argmin())
        if dr[s0] > ROUTE_START:
            self.route_why = f'ロボットのそばに通った所がない（いちばん近くて {dr[s0] * 100:.0f} cm）'
            return None
        dg = np.hypot(P[:, 0] - g[0], P[:, 1] - g[1])
        # 終わりの点は、前に通った隙間の入口 (ROUTE_END_GAP 以内) でなく、ゴールとの間に前に通った隙間をはさまない所
        # (2026-12-31 今回の走行: G2 から G3 への道が隙間の入口で終わり、そこから隙間の開いた所越しに G3 へ斜めに寄ろうとして
        # 隙間の中で動けなくなり、隙間を通る段も「回る前に、まわりの物が 0.114 m」でやめた)
        gaps = getattr(self, 'good_gaps', [])
        ends = [int(i) for i in np.nonzero(dg <= reach)[0]
                if not any(math.hypot(P[i, 0] - e['C'][0], P[i, 1] - e['C'][1]) <= ROUTE_END_GAP for e in gaps)
                and (not gaps or self.route_gap([P[i], np.asarray(g, float)]) is None)
                and self.sight_ok((P[i, 0], P[i, 1]), g)]
        if not ends:
            near = int((dg <= reach).sum())
            self.route_why = (f'行き先から {reach * 100:.0f} cm 以内に通った所がない（いちばん近くて {float(dg.min()) * 100:.0f} cm）'
                              if not near else f'行き先から {reach * 100:.0f} cm 以内の通った所 {near} 点が、どれも見通しがないか、'
                              f'前に通った隙間の入口にある')
            return None
        n = len(P)
        D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
        dist = np.full(n, np.inf)
        prev = np.full(n, -1)
        dist[s0] = 0.0
        done = np.zeros(n, bool)
        h = [(0.0, s0)]
        while h:
            d, i = heapq.heappop(h)
            if done[i]:
                continue
            done[i] = True
            nb = set(np.nonzero(D[i] <= ROUTE_LINK)[0].tolist())
            for j in (i - 1, i + 1):                        # いた順に続く所 (位置が飛んだ所はつながない)
                if 0 <= j < n and D[i, j] <= ROUTE_LINK:   # 位置が跳んだ所はつながない (Codex のレビュー)
                    nb.add(j)
            for j in nb:
                if not done[j] and d + D[i, j] < dist[j]:
                    dist[j], prev[j] = d + D[i, j], i
                    heapq.heappush(h, (dist[j], j))
        e = min(ends, key=lambda i: dist[i] + dg[i])
        if not np.isfinite(dist[e]):
            self.route_why = 'ロボットのそばの通った所から、行き先のそばの通った所へ、つながる道がない'
            return None
        path, i = [], e
        while i != -1:
            path.append(P[i].copy())
            i = int(prev[i])
        return path[::-1]

    def straighten(self, Q, g):
        """The route Q as few straight lines as the grid map allows (each line ROUTE_CLEAR from the walls): from each
        kept point, the furthest later point that can be reached straight. A line never crosses a remembered gap: the
        two points beside the gap are kept, and the gap is passed as before (GapPass)."""
        gx = self.route_gap(Q)
        if gx is not None:
            i = gx[0]
            return self.straighten(Q[:i + 1], g) + self.straighten(Q[i + 1:], g)
        out, i = [Q[0]], 0
        while i < len(Q) - 1:
            j = i + 1
            for jj in range(len(Q) - 1, i + 1, -1):
                if self.seg_clear(tuple(Q[i]), tuple(Q[jj]), g):
                    j = jj
                    break
            out.append(Q[j])
            i = j
        return out

    def route_gap(self, Q):
        """(i, gap): the first remembered gap the route Q crosses between Q[i] and Q[i+1], or None."""
        def side(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        for i in range(len(Q) - 1):
            p1, p2 = Q[i], Q[i + 1]
            for e in getattr(self, 'good_gaps', []):
                A, B = e['A'], e['B']
                if side(A, B, p1) * side(A, B, p2) < 0 and side(p1, p2, A) * side(p1, p2, B) < 0:
                    return i, e
        return None

    def follow_route(self, t, k, g, R, home=False):
        """Follow the crumb route R['route']: drive to the furthest route point that can be reached straight (grid map
        ROUTE_CLEAR, and the scan when near), pass a remembered gap on the way with a GapPass, and at the end go on
        to a ring point (try_direct) or, if none is in reach, to the usual Nav2 way."""
        nav, M = self.nav, self.M
        x, y, yaw = nav.pose
        Q, j0, gx = R['route'], R['rj'], R.get('rgap')
        end = len(Q) - 1 if gx is None else gx[0]
        lab = '出発点' if home else f'G{k}'
        if gx is not None:
            e = gx[1]
            C = e['C']
            if math.hypot(C[0] - x, C[1] - y) <= ROUTE_GAP_NEAR and self.sight_ok((x, y), (float(C[0]), float(C[1]))):
                far = Q[min(gx[0] + 1, len(Q) - 1)]
                nn = e['n'] if float(np.dot(far - C, e['n'])) > 0 else -e['n']
                send_xy(nav, 0.0, 0.0)
                if home:
                    self.HR, self.home_route_tried = None, False   # 隙間を通った後、そこから道を引き直す
                else:
                    self.R = None
                self.gp, self.gap_back = GapPass(nav, e['A'], e['B'], C + nn * 0.5,
                                                 f'通ってきた隙間 {nav.w((float(C[0]), float(C[1])))} を通る', self.log), \
                    ('home' if home else 'approach')
                self.go('gap', t, f'{lab}への道が、前に通った隙間を通る')
                return
        j = min(j0 + 1, end)
        for jj in range(end, j0, -1):
            q = (float(Q[jj][0]), float(Q[jj][1]))
            if self.seg_clear((x, y), q, g) and (math.hypot(q[0] - x, q[1] - y) > 1.0 or nav.line_clear(q, half=0.10)):
                j = jj
                break
        R['rj'] = j
        p = Q[j]
        d = math.hypot(p[0] - x, p[1] - y)
        if j == end and d <= ROUTE_ARRIVE:
            send_xy(nav, 0.0, 0.0)
            R['route'] = None
            if gx is not None:                              # 隙間の手前まで来たが、隙間を通る条件に合わない
                self.log('流れ', f'{lab}への道の、隙間の手前に着きましたが、隙間を見通せません。Nav2 で近づきます')
                return
            self.log('流れ', f'{lab}への道をたどり終えました（{lab}を見通せる所）')
            if home:
                return
            if not self.try_direct(t, k, g, R):
                self.log('流れ', f'G{k} の向きの点へまっすぐ寄れないため、Nav2 で近づきます')
            return
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            send_xy(nav, 0.0, 0.0)
            return
        e_ = wrap(math.atan2(p[1] - y, p[0] - x) - yaw)
        if not len(P):                                      # 点がない (見えない): 進まない
            send_xy(nav, 0.0, 0.0)
            return
        # 進む幅の中、WALK_CLEAR より近くに物があれば道をやめる (walk と同じ、物の種類によらない接近距離の決まり。所有者 2027-01-02)。
        # 向きを合わせてから見る (回る前の目の前の棒は、タッチしたばかりのゴール。回るときは turn_blocked が土台を見る)
        blocked = lane_blocked(P)
        if t - R['route_t'] > R['route_T'] or (abs(e_) <= 0.15 and blocked):
            send_xy(nav, 0.0, 0.0)
            R['route'], R['route_quit'] = None, not home
            why = '前に物' if blocked else f"{R['route_T']:.0f} 秒で着かない"
            self.log('流れ', f'{lab}への通ってきた道をたどれません（{why}）。'
                     f'Nav2 で近づきます')
            return
        eb = wrap(e_ - math.pi)                             # 後ろを向けたときの向きのずれ
        if abs(e_) > 0.15 and abs(eb) <= BACK_ANG:          # 次の点が後ろ側: 回らずにバックで向かう (所有者 2027-01-02。
            # 今回の走行: G3 のタッチの後、真後ろの出発点へ回ろうとして棒に当たりそうになり、道をやめ、Nav2 で 23 秒着けなかった)
            behind = P[(P[:, 0] < 0) & (np.abs(P[:, 1]) < 0.09)]
            if len(behind) and -behind[:, 0].max() < 0.13:  # 後ろに物: 道をやめる (前に物があるときと同じ)
                send_xy(nav, 0.0, 0.0)
                R['route'], R['route_quit'] = None, not home
                self.log('流れ', f'{lab}への道で、バックする後ろに物があるため、道をやめて Nav2 で近づきます')
                return
            if not R.get('back_said'):
                R['back_said'] = True
                self.log('流れ', f'{lab}への道の次の点が後ろ（{math.degrees(abs(eb)):.0f}° ずれ）にあるため、回らずにバックで向かいます')
            send_xy(nav, -min(WALK_V, 0.6 * d + 0.04), max(-0.4, min(0.4, 1.5 * eb)))
            return
        if abs(e_) > 0.15:
            if turn_sweep_hits(nav, e_):                    # 回ると車体の角が当たる (回る向きに掃く所だけ): 道をやめて Nav2 に任せる
                send_xy(nav, 0.0, 0.0)
                R['route'], R['route_quit'] = None, not home
                self.log('流れ', f'{lab}への道で、回ると車体の角が物に当たるため、道をやめて Nav2 で近づきます')
                return
            send_xy(nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.6, 1.2 * abs(e_))), e_))
            return
        send_xy(nav, min(WALK_V, 0.6 * d + 0.04), max(-0.4, min(0.4, 1.5 * e_)))

    def walk(self, t, k, g, R):
        """Drive straight to the near ring point R['cur'] (no Nav2: in the narrow pocket it lost about 8 s per try)."""
        nav, M = self.nav, self.M
        i = R['cur']
        p = R['pts'][i]
        x, y, yaw = nav.pose
        d = math.hypot(p[0] - x, p[1] - y)
        if d <= M.N2_ARRIVE:
            send_xy(nav, 0.0, 0.0)
            R.update(walk=False, arrived=True, close_t=t, col_t=None, close_ok=False)
            self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点に着きました。棒へ寄ります')
            self.go('close', t)
            return
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            send_xy(nav, 0.0, 0.0)
            return
        if not len(P):                                      # 点がない (見えない): 進まない
            send_xy(nav, 0.0, 0.0)
            return
        c, sn = math.cos(yaw), math.sin(yaw)
        if len(P):                                          # 向かうゴールの棒のまわりの点は、前の物の確かめから除く
            W = np.c_[x + c * P[:, 0] - sn * P[:, 1], y + sn * P[:, 0] + c * P[:, 1]]
            near_g = np.hypot(W[:, 0] - g[0], W[:, 1] - g[1]) <= POLE_MATCH   # 推定から 15 cm までは、その棒とみる
            pole = P[near_g]
            P = P[np.hypot(W[:, 0] - g[0], W[:, 1] - g[1]) > 0.10]
            # ただし棒そのものへは、地図の位置でなく LiDAR で測った距離で止まる。地図の位置が止まっていても分かるよう、
            # 前の細い物 (棒) も見る
            dp = float(np.hypot(pole[:, 0], pole[:, 1]).min()) if len(pole) else 9.0
            pp = pole[int(np.argmin(np.hypot(pole[:, 0], pole[:, 1])))] if len(pole) else None
            if dp <= WALK_POLE:
                send_xy(nav, 0.0, 0.0)
                R.update(walk=False, arrived=True, close_t=t, col_t=None, close_ok=False)
                # LiDAR で測った棒の所 (地図の座標) を寄る段へ渡す: 寄る段が同じ物を「ゴールの外の物」と見誤らないように
                # (所有者 2027-01-02。今回の走行: G1 の棒を 0.16 m に測った直後、寄る段が同じ 0.16 m の物をゴールの外の物とし、
                # 寄るのをやめて回り、土台に当たった)
                R['walk_pole'] = (x + c * float(pp[0]) - sn * float(pp[1]), y + sn * float(pp[0]) + c * float(pp[1]))
                self.log('流れ', f'G{k} の棒が LiDAR で {dp:.2f} m に来ました'
                         f'（地図では向きの点まで {d:.2f} m）。ここで止まり、棒へ寄ります')
                self.go('close', t)
                return
        # 車体はゴールの棒へ向けたまま、向きの点へ進む (横にも動く)。着いたら回らずに寄れる (所有者 2027-01-02 今回の走行:
        # 向きの点の方を向いて進み、着くと G1 が 35° ずれていた。回ると角が台に当たるため下がり、壁の端が横に来て寄るのを
        # やめ、別の向きから寄り直した)
        e = wrap(math.atan2(g[1] - y, g[0] - x) - yaw)
        if abs(e) > WALK_FACE and turn_sweep_hits(nav, e, BASE_R.get(k)):
            # 回ると車体の角が物に当たる (回る向きに掃く所だけを見る): 先にまっすぐ下がる。後ろに物があるか、
            # WALK_BACK_T 秒下がっても当たるなら、この向きの点をやめる (所有者 2027-01-02。前回の走行: G3 のそばで
            # 前の円だけで「当たる」とし、この向きをやめて 82 秒かかった)
            behind = P[(P[:, 0] < 0) & (np.abs(P[:, 1]) < 0.09)] if len(P) else P
            if R.get('walk_back_t') is None:
                R['walk_back_t'] = t
            if (len(behind) and -behind[:, 0].max() < 0.13) or t - R['walk_back_t'] > WALK_BACK_T:
                send_xy(nav, 0.0, 0.0)
                late = t - R['walk_back_t'] > WALK_BACK_T
                for dd in (-1, 0, 1):
                    R['failed'].add((i + dd) % M.N2_RING_N)
                R.update(cur=None, walk=False, asked=None, len={}, walk_back_t=None)
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点へは、棒の方へ回ると車体の角が物に当たり、'
                         + (f'{WALK_BACK_T:.0f} 秒下がっても当たるため' if late else '後ろにも物があるため') + '、寄りません')
                return
            if t == R['walk_back_t']:
                self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点へ寄る前に棒の方へ回ると、車体の角が物に当たります。先にまっすぐ下がります')
            send_xy(nav, -LIN_MIN, 0.0)
            return
        R['walk_back_t'] = None
        dxr, dyr = c * (p[0] - x) + sn * (p[1] - y), -sn * (p[0] - x) + c * (p[1] - y)   # 向きの点 (車体の座標)
        # 進む向きの幅の中、WALK_CLEAR より近くに物があれば近づかない (細い物は台の分も。回る前の向きの前にある物
        # (タッチしたばかりのゴールの棒など) では止まらない: 見るのは進む向き)
        blocked = move_blocked(P, math.atan2(dyr, dxr))
        if t - R['walk_t'] > R.get('walk_T', WALK_T) or blocked:
            send_xy(nav, 0.0, 0.0)
            for dd in (-1, 0, 1):
                R['failed'].add((i + dd) % M.N2_RING_N)
            R.update(cur=None, walk=False, asked=None, len={})
            wt = R.get('walk_T', WALK_T)
            self.log('流れ', f'G{k} の {i * 360 // M.N2_RING_N}° の向きの点へ自分で寄れません'
                     f'（{"前に物" if blocked else f"{wt:.0f} 秒で着かない"}）。その向きと両隣を除きます')
            return
        w = max(-0.3, min(0.3, 1.2 * e))
        if abs(e) > WALK_FACE:                              # 棒が大きく横: 先にその場で棒の方へ回る
            send_xy(nav, 0.0, max(-0.4, min(0.4, 1.2 * e)))
            return
        sp = min(WALK_V, 0.5 * d + 0.03)
        send_xy(nav, sp * dxr / d, w, vy=sp * dyr / d)

    def find_gap(self, g, t, label=None):
        nav, M = self.nav, self.M
        x, y, _ = nav.pose
        iy, ix = np.nonzero(nav.score >= M.gridmap.OCC_TH)
        pts = np.c_[(ix + 0.5) * M.gridmap.RES - M.gridmap.SIZE, (iy + 0.5) * M.gridmap.RES - M.gridmap.SIZE]

        def is_wall(px, py):
            cc = M.gridmap.GridNavigator.cell((px, py))
            return 0 <= cc[0] < M.gridmap.N and 0 <= cc[1] < M.gridmap.N and nav.score[cc] >= M.gridmap.OCC_TH
        skip = [c for c, tt in self.gap_tried if t - tt < M.GAP_RETRY] + list(getattr(self, 'gap_narrow', []))
        r = M.find_gap(pts, (x, y), g, gmin=GAP_W_MIN, is_wall=is_wall, skip=skip)
        if r is None:
            self.log('流れ', f'{label or f"G{k_of(nav)}"} との間に、{"ほかに " if skip else ""}通れそうな隙間が地図にありません')
            return None
        (cx, cy), n, w = r
        u = np.array([-n[1], n[0]])
        C = np.array([cx, cy])
        A, B, IN = C + u * w / 2, C - u * w / 2, C + np.array(n) * 0.5
        self.log('流れ', f'幅 {w:.2f} m の隙間 {nav.w((cx, cy))} を、向きを合わせてから前進だけで通します')
        return GapPass(nav, A, B, IN, f'隙間 {nav.w((cx, cy))} を入る', self.log)

    def note_gap_meas(self, gp):
        """Keep the LiDAR measurement (centre, direction, width) of a gap the robot has just passed through."""
        if getattr(gp, 'last', None) is None or not getattr(gp, 'from_lidar', False):
            return
        C, n, w = gp.last
        C = np.asarray(C, float)
        self.gap_meas = [e for e in getattr(self, 'gap_meas', []) if float(np.hypot(*(e['C'] - C))) >= G_MEM_R]
        self.gap_meas.append({'C': C, 'n': np.asarray(n, float), 'w': float(w)})

    def prime_gap(self, gp):
        """Before passing a gap again, give the GapPass the LiDAR measurement from the last time through (turned toward
        this pass's far side): used when the ends cannot be seen from this side, or when a new measurement differs too
        much. 2027-01-01 owner: a gap passed once should be passed using the data from then. 今回の走行: 行きは LiDAR で
        幅 40.0 cm と測って 1 回で通ったが、帰りは両端が見えず、地図で見つけた両端 (幅 35.4 cm、位置もずれた) を使って
        右の物に 3 cm まで寄り、行ったり来たりした."""
        if gp is None or getattr(gp, 'primed', False):
            return
        gp.primed = True
        if gp.last is not None:
            return
        C0 = (np.asarray(gp.A, float) + np.asarray(gp.B, float)) / 2
        e = min(getattr(self, 'gap_meas', []), key=lambda e: float(np.hypot(*(e['C'] - C0))), default=None)
        if e is None or float(np.hypot(*(e['C'] - C0))) > G_MEM_R:
            return
        n = e['n'] if float(np.dot(np.asarray(gp.IN, float) - e['C'], e['n'])) > 0 else -e['n']
        gp.last, gp.lidar_last = (e['C'].copy(), n, e['w']), True
        self.log('隙間', f'{gp.name}: 前に通ったときに LiDAR で測った隙間（幅 {e["w"]:.3f} m）を使います')

    def remember_gap(self, gp):
        """Keep a gap the robot has just passed into (ends A, B, the normal toward the far side), and from now on the
        places the robot goes on that side (trail), until it passes back (s_leave)."""
        if not hasattr(self, 'good_gaps'):
            self.good_gaps = []
        C = (gp.A + gp.B) / 2
        u = gp.B - gp.A
        n = np.array([-u[1], u[0]]) / max(1e-6, float(np.hypot(*u)))
        if float(np.dot(np.asarray(gp.IN, float) - C, n)) < 0:
            n = -n
        e = next((e for e in self.good_gaps if np.hypot(*(C - e['C'])) < 0.10), None)
        if e is None:
            e = {'A': gp.A.copy(), 'B': gp.B.copy(), 'C': C, 'trail': []}
            self.good_gaps.append(e)
        e['n'] = n
        if getattr(gp, 'last', None) is not None:           # LiDAR で測った両端 (壁の端。白い紙の壁は G1 に見える)
            Cm, nm, wm = gp.last
            pm = np.array([-nm[1], nm[0]]) * (wm / 2)
            e['ends'] = [np.asarray(Cm) + pm, np.asarray(Cm) - pm]
        self.in_gap = e

    def out_of_gap(self, A, B):
        """The robot has passed back out through the gap A-B: stop adding to its trail."""
        C = (A + B) / 2
        e = getattr(self, 'in_gap', None)
        if e is not None and np.hypot(*(C - e['C'])) < 0.10:
            self.in_gap = None

    def known_gap(self, g, t, label):
        """For a goal g the robot cannot see (a wall between, on the map): a gap passed before, near whose far-side trail
        (the places the robot went after passing it) g lies, while the robot is now away from that trail; as a GapPass
        to the far side, or None. (2026-12-31 owner: G3 is reached only through the gap at 7.4 o'clock 0.5 m, 0.39 m wide,
        the same one that leads to G1. The robot knew where G3 was but tried two other, too narrow gaps and a 2.3 m Nav2
        way, and ran out of time. The SLAM map lacks most paper walls, so the trail is used, not the map's connections.)"""
        nav = self.nav
        x, y, _ = nav.pose
        if self.sight_ok((x, y), g):
            return None
        best = None
        for e in getattr(self, 'good_gaps', []):
            if e is getattr(self, 'in_gap', None) or len(e['trail']) == 0:
                continue
            T = np.asarray(e['trail'], float)
            if np.hypot(T[:, 0] - g[0], T[:, 1] - g[1]).min() > TRAIL_NEAR:
                continue
            if np.hypot(T[:, 0] - x, T[:, 1] - y).min() < TRAIL_AWAY:
                continue
            C = e['C']
            if any(math.hypot(C[0] - a, C[1] - b) < 0.10 and t - tt < self.M.GAP_RETRY for (a, b), tt in self.gap_tried):
                continue
            d = math.hypot(C[0] - x, C[1] - y) + math.hypot(g[0] - C[0], g[1] - C[1])
            if best is None or d < best[0]:
                best = (d, e)
        if best is None:
            return None
        e = best[1]
        A, B, C = e['A'], e['B'], e['C']
        self.log('流れ', f'{label} は壁の向こうにあります。前に通れた隙間 {nav.w((C[0], C[1]))}（幅 {np.hypot(*(B - A)):.2f} m）を通って向かいます')
        return GapPass(nav, A, B, C + e['n'] * 0.5, f'隙間 {nav.w((C[0], C[1]))} を入る', self.log)

    def s_gap(self, t, k):
        r = getattr(self, 'gp_forced', None)
        self.gp_forced = None
        if r is None:
            self.prime_gap(self.gp)
            r = self.gp.step(t)
        if r is None:
            return
        gp, self.gp = self.gp, None
        if r:
            self.note_gap_meas(gp)
            OUT = gp.last[0] - gp.last[1] * 0.5 if gp.last is not None else None
            if not getattr(gp, 'outside', False):           # 隙間の外を越えたときは、戻る隙間に数えない (P1)
                self.passed.append((gp.A, gp.B, OUT))
                self.remember_gap(gp)
            self.zone_reset('隙間を通った')
            if k is not None and hasattr(self, 'glance_used'):
                self.glance_used[k] = 0.0                   # 隙間の向こうは新しい所: 色を見る時間を戻す
            if self.R is not None:
                self.R.update(failed=set(), asked=None, len={}, cur=None)
            self.go(getattr(self, 'gap_back', 'approach'), t, '隙間を通った')
        else:
            c = gp.last[0] if gp.last is not None else (gp.A + gp.B) / 2
            self.gap_tried.append(((float(c[0]), float(c[1])), t))
            if getattr(gp, 'too_narrow', False):            # 狭すぎた隙間は広がらない: この走行の間は使わず、次は別の隙間を探す
                self.gap_narrow.append((float(c[0]), float(c[1])))   # (所有者 2027-01-01。今回の走行: 幅 0.20 m の隙間を
                                                                      # あきらめた後、同じ隙間の先へ 6 回向かい、約 60 秒使った)
            self.go(getattr(self, 'gap_back', 'approach'), t, '隙間を通れなかった')

    def s_close(self, t, k):
        nav = self.nav
        g = nav.known(k)
        R = self.R
        if g is None or R is None:
            self.go('explore', t, f'G{k} の候補がなくなった')
            return
        if math.hypot(g[0] - R['g'][0], g[1] - R['g'][1]) > MOVED:
            self.go('approach', t, f'G{k} の位置が動いた')
            return
        nav.ring = R
        nav.n2_close(t, k, g, R)
        if R['cur'] is None:                                # 寄れなかった: ほかの向きを調べる
            R['asked'], R['len'] = None, {}
            self.go('approach', t, '寄れなかった')
        elif R.get('close_ok'):
            sh = R.pop('aim_shift', None)
            tc = nav.by_kind.get(k)
            if sh is not None and tc is not None and math.hypot(*sh) > 0.05:   # LiDAR が見た棒に合わせて置き直す
                tc.x, tc.y = tc.x + sh[0], tc.y + sh[1]
                self.log('流れ', f'G{k} の推定を、LiDAR が目の前に見た棒に合わせて {math.hypot(*sh) * 100:.0f} cm 動かしました')
            self.go('touch', t)

    def s_touch(self, t, k):
        nav, M = self.nav, self.M
        goal = nav.known(k)
        if goal is None:
            self.go('explore', t, f'G{k} の候補がなくなった')
            return
        if t - self.t_st > 20.0:
            self.R = None
            self.go('approach', t, 'タッチの前の確かめが 20 秒で終わらない')
            return
        x0, y0, yaw0 = nav.pose
        if math.hypot(goal[0] - x0, goal[1] - y0) < BODY_HX + 0.02:
            # ゴールの推定が車体の下に来た (地図の位置が跳んだ): 目の前の棒の所に置き直す (2026-12-31 今回と前回の走行:
            # 推定が車体の下へ動き、「棒がない」の確かめを 20 秒くり返した)
            fp = front_pole(nav, 0.35)
            tc = nav.by_kind.get(k)
            if fp is not None and tc is not None:
                c0, s0 = math.cos(yaw0), math.sin(yaw0)
                tc.x, tc.y = x0 + c0 * fp[1][0] - s0 * fp[1][1], y0 + s0 * fp[1][0] + c0 * fp[1][1]
                goal = (tc.x, tc.y)
                self.log('流れ', f'G{k} の推定が車体の下に来たため、目の前 {fp[0]:.2f} m の棒 {nav.w(goal)} に置き直します')
        if nav.face_goal(k, goal, t):
            return
        if nav.pole_absent(k, goal, t):
            return
        if not M.KNOWN and nav.wrong_color_at_touch(k, goal):
            self.go('explore', t, '向いて撮った画像で色が違う')
            return
        tc0 = nav.by_kind.get(k)
        if self.low_at_touch(tc0, k):                       # 近づいて確度が下がった: タッチせずに選び直す (2026-12-31 所有者の
            # 判断。今回の走行: 95% の白い 1 本が、タッチの直前に壁の端と分かって 37% になったが、そのままタッチした)
            self.log('流れ', f'G{k} の候補 {nav.w((tc0.x, tc0.y))} の確度が、タッチの前に {nav.conf(tc0, k) * 100:.0f}% に下がりました。'
                     f'タッチせず、選び直します')
            nav.rejected.add(id(tc0))
            nav.by_kind.pop(k, None)
            self.tgt_c, self.R, nav.ring = None, None, None
            self.back0, self.back_d, self.touch_goal, self.touch_k = nav.pose[:2], None, (tc0.x, tc0.y), k
            self.tb = None
            self.lv_plan, self.lv_checked, self.passed_keep = None, True, list(self.passed)
            self.passed = []
            self.go('leave', t, '棒から下がる')
            return
        x, y, _ = nav.pose
        send_xy(nav, 0.0, 0.0)
        nav.touched[k] = nav.el()
        if not hasattr(nav, 'touched_xy'):
            nav.touched_xy = {}
        nav.touched_xy[k] = (float(goal[0]), float(goal[1]))   # タッチした目印の所の候補は、ほかのゴールにしない
        if not hasattr(nav, 'touch_info'):
            nav.touch_info = {}
        tc = nav.by_kind.get(k)
        nav.touch_info[k] = (nav.conf(tc, k) if (tc is not None and nav.conf_on()) else None,
                             nav.color_score(tc, k) if tc is not None else None)
        nav.show_board(f'G{k} にタッチ', f'G{k} touched')
        if nav.beeper:
            nav.beeper(k)
        photo = nav.touch_photo(k)
        basis = ''
        if tc is not None:
            ja, _en = nav.color_note(tc, k)
            basis = ja
            if nav.conf_on():
                basis += f'。確度 {M.pct(nav.conf(tc, k)).strip()}'
        nav.log('タッチ', f'■■■ G{k} にタッチしたと判断しました ■■■ (棒の位置で判断{basis}): 推定位置 {nav.w((x, y))}、'
                f'G{k} の位置 {nav.w(goal)}' + (f'。写真: {photo}' if photo else ''))
        nav.next_stage(t)
        self.R = None
        nav.ring = None
        self.tgt_c, self.gl = None, None                    # 次のゴールに、タッチした候補を持ち越さない (2026-12-31 今回の走行: G1 に
        # タッチした後、隙間を通る間に、向かっていた G1 の候補を G2 にした。G2 の確度が 0% になった)
        # 隙間を通っていなくても、まず棒から下がる (2026-12-31 今回の走行: タッチの直後にその場で回って次の候補を見ようとし、
        # 車体の角が G1 に当たった。その後は棒が車体のそばにあるとして、どこへも動けなくなった)
        self.back0, self.back_d, self.touch_goal, self.touch_k = (x, y), None, (float(goal[0]), float(goal[1])), k
        self.tb = None
        self.lv_plan, self.lv_checked = None, not self.passed
        self.go('leave', t, f'通ってきた隙間 {len(self.passed)} つを戻る' if self.passed else '棒から下がる')

    def nav2_bases(self, k):
        tc = getattr(self, 'tgt_c', None)
        tgt = (k, tc) if tc is not None and k is not None and k == getattr(self, 'tgt_k', None) else None
        return nav2_bases_of(getattr(self.nav, 'touched_xy', {}), tgt)

    def back_need(self):
        """How far to back up straight so the robot can turn on the spot without its corners (turn_r) touching a goal
        base (BASE_R round the touched goal and the other bases(), the touched one by its own goal number) or anything the
        LiDAR sees ahead. At most LEAVE_BACK. (2026-12-31 owner: back up only as much as needed.)"""
        nav = self.nav
        R = turn_r()
        x, y, th = nav.pose
        c, s_ = math.cos(th), math.sin(th)
        need = [(0.0, 0.0, 0.0)]                             # (前, 左, 半径)
        g = getattr(self, 'touch_goal', None)
        bs = list(bases(nav)) if hasattr(nav, 'cands3') else []
        if g is not None:
            bs.append((g[0], g[1], BASE_R.get(getattr(self, 'touch_k', None), BASE_R[2])))
        for bx, by, r in bs:
            dx, dy = bx - x, by - y
            fx = c * dx + s_ * dy
            if fx > 0.0:                                    # Nav2 の車体の形 (前 0.16 m) も台に重ならない所まで (台は Nav2 の地図で通れない所)
                need.append((fx, -s_ * dx + c * dy, max(R, BASE_FOOT) + r))
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            P = np.zeros((0, 2))
        need += [(px, py, R) for px, py in P if px > 0.0]   # 後ろの物は下がっても離れない (下がるときは後ろを確かめる)
        b = 0.0
        for px, py, r in need:
            if abs(py) < r:
                b = max(b, math.sqrt(r * r - py * py) - px)
        return min(LEAVE_BACK, b)

    def after_goal(self, t):
        self.passed = getattr(self, 'passed_keep', None) or []   # タッチをやめたときは、通ってきた隙間を覚えたまま探す
        self.passed_keep = None
        self.leave_tries = 0
        self.t_explore = t
        if self.homing:
            self.home_t0 = t                                # 戻る時間は、隙間を出てから数える (2026-12-31: 出るのに 116 秒
            # かかり、戻る時間が 4 秒しか残らなかった)
            self.go('home', t, '出発点へ戻ります')
            return
        self.go('explore', t, '次のゴールへ')

    def next_target(self):
        """Where the robot heads after this touch: the next goal if located, else the start (program frame)."""
        nav = self.nav
        k = nav.current() if not self.homing else None
        g = nav.known(k) if k is not None else None
        if g is not None:
            return g
        hm = getattr(self, 'home_map', None)
        return self.map_to_prog(hm[:2]) if hm is not None else None

    def leave_check(self, t):
        """Before going back through the passed gaps: ask Nav2 for a path to the next target that does not go through
        them. With one, the gaps are not passed again (self.passed is emptied). True while waiting for the answer.
        (2026-12-31 owner: after G2 the robot went back through the gap for 57 s, and the time ran out before G3.)"""
        nav = self.nav
        tgt = self.next_target()
        if tgt is None:
            self.lv_checked = True
            return False
        S = self.lv_plan
        if S is None:
            # 次がゴールなら、棒そのものではなく、寄り始める点 (まわり 16 方向) へ道を尋ねる。Nav2 の地図では分かっている
            # ゴールの台のまわりが近づかない所のため、棒そのものへは道ができない (2027-01-02 今回の走行: G2 の後、G3 の棒へ
            # 「道がない」として隙間を戻り、また通り直して約 80 秒使った)。地図で壁や台に重なる点は除き、ゴールを確かめた
            # ときにいた側の点を先に、あとは近い順に LEAVE_PTS 点まで (所有者: 手前の 1 点では、壁を置くと誤る)
            k = nav.current() if not self.homing else None
            pts = [tgt] if k is None or nav.known(k) is None else self.ring_try(k, nav.known(k))
            if not pts:
                self.lv_checked = True
                self.log('流れ', f'次の行き先 {nav.w(tgt)} のまわりに、地図で空いた寄り始める点がありません。通ってきた隙間を戻ります')
                return False
            S = self.lv_plan = {'pts': pts, 'i': -1, 't': t, 'len': None}
        if S['len'] == 'wait' and t - S['t'] <= PLAN_WAIT:
            send_xy(nav, 0.0, 0.0)
            return True
        if S['len'] not in (None, 'wait'):
            self.lv_checked = True
            p = S['pts'][S['i']]
            self.log('流れ', f'次の行き先 {nav.w(tgt)} へ、通ってきた隙間を通らない Nav2 の道（{nav.w(p)} まで {S["len"]:.2f} m）が'
                     f'あるため、隙間は戻りません')
            self.passed = []
            return False
        if S['i'] + 1 < len(S['pts']):                      # 次の点を尋ねる (1 つずつ。同時に頼むと前の頼みが取り消される)
            S['i'] += 1
            S['t'], S['len'] = t, 'wait'

            def got(length, S=S, i=S['i']):
                if S['i'] == i:
                    S['len'] = length
            avoid = [tuple((A + B) / 2) for A, B, _ in self.passed]
            if not nav.n2_plan_len(S['pts'][S['i']], got, avoid=avoid):
                S['len'] = None
            send_xy(nav, 0.0, 0.0)
            return True
        self.lv_checked = True
        self.log('流れ', f'次の行き先 {nav.w(tgt)} へは、通ってきた隙間を戻ります（ほかに Nav2 の道がない。尋ねた点 {len(S["pts"])} つ）')
        return False

    def ring_try(self, k, g, n=None):
        """The approach points round goal k at g (N2_RING_R, N2_RING_N directions) that are free on the map, the side
        from which the goal was made sure first (seen_dir), then the nearest to the robot; at most n (LEAVE_PTS)."""
        nav, M = self.nav, self.M
        n = LEAVE_PTS if n is None else n
        x, y, _ = nav.pose
        pts = [(g[0] + M.N2_RING_R * math.cos(2 * math.pi * i / M.N2_RING_N),
                g[1] + M.N2_RING_R * math.sin(2 * math.pi * i / M.N2_RING_N)) for i in range(M.N2_RING_N)]
        free = [i for i in range(M.N2_RING_N) if not self.blocked(pts[i])]
        s = Flow.seen_dir(self, k, g)
        free.sort(key=lambda i: (0 if s is not None and ring_dist(i, s, M.N2_RING_N) <= 1 else 1,
                                 math.hypot(pts[i][0] - x, pts[i][1] - y)))
        return [pts[i] for i in free[:n]]

    def seen_dir(self, k, g):
        """The ring direction (index) from goal k at g toward where the robot was when it made the goal sure, or None.
        (2027-01-02 owner: remember where the robot was when the goal was confirmed, and also try approaching from there.)"""
        p = getattr(self, 'seen_from', {}).get(k)
        if p is None or math.hypot(p[0] - g[0], p[1] - g[1]) < 0.15:
            return None
        a = math.atan2(p[1] - g[1], p[0] - g[0]) % (2 * math.pi)
        return int(round(a / (2 * math.pi / self.M.N2_RING_N))) % self.M.N2_RING_N

    def track_back(self, t, A, B, OUT):
        """Before passing a gap back out: drive to the point where the entry track ran on the gap's centre line
        TB_PRE before the gap, along the entry track (the crumbs, shortcut where the map is clear), turning and going
        forward only. True while doing so. (Owner 2027-01-02: use the way we came in to pass the gap the shortest way.
        That run: from the G1 touch 28 cm beside the centre line, sliding sideways to the pre-point slipped and the
        position drifted 32 cm back; 68 s to pass the gap.)"""
        nav = self.nav
        T = getattr(self, 'tb', None)
        if T is False:
            return False
        x, y, yaw = nav.pose
        if T is None:
            self.tb = False
            C = (np.asarray(A, float) + np.asarray(B, float)) / 2
            u = np.asarray(B, float) - np.asarray(A, float)
            n = np.array([-u[1], u[0]]) / max(float(np.hypot(*u)), 1e-9)
            if float(np.dot(np.asarray(OUT, float) - C, n)) < 0:
                n = -n
            cr = np.asarray(getattr(self, 'crumbs', None) or np.zeros((0, 2)), float).reshape(-1, 2)
            if len(cr) < 2:
                return False
            al = (cr - C) @ n
            la = (cr - C) @ np.array([-n[1], n[0]])
            ok = np.flatnonzero((al <= -TB_PRE[0]) & (al >= -TB_PRE[1]) & (np.abs(la) <= TB_LAT))
            if not len(ok):
                self.log('流れ', '入ってきた経路に、隙間の手前の中心線の上の点がありません。これまでどおり隙間の前で合わせます')
                return False
            i0 = int(ok[-1])
            P0 = C + float(al[i0]) * n
            if math.hypot(P0[0] - x, P0[1] - y) <= TB_ARRIVE:
                return False
            Q = [cr[j] for j in range(len(cr) - 1, i0, -1)] + [P0]
            L = float(sum(math.hypot(*(Q[i + 1] - Q[i])) for i in range(len(Q) - 1))) + math.hypot(Q[0][0] - x, Q[0][1] - y)
            self.tb = T = {'P0': P0, 'Q': Q, 'j': 0, 't': t, 'T': TB_T0 + 2.0 * min(L, 3.0) / WALK_V}
            self.log('流れ', f'隙間の手前の点 {nav.w((float(P0[0]), float(P0[1])))}（中心から {-float(al[i0]) * 100:.0f} cm）へ、'
                     f'入ってきた経路（{L:.2f} m）を前進でたどります')
        P0, Q = T['P0'], T['Q']
        d = math.hypot(P0[0] - x, P0[1] - y)

        def stop(why):
            send_xy(nav, 0.0, 0.0)
            self.tb = False
            self.log('流れ', f'入ってきた経路をたどるのをやめます（{why}）。ここから隙間の前で合わせます')
            return False
        if d <= TB_ARRIVE:
            send_xy(nav, 0.0, 0.0)
            self.tb = False
            self.log('流れ', f'隙間の手前の点に着きました（{t - T["t"]:.1f} 秒）')
            return False
        if t - T['t'] > T['T']:
            return stop(f'{T["T"]:.0f} 秒で着かない')
        j = T['j']
        for jj in range(len(Q) - 1, j - 1, -1):         # 地図で間に物がなく、近ければ LiDAR でも空いている、いちばん先の点
            q = (float(Q[jj][0]), float(Q[jj][1]))
            if self.seg_clear((x, y), q) and (math.hypot(q[0] - x, q[1] - y) > 1.0 or nav.line_clear(q, half=0.10)):
                j = jj
                break
        T['j'] = j
        q = Q[j]
        e = wrap(math.atan2(q[1] - y, q[0] - x) - yaw)
        if abs(e) > TB_TURN:
            if turn_sweep_hits(nav, e):
                return stop('回ると車体の角が物に当たる')
            send_xy(nav, 0.0, math.copysign(max(G_TURN_MIN, min(0.6, 1.2 * abs(e))), e))
            return True
        try:
            P = np.asarray(nav.scan_points(), float).reshape(-1, 2)
        except Exception:                                   # noqa: BLE001
            P = np.zeros((0, 2))
        if len(P) and move_blocked(P, 0.0):
            return stop('前に物がある')
        send_xy(nav, max(LIN_MIN, min(WALK_V, 0.8 * d)), 1.5 * e)
        return True

    def s_leave(self, t, k):
        nav = self.nav
        if self.gp is None:
            x, y, _ = nav.pose
            if getattr(self, 'back_d', None) is None:
                self.back_d = self.back_need()
                if self.back_d > 0.0:
                    self.log('流れ', f'その場で回っても車体が棒や土台に当たらないよう、{self.back_d * 100:.1f} cm 下がります')
            if math.hypot(x - self.back0[0], y - self.back0[1]) < self.back_d and t - self.t_st < 6.0:
                if self.M.nav_base.rear_blocked(nav):
                    send_xy(nav, 0.0, 0.0)
                else:
                    send_xy(nav, -0.05, 0.0)                # まず棒から下がる
                    return
            if not self.passed:
                send_xy(nav, 0.0, 0.0)
                return self.after_goal(t)
            if not getattr(self, 'lv_checked', True):
                if self.leave_check(t):
                    return
                if not self.passed:
                    return self.after_goal(t)
            A, B, OUT = self.passed[-1]
            if OUT is None:
                OUT = (A + B) / 2 + (np.array(nav.pose[:2]) - (A + B) / 2) * -1.0
            if self.track_back(t, A, B, OUT):                # 先に、入ってきた経路で隙間の手前の点へ前進で戻る
                return
            self.gp = GapPass(nav, A, B, OUT, f'隙間 {nav.w(tuple((A + B) / 2))} を出る', self.log, pre=G_PRE_OUT)
        self.prime_gap(self.gp)
        r = self.gp.step(t)
        if r is None:
            return
        gp0, self.gp = self.gp, None
        if r:
            self.note_gap_meas(gp0)
            self.passed.pop()
            self.out_of_gap(gp0.A, gp0.B)
            if self.passed:
                self.back0 = nav.pose[:2]
                return
            self.after_goal(t)
        else:
            self.leave_tries = getattr(self, 'leave_tries', 0) + 1
            if self.leave_tries <= LEAVE_TRIES:             # 出られなかった: 初めから測り直して、もう一度通る
                self.log('流れ', f'隙間を出られませんでした。もう一度通ります（{self.leave_tries}/{LEAVE_TRIES} 回目）')
                return
            self.log('流れ', '隙間を出られませんでした。Nav2 で次へ向かいます')
            self.passed = []
            self.after_goal(t)


def ring_dist(i, j, n):
    """How many steps apart two of the n ring directions are."""
    d = abs(i - j) % n
    return min(d, n - d)


def k_of(nav):
    return nav.current()
