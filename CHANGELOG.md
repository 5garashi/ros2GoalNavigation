<!--
  ファイル名 / File: CHANGELOG.md
  概要 / Description: ros2GoalNavigation の版ごとの変更 / Changes in each version
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-13
  版 / Version: 3.8.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 変更の記録 / Changelog

## 3.8.0 — 2027-01-02

- missions/goals（1.14.0）: カメラの色は、同じゴールの候補が複数あるときの順を決めるのにだけ使う。色だけで候補を外さず、ゴールの色に近い順に決める。暗い部屋や、Gazebo の光の当たらない側で、白い目印が暗く写っても、ゴールを飛ばさなくなった。全域を調べ終えてもゴールが決まらないときは、飛ばす前に、決めきれない候補を数え直しに行く。タッチの前に、色を確かめていない同じ本数のほかの候補を、その場で回ってカメラで見る。走りながらでも棒の色を測れるよう、色を見る帯の動かし方と、棒の距離の求め方を直した。電灯の下で黄色っぽく写る白い目印も、白に見えるようにした。
  missions/goals (1.14.0): colour information from the camera is used only to order several candidates of the same goal. A candidate is never dropped for its colour alone, and candidates are chosen in order of closeness to the goal colour. A goal is no longer skipped when a white marker looks dark, in a dim room or on the unlit side in Gazebo. When a goal is not decided after searching the whole area, the robot recounts the undecided candidates before skipping it. Before a touch, the robot turns on the spot and uses the camera to look at the other candidates with the same number of poles for which the colour has not yet been checked. The way the colour strip is moved and the way the pole distance is determined were revised so that pole colours can be measured while the robot is moving. White markers that look yellowish under electric lighting are now also judged white.
- missions/goals（1.14.0）: 実物の MentorPi M1 で、ゴールの位置を知らずに 3 つのゴールを順に探してタッチし、出発点へ自分で戻る流れ `--flow --mover nav2`（flow.py）を足した。探す・向かう・狭い隙間を通る・タッチする・戻るを、段を 1 つずつ進める 1 本の流れで動かし、地図作りと道の計画には slam_toolbox と Nav2 を使う。候補ごとに、見えた回数・色・壁の近さから確度（0〜1）を出して決める。狭い隙間は、レーザーで見た両端の真ん中に合わせ、前進だけで通る。出発点では、出発点で見たレーザーの景色に重ねて、0.5 cm・0.5° まで合わせる。アルゴリズムと主な数値は FLOW.md に、確かめは test_flow.py（196 項目）にある。2027-01-02 の実物での走行 3 回で、ロボットの記録の上では 3 回とも 3 つのゴールにタッチし、300 秒の中で課題を終えた（159〜164 秒）。
  missions/goals (1.14.0): added `--flow --mover nav2` (flow.py), with which the real MentorPi M1 searches for three goals without knowing where they are, touches them in order and returns to the start on its own. Searching, heading for a goal, passing narrow gaps, touching and returning run as a single flow, one stage at a time, and slam_toolbox and Nav2 build the map and plan the paths. Each candidate gets a confidence (0 to 1) from how often it was seen, its colour and how close it is to a wall, and the goals are decided by it. A narrow gap is passed by moving forward only, lined up on the midpoint between its two edges as seen by the laser. At the start, the robot lines up to within 0.5 cm and 0.5° by matching against the laser scan it recorded there. The algorithm and main parameters are in FLOW.md, and the checks in test_flow.py (196 checks). In three runs on the real robot on 2027-01-02, the robot's logs show that it touched all three goals every time and finished within the 300 s limit (159 to 164 s).
- navigators/nav2: 実物の MentorPi M1 で slam_toolbox と Nav2 を動かす設定を足した（bringup.launch.py・nav2_params.yaml・slam_params.yaml）。地図の升目は 2.5 cm。Nav2 が目的地の近くで出す遅い指令（1 秒に 1〜2 cm）では車輪が回らないため、cmd_lift.py が、前進と回転の比を保ったまま、車輪が回る速さまで指令に比例して引き上げる。段階ごとの試験として、位置を教えてゴールのそばへ行く touch_known.py と、狭い隙間を往復する gap_pass.py を足した。
  navigators/nav2: added the settings that run slam_toolbox and Nav2 on the real MentorPi M1 (bringup.launch.py, nav2_params.yaml, slam_params.yaml), with 2.5 cm map cells. Near its goal, Nav2 sends slow commands (1 to 2 cm per second) at which the wheels do not turn, so cmd_lift.py scales them up proportionally, keeping the ratio of forward speed to turn rate, to speeds at which the wheels turn. As step-by-step trials, added touch_known.py, which goes beside goals whose positions it is given, and gap_pass.py, which passes a narrow gap back and forth.
- common/nav_base.py・navigators/gridmap・navigators/explore: 前と後ろの物を調べる帯の半幅を、体の対角の半分から体の幅の半分（robots の `half_width`、MentorPi M1 は 0.086 m）にした（0.3 m の間の両側の壁を前の物とみなして止まっていたため）。スキャンの継ぎ目（0°）をまたぐ棒を 1 つの物として見つけるようにした。gridmap は、道がないとき回って見回さず、止まって地図が新しくなるのを待つ。斜めの 1 歩で 1 升の厚さの壁をすり抜けないようにした。車輪の空回り（1 秒ごとに、言った動きと実際の動きを比べる）で、レーザーに写らない低い物を地図に書き、下がった所の先を「通れなかった所」として、しばらく避ける。道がふさがった理由を記録に書く。境目を出発点から近い順に選ぶ `SEARCH_FROM = 'start'` を足した。
  common/nav_base.py, navigators/gridmap, navigators/explore: the band in which objects ahead and behind are checked now has half the body width as its half-width (`half_width` in robots; 0.086 m for the MentorPi M1) instead of half the body diagonal (the robot stopped, taking the walls on both sides of a 0.3 m opening as objects ahead). A pole across the seam of the scan (0°) is now found as one object. When gridmap has no path, it stops and waits for the map to be updated instead of turning in place to look around. A diagonal step can no longer slip through a wall one cell thick. When the wheels spin (the commanded motion is compared with the real motion every second), a low object the laser cannot see is drawn on the map, and the place just ahead where the robot backed off is avoided for a while as a spot it failed to pass. The log now says why a path was taken as blocked. Added `SEARCH_FROM = 'start'`, which picks frontiers nearest the start first.

## 3.7.0 — 2026-12-27

- missions/goals（1.13.0）: カメラで目印の色を確かめる（`--colors`、省略時は黒）。違うと分かった候補の次を繰り上げる。色が合うのに棒が少なく見えた候補を見直しに行く。タッチしたらブザーを鳴らす。実物では、棒の形に見えた候補の台のまわりを通らない。実物の MentorPi M1 で、白・白・黒の目印に、座標を渡さずに G1 → G2 → G3 とタッチした（2 回、所有者が目で確かめた）。
  missions/goals (1.13.0): checks marker colours with the camera (`--colors`; black by default), promotes the next candidate when one turns out to be wrong, goes to recount a candidate of the right colour that showed too few poles, and beeps on a touch. On a real robot, it keeps away from the bases of pole-like candidates. On the real MentorPi M1, with white, white and black markers, the robot touched G1 → G2 → G3 without being given coordinates (two runs, checked by the owner by eye).
- navigators/gridmap: 3 秒以内に 1 m 以内で当たった点を覚え、すぐ前の判断と、地図を消して作り直すときに使う（黒く細い物、机の脚など、レーザーに時々しか当たらない物にぶつからないため）。gridmap と reactive: 下がる前に、後ろにものがないかを確かめる（実物では台の分 0.10 m も空ける）。
  navigators/gridmap: points hit within 1 m in the last 3 s are remembered and used for the check right in front and when the map is cleared and rebuilt (so as not to hit thin black objects, such as desk legs, that the laser hits only now and then). gridmap and reactive: before backing up, the robot checks that nothing is behind it (on a real robot, leaving another 0.10 m for marker bases).
- robots: ロボットの設定に `camera`（色の画像・深さの画像・位置・`focal_scale`）と `buzzer` を書けるようにした。MentorPi M1 の値は実物で確かめた（焦点の補正 1.06 は、その場で回って測った）。Gazebo の MentorPi M1 にカメラを足した。common/log_viewer.ps1 に `[繰り上げ]` の色を足した。README の版の表示を直した（3.0.0・3.1.0 のままだった）。
  robots: a robot profile can now have `camera` (colour image, depth image, position, `focal_scale`) and `buzzer`. The MentorPi M1 values were checked on the real robot (the focal correction of 1.06 was measured by turning on the spot). Added a camera to the Gazebo MentorPi M1. Added a colour for `[繰り上げ]` (`[promote]`) to common/log_viewer.ps1. Fixed the version shown in the READMEs (it still said 3.0.0 and 3.1.0).

## 3.6.0 — 2026-12-27

- missions/goals（1.12.0）: 目印の候補の本数を、決めるのに足りる回数見えた本数のうち、いちばん大きい本数で数えるようにした。ゴールを「無い」と判断したときに、使わなかった候補と理由を `[候補]` に書く。実物の MentorPi M1 で、座標を渡さずに G1 → G2 → G3 にタッチした（ロボットの判断）。
  missions/goals (1.12.0): a marker candidate's pole count is now the highest pole count among those seen often enough to decide. When a goal is judged missing, the unused candidates and the reasons are logged as `[candidate]` (`[候補]`). On the real MentorPi M1, the robot touched G1 → G2 → G3 without being given coordinates (robot's own judgement).

## 3.5.0 — 2026-12-27

- common/nav_base.py・robots/mentorpi_m1.yaml・missions/goals（1.11.0）: ロボットの設定に、進んだ距離を測るトピック（`topics.position`）と、それを起動するコマンド（`position_start`）を書けるようにした。MentorPi M1 は、LiDAR から動きを求める `/odom_rf2o` を使う。MentorPi M1 の `/odom` の速さは、送った速さの指令そのもので、測った値ではない（Hiwonder の `odom_publisher_node.py`）。実物で 0.08 m/s・4 秒まっすぐ進めると、`/odom` は 0.317 m、実際は 0.28 m だった（曲がりながら進むと、0.28 m に対し 0.22 m）。`/odom_rf2o` は 0.279 m（実際は 0.29 m）だった。`/odom_rf2o` からは 1 歩の大きさだけを使い、前か後ろかは `/odom` の速さの符号、向きはこれまでどおり IMU で決める（実物では、`/odom_rf2o` の位置が、その向きと逆へ動いたため）。`/odom_rf2o` が出ていないときは、起動のコマンドを示して止まる。ほかのロボットと Gazebo は、これまでどおり `/odom` の速さから距離を出す。tools/verify_robot_profile.py に 8 項目を足した。robots/README の実物の手順に、`/odom_rf2o` の起動を書き足した。
  common/nav_base.py, robots/mentorpi_m1.yaml and missions/goals (1.11.0): a robot profile can now name a topic that measures the distance moved (`topics.position`) and the command that starts it (`position_start`). The MentorPi M1 uses `/odom_rf2o`, which estimates the motion from the LiDAR. On the MentorPi M1, the `/odom` speed is the commanded speed itself, not a measured value (Hiwonder's `odom_publisher_node.py`). Driving the real robot straight at 0.08 m/s for 4 s, `/odom` said 0.317 m while the robot actually moved 0.28 m (when it also turned on the way, `/odom` said 0.28 m while the robot moved 0.22 m); `/odom_rf2o` said 0.279 m (actual 0.29 m). Only the size of each step is taken from `/odom_rf2o`: forward or backward comes from the sign of the `/odom` speed, and the heading still comes from the IMU (on the real robot, the `/odom_rf2o` position moved opposite to its heading). If `/odom_rf2o` is not being published, the rule shows the start command and stops. Other robots and Gazebo still take the distance from the `/odom` speed. Added eight checks to tools/verify_robot_profile.py. The real-robot steps in robots/README now include starting `/odom_rf2o`.


## 3.4.2 — 2026-12-27

- common/nav_base.py・missions/goals（1.10.1）: 実物のロボットで、走り始めた所と向きを、位置の推定の原点にするようにした。これまでは、`/odom` の原点を出発点とみなしていた。実物の `/odom` の原点は、ロボットを動かす部分（bringup）が起動した所で、前に走った後や、ロボットを手で運んだ後は出発点と違う。そのため、実物の MentorPi M1 を手で出発点に戻して走らせると、ゴールを違う向きに置き、90° 回ってから進んだ。Gazebo では、これまでどおり `/odom` の値を使う（世界の起動のたびに、原点が出発点になるため）。tools/verify_robot_profile.py に、この確かめを 4 項目足した（直す前のコードで NG になることも確かめた）。robots/README の実物の手順に、アプリの止め方（速さの指令を出す 5 つの部品だけを止める）と、`--goal` が部屋の座標であることを書き足した。
  common/nav_base.py and missions/goals (1.10.1): on a real robot, the pose where the run starts is now the origin of the pose estimate. Before, the origin of `/odom` was taken as the start point. On a real robot, the `/odom` origin is the place where the bringup was started, which differs from the start point after an earlier run or after the robot has been carried by hand. As a result, when the real MentorPi M1 was carried back to the start and run again, the goal was placed in the wrong direction, and the robot turned 90° before driving. In Gazebo, the `/odom` values are used as before (the origin is the start point each time the world is started). Added four checks for this behaviour to tools/verify_robot_profile.py (they were also confirmed to fail on the code before the fix). In robots/README, the real-robot steps now say how to stop the app (stop only the five nodes that send velocity commands) and that `--goal` takes room coordinates.


## 3.4.1 — 2026-12-27

- robots/mentorpi_m1.yaml: 実物の MentorPi M1（ロボットのソフト V2.0.2）で確かめ、レーザーのトピックを `/scan` から `/scan_raw` に直した。Hiwonder の `lidar.launch.py` では `/scan` を出す部品がコメントで外されていて、`/scan` は出ない。速さの指令（`/controller/cmd_vel`、Twist）・`/odom`・`/imu` は元の値のままで合った。レーザーの角度 0 が前で、左回りに増えることも、箱を置いて確かめた。半径を、実物を巻き尺で測った 0.135 m にした（0.14 m から）。実物でのタッチの距離は 0.265 m から 0.26 m になる（missions/goals の README も直した）。レーザーの位置・速さは、まだ仮の値。robots/README と README の説明も合わせた。
  robots/mentorpi_m1.yaml: checked on the real MentorPi M1 (robot software V2.0.2) and changed the laser topic from `/scan` to `/scan_raw`. In Hiwonder's `lidar.launch.py` the node that publishes `/scan` is commented out, so `/scan` is not published. The velocity command (`/controller/cmd_vel`, Twist), `/odom` and `/imu` matched the existing values. Placing a box confirmed that laser angle 0 points forward and angles increase counter-clockwise. Changed the radius to 0.135 m (from 0.14 m), as measured on the real robot with a tape measure; the touch distance on the real robot changes from 0.265 m to 0.26 m (the missions/goals README was also updated). The laser position and speeds are still provisional. Also updated the descriptions in robots/README and README to match.


## 3.4.0 — 2026-12-24

- goals: 実物で、ゴールの中心から目印の台の縁までの上限を、引数 `--marker-reach m`（省略時 0.095）で変えられるようにした（goals 1.10.0）。
  goals: on a real robot, the upper limit of the distance from the goal centre to the edge of the marker base can now be set with `--marker-reach M` (default 0.095) (goals 1.10.0).


## 3.3.2 — 2026-12-24

- goals: 実物のタッチの距離に使う `MARKER_BASE_R` を、0.09 m から 0.095 m にした（goals 1.9.2）。goalMarker 0.2.0 の G2 は、ゴールの中心から台の最も遠い縁まで 92.9 mm あるため。MentorPi M1 で 0.265 m。Gazebo では変わらない。
  goals: raised `MARKER_BASE_R`, used for the touch distance on a real robot, from 0.09 m to 0.095 m (goals 1.9.2), because for G2 in goalMarker 0.2.0 the farthest edge of the base is 92.9 mm from the goal centre. 0.265 m for the MentorPi M1. Gazebo is unchanged.


## 3.3.1 — 2026-12-23

- goals: Gazebo の棒の形に `POLE_SHAPE=l18`（脚 18 mm の L 字の柱、実物の目印 goalMarker の形）を足した（goals 1.9.1）。脚 25 mm 以上は、斜めから見ると 1 本の奥行きが上限を超える向きがある。MentorPi M1 の Gazebo で、棒の間 10・12 cm の 6 回とも完了した。
  goals: added `POLE_SHAPE=l18` (L-shaped poles with 18 mm legs, the shape of the real markers (goalMarker)) for the poles in Gazebo (goals 1.9.1). With legs of 25 mm or more, there are oblique viewing directions in which the depth of a single pole exceeds the limit. With the MentorPi M1 in Gazebo, all 6 runs with pole spacings of 10 and 12 cm completed.


## 3.3.0 — 2026-12-23

- goals: Gazebo の棒の形を、試験のために L 字の柱にできるようにした（環境変数 `POLE_SHAPE=l25`・`l30`、goals 1.9.0）。MentorPi M1 の Gazebo で、脚 25・30 mm の L 字の柱でも、棒の間 10・12 cm で 18 回とも完了した。
  goals: the poles in Gazebo can be made L-shaped for tests (environment variable `POLE_SHAPE=l25` or `l30`; goals 1.9.0). With the MentorPi M1 in Gazebo, all 18 runs with L-shaped poles with 25 and 30 mm legs, at pole spacings of 10 and 12 cm, completed.


## 3.2.0 — 2026-12-23

- goals（two_goals・three_goals も）: 実物のロボットでは、ゴールの中心から「ロボットの半径 + 0.12 m」（MentorPi M1 で 0.26 m）の手前で止まり、タッチとする（goals 1.8.0）。実物の棒と目印の台にぶつからないため。Gazebo では変わらない。
  goals (including two_goals and three_goals): on a real robot, the robot stops short of the goal centre, at less than "robot radius + 0.12 m" (0.26 m for the MentorPi M1) from it, and counts that as a touch (goals 1.8.0), so that it does not hit the real poles and marker base. Nothing changes in Gazebo.


## 3.1.0 — 2026-12-17

- goals（two_goals・three_goals も）: 目印の位置の推定を、新しい観測ほど重く見るようにした（goals 1.7.0）。長く走ってロボットが思う自分の位置がずれても、近づいて見直せば、タッチの判断が本当の位置に合う。3.0.0 で未完了だった mod_five の two_goals（`--speed max`）が完了するようになった。
  goals (including two_goals and three_goals): the estimate of a marker's position now gives more weight to newer observations (goals 1.7.0). Even when the robot's own position estimate drifts during a long run, looking at the marker again up close updates its estimated position and brings the touch decision back onto the true position. The two_goals run on mod_five with `--speed max`, which was not completed in 3.0.0, now completes.


## 3.0.0 — 2026-12-17

- two_goals と three_goals のプログラムを goals にまとめた（two_goals 2.0.0・three_goals 2.0.0・goals 1.6.0）。two_goals と three_goals の run.sh・verify.sh は、goals を呼ぶだけになった（two_goals は `--count 2 --all-present --time-limit 600`、three_goals は引数を足さない）。いつものコマンドは、そのまま使える。2 つの navigator.py・markers.py・referee.py は消した（前の版は v2.5.0 のタグにある）。ログは missions/goals/logs/ に残る。three_goals の図解（ALGORITHM.md）は goals へ移した。
  The programs of two_goals and three_goals were merged into goals (two_goals 2.0.0, three_goals 2.0.0, goals 1.6.0). The run.sh and verify.sh of two_goals and three_goals now only call goals (two_goals with `--count 2 --all-present --time-limit 600`, three_goals without adding any arguments of its own), so the usual commands still work. Their navigator.py, markers.py and referee.py were removed (the earlier version is at the v2.5.0 tag). Logs are kept in missions/goals/logs/. The three_goals diagrams (ALGORITHM.md) moved to goals.
- two_goals の課題も、goals と同じく、目印の棒の本数を数えて見分け、タッチの前に別の向きからも数えて確かめるようになった。two_goals と three_goals でも `--robot` を選べるようになった。
  The two_goals task now also tells the goals apart by counting the poles of each marker and counts them again from another direction before touching, as goals does. `--robot` can now also be chosen for two_goals and three_goals.
- 変える前の作り（互換でない点）: two_goals のログの形が goals の形になった（`[状態]` の行など）。ログの置き場所が two_goals/logs・three_goals/logs から goals/logs に変わった。two_goals の verify.sh は、`g:X1,Y1,X2,Y2` を goals の形 `g:X1,Y1/X2,Y2` に直して渡す。
  Incompatible changes: the two_goals log now has the goals format (`[status]` lines and so on). Logs moved from two_goals/logs and three_goals/logs to goals/logs. The two_goals verify.sh converts a `g:X1,Y1,X2,Y2` layout to the goals form `g:X1,Y1/X2,Y2` before passing it on.


## 2.5.0 — 2026-12-17

- 進む速さの上限を、その回だけ変えられるようにした: `--speed m/s`（または環境変数 `ROBOT_SPEED`）。どの navigator.py にも、起動のスクリプトにも付けられる（common/robot_profile.py が `--robot` と同じく取り除く）。範囲は 0.05 m/s からロボットの設定の `speed_limit` まで（新しい項目。burger と mentorpi_m1_sim は 0.40。実物の設定には無く、設定の `max_speed` が上限のまま）。0.20 m/s より遅いときは、着けない境目をあきらめるまでの時間と、目印を見直す位置に着けないときの時間を、速さに反比例して伸ばす。`--speed max` で、その上限（`speed_limit`）にする。メーカーの公表値は `hw_max_speed` として設定に参考に書く（burger 0.22、MentorPi M1 0.6。走りには使わない）。使った速さをログの `[配置]` に書く。three_goals 1.4.0・goals 1.5.0・two_goals 1.3.0。tools/verify_robot_profile.py に `--speed` の確かめを足した。
  The forward speed limit can now be set for a single run: `--speed SPEED` in m/s (or the environment variable `ROBOT_SPEED`). It can be given to any navigator.py and to the start scripts (common/robot_profile.py removes it from the arguments, just as it does `--robot`). The range is from 0.05 m/s up to `speed_limit` in the robot profile (a new key: 0.40 for burger and mentorpi_m1_sim; the real-robot profiles have none, so `max_speed` in the profile remains the cap). Below 0.20 m/s, the unreachable-frontier timeout and the timeout before giving up on reaching a viewpoint for re-checking a marker are stretched in proportion. `--speed max` uses that upper limit (`speed_limit`). The manufacturer's stated value is recorded in the profiles as `hw_max_speed` for reference (burger 0.22, MentorPi M1 0.6; not used for driving). The speed used is written to `[setup]` in the log. three_goals 1.4.0, goals 1.5.0, two_goals 1.3.0. Added `--speed` checks to tools/verify_robot_profile.py.


## 2.4.0 — 2026-12-17

- three_goals 1.3.0・goals 1.4.0: 「全域を調べ終えた」の判断を早めた: 境目が無くなったら、その場で回らずに止まって 2 秒待つ（前は 13 秒回った）。着けずにあきらめた境目の確かめ直しはその場で行い、もう境目でなければ待たずに判断する（前はもう 1 回回った）。3.0 m 以内からはまだレーザーで見ていない所（3.0 m より遠くからだけ見た所。地図にはあるが棒を探していない所）も、まだ見ていない所に数え、その境目も行き先にする。G1 なしの配置で「無い」の判断が 85.3 秒から 57.6 秒に、ゴールなしで停止が 90.0 秒から 61.3 秒になった。
  three_goals 1.3.0, goals 1.4.0: The robot now decides sooner that it has searched the whole area: with no frontier left, it stops and waits for 2 s instead of turning in place for 13 s; frontiers that were given up without being reached are rechecked on the spot, and if none is a frontier any more it decides without waiting again (it used to turn once more). Places not yet seen by the laser from within 3.0 m (seen only from farther away: on the map but not yet searched for poles) also count as unexplored, so their borders become frontiers too. With G1 absent, "missing" is now decided at 57.6 s instead of 85.3 s; with no goals, the robot stops at 61.3 s instead of 90.0 s.
- three_goals・goals: 棒が隠れて見えた目印で、ゴールを取り違える不具合を直した: G2 の 1 本が隠れて G2 のそばに「G1」の候補ができると、後で 2 本と数えても G1 の記録が残り、G1 としてタッチしていた（G1 を置かない配置で起きた）。本数の多い目印から 0.5 m 以内の、本数の少ない候補は使わず、前に決めた番号は外して探し直す。数えた本数がゴールの本数より多い目印にはタッチしない。
  three_goals and goals: Fixed goal misidentification when a pole of a marker was hidden: when one pole of G2 was hidden, a "G1" candidate appeared next to G2; the robot kept it as G1 and touched the marker as G1 even after later counting two poles (seen in a layout without G1). A candidate within 0.5 m of a marker with more poles, and having fewer poles itself, is now not used, and any goal number previously assigned to it is cleared so that goal is searched for again. A marker counted as having more poles than the goal has is not touched.
- navigators/explore に、まだ調べていない升目を返すメソッド（unexplored）を足した。explore 自体の動きは変わらない。
  navigators/explore gained a method (unexplored) that returns the cells not yet explored; the explore strategy itself is unchanged.


## 2.3.0 — 2026-12-16

- 「5」の世界（worlds/five）の中の横棒（柱 4-5-6）のてっぺんに「5garashi.com」を刻み、世界を真上から見ると読めるようにした。壁の上に薄い板（0.03 m）を載せて刻む見た目だけの形で、ぶつかる形は変えないので、レーザーとロボットのルールには影響しない。world.yaml に top_engraving を足し、common/make_polygon_world.py が作る。
  Cut "5garashi.com" into the top of the middle bar (pillars 4-5-6) of the "5" world (worlds/five), so it can be read from directly above. It is a thin visual-only plate (0.03 m) on the wall top; the collision shapes are unchanged, so the laser and the robot rules are not affected. Added top_engraving to world.yaml; common/make_polygon_world.py generates the plate.
- README の「5」の世界の画面を、真上から見た画面に替えた。
  Replaced the README screenshot of the "5" world with a view from directly above.
- README の three_goals の Gazebo の画面（真上から）を、刻印の入った世界で撮り直した（ロボットが G1 にタッチしたところ）。
  Retook the README's Gazebo screenshot of three_goals (seen from directly above) in the world with the lettering on the middle bar, just as the robot touches G1.

## 2.2.2 — 2026-12-16

- 英語版 README のログの画面を、英語のログの画面（docs/images/three_goals_log_en.png）に替えた。日本語版 README には、画面の例が `--lang ja` の日本語であること、省略時のログは英語であることを書いた。
  The English README now shows a screenshot of the log window in English (docs/images/three_goals_log_en.png). The Japanese README now says that its screenshot was taken with `--lang ja` and that the log is in English by default.
- 英語版 README で、ログの種類を日本語のタグ（`[発見]` など）で書いていた所を、英語のタグ（`[found]` など）に直した（three_goals、goals、robots）。
  The English READMEs (three_goals, goals, robots) now name log lines by their English tags (`[found]` and so on) instead of the Japanese ones.
- 英語のログの言い回しを、Muse の訳の見直しに沿って直した: ゴールの並べ方を中黒からコンマに（`goals found G1, G3`）、`(missing: G1, G3)`・`(unreachable: G2)`、`true distances (unknown to the robot):`。two_goals 1.2.2、three_goals 1.2.2、goals 1.3.2。
  Revised English log wording after a translation review by Muse: goals are listed with commas (`goals found G1, G3`), `(missing: G1, G3)`, `(unreachable: G2)`, and `true distances (unknown to the robot):`. two_goals 1.2.2, three_goals 1.2.2, goals 1.3.2.

## 2.2.1 — 2026-12-16

- 英語の表示と英語版 README の訳を、Codex の見直しに沿って直した（言い回しと用語: velocity command、ground truth、occupancy grid、「未満」の距離の書き方など）。two_goals 1.2.1、three_goals 1.2.1、goals 1.3.1。
  Revised the English messages and English READMEs after a translation review by Codex (wording and terms such as velocity command, ground truth, occupancy grid, and "less than" for distance thresholds). two_goals 1.2.1, three_goals 1.2.1, goals 1.3.1.
- tools/verify_nav.sh と tools/verify_sim.sh の英語の中止の文が、引用符の誤りで途中で切れていたのを直した。
  Fixed the English abort message of tools/verify_nav.sh and tools/verify_sim.sh, which was cut short by unescaped quotes.
- README のスクリプトの引数の表に `--lang`（log_viewer は `-Lang`）を足した。three_goals の README のログを読む例が英語の `[status]` も除くようにした。goals の README の「0.06 m 以内」を、コードに合わせて「未満」に直した。
  Added `--lang` (`-Lang` for log_viewer) to the option tables. The three_goals log filter example now also removes English `[status]` lines. goals README now says "less than 0.06 m", matching the code.

## 2.2.0 — 2026-12-16

- プログラムの表示（ターミナル・ログの窓・ログのファイル・起動と試験のスクリプト）を、英語と日本語で出せるようにした。省略時は英語。`--lang ja` か環境変数 `GOALNAV_LANG=ja` で日本語になる（common/i18n.py・common/lang.sh を足した）。ログの印も `[found]`（`[発見]`）のように切り替わる。前の版と同じ日本語の表示にするには `--lang ja` を付ける。two_goals 1.2.0、three_goals 1.2.0、goals 1.3.0。位置の記録（CSV）の見出しも、英語では英語になる。tools/verify_robot_profile.py に言語の確かめを足した。
  Program messages (terminal, log window, log files, launch and test scripts) can now be shown in English or Japanese. English is the default; use `--lang ja` or `GOALNAV_LANG=ja` for Japanese (new common/i18n.py and common/lang.sh). Log tags switch too, for example `[found]` (`[発見]`). Add `--lang ja` to keep the previous Japanese output. two_goals 1.2.0, three_goals 1.2.0, goals 1.3.0. The CSV header is in English too when English is chosen. tools/verify_robot_profile.py checks the language selection.


## 2.1.0 — 2026-12-16

- 英語版の README を足した（最上位の README.en.md と、worlds・navigators・robots・missions の各 README.en.md）。日本語の README から、互いに切り替えのリンクを付けた。two_goals 1.1.4、three_goals 1.1.5、goals 1.2.1。図解（ALGORITHM.md）・TESTING.md・プログラムの表示は日本語のまま。robots/README.md の「非公開なので clone に認証が要る」を、公開に合わせて直した。
  Added English editions of the READMEs (top level and worlds, navigators, robots and missions) with language links. two_goals 1.1.4, three_goals 1.1.5, goals 1.2.1. ALGORITHM.md, TESTING.md and program messages remain in Japanese. robots/README.md no longer says the repository is private.

## 2.0.0 — 2026-12-16

- 公開用のリポジトリ ros2GoalNavigation として出し直した。置き場所の例が `C:\5garashi.com.programs\ros2` から `C:\5garashi.com.programs\ros2GoalNavigation` に変わり、README・各スクリプトの説明のコマンドのパスも変わった（使い方が変わるため、1 つ目の数字を上げた）。移り方: 新しい場所に clone し直し、コマンドのパスの `ros2` を `ros2GoalNavigation` に読み替える。スクリプトの引数と動きは 1.18.1 と同じ。
  Republished as the public repository ros2GoalNavigation. The example location and the paths in the commands changed; arguments and behaviour are the same as 1.18.1. To migrate, clone to the new location and replace `ros2` with `ros2GoalNavigation` in command paths.
- LICENSE（MIT）、NOTICE（他から作ったファイルと出典）、LICENSES/Apache-2.0.txt を足した。
  Added LICENSE, NOTICE and the Apache-2.0 text.
- README に「0. 準備する」（必要なもの、置く場所、ros2_env.sh を写す）を足し、作者の PC だけに当てはまる書き方を直した。学習と機材の検討の資料は、公開しないため外した。
  Added "0. Setup" to the README, reworded author-specific text, and removed the private study notes.

## 1.18.1 — 2026-12-16

- README の冒頭を、初めて読む人向けの説明に直し、「画面の例」（「5」の世界、three_goals の Gazebo・RViz2・ログの窓）を足した。画像は docs/images/。
  Rewrote the README introduction for first-time readers and added screenshots.

## 1.18.0 — 2026-12-16

- Gazebo で Hiwonder MentorPi M1 を動かせるようにした。モデル robots/mentorpi_m1/（model.sdf・bridge.yaml。見た目の 3D データと車輪・LiDAR の位置は Hiwonder/MentorPi-ROS（MIT）から）と、ロボットの設定 mentorpi_m1_sim を足した。速さの指令は実物と同じ /controller/cmd_vel の Twist。
  Added a Gazebo model of the Hiwonder MentorPi M1 and the mentorpi_m1_sim profile.
- 世界の起動のファイル（pentagon・five）が、環境変数 ROBOT_PROFILE でロボットを選んで置くようにした（common/robot_spawn.py）。scripts/goal_demo.sh と missions/goals/run.sh に `--robot` を足した。verify_nav.sh と goals の verify.sh は ROBOT_PROFILE に従う。two_goals・three_goals は TurtleBot3 burger に固定した。
  The world launch files and scripts now choose the robot with ROBOT_PROFILE / --robot.
- ロボットの設定に gz_model（Gazebo の中のモデルの名前）を足した。mentorpi_m1 の LiDAR の位置と高さを、公式の形のファイルの値（後ろへ 0.012 m、床から 0.143 m）に直した。
  Added gz_model to the profiles and corrected the MentorPi LiDAR position.

## 1.17.0 — 2026-12-16

- 実物のロボットで動かす形を足した。`simulated: false` のロボットでは、世界を `--world` で指定し（無いと止まる）、Gazebo の目印を置かず、ゴールの位置を「出発点から前へ ○ m、左へ ○ m」とログに出して、人が棒を置くのを待つ（`--no-wait` で待たない）。時間は実際の時間だけを出す。
  Added a real-robot mode for robots with `simulated: false`.
- Hiwonder MentorPi M1 の仮の設定（robots/mentorpi_m1.yaml）と、実物を動かす部屋の世界（worlds/room）を足した。robots/README.md に、実物で動かす形と、MentorPi M1 で動かす手順（まだ試していない）を書いた。
  Added the MentorPi M1 profile, the room world, and the steps to run on the real robot.
- tools/verify_robot_profile.py に、実物の形の確認（`--world` が無いと止まる、Gazebo の gz の部品が無くても読み込める）を足した（30 項目）。
  Added real-mode checks to verify_robot_profile.py.

## 1.16.1 — 2026-12-16

- ロボットの設定を Gazebo を使わずに確かめる tools/verify_robot_profile.py を足し、TESTING.md の「2-2. ロボットの設定の確認」に書いた（27 項目、RESULT: OK）。
  Added tools/verify_robot_profile.py and its section in TESTING.md.

## 1.16.0 — 2026-12-16

- ロボットの設定（robots/<名前>.yaml）を足した。半径・レーザーの位置・速さの上限・加速の上限・トピックの名前と型（TwistStamped か Twist）・シミュレーション時間を使うかを、`--robot 名前` か環境変数 `ROBOT_PROFILE` で切り替える。省略時の turtlebot3_burger は、これまでの値と同じ。Waveshare UGV Rover の仮の設定（ugv_rover）も足した。common/nav_base.py・navigators/gridmap・navigators/reactive・missions の navigator.py が、設定から読むようにした。
  Added robot profiles (robots/*.yaml), selected with --robot or ROBOT_PROFILE.

## 1.15.0 — 2026-12-16

- missions/goals を足した。ゴールの数・必ず置くか・ゴールの座標をロボットのルールに渡すか・地図を作るか（gridmap・reactive）を引数で選び、three_goals・two_goals・explore・gridmap・reactive の課題を 1 つのプログラムで動かせる。塀で囲んだゴールは「行けない」と判断する。区画の版は 1.0.0（missions/goals/CHANGELOG.md）。README の使い方のまとめ・フォルダー・使い分け・コマンドの例に足した。
  Added missions/goals, one program for the single and multi-goal tasks.

## 1.14.2 — 2026-12-16

- 「ゴールの位置を教える・教えない」という言い方を、「ゴールの座標をロボットのルールに渡す・渡さない」に改めた（README、navigators/ の README と図解、missions/three_goals の README）。何が起きているかが、具体的に分かるようにするため。
  Docs: "tell the goal" is now "pass (or not pass) the goal coordinates to the rule".

## 1.14.1 — 2026-12-16

- README の「8. プログラムの構成」に「scripts/ と missions/ の使い分け」を足した。2 つのフォルダーの違いと、新しく足すときにどこへ置くかの目安を表にした。
  README: explains when to use scripts/ and when to use missions/.

## 1.14.0 — 2026-12-16

- README の末尾に「10. コマンドの例（すべての引数）」を足した。goal_demo.sh・missions/two_goals/run.sh・missions/three_goals/run.sh・log_viewer.ps1・試験の道具について、使える引数をすべて付けた例と、引数ごとの意味と省略時の値を書いた。
  README: added full-option command examples for every script, with the meaning and default of each option.

## 1.13.0 — 2026-12-16

- README の「1. 起動する」に「画面の操作（Gazebo Sim と RViz2）」を足した。拡大・縮小、平行移動、回転、初めの視点に戻す、真上から見る、などの操作を表にした。Gazebo は公式の説明で、RViz2 は作者の PC の RViz2 が出す操作の説明で確かめた。「使い方のまとめ」から案内した。
  README: added mouse controls for Gazebo Sim and RViz2 (zoom, pan, rotate, reset view).

## 1.12.1 — 2026-12-16

- README の「一般的な言葉との対応」を「ロボット工学の用語との対応」に改めた。表の列の名前と補足も、「一般的な言葉」ではなく「ロボット工学の用語」「計算機科学の用語」と書くようにした（「一般的な言葉」では、ほとんどの英単語が当てはまるため）。
  README: renamed the glossary to "robotics terms" and named the field of each term.

## 1.12.0 — 2026-12-16

- README の「8. プログラムの構成」に「使っている出来合いのモジュール」を足した。ROS 2・Gazebo・TurtleBot3 のパッケージ、ROS 2 の Python の部品とメッセージの型、Python のライブラリー、OS の道具について、版、何をするものか、このアプリでの使い方を書いた。入っているが使っていないもの（Nav2・Cartographer）も書いた。
  README: lists the ready-made modules the app uses (ROS 2, Gazebo, TurtleBot3 packages, Python libraries, OS tools) and how each is used.

## 1.11.0 — 2026-12-16

- README の「8. プログラムの構成」に「使っている一般的なアルゴリズム」を足した。推測航法、時刻による位置の補間、占有格子地図の更新、膨張、A*、先の点を追う経路追従、向きを順に試す障害物回避、フロンティアの検出と連結成分、幅優先探索、スキャンの分割、観測の対応づけと確定の 11 個について、一般的な説明、このアプリでの使い方（場所と数値）、一般的なものとの違いを書いた。
  README: explains the 11 common algorithms the rules use, how this app uses them, and how they differ from the usual forms.

## 1.10.0 — 2026-12-16

- README の「8. プログラムの構成」に「一般的な言葉との対応」を足した。ルールの名前、位置と地図、道の計画と走り方、探索と目印、試験と記録について、このアプリの言葉と、ロボットの分野・ROS 2・Nav2 の一般的な言葉を対応させた。「ルールの違い」から案内した。
  README: added a glossary that maps the plain words used in this app to common robotics, ROS 2 and Nav2 terms.

## 1.9.2 — 2026-12-16

- explore の図解（ALGORITHM.md）と navigator.py の説明の「世界の形」を「建物の配置」に改め、README と同じ言い方にそろえた。
  explore: ALGORITHM.md and navigator.py now say "building layout", as the README does.

## 1.9.1 — 2026-12-16

- README の「ルールの違い」に「前もって知っていること（まとめ）」を足し、reactive・gridmap・explore のそれぞれについて、建物の配置とゴールの位置を前もって知っているかを明記した。`--nav` の説明、比べる表、各ルールの節の書き出し、navigators/ の各 README の書き出しも、同じ書き方にそろえた。
  README: states for each rule whether the robot knows the building layout and the goal position in advance.
- 直した: README の本文の版が 1.8.4 のままだった（ヘッダーは 1.9.0）。CHANGELOG のヘッダーの版も 1.8.4 のままだった。
  Fixed: the version shown in the README body and the CHANGELOG header was still 1.8.4.

## 1.9.0 — 2026-12-15

- すべてのルールに出来事のログを足した。reactive（`[回避]`・`[行き詰まり]`）、gridmap（`[計画]`・`[道なし]`・`[後退]`・`[地図]`）、explore（`[境目]`・`[あきらめ]`・`[見回し]`・`[候補]`・`[発見]`・`[到着]`）。どのルールも nav_base が `[配置]`・`[開始]`・2 秒ごとの `[状態]`・`[到着]`・`[時間切れ]`・`[結果]`・`[終了]` を書く。ログは `logs/ルール-日時.log` に残す（git には入れない）。
  Added event logs to every rule, written to logs/<rule>-<date>.log.
- goal_demo.sh が「ロボットのログ」の窓を開き、ログを走っている間に流すようにした（`--no-viewer` で開かない）。窓と、それを開く関数を common/log_viewer.ps1・common/log_viewer.sh に置き、missions/two_goals（1.1.0）と missions/three_goals（1.1.1）も使う。ログを書く部品 common/runlog.py を足した。
  goal_demo.sh opens a live log window (common/log_viewer.ps1), shared with the missions.
- nav_base の引数に `--log-dir`・`--log-name` を足した。
  Added --log-dir and --log-name to every navigator.

## 1.8.4 — 2026-12-15

- README の「3. ランダムなゴールへ自動で向かわせる」に「ルールの違い」を足した。reactive・gridmap・explore について、ロボットが何を知っているか、見たものを覚えるか、動き方の手順、良い所と苦手な所、比べた結果、選び方を書いた。
  README: added a section that explains the differences between the reactive, gridmap and explore rules.

## 1.8.3 — 2026-12-15

- 直した: 回り続けると地図が崩れ、どこへも道がなくなって、回る → 下がるを繰り返すことがあった（gridmap・explore・missions/two_goals）。地図を書くときに、レーザーを測った時刻の位置ではなく、処理した時点の最新の位置を使っていたため（最大 0.2 秒のずれで、回っていると 6〜12°）。nav_base に位置の履歴と `pose_at()` を足し、gridmap の地図と explore の棒の見分けは、レーザーを測った時刻の位置を使うようにした。
  Fixed: the map was drawn with the latest pose instead of the pose at the scan's time, so turning smeared the walls and could block every path. The map and the pole detection now use the pose at the scan's stamp.
- gridmap に、45 秒で 0.5 m も動けなければ地図を消して見直す決まり（`LOST_TIME`・`LOST_MOVE`）を足した。explore と missions/two_goals も使う。
  gridmap forgets its map when the robot has not moved 0.5 m in 45 s (also used by explore and missions/two_goals).

## 1.8.2 — 2026-12-15

- gridmap と reactive のアルゴリズムの図解（navigators/gridmap/ALGORITHM.md・navigators/reactive/ALGORITHM.md）を足した。状態の移り変わり、シーケンス図、フローチャート、A* の手順（gridmap）、通れる向きの探し方（reactive）、行き止まりでの違い、クラス図、主な数値。図はすべて描けることを確かめた。
  Added diagram explanations of gridmap and reactive (ALGORITHM.md in each folder).

## 1.8.1 — 2026-12-15

- explore のアルゴリズムの図解 navigators/explore/ALGORITHM.md を足した（状態の移り変わり、シーケンス図、フローチャート、地図・棒・境目の図、クラス図、主な数値）。図は Mermaid で書き、すべて描けることを確かめた。
  Added navigators/explore/ALGORITHM.md, which explains the explore algorithm with Mermaid diagrams.

## 1.8.0 — 2026-12-14

- ルール explore を足した。ゴールの位置も世界の形も教えられずに、gridmap の地図で見ていない所（境目）を順に見に行き、レーザーで細い棒（ゴールの目印）を見分けて向かい、自分で着いたと判断して止まる。
  Added the rule explore: without being told the goal or the walls, it explores frontiers on the gridmap map, recognizes the goal pole with the lidar, drives to it and decides by itself that it has arrived.
- nav_base: `KNOWS_GOAL` を足した。False のルールでは、本当のゴールまでの距離で止めず、進み具合の表示に「(ロボットは知らない)」と書く。
  nav_base: added `KNOWS_GOAL`; rules that do not know the goal stop by their own decision.
- gridmap: 目指す点（`target_o`）と、地図に書かない点（`marker_o`）を差し替えられるようにし、道をたどる処理を `drive()` に分けた（動きは同じ）。
  gridmap: added the hooks `target_o` / `marker_o` and split `drive()` (same behavior).

## 1.7.0 — 2026-12-14

- 世界 five を足した。pentagon の中の 9 本の柱を、柱の直径と同じ厚さの壁でつなぎ、上から見て「5」の形にした（world.yaml の `inner_walls`）。
  Added the world five: the nine pillars of pentagon are joined by walls as thick as a pillar, forming a "5" seen from above.
- ルール gridmap を足し、goal_demo.sh の省略時のルールにした。見た壁を升目の地図に覚え、A* でゴールまでの道を計画する。reactive が five の袋で同じ失敗を繰り返した件への対処。
  Added the rule gridmap (occupancy grid + A*) and made it the default of goal_demo.sh; reactive kept repeating the same dead end in five.
- ルールの共通の土台 common/nav_base.py を足した（位置の推定、目印、表示、引数、終了コード）。reactive もこれを使うように書き直した（動きは同じ）。
  Added common/nav_base.py as the base of all rules; reactive now uses it (same behavior).
- RViz2 に、ロボットが作った地図（/nav_map）と計画した道（/nav_path）を出すようにした。RViz2 が設定のファイルを書き換えるため、goal_demo.sh は写しを使う。
  RViz2 shows /nav_map and /nav_path; goal_demo.sh passes a copy of the config because RViz2 may overwrite it.
- goal_demo.sh: 終わったときの「次のゴールへ」の案内に、選んだ世界とルール（`--world five` など）を付けるようにした。
  The "next goal" hint of goal_demo.sh keeps the chosen world and rule.
- verify_nav.sh: 種の代わりに `goal:X,Y` でゴールを決められるようにした。本当の位置の読み取りを 3 回まで試すようにした。
  verify_nav.sh accepts `goal:X,Y` instead of a seed and retries reading the true pose.

## 1.6.0 — 2026-12-14

- 世界とロボットのルールを、フォルダーごとに分けた。世界は worlds/<名前>/（README・world.yaml・make_world.py・world.sdf・launch.py）、ルールは navigators/<名前>/（README・navigator.py）、共通の部品は common/。
  Split worlds and robot rules into folders: worlds/<name>/, navigators/<name>/, and shared parts in common/.
- 世界の形の数値を world.yaml の 1 か所にまとめた。世界を作るスクリプト、起動のファイル、ルールのプログラムは、どれもここを読む（前は make_pentagon_world.py と goal_navigator.py の両方に書いていた）。
  World geometry is written once in world.yaml and read by the generator, the launch file and the navigators.
- 移した先: tools/make_pentagon_world.py → worlds/pentagon/make_world.py、worlds/pentagon_world.sdf → worlds/pentagon/world.sdf、launch/pentagon_world.launch.py → worlds/pentagon/launch.py、scripts/goal_navigator.py → navigators/reactive/navigator.py。元の世界は worlds/hexagon/ から起動できる。
  Moved files as listed; the original world is available as worlds/hexagon/.
- goal_demo.sh・verify_nav.sh に `--world`・`--nav` を足した。世界の呼び名 `world` は `hexagon` に替えた（`world` も当面使える）。
  goal_demo.sh and verify_nav.sh take `--world` and `--nav`; the world name `world` is now `hexagon` (the old name still works).
- hexagon の世界では、ゴールを探す範囲を壁の大きさに合わせたため、同じ種でも 1.5 までとは別のゴールになる。pentagon は同じ。
  In hexagon, goals for a given seed differ from 1.5 because the sampling area now follows the wall size; pentagon is unchanged.
- README: 世界とルールの一覧、「9. 世界とルールを足す」を足した。仕様は各フォルダーの README に移した。
  README lists worlds and rules and explains how to add them; specs moved to each folder's README.
- git で記録を始めた（手元だけ）。
  Started a local git repository.

## 1.5.2 — 2026-12-14

- README: 冒頭に「使い方のまとめ」（やりたいこと別のコマンド）を足し、「8. このフォルダーのファイル」を「8. プログラムの構成」（全体の流れ、goal_navigator.py の動き、各ファイルの意味、ライセンス）に書き直した。
  README: added a usage summary at the top and rewrote section 8 as "program structure" (data flow, how goal_navigator.py works, what each file does, licenses).
- .gitignore: Python が作る `__pycache__/` を足した。
  .gitignore: added `__pycache__/`.
- README: 「goal_navigator.py の仕様: ロボットが知っていること・知らないこと」を足した（地図を持たず、学習しない反応型であること、次の段階の方法）。
  README: added the spec of goal_navigator.py (reactive, no map, no learning) and the next stages.

## 1.5.1 — 2026-12-14

- goal_demo.sh: `--again`（起動し直さずに続ける）をなくし、毎回起動し直す形にした。続けると、それまでにたまった odom のずれ（使う人の画面で 4.5 m）を引き継ぎ、ゴールと違う所へ向かったため。起動し直すときに、前の goal_navigator も止めるようにした。
  goal_demo.sh: removed `--again`; every run restarts, because continuing inherited the accumulated odom drift (4.5 m in one case). A leftover goal_navigator is now stopped too.

## 1.5.0 — 2026-12-14

- 世界と RViz2 を起動し直し、ランダムなゴールへ向かわせるまでを 1 つのコマンドで行う scripts/goal_demo.sh と、ゴールの目印も表示する RViz2 の設定 rviz/goal_demo.rviz を足した。
  Added scripts/goal_demo.sh (restart the world and RViz2 and drive to a random goal in one command) and rviz/goal_demo.rviz (RViz2 view with the goal marker).

## 1.4.1 — 2026-12-14

- goal_navigator.py: ゴールの約 0.2 m 手前で回り続け、着けないことがあった。ゴールの目印の棒をレーザーが障害物として見ていたため。ゴールから 10 cm 以内の点を障害物にしないようにした。
  goal_navigator.py: the robot could circle about 0.2 m from the goal, because the lidar saw the goal marker's pole as an obstacle. Points within 10 cm of the goal are now ignored.
- goal_navigator.py: 向きを /imu（ジャイロ）から取り、進んだ距離を /odom から取るようにした。車輪だけでは、回るときの滑りで向きが 86° ずれたことがあった。
  goal_navigator.py: the heading now comes from /imu and the distance from /odom; wheel odometry alone once drifted 86 degrees in heading.
- tools/verify_nav.sh: 進み具合（時刻、2 秒ごとの「ゴールまで」）を流して表示するようにした。
  tools/verify_nav.sh now streams progress (timestamps and distance to the goal every 2 s).

## 1.4.0 — 2026-12-14

- ランダムなゴールへ障害物を避けて向かい、着いたら止まって時間を表示する scripts/goal_navigator.py と、その自動の確認 tools/verify_nav.sh を足した。
  Added scripts/goal_navigator.py (drive to a random goal while avoiding obstacles, stop, and show the time) and its automated check tools/verify_nav.sh.

## 1.3.0 — 2026-12-14

- 正五角形の壁の世界: 緑の六角形を外し、壁の 5 つの頂点に、一辺（底辺）を中心に向けた緑の五角柱を置いた。
  Pentagon world: replaced the green hexagon blocks with a green pentagonal column at each wall vertex, one edge (base) facing the center.
- tools/verify_sim.sh: 前の Gazebo が残っているときは、流さずに止まる（終了コード 2）ようにした。README の「動かないとき」に、その確かめ方と止め方を足した。
  tools/verify_sim.sh now stops (exit code 2) when another Gazebo is running; README explains how to find and stop it.

## 1.2.0 — 2026-12-14

- 五角形の壁に「5garashi.com」を刻んだ世界（worlds/pentagon_world.sdf）と、その起動のファイル（launch/pentagon_world.launch.py）、作るスクリプト（tools/make_pentagon_world.py）を足した。
  Added a world with a pentagon wall engraved with "5garashi.com", its launch file, and the script that generates it.
- tools/verify_sim.sh: 引数 `pentagon` で五角形の世界を確かめられるようにした。負荷が高いときに誤って不合格にならないよう、前進と RViz2 の確認を、条件がそろうまで待つ形にした。自分が起動した RViz2 だけを数えるようにした。
  tools/verify_sim.sh: added the `pentagon` option; the drive and RViz2 checks now wait for their conditions, and only count the RViz2 it started.

## 1.1.0 — 2026-12-14

- README.md の「動かないとき」に、柱にぶつけた後にロボットが回り続ける事象、odom のずれが残ること（仕様）、Gazebo のリセットでロボットが消えることの 3 点と、やり直す（リセット）手順を足した。
  Added to "Troubleshooting" in README.md: the robot spinning after hitting a pillar, odom drift that stays (by design), the Gazebo reset removing the robot, and steps to start over.

## 1.0.0 — 2026-12-13

- WSL2 上に Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、TurtleBot3 のシミュレーションを構築した。起動と再開の手順を README.md に書いた。
  Set up Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, and the TurtleBot3 simulation on WSL2, with start and resume steps in README.md.
- 環境を読み込む ros2_env.sh と、自動の確認 tools/verify_sim.sh、確かめ方の TESTING.md を足した。
  Added ros2_env.sh (environment), tools/verify_sim.sh (automated check), and TESTING.md.
