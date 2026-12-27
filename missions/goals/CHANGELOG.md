<!--
  ファイル名 / File: missions/goals/CHANGELOG.md
  概要 / Description: 統合したゴールのルールの版ごとの変更 / Changes in each version
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  版 / Version: 1.13.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 変更の記録 / Changelog（missions/goals）

この区画の版は、リポジトリ全体の版（最上位の VERSION）とは別に数えます。

## 1.13.0 — 2026-12-27

- カメラで目印の色を確かめるようにした。レーザーで見つけた候補の位置を、カメラの画像の中へ写し、棒の色を見る。目印の色は `--colors c1,c2,c3`（black・white・red・blue・yellow・green）で選ぶ。省略時は 3 つとも黒（実物の目印 goalMarker の色）。Gazebo の目印の色も、これに合わせる。色が違う候補は、そのゴールに決めない。色が合う候補は先に決め、黒でなければ、壁や箱のそばにあっても決める。深さの画像があれば、棒の距離の点だけを使い、背景の色を数えない。ロボットが速く回っている間と、棒が手前のものに隠れているときは数えない。`--no-camera` で使わない。`--camera-debug DIR` で、色を見た画像を保存する。ロボットの設定に `camera` がなければ、これまでどおりレーザーだけで決める。
  The rule now checks marker colours with the camera. Each candidate found by the laser is projected into the camera image, and the colour of the pole is checked. Marker colours are chosen with `--colors c1,c2,c3` (black, white, red, blue, yellow, green); the default is black for all three, the colour of the real goalMarker markers. The Gazebo markers use the same colours. A candidate of the wrong colour is not used for that goal. Candidates of the right colour are chosen first, and, unless the colour is black, they are accepted even next to a wall or a box. When a depth image is available, only the pixels at the pole's distance are used, so the background colour is not counted. Colours are not counted while the robot is turning fast, or when the pole is hidden by something in front. `--no-camera` turns this off. `--camera-debug DIR` saves the images used to check colours. If the robot profile has no `camera`, the rule decides with the laser only, as before.
- タッチの前の確かめで候補が違うと分かったら、そのゴールの次の候補を繰り上げて、すぐに向かうようにした（ログの `[繰り上げ]`）。探しているゴールの候補がないとき、そのゴールの色に見えたのに棒が少なく見えた候補の横へ行き、本数を見直すようにした（ログの `[確認]`）。
  When the check before touching shows that a candidate is wrong, the next candidate for that goal is promoted and the robot heads for it at once (`[promote]`, `[繰り上げ]`, in the log). When there is no candidate for the goal being searched for, the robot goes beside a candidate that looked the right colour but showed too few poles, and counts its poles again (`[check]`, `[確認]`, in the log).
- タッチしたとき、ロボットの設定に `buzzer` があれば、ゴールの番号の回数だけブザーを鳴らすようにした（MentorPi M1）。
  On a touch, the robot beeps as many times as the goal number if the robot profile has a `buzzer` (MentorPi M1).
- 実物で、棒の形に見えたすべての候補のまわりを、レーザーに写らない台の分だけ通らないようにした（ロボットの半径 + 台の半径 + 3 cm）。2026-12-27、ほかの黒い棒の台にぶつかったため。
  On a real robot, the robot now does not pass within robot radius + base radius + 3 cm of any pole-like candidate, allowing for its base, which the laser does not see. On 2026-12-27 it hit the base of another black pole.
- RViz2 のゴールの円と見つけた位置の球は、目印の色によらず G1 赤・G2 青・G3 黄にした（黒は暗い背景で見えないため）。`test_classify.py` の場面を 15 にした。
  In RViz2, the goal circles and the spheres for found goals are now G1 red, G2 blue and G3 yellow whatever the marker colours (black is hard to see on the dark background). `test_classify.py` now has 15 scenarios.

## 1.12.0 — 2026-12-27

- 目印の候補の本数を、「決めるのに足りる回数（1 本なら 5 回、2・3 本なら 3 回）見えた本数のうち、いちばん大きい本数」で数えるようにした。ゴールの番号を決めるとき、タッチの前に本数を確かめるとき、`--known` で棒に合わせるときに使う。これまでは、1・2 回しか見えていない多い本数でも数えていたため、実物で次のことが起きた: 2 本に 3 回見えなかった物を、「2 本」とログに書いたうえで G1 としてタッチした。一度でも 3 本に見えた G2 の候補が、G2 にも G3 にも決まらなくなるおそれがあった。
  A marker candidate's pole count is now the highest pole count among those seen often enough to decide (5 sightings for 1 pole, 3 sightings for 2 or 3 poles). It is used to decide the goal number, to check the pole count before touching, and to align with the poles with `--known`. Before, a higher pole count was used even if it had been seen only once or twice. On the real robot, it logged an object as "2 poles" and then touched it as G1, even though the object had been seen as 2 poles on fewer than 3 occasions. A G2 candidate seen as 3 poles even once might also no longer be classifiable as either G2 or G3.
- ゴールを「無い」と判断したとき、その本数に見えて使わなかった候補を、本数ごとの見えた回数と理由をつけて `[候補]` に書くようにした。
  When a goal is judged missing, each candidate seen with the goal's number of poles but not used is logged as `[candidate]` (`[候補]`), with the number of sightings for each pole count and the reason.
- 試験 `test_classify.py`（Gazebo を使わない）を足した。README に、実物で目印を置くときの注意（壁・箱・家具から 30 cm 以上離す、細い物を近くに置かない）を足した。
  Added `test_classify.py`, a test that does not use Gazebo. Added cautions on placing markers for real runs to the README (at least 30 cm from walls, boxes and furniture; no thin objects nearby).

## 1.11.0 — 2026-12-27

- 実物で、進んだ距離を測るトピック（ロボットの設定の `topics.position`。MentorPi M1 は `/odom_rf2o`）が出ていないときは、起動のコマンドを示して止まるようにした。距離の測り方は、全体の common/nav_base.py の変更による。全体の 3.5.0。
  On a real robot, the rule now shows the start command and stops if the topic that measures the distance moved (`topics.position` in the robot profile; `/odom_rf2o` on the MentorPi M1) is not being published. The distance measurement itself comes from the change to common/nav_base.py. Repository 3.5.0.


## 1.10.1 — 2026-12-27

- 実物のロボットで、出発点（ゴールを乱数で選ぶときの基準）を、`/odom` の位置ではなく、部屋の世界の出発点にした。位置の推定の原点を走り始めた所にする、全体の common/nav_base.py の直しに合わせた。全体の 3.4.2。
  On a real robot, the start point (the reference for picking goals at random) is now the room world's start point, not the `/odom` position, to match the fix in common/nav_base.py that makes the pose where the run starts the origin of the pose estimate. Repository 3.4.2.


## 1.10.0 — 2026-12-24

- 実物のタッチの距離に使う、ゴールの中心から目印の台の縁までの上限（`MARKER_BASE_R`）を、引数 `--marker-reach m`（0〜0.30、省略時 0.095）で変えられるようにした。goalMarker 以外の台を使うとき用。ログの `[配置]` に、使った値と止まる距離（小数 3 桁）が出る。Gazebo では使わない（0.06 m のまま）。全体の 3.4.0。
  The upper limit of the distance from the goal centre to the edge of the marker base (`MARKER_BASE_R`), used for the touch distance on a real robot, can now be set with `--marker-reach M` (0 to 0.30; default 0.095), for bases other than goalMarker. `[setup]` in the log shows the value used and the stop distance (three decimals). Not used in Gazebo (still 0.06 m). Repository 3.4.0.


## 1.9.2 — 2026-12-24

- 実物のタッチの距離に使う `MARKER_BASE_R` を、0.09 m から 0.095 m にした。意味も「台の半径の上限」から「ゴールの中心から台の縁までの上限」に改めた。goalMarker 0.2.0 の G2 は、G3 の溝 2 本を使うため、2 本の棒の真ん中（ゴールの中心）が台の中心から 28.9 mm ずれ、最も遠い縁まで 92.9 mm になり、0.09 m では体と台の間が 30 mm より狭くなる向きがあったため。MentorPi M1 で 0.26 m から 0.265 m。Gazebo では変わらない（0.06 m）。区画の VERSION と README の版の表示が古いまま（1.7.0・1.6.0）だったので、あわせて直した。全体の 3.3.2。
  Raised `MARKER_BASE_R`, used for the touch distance on a real robot, from 0.09 m to 0.095 m, and redefined it from "upper limit of the marker base radius" to "upper limit of the distance from the goal centre to the edge of the base". In goalMarker 0.2.0, G2 uses two of the G3 slots, so the midpoint of its two poles (the goal centre) is 28.9 mm from the centre of the base and the farthest edge is 92.9 mm away; with 0.09 m, the gap between the robot body and the base could be less than 30 mm in some directions. For the MentorPi M1, the distance goes from 0.26 m to 0.265 m. Gazebo is unchanged (0.06 m). The section's VERSION file and the version shown in the README were out of date (1.7.0 and 1.6.0) and were corrected too. Repository 3.3.2.


## 1.9.1 — 2026-12-23

- Gazebo の棒の形に `POLE_SHAPE=l18`（脚 18 mm の L 字の柱）を足した。実物の目印（goalMarker）の形。脚 25 mm 以上の L 字の柱は、2 本の脚の先を結ぶ向きから見ると、1 本の奥行きが上限 3 cm を超える（脚 25 mm で 33.7 mm、360° のうち 50°）ため、18 mm（最大 23.9 mm）にした。全体の 3.3.1。
  Added `POLE_SHAPE=l18` (an L-shaped pole with 18 mm legs) for the poles in Gazebo; this is the shape of the real markers (goalMarker). Viewed along the line joining the tips of the two legs, an L-shaped pole with legs of 25 mm or more exceeds the 3 cm depth limit for a single pole (33.7 mm for 25 mm legs, over a 50° range out of 360°), so 18 mm legs (at most 23.9 mm) were chosen. Repository 3.3.1.


## 1.9.0 — 2026-12-23

- Gazebo の棒の形を、試験のために変えられるようにした（環境変数 `POLE_SHAPE`: `round`・`l25`・`l30`。省略時は今までどおり円柱）。`l25`・`l30` は脚 25・30 mm、厚さ 2 mm の L 字の柱で、向きは 1 本ずつランダム。実物の目印を 3D プリンターで刷りやすい L 字にしても見分けられるかを確かめるため。全体の 3.3.0。
  The shape of the poles in Gazebo can now be changed for tests (environment variable `POLE_SHAPE`: `round`, `l25` or `l30`; the default is the cylinder, as before). `l25` and `l30` are L-shaped poles (angle sections) with 25 or 30 mm legs, 2 mm thick, each at a random orientation. This checks whether the poles can still be detected when the real markers are made with L-shaped poles, which are easy to 3D-print. Repository 3.3.0.


## 1.8.0 — 2026-12-23

- 実物のロボットでは、ゴールの中心まで行かず、手前で止まった所をタッチとするようにした。距離は「ロボットの半径 + 目印の台の半径の上限 0.09 m + 0.03 m」（MentorPi M1 で 0.26 m。`MARKER_BASE_R`・`TOUCH_MARGIN`）で、ログの `[配置]` に出る。Gazebo の目印は見た目だけでぶつからないが、実物の棒と台は本物なので、中心（0.06 m 未満）まで行くとぶつかる。Gazebo では変わらない（0.06 m）。全体の 3.2.0。
  On a real robot, the robot no longer drives to the goal centre: it stops short and counts that as a touch. The touch distance is "robot radius + upper limit of the marker base radius 0.09 m + 0.03 m" (0.26 m for the MentorPi M1; `MARKER_BASE_R`, `TOUCH_MARGIN`) and is shown in `[setup]` in the log. The Gazebo markers are visual only, but real poles and bases are solid, so driving to within less than 0.06 m of the centre would hit them. In Gazebo, the distance remains 0.06 m. Repository 3.2.0.


## 1.7.0 — 2026-12-17

- 目印の位置の推定を、新しい観測ほど重く見るようにした（最初の 10 回は平均し、その後は新しい観測を 1/10 の重さで混ぜる。全体の 3.1.0）。長く走ってロボットが思う自分の位置がずれたとき、前に何度も見た目印の位置が古いまま残り、タッチの判断が本当の位置から外れていた（mod_five、`--speed max` で、G2 の 0.22 m 手前で止まった）。
  The estimate of a marker's position now gives more weight to newer observations (the first 10 observations are averaged; after that, each new observation is blended in with a weight of 1/10; repository 3.1.0). When the robot's own position estimate drifted during a long run, the position of a marker seen many times earlier stayed at its old value, and the touch decision missed the true position (on mod_five with `--speed max`, the robot stopped 0.22 m short of G2).


## 1.6.0 — 2026-12-17

- two_goals と three_goals のプログラムを、この区画にまとめた（全体の 3.0.0）。two_goals・three_goals の run.sh と verify.sh は、この区画のものを呼ぶ。three_goals の図解（ALGORITHM.md）を移し、goals の省略時の動きの図解とした。navigator.py は変えていない。
  The programs of two_goals and three_goals were merged into this folder (repository 3.0.0). The run.sh and verify.sh of two_goals and three_goals call the ones in this folder. The three_goals diagrams (ALGORITHM.md) moved here as the diagrams of the default behaviour of goals. navigator.py was not changed.


## 1.5.0 — 2026-12-17

- `--speed m/s`（共通。最上位の 2.5.0）で進む速さの上限を変えられるようにした。使った速さをログの `[配置]` に書く。目印を見直す位置に着けないときの時間（25 秒）は、0.20 m/s より遅いとき伸ばす。reactive で歩き回る速さも、`--speed` の 0.9 倍になる。
  The forward speed limit can be set with `--speed SPEED` (m/s) (shared; repository 2.5.0). The speed used is written to `[setup]` in the log. Below 0.20 m/s, the timeout before giving up on reaching a viewpoint for re-checking a marker (25 s) is stretched. The wandering speed of reactive also becomes 0.9 × `--speed`.


## 1.4.0 — 2026-12-17

- 「全域を調べ終えた」の判断を早めた: 境目が無くなったら、その場で回らずに止まって 2 秒待つ（前は 13 秒回った）。着けずにあきらめた境目の確かめ直しはその場で行い、もう境目でなければ待たずに判断する（前はもう 1 回回った）。3.0 m 以内からはまだレーザーで見ていない所（3.0 m より遠くからだけ見た所。地図にはあるが棒を探していない所）も、まだ見ていない所に数え、その境目も行き先にする。G1 なしの配置で「無い」の判断が 85.3 秒から 57.6 秒に、ゴールなしで停止が 90.0 秒から 61.3 秒になった。（explore の動き）
  The robot now decides sooner that it has searched the whole area: with no frontier left, it stops and waits for 2 s instead of turning in place for 13 s; frontiers that were given up without being reached are rechecked on the spot, and if none is a frontier any more it decides without waiting again (it used to turn once more). Places not yet seen by the laser from within 3.0 m (seen only from farther away: on the map but not yet searched for poles) also count as unexplored, so their borders become frontiers too. With G1 absent, "missing" is now decided at 57.6 s instead of 85.3 s; with no goals, the robot stops at 61.3 s instead of 90.0 s. (explore strategy)
- 棒が隠れて見えた目印で、ゴールを取り違える不具合を直した: G2 の 1 本が隠れて G2 のそばに「G1」の候補ができると、後で 2 本と数えても G1 の記録が残り、G1 としてタッチしていた（G1 を置かない配置で起きた）。本数の多い目印から 0.5 m 以内の、本数の少ない候補は使わず、前に決めた番号は外して探し直す。数えた本数がゴールの本数より多い目印にはタッチしない。
  Fixed goal misidentification when a pole of a marker was hidden: when one pole of G2 was hidden, a "G1" candidate appeared next to G2; the robot kept it as G1 and touched the marker as G1 even after later counting two poles (seen in a layout without G1). A candidate within 0.5 m of a marker with more poles, and having fewer poles itself, is now not used, and any goal number previously assigned to it is cleared so that goal is searched for again. A marker counted as having more poles than the goal has is not touched.


## 1.3.2 — 2026-12-16

- 英語のログで、ゴールをコンマで並べ（`(missing: G1, G3)`、`(unreachable: G2)`）、`true distances (unknown to the robot):` とした。日本語の「（G2 は行けない）」を「（G2 には行けない）」に直した。英語版 README のログの種類を英語のタグで書いた（全体 2.2.2）。
  English log: goals are listed with commas (`(missing: G1, G3)`, `(unreachable: G2)`), and the status line says `true distances (unknown to the robot):`. The English README names log lines by their English tags (repository 2.2.2).

## 1.3.1 — 2026-12-16

- 英語の表示と英語版 README の訳を、Codex の見直しに沿って直した（言い回しと用語。動きは変わらない）。
  Revised the English messages and the English README after a translation review by Codex (wording and terms only; behaviour unchanged).

## 1.3.0 — 2026-12-16

- 表示（ターミナル・ログの窓・ログのファイル）を英語と日本語で出せるようにした。省略時は英語、`--lang ja` で日本語（全体 2.2.0）。
  Messages can be shown in English (default) or Japanese with `--lang ja` (repository 2.2.0).


## 1.2.1 — 2026-12-16

- 英語版の README（README.en.md）を足し、README.md から切り替えのリンクを付けた。
  Added the English edition of the README (README.en.md) with language links.

## 1.2.0 — 2026-12-16

- run.sh に `--robot` を足した（`mentorpi_m1_sim` で Gazebo の MentorPi M1）。verify.sh は環境変数 ROBOT_PROFILE に従う。審判は、設定の gz_model のモデルの位置を読む。
  Added --robot to run.sh; the referee reads the model named by the profile's gz_model.

## 1.1.0 — 2026-12-16

- 実物のロボット（`--robot mentorpi_m1` など、`simulated: false`）で動かす形を足した。Gazebo の目印・塀・審判を使わず、ゴールの位置をログの `[配置]` に出して、人が棒を置くのを待つ（`--no-wait` で待たない）。結果は「結果（ロボットの判断）」として出す。`--world` が要る。
  Added a real-robot mode without Gazebo markers, fences or the referee.
- referee（Gazebo の gz の部品を使う）を、読み込めなくても起動できるようにした。実物のロボットの中には gz が無いため。
  The referee import is now optional, so the rule starts where gz is not installed.

## 1.0.2 — 2026-12-16

- TESTING.md に「3. 手で確かめること」（Gazebo の目印と塀、RViz2、ログの窓、飛ばすときのログ、起動し直し）を足した。プログラムは変えていない。
  Added the manual checks to TESTING.md.

## 1.0.1 — 2026-12-16

- ロボットの設定（最上位の robots/）に合わせ、/odom・/cmd_vel のトピックの名前を設定から読むようにした。歩き回る速さは、設定の速さの上限の 0.9 倍（burger では 0.18 m/s で、これまでと同じ）。ログの `[配置]` に、選んだロボットを書く。`--robot 名前` で切り替えられる。省略時の動きは変わらない。
  Topic names now come from the robot profile (--robot).

## 1.0.0 — 2026-12-16

- 統合したゴールのルールを作った（three_goals を元にした別の区画。three_goals・two_goals・navigators/ は残す）。`--count`（ゴールの数 1〜3）、`--all-present`（必ず置く）、`--known`（置いたゴールの座標をロボットのルールに渡す）、`--nav gridmap|reactive`（地図を作るか）の組み合わせで、three_goals・two_goals・explore・gridmap・reactive の課題を動かせる。
  Added the goals mission: one program for the single and multi-goal tasks, chosen with --count, --all-present, --known and --nav.
- `--known` のとき、渡された座標の近くに、そのゴールの棒が見えたら棒の位置に合わせ、見えなければ座標で判断する。`--no-pole` で棒を置かずに試せる。
  With --known, a pole seen near a passed coordinate is used; otherwise the coordinate. --no-pole places no poles.
- `--fence` で、ゴールをレーザーより高い塀で囲める。gridmap は、まだ見ていない所を通れるとしても道がない状態が 10 秒続き、地図を作り直しても同じなら「行けない」と判断して飛ばす。審判は、塀で囲まれたゴールをタッチしなくてよいゴールとして扱う。
  --fence surrounds goals with a fence; an enclosed goal is judged unreachable and skipped.
- `--nav reactive` で、地図を作らずに探せる。歩き回り方を `--wander random`（ランダムに進む）と `--wander wall`（壁に沿って進む）から選び、`--give-up`（省略時 300 秒）で「無い」「行けない」とみなす。
  --nav reactive searches without a map (--wander random or wall) and gives up after --give-up seconds.

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-27 JST
