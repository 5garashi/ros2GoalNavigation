<!--
  ファイル名 / File: missions/goals/CHANGELOG.md
  概要 / Description: 統合したゴールのルールの版ごとの変更 / Changes in each version
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  版 / Version: 1.14.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 変更の記録 / Changelog（missions/goals）

この区画の版は、リポジトリ全体の版（最上位の VERSION）とは別に数えます。

## 1.14.0 — 2027-01-02

- 実物の MentorPi M1 で 3 つのゴールを探してタッチし、出発点へ戻る流れ `--flow --mover nav2`（flow.py）を足した。アルゴリズムと主な数値は FLOW.md にある。確度は、壁の一部とみなした候補（Nav2 の地図で、候補の中心から 4.5〜10.5 cm の輪に壁の升目が 8 個以上）を 0 にし、一度壁とした候補は 5 個以下に減るまで壁のままにする。ゴールと確定した候補は、壁の判定から外す。色を測る前に、レーザーで棒の距離に続く面の幅を測り、12 cm より広ければ壁として測らない。`test_flow.py`（196 項目）を足し、`test_classify.py` の確かめを 448 項目にした。
  Added `--flow --mover nav2` (flow.py), with which the real MentorPi M1 searches for three goals, touches them and returns to the start. The algorithm and main parameters are in FLOW.md. A candidate taken as part of a wall (8 or more wall cells of the Nav2 map in the ring 4.5 to 10.5 cm from its centre) is now given a confidence of 0 and stays classed as a wall until the count drops to 5 or fewer. A candidate confirmed as a goal is no longer checked against walls. Before measuring a colour, the robot measures with the laser how wide the surface at the pole's distance is, and does not measure it if it is wider than 12 cm (a wall). Added `test_flow.py` (196 checks); `test_classify.py` now has 448 checks.
- カメラの色は、同じゴールの候補が複数あるときの順を決めるのにだけ使うようにした（所有者の案。暗い部屋では色が薄れ、白い棒も黒っぽく写るため）。色だけで候補を外さない。見るたびに、ゴールの色への近さ（0〜1）を測って平均し、同じゴールの候補が複数あれば、近さの高い順に決める。決めた後でも、近さが 0.15 以上高い候補が見つかれば、そちらに決め直す（タッチした後なら、本数を数え直したときと同じく、タッチを取り消して戻る）。1.13.0 では、ゴールの色に見えない候補は、ほかに候補がなくても使わなかったため、Gazebo で光の当たらない側から見た白い棒（灰色に写る）を使わず G1 を飛ばし、実物では暗い部屋で黒っぽく写った白い G2 を飛ばした。深さの画像で背景を除くとき、棒の距離の点がある列の中で、距離の出ない点も使うようにした（深さの画像は床に近いほど写らず、白い棒も上の方しか距離が出ないため、1.13.0 では暗い部屋で白い棒を外して横の暗い所を測った）。全域を調べ終えてもゴールが決まらないときは、飛ばす前に、そのゴールの本数に 1 回でも見えたが決めるのに足りない候補を、近い順に数え直しに行くようにした（ログの `[確認]`。実物で、狭い部屋では出発点から見える所だけで 4 秒で「全域を調べ終えた」となり、そうした候補 8 個を残して G1 を飛ばしたため）。決めた候補へ近づけずに地図を作り直したとき、同じ本数のほかの候補があれば、1 回で繰り上げるようにした（前は 2 回）。決めた候補をカメラでまだ色を確かめられていないときは、ゴールの色と確かめた候補が見つかれば、そちらに決め直す（タッチした後は、確かめていない色を理由に取り消さない）。実物で、色を確かめていない遠くの G1 に近づけず 90 秒使い、白に見えた本物を後回しにしたため。全域を調べ終えた後に、タッチの前の数え直しでゴールを外すと、向かう先がなくなってプログラムが止まっていたのを直した（止まって、次の判断を待つ）。1 回のスキャンで、棒の間の 0.65 倍より近い 2 つの棒は、重なって見えた 1 本にまとめ、1 本の候補として残すようにした。前は 2 本としても 1 本としても数えなかったため、実物で、見る向きにほぼ一直線に並んだ G2 を 55 秒見落とし、別の物を G2 としてタッチした。カメラがあれば、タッチしたときの画像をログの横に残す（所有者の依頼）。走り終えたとき、すべての候補をログのファイルにだけ書く。`--camera-debug` で色を見た画像を残すとき、写しを取らずにカメラの画像そのものに枠を描いていたため、同じ画像で次に測る候補の色がずれることがあったのを直した。決めた候補がゴールの色と確かめられていなければ、タッチしに行く前に、カメラでまだ見ていない同じ本数の候補を、その場で回って見るようにした（実物で、1 本に 225 回見えた本物の G1 をカメラで一度も見ないまま、棚の下の暗い物を G1 としてタッチしたため）。タッチの前に見る候補は、そのたびに選び直す（実物で、G1 と決めた 0.5 秒にはほかの候補がなく、3.8 秒に候補になった本物の G1 を見なかったため）。止まって見るのは、色を判断できる 3 回を測れるまで（最大 6 秒）とし、測りきれなかった候補はもう 1 回見に行く（実物で、3 秒では 2 回しか測れず、白に見えた本物の G1 に替えなかったため）。見回りで止まっている間は、地図を作り直す判断（45 秒で 0.5 m 動けない）に数えない（実物で、見回りの時間でこの判断に当たり、数え終えた本物の G2 を近づけないとして外したため）。色を見る帯を左右に動かす幅を ±1.5 cm から ±3 cm にし、棒の距離は深さの画像で決め直すようにした（実物で走りながら見ると、レーザーから求めた棒の位置が数 cm ずれ、白い G2 の棒の横の暗い所を測って、白に見えた回数が 36 回中 0 回だった）。電灯の下で黄色っぽく写る白い棒も、白に見えるようにした（実物で、白い G2 の棒が色合い 37〜51°・鮮やかさ 0.29〜0.62 に写り、2 回の走行で白に見えた回数が 48 回中 0 回・3 回中 0 回だった。同じ色合いの床や段ボールは鮮やかさ 0.85〜0.96 なので、白としない）。黄色は、黄色っぽく写る白と分けるため、鮮やかさ 0.65 以上とした。カメラで色を見るのは、カメラから 0.4 m より先の候補だけにした（前は 0.25 m。実物で、カメラから 0.22〜0.34 m では白い棒の深さが出ず、横の暗い所を黒と測ったため。0.6〜0.8 m では白と見た）。本数の多いゴールのそばの候補を「その棒が隠れて少なく見えたもの」とする距離を、0.5 m に固定から、棒の間の 2.5 倍（下限 0.25 m）にした（実物で、棒の間 0.10 m のとき、G3 から 0.43 m の黒い G1 を G3 の一部として外し、棚の下の暗い物を G1 としてタッチしたため。棒の間 0.20 m では、これまでどおり 0.5 m）。決めた候補の色によらず、タッチの前に、カメラでまだ色を測れていない同じ本数の候補をすべて見るようにした（所有者の判断。実物で、黒への近さ 0.41 の棚の下の暗い物を「黒」と確かめたとして見回りをやめ、出発点のすぐそばにあった本物の黒い G1 を一度もカメラで見ずに、暗い物を G1 としてタッチしたため。暗い家具も黒に見える）。色の近さは、帯の近さから、帯の左右 2 cm 離れた幅 4 cm のまわりの近さを引いた「目立ち具合」で測るようにした（実物で、椅子のキャスターと影が黒への近さ 0.82、本物の黒い棒が 0.90 で分けられず、キャスターを G1 としてタッチしたため。目立ち具合では、画像で測ると、本物の棒 0.27、キャスター 0 以下）。ほかの候補を見ている途中でも、決めた候補がゴールの色と確かめられ、色の近さ（目立ち具合）が 0.4 以上になったら、見るのをやめてタッチしに行くようにした（所有者の依頼。実物で、すべての候補を見て回り、時間が 23 秒長くかかったため。本物の黒い棒は 0.45、キャスターは 0.17）。その本数に 30 回以上、かつ同じ本数のほかのどの候補の 10 倍以上見えた候補は、まわりの輪の調べを通らなくても候補にし、どちらも色を測れていなければ、少なく見えた候補から替えるようにした。同じ色の近さの候補は、見つけた順ではなく、見えた回数の多い順に選ぶ（所有者の判断。実物で、家具のそばの本物の G2 は 2 本に 1694 回見えたが輪の調べを通らず、2 本に 4 回しか見えなかった家具の下の物を G2 としてタッチしたため）。候補が少ない本数に 100 倍以上見えていれば、多い本数はたまたま並んだものとして数えないようにした（実物で、1 本に 2491 回、2 本に 3 回だけ見えた白い 1 本の棒を、白への近さが高いため G2 とし、本物の G2 へのタッチを取り消したため）。色を確かめていない候補から色を確かめた候補へ替えるのは、替える先の色の近さが 0.4 以上のときだけにした（実物で、黒への近さ 0.09 の物に替えたため）。見回りでは、決めた候補そのものも、色を測れていなければ見るようにした。ほかの候補は、その本数に 20 回以上見えたものだけを見る。1 つのゴールの見回りは、合わせて 30 秒までとした（所有者の判断。実物で、見回りを 13 回くり返して G1 だけで 108 秒かかり、色を一度も測らずに白い 1 本の棒を黒い G1 としてタッチし、300 秒で時間切れになったため）。目印のまわりにほかの棒があってはならない範囲を、0.35 m に固定から、棒の間の 1.75 倍（下限 0.20 m）にした（所有者の判断。実物で、棒の間 0.10 m の G2 が箱から約 0.3 m にあり、一度も候補にならなかったため。棒の間 0.20 m では、これまでどおり 0.35 m）。深さの画像で決め直した距離が、そのときレーザーが棒の向きに測った距離より 0.10 m 以上遠いときは、棒の後ろの壁や箱とみなし、深さの値がない点を使うようにした（実物で、白い紙を巻いた棒は深さが返らず、0.2 m 後ろの箱を棒の距離として、白い G2 を 14 回中 4 回しか白と見なかったため。直した後は 14 回中 14 回）。`--camera-debug` で、画像ごとに深さの画像と使った距離も `.npz` に保存するようにした。`test_classify.py` の確かめを 91 項目にした。
  Colour information from the camera is now used only to order several candidates of the same goal (the owner's idea: in a dark room colours fade, and even a white pole can look dark). A candidate is never dropped for its colour alone. Each time the camera sees a candidate, its closeness to the goal colour (0 to 1) is measured and averaged, and when a goal has several candidates, they are chosen in order of closeness. Even after one is chosen, if the robot finds another candidate whose closeness is at least 0.15 higher, it switches to that candidate (if it has already touched the first one, the touch is cancelled and the robot goes back, as when a marker is recounted). In 1.13.0, a candidate that did not look the goal colour was not used even when there was no other candidate, so in Gazebo a white pole seen from its unlit side (which looks grey) was not used and G1 was skipped, and on the real robot a white G2 that looked dark in a dim room was skipped. When the depth image is used to leave out the background, pixels without a distance are now also used in the columns that contain pixels at the pole's distance (the depth image has fewer distances closer to the floor, and a white pole has a distance only on its upper part, so in a dark room 1.13.0 left out the white pole and measured the dark area beside it). When a goal is not decided after searching the whole area, the robot now goes, before skipping it, to recount the candidates seen with the goal's number of poles at least once but not often enough to decide, nearest first (`[check]`, `[確認]`, in the log; on the real robot, in a small room the whole area was 'searched' from the start in 4 s, and G1 was skipped with eight such candidates left). When the robot cannot get near the chosen candidate and rebuilds the map, it now promotes another candidate with the same number of poles after one rebuild (two before). When the chosen candidate has not yet been colour-checked by the camera, the robot switches to a candidate confirmed to have the goal colour (after a touch, an unchecked colour does not cancel it). On the real robot, it spent 90 s failing to reach a far G1 candidate whose colour had not been checked, while the real one, which looked white, waited. Fixed a crash when a goal was dropped by the recount before touching after the whole area had been searched, leaving nothing to head for (the robot now stops and waits for the next decision). In one scan, two poles closer than 0.65 times the pole spacing are now merged into one pole seen overlapping, and kept as a one-pole candidate. Before, they were counted neither as two poles nor as one, so on the real robot a G2 lined up with the viewing direction was missed for 55 s, and another object was touched as G2. With a camera, the picture at each touch is saved next to the log (the owner's request). At the end of the run, every candidate is written to the log file only. Fixed `--camera-debug` drawing its boxes on the camera image itself instead of a copy, which could shift the colour measured next on the same image. If the chosen candidate has not been confirmed in the goal colour, before going to touch it the robot now turns on the spot to look at the other candidates with the same number of poles that the camera has not seen yet (on the real robot, the real G1, seen 225 times as one pole, was never seen by the camera, and a dark object under a shelf was touched as G1). The candidates to look at before a touch are now reselected each time (on the real robot, there was no other candidate when a candidate was taken as G1 at 0.5 s, so the real G1, which became a candidate at 3.8 s, was never looked at). The robot now stays stopped and keeps looking until it has taken the three measurements needed to judge the colour (up to 6 s), and goes to look once more at any candidate for which it could not complete the measurements (on the real robot, only two measurements could be taken in 3 s, so the robot did not switch its target to the real G1, which looked white). Time spent standing still during this look-around no longer counts toward the condition for rebuilding the map (moving less than 0.5 m in 45 s). On the real robot, the time spent looking around met this condition, and the real G2, whose poles had already been counted, was dropped after being judged impossible to approach. The colour strip now slides ±3 cm instead of ±1.5 cm, and the pole distance is redetermined from the depth image (on the real robot, when the robot looked while moving, the pole position obtained from the laser was off by a few centimetres, so the dark area beside the white G2 poles was measured, and the poles were judged white in 0 of 36 views). White poles that look yellowish under electric lighting are now also judged white (on the real robot, the white G2 poles appeared with a hue of 37–51° and a saturation of 0.29–0.62; in two runs they were judged white in 0 of 48 views in one run and 0 of 3 in the other. The floor and cardboard of the same hue have a saturation of 0.85–0.96, so they are not judged white). To distinguish yellow from white that looks yellowish, yellow now needs a saturation of at least 0.65. The camera now checks the colour only for candidates more than 0.4 m in front of it (previously 0.25 m; on the real robot, at 0.22–0.34 m from the camera no depth reading was obtained for the white poles, so the dark area beside them was judged black, whereas at 0.6–0.8 m the poles were judged white). A candidate near a goal with more poles is taken as that same goal with a pole hidden (so that it looks as if it had fewer poles) only within 2.5 times the pole spacing (at least 0.25 m), instead of a fixed 0.5 m (on the real robot, with a pole spacing of 0.10 m, a black G1 0.43 m from G3 was mistaken for part of G3 and rejected, and the robot touched a dark object under a shelf as G1; with a pole spacing of 0.20 m, the distance remains 0.5 m, as before). Whatever the colour of the chosen candidate, before touching it the robot now looks at every other candidate with the same number of poles whose colour the camera has not yet measured (the owner's decision; on the real robot, a dark object under a shelf whose closeness to black was 0.41 was treated as confirmed black, so the robot stopped looking around, never once saw with its camera the real black G1 right next to the starting point, and touched the dark object, mistaking it for G1; dark furniture can also look black). Colour closeness is now measured as how much the strip stands out: the closeness of the strip minus that of its surroundings, 4 cm wide and 2 cm to its left and right (on the real robot, a chair castor in shadow had a closeness to black of 0.82 and the real black pole 0.90, so they could not be told apart, and the castor was touched as G1; measured on the pictures, how much they stand out is 0.27 for the real pole and 0 or less for the castor). Even while looking at the other candidates, the robot now stops and goes to touch the chosen candidate once it has been confirmed to match the goal colour with a colour closeness (how much it stands out) of 0.4 or more (the owner's request; on the real robot, looking at all the candidates took 23 s longer; the real black pole scored 0.45 and the castor 0.17). A candidate seen with a number of poles at least 30 times, and at least 10 times as often as any other candidate with that number, is now used even if it fails the ring check, and replaces a candidate seen less often when neither colour has been measured. Candidates with the same colour closeness are now chosen in order of how often they were seen, not in the order they were found (the owner's decision; on the real robot, the real G2 beside furniture was seen as two poles 1694 times but failed the ring check, and an object under furniture seen as two poles only 4 times was touched as G2). A higher pole count is no longer counted when the candidate was seen with fewer poles at least 100 times as often; it is taken as poles lined up by chance (on the real robot, a single white pole seen 2491 times as one pole and only 3 times as two poles was taken as G2 for its closeness to white, and the touch of the real G2 was cancelled). The robot now switches from a candidate whose colour has not been checked to a colour-checked one only if the latter's colour closeness is 0.4 or more (on the real robot, it switched to an object with a closeness to black of 0.09). When looking around, the robot now also looks at the chosen candidate itself if its colour has not been measured, and looks only at other candidates seen with that number of poles at least 20 times. Looking around for one goal now takes at most 30 s in total (the owner's decision; on the real robot, the robot looked around 13 times, spent 108 s on G1 alone, touched a single white pole as the black G1 without ever measuring its colour, and ran out of time at 300 s). The range around a marker within which no other pole may be seen is now 1.75 times the pole spacing (at least 0.20 m) instead of a fixed 0.35 m (the owner's decision; on the real robot, a G2 with a pole spacing of 0.10 m stood about 0.3 m from a box and never became a candidate; with a pole spacing of 0.20 m the range remains 0.35 m, as before). When the distance found in the depth image is at least 0.10 m farther than the distance the laser currently measures in the pole's direction, it is now taken as a wall or box behind the pole, and the pixels with no depth value are used instead (on the real robot, a white pole wrapped in paper returned no depth, the box 0.2 m behind it was taken as the pole's distance, and the white G2 looked white in only 4 of 14 camera views; afterwards, in 14 of 14). `--camera-debug` now also saves the depth image and the distances used, in a `.npz` file next to each picture. `test_classify.py` now has 91 checks.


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
