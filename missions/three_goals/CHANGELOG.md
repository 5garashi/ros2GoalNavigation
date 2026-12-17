<!--
  ファイル名 / File: missions/three_goals/CHANGELOG.md
  概要 / Description: 3 つのゴールのルールの版ごとの変更 / Changes in each version
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-15
  版 / Version: 2.0.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 変更の記録 / Changelog（missions/three_goals）

この区画の版は、リポジトリ全体の版（最上位の VERSION）とは別に数えます。

## 2.0.0 — 2026-12-17

- プログラムを goals にまとめた（全体の 3.0.0）。run.sh と verify.sh は、goals に引数を足さずに呼ぶだけになった（goals は 1.4.0 を元にしているので、動きは同じ）。navigator.py・markers.py・referee.py は消し、ALGORITHM.md は goals へ移した。ログは missions/goals/logs/ に残る。`--robot` も選べる。
  The program was merged into goals (repository 3.0.0). run.sh and verify.sh now only call goals without adding any arguments of its own (goals is based on 1.4.0, so the behaviour is the same). navigator.py, markers.py and referee.py were removed and ALGORITHM.md moved to goals. Logs are kept in missions/goals/logs/. `--robot` can also be chosen.


## 1.4.0 — 2026-12-17

- `--speed m/s`（共通。最上位の 2.5.0）で進む速さの上限を変えられるようにした。使った速さをログの `[配置]` に書く。目印を見直す位置に着けないときの時間（25 秒）は、0.20 m/s より遅いとき伸ばす。
  The forward speed limit can be set with `--speed SPEED` (m/s) (shared; repository 2.5.0). The speed used is written to `[setup]` in the log. Below 0.20 m/s, the timeout before giving up on reaching a viewpoint for re-checking a marker (25 s) is stretched.


## 1.3.0 — 2026-12-17

- 「全域を調べ終えた」の判断を早めた: 境目が無くなったら、その場で回らずに止まって 2 秒待つ（前は 13 秒回った）。着けずにあきらめた境目の確かめ直しはその場で行い、もう境目でなければ待たずに判断する（前はもう 1 回回った）。3.0 m 以内からはまだレーザーで見ていない所（3.0 m より遠くからだけ見た所。地図にはあるが棒を探していない所）も、まだ見ていない所に数え、その境目も行き先にする。G1 なしの配置で「無い」の判断が 85.3 秒から 57.6 秒に、ゴールなしで停止が 90.0 秒から 61.3 秒になった。
  The robot now decides sooner that it has searched the whole area: with no frontier left, it stops and waits for 2 s instead of turning in place for 13 s; frontiers that were given up without being reached are rechecked on the spot, and if none is a frontier any more it decides without waiting again (it used to turn once more). Places not yet seen by the laser from within 3.0 m (seen only from farther away: on the map but not yet searched for poles) also count as unexplored, so their borders become frontiers too. With G1 absent, "missing" is now decided at 57.6 s instead of 85.3 s; with no goals, the robot stops at 61.3 s instead of 90.0 s.
- 棒が隠れて見えた目印で、ゴールを取り違える不具合を直した: G2 の 1 本が隠れて G2 のそばに「G1」の候補ができると、後で 2 本と数えても G1 の記録が残り、G1 としてタッチしていた（G1 を置かない配置で起きた）。本数の多い目印から 0.5 m 以内の、本数の少ない候補は使わず、前に決めた番号は外して探し直す。数えた本数がゴールの本数より多い目印にはタッチしない。
  Fixed goal misidentification when a pole of a marker was hidden: when one pole of G2 was hidden, a "G1" candidate appeared next to G2; the robot kept it as G1 and touched the marker as G1 even after later counting two poles (seen in a layout without G1). A candidate within 0.5 m of a marker with more poles, and having fewer poles itself, is now not used, and any goal number previously assigned to it is cleared so that goal is searched for again. A marker counted as having more poles than the goal has is not touched.


## 1.2.2 — 2026-12-16

- 英語のログで、ゴールをコンマで並べ（`goals found G1, G3`、`(missing: G1, G3)`）、`true distances (unknown to the robot):` とした。英語版 README のログの種類を英語のタグで書いた（全体 2.2.2）。
  English log: goals are listed with commas (`goals found G1, G3`, `(missing: G1, G3)`), and the status line says `true distances (unknown to the robot):`. The English README names log lines by their English tags (repository 2.2.2).

## 1.2.1 — 2026-12-16

- 英語の表示と英語版 README の訳を、Codex の見直しに沿って直した（言い回しと用語。動きは変わらない）。
  Revised the English messages and the English README after a translation review by Codex (wording and terms only; behaviour unchanged).

## 1.2.0 — 2026-12-16

- 表示（ターミナル・ログの窓・ログのファイル）を英語と日本語で出せるようにした。省略時は英語、`--lang ja` で日本語（全体 2.2.0）。
  Messages can be shown in English (default) or Japanese with `--lang ja` (repository 2.2.0).


## 1.1.5 — 2026-12-16

- 英語版の README（README.en.md）を足し、README.md から切り替えのリンクを付けた。
  Added the English edition of the README (README.en.md) with language links.

## 1.1.4 — 2026-12-16

- run.sh と verify.sh で、ロボットを TurtleBot3 burger に固定した（環境変数 ROBOT_PROFILE を turtlebot3_burger にする）。全体の 1.18.0 で、世界の起動のファイルがロボットを選べるようになったため。
  Pinned the robot to TurtleBot3 burger in run.sh and verify.sh.

## 1.1.3 — 2026-12-16

- ロボットの設定（最上位の robots/）に合わせ、/odom・/cmd_vel のトピックの名前を設定から読むようにした。`--robot 名前` で切り替えられる。省略時の動きは変わらない。
  Topic names now come from the robot profile (--robot).

## 1.1.2 — 2026-12-16

- README の書き出しに「前もって知っているか」の表を足し、建物の配置とゴールの位置を前もって知らないことを明記した。「世界の形」という言い方を「建物の配置（外壁・内壁・柱の位置と形）」に改めた。
  README: states that the robot knows neither the building layout nor the goal positions in advance.

## 1.1.1 — 2026-12-15

- ログを見る窓（log_viewer.ps1）を、ほかのルールと共通の common/log_viewer.ps1 に移した。run.sh と verify.sh は common/log_viewer.sh の `open_viewer` で開く。動き方は変わらない。
  Moved the log window to common/log_viewer.ps1, shared with the other rules.
- 元にした gridmap と explore が出来事を書くようになったため、ログに `[計画]`・`[道なし]`・`[後退]` の行が増えた。地図を消したときの行は、gridmap の行と「見つけたゴールの位置は覚えています」の 2 行になった。
  The log now also has the gridmap events ([計画], [道なし], [後退]).

## 1.1.0 — 2026-12-15

- G2・G3 の棒の間を変えられるようにした（run.sh・navigator.py の `--spacing`、verify.sh の `SPACING=`。0.10〜0.25 m、省略時 0.20 m）。目印を見分ける距離（`LINK`・`GAP`）は、棒の間に合わせて決まる。ロボットは、目印の形（棒の間）を知っている。
  Added --spacing (0.10-0.25 m) for the pole spacing of G2/G3.
- 棒の見つけ方を、three_goals の中だけで差し替えた。近くにまとまった物を 1 つの目印の候補とし、外側が奥に抜けていて目印より広くなければ、中を距離の段差で棒に分ける（`CLUSTER_STEP`・`IN_STEP`・`PIECE_DEPTH`）。棒の間が 10 cm だと、手前の 2 本の間を通った光が奥の棒に当たり、explore の「両どなりが奥に抜けている棒」という条件を、どの棒も満たせなかったため。explore と two_goals は変えていない。
  Poles are now found as one small object split into poles, so markers with 10 cm spacing are counted; explore is unchanged.
- 試験の途中で、新しい見つけ方の中の繰り返しの名前 `x` が、ロボットの位置 `x` を上書きしていた不具合を直した（棒の位置が 1 m 単位でずれ、ありもしない目印が並び、ロボットが着けない所へ向かい続けた）。合成のスキャンの試験で、本数に加えて位置も確かめるようにした。
  Fixed a loop variable that overwrote the robot's x position during development.

## 1.0.3 — 2026-12-15

- 不具合: 棒 3 本の G3 を、1 本が隠れた向きから見て G2 と取り違え、G2 としてタッチしていた。後で 3 本に見えて番号を直しても、タッチを取り消さず、本当の G2 を探さないまま「完了」と判断していた（審判の判定は未完了）。
  Fix: G3 seen with one pole hidden was taken for G2 and touched; the touch was never undone.
- タッチした後で番号が変わったら、そのタッチを取り消し、順番をそのゴールへ戻して探し直すようにした（ログに `[取り消し]`）。
  A touch is undone when the goal's number changes afterwards.
- G1・G2 は、目印から 1.0 m 以内で、向きが 30° 以上違う所から見てからタッチするようにした。足りなければ、目印から 0.45 m の所を横へ 45° 回って見直す（ログに `[確認]`）。ただし、この配置の試験では、近くで横へ回っても G3 は 2 本に見えたままで、取り違えを防げたのは取り消しの方だった。
  G1/G2 are viewed from directions 30 degrees apart before touching; this alone did not catch the case above.

## 1.0.2 — 2026-12-15

- 走っている間にログを見る窓（log_viewer.ps1、Windows PowerShell）を足した。run.sh と verify.sh が走らせる前に開き、.log に書かれた行を、種類ごとに色を変えて、その場で表示する。run.sh の `--no-viewer` で開かない。navigator.py に、ログのファイル名を決める `--log-name` を足した。
  Added a live log window (log_viewer.ps1) that run.sh and verify.sh open; added --log-name to navigator.py.

## 1.0.1 — 2026-12-15

- アルゴリズムの図解 ALGORITHM.md を足した（状態の移り変わり、シーケンス図、0.1 秒ごとの処理、棒を目印にまとめる手順、番号の決め方と見直し、順番がまだのゴールを避ける範囲、全域を調べ終えた判断、ログの流れ、クラス図、主な数値、使う人の画面での実際の動き）。図はすべて描けることを確かめた。
  Added ALGORITHM.md, which explains the algorithm with Mermaid diagrams.
- verify.sh: 配置の書き方 `g:…/…/…` の「/」を、行の頭の印（sed）と記録のファイル名に使うと止まっていたのを直した。
  verify.sh: fixed the run stopping when the placement token contained "/".

## 1.0.0 — 2026-12-15

- 3 つのゴールのルールを作った（two_goals を元にした別の区画。two_goals は残す）。G1・G2・G3 はランダムに置き、置かないこともある。世界の形もゴールも知らずに探し、置かれたゴールに G1 → G2 → G3 の順にタッチする。全域を調べても見つからないゴールは飛ばし、1 つもなければ停止する。
  First version: up to three goals, each may be absent; touch the present ones in order, skip the ones not found after exploring everything, and stop when there is none.
- G3 は黄の棒 3 本（1 辺 20 cm の正三角形）。1 回のスキャンで同時に見えた本数の最大で G1・G2・G3 を見分け、後でもっと多く見えたら番号を直す。
  G3 is three yellow poles on a triangle; goals are told apart by the largest number of poles seen together in one scan.
- ログ: 走らせるたびに logs/ に、出来事（配置、発見、見直し、探索、欠落、タッチ、審判、結果）を時刻つきで書く .log と、1 秒ごとの位置を書く .csv を作る。
  Logs: each run writes timed events to logs/<date>.log and the pose every second to logs/<date>.csv.
