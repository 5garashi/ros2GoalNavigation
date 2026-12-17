<!--
  ファイル名 / File: missions/two_goals/CHANGELOG.md
  概要 / Description: 2 つのゴールのルールの版ごとの変更 / Changes in each version
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-15
  版 / Version: 2.0.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 変更の記録 / Changelog（missions/two_goals）

この区画の版は、リポジトリ全体の版（最上位の VERSION）とは別に数えます。

## 2.0.0 — 2026-12-17

- プログラムを goals にまとめた（全体の 3.0.0）。run.sh と verify.sh は、goals を `--count 2 --all-present --time-limit 600` で呼ぶだけになった。navigator.py・markers.py・referee.py は消した。棒の見分けとタッチの前の確かめは、goals と同じになった（目印の棒の本数を数え、別の向きからも数える）。ログは missions/goals/logs/ に、goals の形で残る。`--robot` も選べる。
  The program was merged into goals (repository 3.0.0). run.sh and verify.sh now only call goals with `--count 2 --all-present --time-limit 600`. navigator.py, markers.py and referee.py were removed. Goal identification and the pre-touch check now work the same way as in goals (counting the poles of each marker, and counting them again from another direction). Logs are kept in missions/goals/logs/ in the goals format. `--robot` can also be chosen.


## 1.3.0 — 2026-12-17

- `--speed m/s`（共通。最上位の 2.5.0）で進む速さの上限を変えられるようにした。使った速さをログの `[配置]` に書く。
  The forward speed limit can be set with `--speed SPEED` (m/s) (shared; repository 2.5.0). The speed used is written to `[setup]` in the log.


## 1.2.2 — 2026-12-16

- 英語の [status] の行で、「(unknown to the robot)」を本当の距離の後ろに置いた（全体 2.2.2）。
  In the English [status] line, "(unknown to the robot)" now follows the true distances (repository 2.2.2).

## 1.2.1 — 2026-12-16

- 英語の表示と英語版 README の訳を、Codex の見直しに沿って直した（言い回しと用語。動きは変わらない）。
  Revised the English messages and the English README after a translation review by Codex (wording and terms only; behaviour unchanged).

## 1.2.0 — 2026-12-16

- 表示（ターミナル・ログの窓・ログのファイル）を英語と日本語で出せるようにした。省略時は英語、`--lang ja` で日本語（全体 2.2.0）。
  Messages can be shown in English (default) or Japanese with `--lang ja` (repository 2.2.0).


## 1.1.4 — 2026-12-16

- 英語版の README（README.en.md）を足し、README.md から切り替えのリンクを付けた。
  Added the English edition of the README (README.en.md) with language links.

## 1.1.3 — 2026-12-16

- run.sh と verify.sh で、ロボットを TurtleBot3 burger に固定した（環境変数 ROBOT_PROFILE を turtlebot3_burger にする）。全体の 1.18.0 で、世界の起動のファイルがロボットを選べるようになったため。
  Pinned the robot to TurtleBot3 burger in run.sh and verify.sh.

## 1.1.2 — 2026-12-16

- ロボットの設定（最上位の robots/）に合わせ、/odom・/cmd_vel のトピックの名前を設定から読むようにした。`--robot 名前` で切り替えられる。省略時の動きは変わらない。
  Topic names now come from the robot profile (--robot).

## 1.1.1 — 2026-12-16

- README の書き出しに「前もって知っているか」の表を足し、建物の配置とゴールの位置を前もって知らないことを明記した。「世界の形」という言い方を「建物の配置（外壁・内壁・柱の位置と形）」に改めた。
  README: states that the robot knows neither the building layout nor the goal positions in advance.

## 1.1.0 — 2026-12-15

- 出来事のログを足した。ロボットの判断（見つけた、タッチした）と審判の判定を、時刻とともに `logs/日時.log` に書き、run.sh が開く「ロボットのログ」の窓に、走っている間に流す。2 秒ごとの `[状態]` と、元にした gridmap の出来事（計画、道なし、後退、地図を消した）も書く。run.sh に `--no-viewer`、navigator.py に `--log-dir`・`--log-name` を足した。verify.sh も窓を開き、終わると 15 秒で閉じる。
  Added an event log (logs/<date>.log) shown live in a log window that run.sh opens; added --no-viewer, --log-dir and --log-name.

## 1.0.1 — 2026-12-15

- 直した: 使う人の画面で、回る → 下がるを 30 秒ごとに繰り返し、何分も動けなかった。使っている部品（gridmap）が、回りながら地図を書くと壁を扇形にずらしていたため。部品の側で直した（リポジトリ全体の 1.8.3）。あわせて、ゴールのない「行き先がない」状態でも、45 秒で 0.5 m 動けなければ地図を消して見直すようにした。
  Fixed: the robot turned and backed up for minutes because the shared map was smeared while turning (fixed in the shared parts, repository 1.8.3). It now also forgets a broken map when it has nowhere to go.

## 1.0.0 — 2026-12-15

- 2 つのゴールのルールを作った。世界の形も G1・G2 の位置も知らずに探し、G1 にタッチしてから G2 にタッチすると完了。G1 より先に見つけた G2 の位置は覚え、G1 の前には近づかない。
  First version: find and touch G1, then G2, without knowing the walls or the goals; a G2 found early is remembered and avoided until G1 is touched.
- G1 は赤い棒 1 本、G2 は青い棒 2 本（20 cm 離す）の目印。審判（referee.py）が Gazebo の本当の位置でタッチを判定する。
  G1 is one red pole, G2 two blue poles; a referee judges the touches with the true pose from Gazebo.
- 1 つのコマンド（run.sh）と、試験の道具（verify.sh。試験の様子を見られるよう RViz2 も開く）を作った。
  Added run.sh and verify.sh (which also opens RViz2 so the test can be watched).
