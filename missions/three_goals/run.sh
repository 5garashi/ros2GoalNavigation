#!/bin/bash
# ファイル名 / File: missions/three_goals/run.sh
# 概要 / Description: 3 つのゴールの課題を、統合したルール (missions/goals) で動かす
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 3.0.0 から、three_goals のプログラムは goals にまとめた。このスクリプトは、goals を
# 省略時の引数 (--count 3) で動かすだけ。
# Since 3.0.0 the three_goals program is merged into goals. This script only runs goals
# with its default arguments (--count 3).
#
# 使い方 / Usage
#   Windows の PowerShell から / from PowerShell:
#     wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh
#   Ubuntu の中から / in Ubuntu:
#     bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh [--world 世界] [--seed 番号] [--g1 X Y] [--g2 X Y] [--g3 X Y] [--none] [--spacing 0.10] [--speed 値|max]
#   引数の意味は missions/goals/README.md の「4. 引数」/ see section 4 of missions/goals/README.en.md
#   ログは missions/goals/logs/ に残る / logs are written to missions/goals/logs/
HERE=$(cd "$(dirname "$0")" && pwd)
exec bash "$HERE/../goals/run.sh" "$@"
