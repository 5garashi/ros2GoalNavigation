#!/bin/bash
# ファイル名 / File: missions/three_goals/verify.sh
# 概要 / Description: 3 つのゴールの課題を、統合したルール (missions/goals) の試験で確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   bash missions/three_goals/verify.sh [--no-rviz] [世界] [種 / seed ...]     # 既定: five 1 2 3
#   種の代わりに g:X1,Y1/X2,Y2/X3,Y3 (置かないゴールは -)、none も書ける
#   棒の間を変えるとき: SPACING=0.10 bash missions/three_goals/verify.sh five 3
# missions/goals/verify.sh を、省略時の引数 (--count 3) で動かすだけ。
# Only runs missions/goals/verify.sh with its default arguments (--count 3).
HERE=$(cd "$(dirname "$0")" && pwd)
exec bash "$HERE/../goals/verify.sh" "$@"
