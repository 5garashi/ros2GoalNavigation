#!/bin/bash
# ファイル名 / File: missions/two_goals/verify.sh
# 概要 / Description: 2 つのゴールの課題を、統合したルール (missions/goals) の試験で確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   bash missions/two_goals/verify.sh [--no-rviz] [世界] [種 / seed ...]     # 既定: five 1 2 3
#   種の代わりに g:X1,Y1,X2,Y2 と書くと、G1・G2 を決めて走らせる (goals の g:X1,Y1/X2,Y2 に直して渡す)
# missions/goals/verify.sh を、OPTS に「--count 2 --all-present --time-limit 600」を足して動かす。
# Runs missions/goals/verify.sh with "--count 2 --all-present --time-limit 600" added to OPTS.
HERE=$(cd "$(dirname "$0")" && pwd)
A=()
for a in "$@"; do
  if [[ "$a" =~ ^g:([^,/]+),([^,/]+),([^,/]+),([^,/]+)$ ]]; then
    a="g:${BASH_REMATCH[1]},${BASH_REMATCH[2]}/${BASH_REMATCH[3]},${BASH_REMATCH[4]}"
  fi
  A+=("$a")
done
OPTS="--count 2 --all-present --time-limit 600 ${OPTS:-}" exec bash "$HERE/../goals/verify.sh" "${A[@]}"
