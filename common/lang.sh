# ファイル名 / File: common/lang.sh
# 概要 / Description: 表示の言語を選ぶ（--lang en|ja、環境変数 GOALNAV_LANG、省略時は英語）。source "$ROOT/common/lang.sh" "$@" で使う / Chooses the display language; use with: source "$ROOT/common/lang.sh" "$@"
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
# --lang は引数から取り除かない。ルールのプログラム（Python）にもそのまま渡り、そちらで取り除かれる
# --lang is not removed here: it is passed on to the rule (Python), which removes it
_prev=""
for _a in "$@"; do
  [ "$_prev" = --lang ] && GOALNAV_LANG="$_a"
  case "$_a" in --lang=*) GOALNAV_LANG="${_a#--lang=}" ;; esac
  _prev="$_a"
done
GOALNAV_LANG="${GOALNAV_LANG:-en}"
case "$GOALNAV_LANG" in
  en|ja) ;;
  *) echo "Unknown language \"$GOALNAV_LANG\". Choose from: en, ja"; exit 2 ;;
esac
export GOALNAV_LANG
# T "日本語" "English": 選んだ言語の文を出す / prints the text in the chosen language
T() { if [ "$GOALNAV_LANG" = ja ]; then printf '%s' "$1"; else printf '%s' "$2"; fi; }
