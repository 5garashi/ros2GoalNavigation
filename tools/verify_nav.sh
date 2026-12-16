#!/bin/bash
# ファイル名 / File: tools/verify_nav.sh
# 概要 / Description: ロボットのルール (navigators/<名前>/navigator.py) が障害物を避けてゴールに着くかを自動で確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   bash tools/verify_nav.sh [--nav ルール] [世界] [種 / seed ...]   # 既定: --nav reactive pentagon 1 2 3
#   世界は worlds/ の、ルールは navigators/ のフォルダー名
#   種の代わりに goal:X,Y と書くと、そのゴールへ向かわせる (例: goal:-0.55,-0.5)
source ~/ros2_env.sh
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/common/lang.sh"   # 表示の言語は環境変数 GOALNAV_LANG で選ぶ / display language from GOALNAV_LANG
NAV=reactive
if [ "${1:-}" = --nav ]; then NAV="$2"; shift 2; fi
WORLD="${1:-pentagon}"; [ $# -gt 0 ] && shift
SEEDS="${*:-1 2 3}"
[ "$WORLD" = world ] && WORLD=hexagon   # 1.5 までの呼び名 / old name
if [ ! -f "$ROOT/worlds/$WORLD/launch.py" ]; then
  echo "$(T "世界 $WORLD がありません。使える世界: $(ls "$ROOT/worlds")" "There is no world $WORLD. Worlds: $(ls "$ROOT/worlds")")"; exit 2
fi
source "$ROOT/common/robot_select.sh"   # ROBOT_PROFILE (環境変数) を確かめ、Gazebo の中のモデルの名前 GZM を決める
LAUNCH=("$ROOT/worlds/$WORLD/launch.py")
NAV_PY="$ROOT/navigators/$NAV/navigator.py"
if [ ! -f "$NAV_PY" ]; then
  echo "$(T "ルール $NAV がありません。使えるルール: $(ls "$ROOT/navigators")" "There is no rule $NAV. Rules: $(ls "$ROOT/navigators")")"; exit 2
fi
if [ -z "${GZ_PARTITION:-}" ] && pgrep -f "gz sim" >/dev/null; then
  echo "$(T "中止: 別の Gazebo が動いています。止めてから流してください (README「動かないとき」)。" "Aborted: another Gazebo instance is running. Stop it first (see \"7. Troubleshooting\" in README.en.md).")"
  pgrep -a -f "gz sim" | cut -c1-150
  exit 2
fi
ros2 daemon stop >/dev/null 2>&1
echo "== 世界 / world: $WORLD  ルール / navigator: $NAV  種 / seeds: $SEEDS"
echo "$(date +%H:%M:%S) 世界を起動しています / launching the world"
setsid ros2 launch "${LAUNCH[@]}" > /tmp/nav_world.log 2>&1 &
W=$!
for _ in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -qx /scan && break; sleep 2; done
# ロボットが世界に置かれるまで待つ
for _ in $(seq 1 30); do timeout 20 gz model --list 2>/dev/null | grep -q -- "- $GZM" && break; sleep 2; done
sleep 3
echo "$(date +%H:%M:%S) 世界が起動しました / world is up"
FAIL=0
for s in $SEEDS; do
  echo "$(date +%H:%M:%S) [seed $s] 開始 / start"
  # 進み具合 (2 秒ごと) をそのまま表示する / stream the progress lines
  case "$s" in
    goal:*) G2=${s#goal:}; ARGS=(--goal "${G2%,*}" "${G2#*,}") ;;
    *) ARGS=(--seed "$s") ;;
  esac
  python3 -u "$NAV_PY" "${ARGS[@]}" --time-limit 300 2>&1 \
    | tee /tmp/nav_$s.log | sed -u "s/^/  [seed $s] /"
  RC=${PIPESTATUS[0]}
  G=$(grep -oE '(ゴール|Goal): x [-0-9.]+ m, y [-0-9.]+' /tmp/nav_$s.log | head -1 | awk '{print $3, $6}')
  # Gazebo の本当の位置。負荷が高いと読めないことがあるため、3 回まで試す
  T=
  for _ in 1 2 3; do
    T=$(timeout 20 gz model -m "$GZM" -p 2>/dev/null | grep -A1 'XYZ' | tail -1 | tr -d '[]')
    [ -n "$T" ] && break
  done
  ERR=$(python3 -c "g='$G'.split(); t='$T'.split(); import math; print(f'{math.hypot(float(g[0])-float(t[0]), float(g[1])-float(t[1])):.3f}')" 2>/dev/null)
  echo "  [seed $s] goal ($G), true position in Gazebo ($T), error ${ERR:-unknown} m"
  if [ $RC = 0 ] && python3 -c "import sys; sys.exit(0 if float('${ERR:-9}') < 0.30 else 1)"; then
    echo "OK: seed $s arrived"
  else
    echo "NG: seed $s (exit code $RC, error ${ERR:-unknown} m)"; FAIL=1
  fi
done
kill -INT -$W 2>/dev/null; sleep 8; kill -9 -$W 2>/dev/null
[ $FAIL = 0 ] && echo "RESULT: OK" || echo "RESULT: NG"
exit $FAIL
