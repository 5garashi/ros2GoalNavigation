#!/bin/bash
# ファイル名 / File: missions/goals/verify.sh
# 概要 / Description: 統合したゴールのルールを、決まった種で続けて走らせ、審判の判定で確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   bash missions/goals/verify.sh [--no-rviz] [世界] [種 / seed ...]     # 既定: five 1 2 3
#   種の代わりに g:X1,Y1/X2,Y2/X3,Y3 と書くと、ゴールを決めて走らせる。置かないゴールは - と書く
#   (例: g:-/1.0,2.0/0.5,-1.5 は G1 を置かない)。none と書くと、ゴールを 1 つも置かない
#   棒の間を変えるとき: SPACING=0.10 bash missions/goals/verify.sh five 3
#   ルールの引数を足すとき: OPTS="--count 2 --all-present --known" bash missions/goals/verify.sh five 1 2
# 種ごとに世界を起動し直す (前の odom のずれを引き継がないため)。
# 流している様子を見られるよう、RViz2 と、ログを見る窓 (Windows の PowerShell。終わると 15 秒で閉じる) も開く
# (--no-rviz で RViz2 も窓も開かない)。
# ほかのシミュレーションを開いたまま流すときは、先に export GZ_PARTITION=… ROS_DOMAIN_ID=… で通信を分ける。
source ~/ros2_env.sh
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
source "$ROOT/common/lang.sh"   # 表示の言語は環境変数 GOALNAV_LANG で選ぶ / display language from GOALNAV_LANG
RVIZ=1
if [ "${1:-}" = --no-rviz ]; then RVIZ=0; shift; fi
VIEWER=$RVIZ
WORLD="${1:-five}"; [ $# -gt 0 ] && shift
SEEDS="${*:-1 2 3}"
if [ ! -f "$ROOT/worlds/$WORLD/launch.py" ]; then
  echo "$(T "世界 $WORLD がありません。使える世界: $(ls "$ROOT/worlds")" "There is no world $WORLD. Worlds: $(ls "$ROOT/worlds")")"; exit 2
fi
source "$ROOT/common/robot_select.sh"   # ROBOT_PROFILE (環境変数) を確かめ、Gazebo の中のモデルの名前 GZM を決める
if [ -z "${GZ_PARTITION:-}" ] && pgrep -f "gz sim" >/dev/null; then
  echo "$(T "中止: 別の Gazebo が動いています。止めるか、GZ_PARTITION・ROS_DOMAIN_ID を分けて流してください。" "Aborted: another Gazebo instance is running. Stop it, or run with different values of both GZ_PARTITION and ROS_DOMAIN_ID.")"
  exit 2
fi
LOG=/tmp/goals_verify_${GZ_PARTITION:-default}
mkdir -p "$LOG"
say() { echo "$(date +%H:%M:%S) $*"; }
source "$ROOT/common/log_viewer.sh"    # open_viewer: ログを見る窓を開く
ros2 daemon stop >/dev/null 2>&1
SP=(); [ -n "${SPACING:-}" ] && SP=(--spacing "$SPACING")    # 棒の間: SPACING=0.10 bash verify.sh ...
read -r -a OP <<< "${OPTS:-}"                                # ルールの引数: OPTS="--known --nav reactive" bash verify.sh ...
echo "== 世界 / world: $WORLD  種 / seeds: $SEEDS  RViz2: $RVIZ  棒の間 / spacing: ${SPACING:-既定}  引数 / options: ${OPTS:-なし}"

start_world() {
  setsid ros2 launch "$ROOT/worlds/$WORLD/launch.py" > "$LOG/world.log" 2>&1 &
  W=$!
  for _ in $(seq 1 60); do ros2 topic list --no-daemon 2>/dev/null | grep -qx /scan && break; sleep 2; done
  for _ in $(seq 1 30); do timeout 20 gz model --list 2>/dev/null | grep -q -- "- $GZM" && break; sleep 2; done
  if [ $RVIZ = 1 ]; then
    cp "$ROOT/rviz/goal_demo.rviz" "$LOG/view.rviz"
    setsid rviz2 -d "$LOG/view.rviz" > "$LOG/rviz.log" 2>&1 &
    R=$!
    sleep 6
  fi
}
stop_world() {
  [ -n "${R:-}" ] && { kill -INT -- -$R 2>/dev/null; sleep 2; kill -9 -- -$R 2>/dev/null; R=; }
  kill -INT -- -$W 2>/dev/null
  for _ in $(seq 1 10); do kill -0 -- -$W 2>/dev/null || break; sleep 1; done
  kill -9 -- -$W 2>/dev/null
  sleep 2
}
trap 'stop_world; exit 130' INT TERM

FAIL=0
for s in $SEEDS; do
  if [[ "$s" == g:* ]]; then
    IFS=/ read -r p1 p2 p3 <<< "${s#g:}"
    ARG=()
    k=1
    for p in "$p1" "$p2" "$p3"; do
      [ -n "$p" ] && [ "$p" != - ] && ARG+=(--g$k "${p%,*}" "${p#*,}")
      k=$((k + 1))
    done
    [ ${#ARG[@]} = 0 ] && ARG=(--none)
  elif [ "$s" = none ]; then
    ARG=(--none)
  else
    ARG=(--seed "$s")
  fi
  TAG=${s//\//_}                        # ファイル名と sed に使えるよう、/ を _ にする
  say "$(T "[種 $s] 世界を起動しています" "[seed $s] Starting the world")"
  start_world
  say "$(T "[種 $s] 走らせます" "[seed $s] Running")"
  NAME="$(date +%Y%m%d-%H%M%S)_test_${TAG//[^A-Za-z0-9._-]/_}"
  open_viewer "$HERE/logs/$NAME.log" 1
  python3 -u "$HERE/navigator.py" --world "$WORLD" --log-name "$NAME" "${SP[@]}" "${OP[@]}" "${ARG[@]}" 2>&1 | sed -u "s|^|  [seed $TAG] |" | tee "$LOG/run_$TAG.log"
  if grep -qE "結果（審判）: 完了|Result \(referee\): done" "$LOG/run_$TAG.log"; then
    echo "$(T "OK: 種 $s 完了" "OK: seed $s done")"
  else
    echo "$(T "NG: 種 $s 未完了" "NG: seed $s not done")"
    FAIL=1
  fi
  stop_world
done
[ $FAIL = 0 ] && echo "RESULT: OK" || echo "RESULT: NG"
exit $FAIL
