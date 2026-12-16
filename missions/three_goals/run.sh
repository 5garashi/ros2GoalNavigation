#!/bin/bash
# ファイル名 / File: missions/three_goals/run.sh
# 概要 / Description: 3 つのゴールのルールを 1 つのコマンドで動かす (世界と RViz2 を起動し直してから)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage
#   Windows の PowerShell から / from PowerShell:
#     wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh
#   Ubuntu の中から / in Ubuntu:
#     bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh [--world 世界] [--seed 番号] [--g1 X Y] [--g2 X Y] [--g3 X Y] [--none] [--spacing 0.10]
#
#   --world  worlds/ のフォルダー名。省略時は five (柱を壁でつないだ「5」の世界)
#   --no-viewer  ログを見る窓 (Windows の PowerShell の窓) を開かない
#   --spacing  G2・G3 の棒の間 (中心から中心) [m]。0.10〜0.25、省略時 0.20
#   ほかの引数は navigator.py に渡す
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
export ROBOT_PROFILE=turtlebot3_burger   # この区画は TurtleBot3 burger だけで動かす (goals は --robot で選べる)
source "$ROOT/ros2_env.sh"
source "$ROOT/common/lang.sh" "$@"   # 表示の言語 / display language (--lang en|ja)

WORLD=five
VIEWER=1
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --world) WORLD="$2"; shift 2 ;;
    --no-viewer) VIEWER=0; shift ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
if [ ! -f "$ROOT/worlds/$WORLD/launch.py" ]; then
  echo "$(T "世界 $WORLD がありません。使える世界: $(ls "$ROOT/worlds" | tr '\n' ' ')" "There is no world $WORLD. Worlds: $(ls "$ROOT/worlds" | tr '\n' ' ')")"; exit 2
fi
LOG=/tmp/three_goals
mkdir -p "$LOG"
say() { echo "$(date +%H:%M:%S) $*"; }
source "$ROOT/common/log_viewer.sh"    # open_viewer: ログを見る窓を開く

# 1. 動いているものを止める (前の odom のずれを引き継がないため) / stop what is running
if pgrep -f "gz sim|rviz2|teleop_keyboard|navigator.py" >/dev/null; then
  say "$(T "1/4 動いている Gazebo・RViz2・teleop_keyboard・ルールのプログラムを止めます" "1/4 Stopping the running Gazebo, RViz2, teleop_keyboard and rule programs")"
  pkill -INT -f teleop_keyboard
  pkill -INT -f "navigators/.*/navigator.py"
  pkill -INT -f "missions/.*/navigator.py"
  pkill -INT -f "ros2 launch"
  pkill -INT -f "gz sim"
  pkill -INT -x rviz2
  for _ in $(seq 1 10); do pgrep -f "gz sim|rviz2" >/dev/null || break; sleep 1; done
  pkill -TERM -f "gz sim"; pkill -TERM -x rviz2
  sleep 2
  pkill -9 -f "gz sim"; pkill -9 -x rviz2
  if pgrep -f "gz sim" >/dev/null; then
    say "$(T "中止: Gazebo を止められませんでした。pgrep -a -f \"gz sim\" で確かめてください。" "Aborted: could not stop Gazebo. Check with pgrep -a -f \"gz sim\".")"
    exit 2
  fi
else
  say "$(T "1/4 止めるものはありません" "1/4 Nothing to stop")"
fi
ros2 daemon stop >/dev/null 2>&1

# 2. 世界を起動する / launch the world
say "$(T "2/4 世界（$WORLD）を起動します。Gazebo の窓が開きます" "2/4 Starting the world ($WORLD). The Gazebo window opens")"
setsid nohup ros2 launch "$ROOT/worlds/$WORLD/launch.py" > "$LOG/world.log" 2>&1 < /dev/null &
ok=0
for _ in $(seq 1 60); do ros2 topic list --no-daemon 2>/dev/null | grep -qx /scan && { ok=1; break; }; sleep 2; done
for _ in $(seq 1 30); do timeout 20 gz model --list 2>/dev/null | grep -q -- "- burger" && break; sleep 2; done
if [ $ok = 0 ]; then
  say "$(T "中止: 世界が起動しませんでした。記録: $LOG/world.log" "Aborted: the world did not start. Log: $LOG/world.log")"
  exit 2
fi

# 3. RViz2 を起動する (地図・道・3 つのゴールの印を表示) / launch RViz2
say "$(T "3/4 RViz2 を起動します（地図・計画した道・ゴールの印 G1 赤・G2 青・G3 黄を表示します）" "3/4 Starting RViz2 (shows the map, the planned path and the goal markers: G1 red, G2 blue, G3 yellow)")"
cp "$ROOT/rviz/goal_demo.rviz" "$LOG/three_goals.rviz"    # RViz2 が設定のファイルを書き換えることがあるため、写しを使う
setsid nohup rviz2 -d "$LOG/three_goals.rviz" > "$LOG/rviz.log" 2>&1 < /dev/null &
sleep 8

# 4. 走らせる / run
NAME=$(date +%Y%m%d-%H%M%S)
[ "$VIEWER" = 1 ] && say "$(T "    ログを見る窓（ロボットのログ）を開きます。出来事が、その場で流れます" "    Opening the log window (robot log). Events appear there as they happen")"
open_viewer "$HERE/logs/$NAME.log"
say "$(T "4/4 置かれたゴールに G1 → G2 → G3 の順にタッチしに行きます（Ctrl+C で止められます）" "4/4 Going to touch the placed goals in the order G1 -> G2 -> G3 (Ctrl+C stops it)")"
python3 -u "$HERE/navigator.py" --log-name "$NAME" "${ARGS[@]}"
RC=$?
echo
say "$(T "終わりました。Gazebo と RViz2 は開いたままです。" "Finished. Gazebo and RViz2 stay open.")"
AGAIN=""
[ "$WORLD" != five ] && AGAIN=" --world $WORLD"
echo "$(T "  もう一度 (PowerShell・コマンド プロンプト):  wsl -d Ubuntu-24.04 -- bash $HERE/run.sh$AGAIN" "  Run again (PowerShell, Command Prompt):  wsl -d Ubuntu-24.04 -- bash $HERE/run.sh$AGAIN")"
echo "$(T "  もう一度 (Ubuntu):                          bash $HERE/run.sh$AGAIN" "  Run again (Ubuntu):                      bash $HERE/run.sh$AGAIN")"
echo "$(T "  記録 (ログと位置の CSV): $HERE/logs/" "  Records (logs and position CSV): $HERE/logs/")"
echo "$(T "  すべて止める (Ubuntu):      pkill -INT -f \"gz sim\"; pkill -INT -x rviz2" "  Stop everything (Ubuntu):   pkill -INT -f \"gz sim\"; pkill -INT -x rviz2")"
exit $RC
