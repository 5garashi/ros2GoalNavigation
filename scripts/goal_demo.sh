#!/bin/bash
# ファイル名 / File: scripts/goal_demo.sh
# 概要 / Description: 世界と RViz2 を起動し直し、ランダムなゴールへ向かわせる (1 つのコマンドで)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage
#   Windows の PowerShell から / from PowerShell:
#     wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh
#   Ubuntu の中から / in Ubuntu:
#     bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh [--world 世界] [--nav ルール] [ルールの引数]
#
#   --world  worlds/ のフォルダー名。省略時は pentagon (正五角形)。hexagon は TurtleBot3 の元の世界
#   --nav    navigators/ のフォルダー名。省略時は gridmap (地図を作りながら道を計画する)。reactive は地図なしの反応型
#   --no-viewer  ログを見る窓 (Windows の PowerShell の窓) を開かない
#   ほかの引数はルールのプログラムに渡す (例: --seed 3, --goal 1.5 1.0)
#   ログは logs/<ルール>-<日時>.log に残る
#   世界の名前だけを書いてもよい (例: goal_demo.sh hexagon)
#
# 毎回、動いている Gazebo・RViz2・teleop_keyboard・ルールのプログラムを止めて起動し直す。起動し直さずに続けると、
# それまでにたまった odom のずれを引き継ぎ、ゴールと違う所へ向かうため (1.5.0 の --again で起きた)。
# Every run stops any running Gazebo, RViz2 and teleop_keyboard and starts fresh, because
# continuing in a running world inherits the odom drift (seen with the removed --again option).
ROOT=$(cd "$(dirname "$0")/.." && pwd)
source "$ROOT/ros2_env.sh"
source "$ROOT/common/lang.sh" "$@"   # 表示の言語 / display language (--lang en|ja)

WORLD=pentagon
NAV=gridmap
NAV_ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --world) WORLD="$2"; shift 2 ;;
    --nav) NAV="$2"; shift 2 ;;
    --no-viewer) VIEWER=0; shift ;;
    --robot) ROBOT_PROFILE="$2"; shift 2 ;;
    world) WORLD=hexagon; shift ;;                    # 1.5 までの呼び名 / old name
    *) if [ -f "$ROOT/worlds/$1/world.yaml" ]; then WORLD="$1"; else NAV_ARGS+=("$1"); fi; shift ;;
  esac
done
if [ ! -f "$ROOT/worlds/$WORLD/launch.py" ]; then
  echo "$(T "世界 $WORLD がありません。使える世界: $(ls "$ROOT/worlds" | tr '\n' ' ')" "There is no world $WORLD. Worlds: $(ls "$ROOT/worlds" | tr '\n' ' ')")"; exit 2
fi
source "$ROOT/common/robot_select.sh"   # ROBOT_PROFILE を確かめ、Gazebo の中のモデルの名前 GZM を決める
NAV_PY="$ROOT/navigators/$NAV/navigator.py"
if [ ! -f "$NAV_PY" ]; then
  echo "$(T "ルール $NAV がありません。使えるルール: $(ls "$ROOT/navigators" | tr '\n' ' ')" "There is no rule $NAV. Rules: $(ls "$ROOT/navigators" | tr '\n' ' ')")"; exit 2
fi
LOG=/tmp/goal_demo
mkdir -p "$LOG"
say() { echo "$(date +%H:%M:%S) $*"; }
source "$ROOT/common/log_viewer.sh"    # open_viewer: ログを見る窓を開く

# 1. 動いているものを止める / stop what is running
if pgrep -f "gz sim|rviz2|teleop_keyboard|navigators/.*/navigator.py" >/dev/null; then
  say "$(T "1/4 動いている Gazebo・RViz2・teleop_keyboard・前のルールのプログラムを止めます" "1/4 Stopping the running Gazebo, RViz2, teleop_keyboard and the previous rule program")"
  pkill -INT -f teleop_keyboard
  pkill -INT -f "navigators/.*/navigator.py"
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
for _ in $(seq 1 30); do timeout 20 gz model --list 2>/dev/null | grep -q -- "- $GZM" && break; sleep 2; done
if [ $ok = 0 ]; then
  say "$(T "中止: 世界が起動しませんでした。記録: $LOG/world.log" "Aborted: the world did not start. Log: $LOG/world.log")"
  exit 2
fi

# 3. RViz2 を起動する (ゴールの目印も表示) / launch RViz2 with the goal markerer display
say "$(T "3/4 RViz2 を起動します（ゴールの目印も表示します）" "3/4 Starting RViz2 (also shows the goal marker)")"
# RViz2 は終わるときに設定のファイルを上書きすることがあるため、写しを使う
cp "$ROOT/rviz/goal_demo.rviz" "$LOG/goal_demo.rviz"
setsid nohup rviz2 -d "$LOG/goal_demo.rviz" > "$LOG/rviz.log" 2>&1 < /dev/null &
sleep 8

# 4. ゴールへ向かう / drive to the goal
say "$(T "4/4 ルール $NAV で、ランダムなゴールへ向かいます（Ctrl+C で止められます）" "4/4 Driving to a random goal with rule $NAV (Ctrl+C stops it)")"
NAME="$NAV-$(date +%Y%m%d-%H%M%S)"
open_viewer "$ROOT/logs/$NAME.log"
python3 -u "$NAV_PY" --log-name "$NAME" "${NAV_ARGS[@]}"
RC=$?
echo
say "$(T "終わりました。Gazebo と RViz2 は開いたままです。" "Finished. Gazebo and RViz2 stay open.")"
AGAIN=""
[ "$WORLD" != pentagon ] && AGAIN+=" --world $WORLD"
[ "$NAV" != gridmap ] && AGAIN+=" --nav $NAV"
[ "$ROBOT_PROFILE" != turtlebot3_burger ] && AGAIN+=" --robot $ROBOT_PROFILE"
echo "$(T "  次のゴールへ (PowerShell・コマンド プロンプト):  wsl -d Ubuntu-24.04 -- bash $ROOT/scripts/goal_demo.sh$AGAIN" "  Next goal (PowerShell, Command Prompt):  wsl -d Ubuntu-24.04 -- bash $ROOT/scripts/goal_demo.sh$AGAIN")"
echo "$(T "  次のゴールへ (Ubuntu):                          bash $ROOT/scripts/goal_demo.sh$AGAIN" "  Next goal (Ubuntu):                      bash $ROOT/scripts/goal_demo.sh$AGAIN")"
echo "$(T "  (同じ世界とルールで。毎回起動し直して、ずれのない状態から始めます)" "  (Same world and rule. Each run restarts everything, so it starts with no drift)")"
echo "$(T "  手で動かす (Ubuntu):        source ~/ros2_env.sh; ros2 run turtlebot3_teleop teleop_keyboard" "  Drive by hand (Ubuntu):     source ~/ros2_env.sh; ros2 run turtlebot3_teleop teleop_keyboard")"
echo "$(T "  すべて止める (Ubuntu):      pkill -INT -f \"gz sim\"; pkill -INT -x rviz2" "  Stop everything (Ubuntu):   pkill -INT -f \"gz sim\"; pkill -INT -x rviz2")"
exit $RC
