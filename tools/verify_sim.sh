#!/bin/bash
# ファイル名 / File: tools/verify_sim.sh
# 概要 / Description: TurtleBot3 シミュレーションの起動・走行・RViz2 を自動で確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-13
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   bash tools/verify_sim.sh            # worlds/hexagon (TurtleBot3 の元の世界、六角形の壁)
#   bash tools/verify_sim.sh pentagon   # worlds/pentagon (正五角形の壁)
#   世界の名前は worlds/ のフォルダー名
# 前提: ~/ros2_env.sh があること (README の 3)
source ~/ros2_env.sh
echo "ROS_DISTRO=$ROS_DISTRO TURTLEBOT3_MODEL=$TURTLEBOT3_MODEL"
gz sim --versions
dpkg -l | awk '/ros-jazzy-(desktop|ros-gz|turtlebot3)[ :]/ {print $2, $3}'
FAIL=0
ros2 daemon stop >/dev/null 2>&1  # 前回の古い話題の控えを捨てる
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/common/lang.sh"   # 表示の言語は環境変数 GOALNAV_LANG で選ぶ / display language from GOALNAV_LANG
WORLD="${1:-hexagon}"
[ "$WORLD" = world ] && WORLD=hexagon   # 1.5 までの呼び名 / old name
if [ ! -f "$ROOT/worlds/$WORLD/launch.py" ]; then
  echo "$(T "世界 $WORLD がありません。使える世界: $(ls "$ROOT/worlds")" "There is no world $WORLD. Worlds: $(ls "$ROOT/worlds")")"; exit 2
fi
LAUNCH=("$ROOT/worlds/$WORLD/launch.py")
echo "== 世界 / world: $WORLD"
# 前の Gazebo が残っていると、新しい世界ではなくそちらにつながるため、先に止めてもらう
# (通信を分けて流すとき (GZ_PARTITION を設定) は調べない)
if [ -z "${GZ_PARTITION:-}" ] && pgrep -f "gz sim" >/dev/null; then
  echo "$(T "中止: 別の Gazebo が動いています。止めてから流してください (README「動かないとき」)。" "Aborted: another Gazebo instance is running. Stop it first (see \"7. Troubleshooting\" in README.en.md).")"
  pgrep -a -f "gz sim" | cut -c1-150
  exit 2
fi
setsid ros2 launch "${LAUNCH[@]}" > /tmp/world.log 2>&1 &
W=$!
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -qx /scan && break; sleep 2; done
ros2 topic list | grep -qx /scan || { echo "NG: no /scan"; FAIL=1; }
echo "== /scan の周期 / rate"; timeout 15 ros2 topic hz /scan --window 20 2>&1 | tail -1
odom_x() {  # /odom の x を1つ読む。受け取れなければ3回まで試す
  for _ in 1 2 3; do
    v=$(timeout 20 ros2 topic echo --once /odom --field pose.pose.position.x 2>/dev/null | grep -E "^-?[0-9]" | sed -n 1p)
    [ -n "$v" ] && { echo "$v"; return; }
  done
}
X0=$(odom_x)
# 負荷が高いと、指令の通り道 (bridge) の準備が遅れるため、進むまで3回まで送る
for _ in 1 2 3; do
  timeout 5 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}" >/dev/null
  X1=$(odom_x)
  python3 -c "import sys; sys.exit(0 if float('${X1:-nan}')-float('${X0:-nan}')>0.05 else 1)" && break
done
echo "odom x: $X0 -> $X1"
python3 -c "import sys; sys.exit(0 if float('${X1:-nan}')-float('${X0:-nan}')>0.05 else 1)" && echo "OK: moved forward" || { echo "NG: did not move forward"; FAIL=1; }
setsid ros2 launch turtlebot3_bringup rviz2.launch.py > /tmp/rviz.log 2>&1 &
R=$!
# rviz2 が /scan を購読するまで、最大 60 秒待つ
SUB=0
for _ in $(seq 1 12); do
  sleep 5
  ros2 topic info --no-daemon -v /scan | grep -q 'Node name: rviz2' && { SUB=1; break; }
done
sleep 5
pgrep -g $R -x rviz2 >/dev/null && echo "OK: rviz2 is running" || { echo "NG: rviz2 crashed"; FAIL=1; }
[ $SUB = 1 ] && echo "OK: rviz2 subscribes to /scan" || { echo "NG: rviz2 does not subscribe to /scan"; FAIL=1; }
# 止める前のログで判定する (止めるときの遅れや落ち方は、TESTING.md の「既知の事象」)
cp /tmp/world.log /tmp/world_running.log; cp /tmp/rviz.log /tmp/rviz_running.log
kill -INT -$R 2>/dev/null; sleep 3; kill -INT -$W 2>/dev/null; sleep 8
kill -9 -$R -$W 2>/dev/null
grep -iE 'error|fatal|segmentation' /tmp/world_running.log /tmp/rviz_running.log && { echo "NG: errors in the logs"; FAIL=1; }
grep -q 'exit code -11' /tmp/rviz.log && echo "Note: rviz2 crashed with exit code -11 when closing (a known issue)"
[ $FAIL = 0 ] && echo "RESULT: OK" || echo "RESULT: NG"
exit $FAIL
