# ファイル名 / File: common/robot_select.sh
# 概要 / Description: 起動のスクリプトから読む: ロボットの設定 (ROBOT_PROFILE) を確かめ、Gazebo の中のモデルの名前 (GZM) を決める
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方: スクリプトの引数で --robot 名前 を受け取ったら ROBOT_PROFILE に入れ、ROOT を決めてから source する。
# ROBOT_PROFILE は、世界の起動のファイル (common/robot_spawn.py) とロボットのルール (common/robot_profile.py) も読む。

ROBOT_PROFILE="${ROBOT_PROFILE:-turtlebot3_burger}"
export ROBOT_PROFILE
_rf="$ROOT/robots/$ROBOT_PROFILE.yaml"
if [ ! -f "$_rf" ]; then
  echo "$(T "中止: ロボットの設定 $ROBOT_PROFILE がありません。選べるもの: $(ls "$ROOT/robots" | sed -n 's/\.yaml$//p' | tr '\n' ' ')" "Aborted: there is no robot profile $ROBOT_PROFILE. Profiles: $(ls "$ROOT/robots" | sed -n 's/\.yaml$//p' | tr '\n' ' ')")"
  exit 2
fi
if ! grep -q '^simulated: *true' "$_rf"; then
  echo "$(T "中止: $ROBOT_PROFILE は実物のロボットの設定です。Gazebo では、simulated: true の設定（例: mentorpi_m1_sim）を選んでください" "Aborted: $ROBOT_PROFILE is a profile for a real robot. In Gazebo, choose a profile with simulated: true (for example mentorpi_m1_sim)")"
  exit 2
fi
GZM=$(sed -n 's/^gz_model: *\([A-Za-z0-9_]*\).*/\1/p' "$_rf")
GZM="${GZM:-burger}"
# 世界の起動のファイルが、ロボットを選べるか (common/robot_spawn.py を使っているか)
if [ "$GZM" != burger ] && [ -n "${WORLD:-}" ] && ! grep -q robot_spawn "$ROOT/worlds/$WORLD/launch.py" 2>/dev/null; then
  echo "$(T "中止: 世界 $WORLD は TurtleBot3 burger だけで起動します。$ROBOT_PROFILE は pentagon か five で使ってください" "Aborted: world $WORLD starts only with TurtleBot3 burger. Use $ROBOT_PROFILE with pentagon or five")"
  exit 2
fi
