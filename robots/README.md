<!--
  ファイル名 / File: robots/README.md
  概要 / Description: ロボットの設定 (robots/<名前>.yaml) の中身と、切り替え方
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# ロボットの設定（robots/）

日本語 | [English](README.en.md)

ロボットのルール（navigators/ と missions/ の navigator.py）が使う、ロボットごとの数値とトピックを、1 台につき 1 つの YAML ファイルに書いています。ルールの中身（地図、A*、境目の探索、棒の見分け）は、どのロボットでも同じです。

| ファイル | ロボット | 状態 |
| :--- | :--- | :--- |
| [turtlebot3_burger.yaml](turtlebot3_burger.yaml) | TurtleBot3 burger（Gazebo のシミュレーション） | 省略時に使う。これまでプログラムに直接書いていた値と同じ |
| [ugv_rover.yaml](ugv_rover.yaml) | Waveshare UGV Rover（実物、D500 LiDAR 付き、ROS 2 Humble） | 仮の値。実物で確かめていない |
| [mentorpi_m1.yaml](mentorpi_m1.yaml) | Hiwonder MentorPi M1（実物、メカナムホイール、LiDAR 付き、ROS 2 Humble） | トピックとレーザーの向きは実物で確かめた（2026-12-27）。半径は実物で測った。レーザーの位置・速さは、まだ仮の値 |
| [mentorpi_m1_sim.yaml](mentorpi_m1_sim.yaml) | Hiwonder MentorPi M1 の Gazebo のシミュレーション（モデルは [mentorpi_m1/](mentorpi_m1/README.md)） | 実物の設定と同じトピック・大きさ・速さ。時間だけシミュレーション時間 |

## 1. 項目

| 項目 | 意味 | 使う所 |
| :--- | :--- | :--- |
| `label` | 表示の名前 | ログの `[配置]` |
| `simulated` | true: Gazebo のシミュレーション時間（/clock）を使う。false: 実際の時間を使う | ノードの use_sim_time |
| `gz_model` | Gazebo の中のモデルの名前（`burger` か `mentorpi`）。simulated: true のときだけ。省略時は `burger` | 世界の起動のファイルが置くロボット、審判と試験が位置を読むモデル |
| `radius` | ロボットの半径 [m]。上から見て、中心からいちばん遠い角まで | 壁から離れる距離（gridmap: 半径 + 0.08 m）、前が空いているかの判断、通り道の幅（reactive: 半径 + 0.10 m） |
| `lidar_x` | レーザーの取り付け位置。ロボットの中心から前へ [m]（後ろはマイナス） | レーザーの点を、ロボットの位置に直すとき |
| `lidar_height` | レーザーの床からの高さ [m] | 記録のため（これより低い塀や棒は、レーザーに見えない） |
| `max_speed`・`max_turn` | 進む速さ [m/s]・回る速さ [rad/s] の上限 | gridmap・reactive の速さ。goals で歩き回る速さは `max_speed` の 0.9 倍 |
| `speed_limit` | `--speed` で選べる進む速さの上限 [m/s]（このプログラムで走らせてよい上限）。`--speed max` はこの値。省略すると `max_speed`（遅くはできるが、速くはできない）。burger と mentorpi_m1_sim（Gazebo）は 0.40 | `--speed` の範囲の確かめ |
| `hw_max_speed` | メーカーの公表値の、進む速さの上限 [m/s]。参考として書くだけで、走りには使わない（省略できる）。burger 0.22、MentorPi M1 0.6。UGV Rover は、信頼できる出典で確かめられていないので書いていない | ログの `[配置]` |
| `accel`・`turn_accel` | 速さの変化の上限 [m/s²]・[rad/s²] | 速さの指令を少しずつ変える（急に変えると車輪が滑る） |
| `topics.cmd_vel` | 速さの指令を送るトピック | |
| `topics.cmd_vel_type` | `TwistStamped`（ROS 2 Jazzy の TurtleBot3）か `Twist` | |
| `topics.odom`・`topics.scan`・`topics.imu` | 車輪の進んだ距離・レーザー・ジャイロのトピック | 位置の推定、地図、棒の見分け |
| `topics.position`・`position_start` | 進んだ距離を測るトピックと、それを起動するコマンド（省略できる。MentorPi M1 は `/odom_rf2o`） | 位置の推定。出ていなければ、起動のコマンドを示して止まる（3.5.0） |
| `camera.image`・`camera.info` | カメラの色の画像と、焦点などの値のトピック（省略できる。省略すると色を確かめない） | goals で、目印の色を確かめる（3.7.0） |
| `camera.depth` | 色の画像にそろえた深さの画像のトピック（省略できる。16UC1 の mm か 32FC1 の m） | 棒と背景を分ける（3.7.0） |
| `camera.x`・`camera.y`・`camera.z` | カメラの位置。ロボットの中心から前へ・左へ、床から [m] | 候補の位置を画像の中へ写す |
| `camera.focal_scale` | 焦点距離に掛ける値（省略時 1.0）。MentorPi M1 は実物で測った 1.06 | 同上 |
| `buzzer.topic`・`buzzer.type`・`buzzer.freq`・`buzzer.on_time`・`buzzer.off_time` | ブザーを鳴らすトピックと型、音の高さ [Hz]、鳴らす・休む時間 [s]（省略できる。MentorPi M1 は Hiwonder の基板のブザー） | goals で、タッチしたらゴールの番号の回数だけ鳴らす（3.7.0） |

## 2. 切り替え方

どちらかで選びます。両方あるときは `--robot` が優先です。省略すると `turtlebot3_burger` です。

```bash
python3 navigators/gridmap/navigator.py --robot ugv_rover --goal 1.0 0.5 --world five
ROBOT_PROFILE=ugv_rover python3 missions/goals/navigator.py --count 1 --all-present --known
```

`--robot` は、どの navigator.py にも付けられます（[common/robot_profile.py](../common/robot_profile.py) が、ほかの引数を読む前に取り除きます）。選んだロボットは、ログの `[配置]` に書きます。

### 進む速さを変える（--speed）

`--speed 0.30` のように付けると、その回だけ、進む速さの上限（`max_speed`）を変えます。環境変数 `ROBOT_SPEED` でも同じです（両方あるときは `--speed`）。`--robot` と同じく、どの navigator.py にも、起動のスクリプト（`scripts/goal_demo.sh`・`missions/*/run.sh`）にも付けられます。

- 範囲は 0.05 m/s から、設定の `speed_limit` まで。範囲の外なら、範囲を示して止まります。
- `--speed max` で、その上限（`speed_limit`）にします。Gazebo の burger と MentorPi M1 では 0.40 m/s です。メーカーの公表値（`hw_max_speed`）にはしません。このプログラムで確かめた速さを超えると、地図づくりと棒の見分けが間に合わず、止まるまでの距離も長くなるおそれがあるためです。
- 実物の設定（`mentorpi_m1`・`ugv_rover`）には `speed_limit` が無いので、設定の `max_speed` が上限のままです（遅くはできますが、速くはできません。`--speed max` も `max_speed`）。実物で遅い速さから確かめたら、設定に `speed_limit` を足して、少しずつ上げます。
- 0.20 m/s より遅くすると、着けない境目をあきらめるまでの時間（20 秒）と、目印を見直す位置に着けないときの時間（25 秒）を、速さに反比例して伸ばします（0.10 m/s なら 2 倍）。
- 回る速さ（`max_turn`）と加速の上限は変えません。
- ログの `[配置]` に、使った速さと設定の値を書きます。

### Gazebo で MentorPi M1 を動かす

起動のスクリプト（`scripts/goal_demo.sh`・`missions/goals/run.sh`）に `--robot mentorpi_m1_sim` を付けます。世界も、ロボットのルールも、同じロボットで起動します。

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --robot mentorpi_m1_sim
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore --robot mentorpi_m1_sim
```

- 使える世界は pentagon と five です（hexagon は TurtleBot3 の元の起動のファイルなので、burger だけ）。
- two_goals と three_goals も、3.0.0 から goals を呼ぶので、`--robot` でロボットを選べます。
- Ubuntu の中で世界だけを起動するときは、`ROBOT_PROFILE=mentorpi_m1_sim ros2 launch .../worlds/five/launch.py` です。

## 3. 実物で動かす形

`simulated: false` のロボットを選ぶと、ロボットのルールは「実物で動かす形」になります。Gazebo を使う部分は、次のように変わります。

| | Gazebo（simulated: true） | 実物（simulated: false） |
| :--- | :--- | :--- |
| 世界 | 動いている Gazebo から自動で判定する | `--world` で指定する（例: [worlds/room](../worlds/room/README.md)）。無いと止まる |
| ゴールの目印・塀 | Gazebo に置く | 置かない。ルールが「出発点から前へ ○ m、左へ ○ m」とログに出すので、人が棒（と塀）を置く。置いたら Enter を押す（`--no-wait` で待たない） |
| 審判（goals） | Gazebo の本当の位置で判定する | 使わない。結果は「結果（ロボットの判断）」として出すので、人が見て確かめる |
| 時間 | シミュレーション時間 | 実際の時間 |

起動に使う `scripts/goal_demo.sh` と `missions/*/run.sh` は、Gazebo と TurtleBot3 を起動するためのものなので、実物では使いません。navigator.py を直接動かします。実物の形に対応しているのは、navigators/ の 3 つ（gridmap・explore・reactive）と missions/goals です。two_goals・three_goals は、Gazebo だけで動きます。

出発点の向きは、世界の +x（world.yaml の `yaw: 0`）だけに対応しています。ロボットは、正面を +x に向けて置きます。

## 4. MentorPi M1 で動かす手順

Hiwonder の説明（wiki.hiwonder.com の MentorPi、2026-12-16 に読んだ）から書いた手順です。2026-12-27 に、実物（ロボットのソフト V2.0.2）で 4-2・4-4 と、4-6 の gridmap のゴール 1 つ（0.08 m/s）を確かめて直しました。4-3・4-5 の git clone と、missions/goals は、まだ実物で確かめていません。

**4-1. つなぐ**

1. ロボットの電源を入れ、PC をロボットと同じネットワークにつなぎます（ロボットが出す Wi-Fi か、家の Wi-Fi。家の Wi-Fi に入れる設定は、Hiwonder の説明の「LAN モード」）。
2. PC から SSH でロボットの Raspberry Pi に入り、ROS 2 の入った Docker のコンテナに入ります。コンテナの名前は `docker ps` で確かめます。

   ```bash
   docker ps
   docker exec -it <コンテナの名前> bash
   ```

**4-2. ロボットのアプリの自動起動を止める**

ロボットは電源を入れると、Hiwonder のアプリ（手元の操作など）が自動で動きます。そのうち 5 つの部品が、速さの指令（`/controller/cmd_vel`）を送る口を持っています。ルールは、ほかに速さの指令を送るものがあると、走らずに止まります。コンテナの中で、この 5 つだけを止めます。モーター・LiDAR・`/odom` を動かす部分は止めないので、4-3 は、最後の「LiDAR から進んだ距離を求める部品」だけを起動します（ロボットのソフト V2.0.2 で確かめた。2026-12-27）。

```bash
for p in lidar_controller line_following object_tracking hand_gesture joystick_control; do
  pkill -INT -f "install/.*/lib/.*/$p --ros-args"
done
ros2 topic info /controller/cmd_vel   # Publisher count: 0 になったことを確かめる
```

`~/.stop_ros.sh` でも止められますが、ROS の部品をすべて止めるため、4-3 の bringup を起動し直す必要があります。終わった後にアプリを戻すときは、コンテナの外（ロボットの Raspberry Pi）で `sudo systemctl restart start_node.service` を実行します。

**4-3. ロボットを動かす部分（bringup）を起動する**

モーター・車輪の進んだ距離・ジャイロ・LiDAR を動かすノードを起動します。説明に出ていた起動のファイルは次のものです。ターミナルを分けて起動します。

```bash
ros2 launch ros_robot_controller ros_robot_controller.launch.py   # モーターの基板とジャイロ
ros2 launch controller controller.launch.py                        # 速さの指令を車輪へ。車輪の進んだ距離
ros2 launch controller odom_publisher.launch.py                    # /odom（車輪とジャイロを EKF でまとめる）
ros2 launch peripherals lidar.launch.py                            # LiDAR
```

次に、LiDAR から進んだ距離を求める部品（`/odom_rf2o` を出す）を起動します。Hiwonder のアプリの自動起動では動かないので、どちらの場合も起動します（3.5.0 から）。

```bash
ros2 launch controller rf2o_laser_odometry.launch.py
```

MentorPi M1 の `/odom` の速さは、送った速さの指令そのもので、測った値ではありません（Hiwonder の `odom_publisher_node.py`）。0.08 m/s で 4 秒まっすぐ進めると、`/odom` は 0.317 m、実際は 0.28 m でした。`/odom_rf2o` は 0.279 m（実際は 0.29 m）だったので、ルールは進んだ距離を `/odom_rf2o` で測ります（設定の `topics.position`）。向きは、これまでどおりジャイロ（`/imu`）です。`/odom_rf2o` が出ていないと、ルールは起動のコマンドを示して止まります。LiDAR から求めるため、周りに壁や物がない広い所では、ずれやすくなります。

**4-4. トピックを確かめて、設定を直す**

```bash
ros2 topic list
ros2 topic info -v /controller/cmd_vel
ros2 topic echo --once /odom --field pose.pose.position
```

- `topics` の名前と、速さの指令の型（Twist か TwistStamped）を、[mentorpi_m1.yaml](mentorpi_m1.yaml) と合わせます。実物（ロボットのソフト V2.0.2、2026-12-27）では、速さの指令は `/controller/cmd_vel` の Twist、レーザーは `/scan_raw` でした。Hiwonder の `lidar.launch.py` では、体に当たった点を除いて `/scan` を出す部品がコメントで外されていて、`/scan` は出ません。レーザーの角度 0 は前で、左回りに増えます（ROS の決まりのとおり）。
- LiDAR の取り付けの位置と高さ、ロボットの半径を巻き尺で測り、`lidar_x`・`lidar_height`・`radius` を直します。

**4-5. プログラムを入れる**

ロボットの中で、このリポジトリを `git clone https://github.com/5garashi/ros2GoalNavigation.git` で取ります。PC から、要るフォルダー（`common`・`navigators`・`missions/goals`・`robots`・`worlds`）だけを写してもかまいません。コンテナの中で `python3 -c "import numpy, yaml"` が通ることも確かめます。このプログラムは ROS 2 Jazzy で作り、Humble ではまだ動かしていません。

**4-6. 動かす**

部屋に囲い（[worlds/room](../worlds/room/README.md) の例では一辺 2.4 m）を作り、ロボットを出発点に、正面を +x に向けて置きます。初めは、ゴールの座標をロボットのルールに渡す、ゴール 1 つの形から始めます。

- ルールは、走り始めた所と向きを原点にします。前に走った後や、ロボットを手で運んだ後でも、そのまま走らせられます（3.4.2 から）。
- `--goal` は部屋の座標です。room の出発点は (-0.80, 0.00) なので、`--goal 0.8 0.0` は出発点から前へ 1.60 m、`--goal -0.4 0.0` は前へ 0.40 m です。ログの `[配置]` に「出発点から前へ ○ m、左へ ○ m」と出ます。

```bash
python3 navigators/gridmap/navigator.py --robot mentorpi_m1 --world room --goal 0.8 0.0
python3 missions/goals/navigator.py --robot mentorpi_m1 --world room --count 1 --all-present --known
```

- いつでも Ctrl+C で止められます。止めると、ルールは速さ 0 の指令を送ります。念のため、ロボットの電源をすぐ切れる所にいます。
- ゴールの棒は、LiDAR の高さ（`lidar_height`）より高くします。細い棒（3 cm）は、遠いとレーザーに当たりにくいので、5 cm ほどが確かです。
- 実物では、ロボットはゴールの中心まで行かず、中心から「ロボットの半径 + 0.12 m」の手前で止まってタッチとします（棒と台にぶつからないため。missions/goals 1.8.0）。目印の台は、直径 180 mm 以下にします。
- PC の RViz2 でロボットの地図やレーザーを見るには、PC とロボットの `ROS_DOMAIN_ID` を合わせます。PC は Jazzy、ロボットは Humble なので、つながらないときは、ロボットのログ（ターミナル）で確かめます。

## 5. 新しいロボットを足す

1. `turtlebot3_burger.yaml` を写して、`robots/<名前>.yaml` を作ります。
2. ロボットの上で `ros2 topic list` と `ros2 topic info -v /cmd_vel` を実行し、トピックの名前と型を書きます。
3. 半径、レーザーの位置と高さを測って書きます。速さは、初めは遅くします。

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-27 JST
