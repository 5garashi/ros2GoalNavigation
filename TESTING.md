<!--
  ファイル名 / File: TESTING.md
  概要 / Description: ROS 2 学習環境の確かめ方
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-13
  版 / Version: 2.5.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 確かめ方（TESTING）

このフォルダーを変えたとき（README の手順、`ros2_env.sh`、入れるパッケージ、`.wslconfig` など）は、下の「1. 自動の確認」を流し、`RESULT: OK` を確かめてから終えます。共通の決まりは、品質確認規定（<https://5garashi.github.io/5garashi-quality/>）の第11条 （9） と 4-2 によります。

`missions/` の下の区画（[missions/goals](missions/goals/TESTING.md)・[missions/two_goals](missions/two_goals/TESTING.md)・[missions/three_goals](missions/three_goals/TESTING.md)）は、それぞれの TESTING.md で確かめます。3.0.0 から、two_goals と three_goals は goals を呼ぶだけなので、goals を変えたときは 3 つとも流します。`navigators/explore`・`navigators/gridmap`・`common/` を変えたときは、それを使う区画の確認も流します。

## 1. 自動の確認（tools/verify_sim.sh）

Ubuntu の中で、このフォルダーから実行します。所要時間は 1 回 2 分ほどです。Gazebo と RViz2 の画面が開き、終わると自動で閉じます。

```bash
wsl -d Ubuntu-24.04
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation
bash tools/verify_sim.sh hexagon    # 元の世界（六角形の壁）。省略時もこれ
bash tools/verify_sim.sh pentagon   # 正五角形の壁の世界
bash tools/verify_sim.sh five       # 柱を壁でつないだ「5」の世界
```

世界の名前は `worlds/` のフォルダー名です。ある世界のフォルダー（`worlds/名前/`）を変えたときはその世界を、`common/` やそれ以外を変えたときは、すべての世界を流します。

ほかのシミュレーションを開いたまま流すときは、通信を分けるため、先に `export GZ_PARTITION=verify ROS_DOMAIN_ID=77` を実行します。分けずに流したときに別の Gazebo が動いていると、スクリプトは何もせずに止まります（終了コード 2）。

確かめること:

| 番号 | 確かめること | 合格の条件 |
| :--- | :--- | :--- |
| 1 | 環境 | `ROS_DISTRO=jazzy`、`TURTLEBOT3_MODEL=burger`、パッケージの版が表示される |
| 2 | Gazebo で世界を起動 | 120 秒以内に `/scan` が出る |
| 3 | /scan の周期 | 値が出る（参考。5 Hz の設定に対し、作者の PC では約 4 Hz） |
| 4 | `/cmd_vel`（TwistStamped）で前進 | `/odom` の x が 0.05 m より大きく増える（`OK: 前進した`）。進まなければ 3 回まで送り直す |
| 5 | RViz2 を起動 | 60 秒以内に `/scan` を購読し、その後も動いている |
| 6 | ログ | 止める前の Gazebo・RViz2 のログに error・fatal・segmentation がない |

終了コードは、合格で 0、不合格で 1、別の Gazebo が動いていて中止したときは 2 です。

## 2. ゴールへ向かう確認（tools/verify_nav.sh）

ロボットのルール（`navigators/名前/`）・`common/`・世界を変えたときに流します。世界を起動し、決まった乱数の種で続けてゴールへ向かわせ、毎回、Gazebo の本当の位置とゴールの差を測ります。1 回 3〜5 分ほどかかります。流している間、起動と各種の開始の時刻、2 秒ごとの「ゴールまで」を表示します。ファイルに書き出すときは `tail -f` で進み具合を見られます。

```bash
bash tools/verify_nav.sh pentagon 1 2 3                  # ルール reactive（省略時）、正五角形の世界、種 1・2・3
bash tools/verify_nav.sh --nav gridmap hexagon 1 2       # ルールを指定、元の世界、種 1・2
bash tools/verify_nav.sh --nav gridmap five goal:-0.55,-0.5 goal:0.55,0.6   # 種の代わりにゴールを指定（five の袋の中）
```

ゴールの位置を知らないルール（explore）も、同じ道具と同じ基準（本当の位置とゴールの差が 0.30 m 未満）で確かめます。ロボットが自分で「着いた」と判断して止まった位置を測ります。

流している様子は、別の RViz2 で見られます。`GZ_PARTITION`・`ROS_DOMAIN_ID` を分けて流しているときは、同じ `ROS_DOMAIN_ID` で `ROS_DOMAIN_ID=77 rviz2 -d rviz/goal_demo.rviz の写し` を開きます（設定のファイルは RViz2 が書き換えることがあるため、写しを渡す）。

ルールを変えたときは、そのルールで pentagon 種 1〜3 と、five の袋の中の 2 つのゴール（上の例）を流します。common/ を変えたときは、すべてのルールで pentagon 種 1〜3 を流します。ロボットの設定を変えたときは、2-2 も流します。

**流している間は、スクリプト（tools/・scripts/）を書き換えないでください。** bash は流しながらスクリプトを読むため、途中で書き換えると、構文の誤りで止まり、後片付け（世界を止める）が動かずに試験の世界が残ります（2026-12-14 に起きた）。残ったときは、その GZ_PARTITION のプロセスを止めます。

| 確かめること | 合格の条件 |
| :--- | :--- |
| ルールのプログラム（navigator.py）の結果 | 終了コード 0（「到着しました」） |
| 本当に着いたか | Gazebo の本当の位置とゴールの差が 0.30 m 未満（位置を車輪と IMU から求めるため、0.1〜0.2 m のずれは残る） |

ほかのシミュレーションを開いたまま流すときは、`tools/verify_sim.sh` と同じく、先に `export GZ_PARTITION=verify ROS_DOMAIN_ID=77` を実行します。

## 2-2. ロボットの設定の確認（tools/verify_robot_profile.py）

ロボットの設定（`robots/*.yaml`・`common/robot_profile.py`）や、それを読む所（`common/nav_base.py`・各 navigator.py の速さと大きさ）を変えたときに流します。Gazebo は使わず、1 分ほどで終わります。最後に `RESULT: OK` が出れば合格です。

```bash
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation
python3 tools/verify_robot_profile.py
```

| 確かめること | 合格の条件 |
| :--- | :--- |
| 省略時の設定 | `turtlebot3_burger` が選ばれ、半径・レーザーの位置・加速・速さの上限・壁から離れる距離・通り道の幅・goals の歩き回る速さ・トピック・時間が、設定を足す前（1.15.0）にプログラムに書いていた値と同じ |
| 速さの指令 | burger は TwistStamped、ugv_rover は Twist で作られ、渡した速さが入る |
| 選び方 | `--robot 名前`・`--robot=名前`・環境変数 `ROBOT_PROFILE` で選べ、両方あるときは `--robot` が優先される。`--robot` は、ルールの引数から取り除かれる |
| 知らない名前 | 選べるものを示して止まる |
| 設定ファイル | `robots/` のすべての YAML に、必要な項目がそろっている |
| 実物の形 | `--robot mentorpi_m1` で `--world` を付けないと、gridmap と goals が部屋の世界の指定を求めて止まる。Gazebo の gz の部品が無くても、読み込みで失敗しない |
| 進んだ距離を測るトピック | `topics.position` は mentorpi_m1 だけが `/odom_rf2o`（起動のコマンド `position_start` もある）。mentorpi_m1 では、`/odom_rf2o` の 1 歩の大きさだけ前へ進み、`/odom` の速さ（指令）は足さない。`/odom` の速さが 0 のあいだは進まず、負なら後ろへ進み、0.3 m より大きい 1 歩は数えない（3.5.0） |
| 位置の原点 | 実物（mentorpi_m1）では、`/odom` の (1.0, 0.5)・左 90° の所から走り始めても、そこが原点 (0, 0, 0) になり、前へ進むと +x へ進む（IMU あり・なしの両方）。Gazebo（burger）では、これまでどおり `/odom` の値をそのまま使う（3.4.2） |
| 進む速さ（`--speed`） | `--speed`・`--speed=`・環境変数 `ROBOT_SPEED` で、gridmap・reactive の速さの上限と goals の歩き回る速さ（0.9 倍）が変わり、`--speed` が優先され、ルールの引数から取り除かれる。0.20 m/s より遅いと時間の閾値が伸び（0.10 で 2 倍）、ログの `[配置]` に値が出る。範囲の外（burger の 0.40 より速い、0.05 より遅い、数でない、実物で設定の値より速い）は、範囲を示して止まる。`--speed max`（大文字・環境変数でも）は burger で 0.40、実物の mentorpi_m1 で 0.15（メーカーの公表値 0.6 にはならない）。すべての設定で max_speed ≤ speed_limit（実物は ≤ hw_max_speed） |

実物のロボット（ugv_rover・mentorpi_m1）に速さの指令が届くかと、実物の形でゴールまで動くかは、この確認では分かりません。実物で、[robots/README.md](robots/README.md) の手順で確かめます。

## 2-3. Gazebo の MentorPi M1 の確認

robots/mentorpi_m1/・robots/mentorpi_m1_sim.yaml・common/robot_spawn.py・common/robot_select.sh・世界の launch.py を変えたときに流します。環境変数 `ROBOT_PROFILE` で MentorPi M1 を選び、「2.」と goals の verify.sh を流します。1 回 2〜5 分です。

```bash
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation
export ROBOT_PROFILE=mentorpi_m1_sim
bash tools/verify_nav.sh --nav gridmap five 1
bash tools/verify_nav.sh --nav reactive pentagon 1
bash tools/verify_nav.sh --nav explore five 1
OPTS="--count 3" bash missions/goals/verify.sh five 3
```

合格の条件は「2.」と goals の verify.sh と同じです（到着、審判の判定で完了）。MentorPi は速さの上限が 0.15 m/s なので、TurtleBot3（0.20 m/s）より時間がかかります。

## 3. 手で確かめること

自動の確認では、キーボードの操作と画面の見た目は確かめられません。README の手順を変えたときは、次も手で確かめます。

1. README の「1. 起動する」の 3 つのターミナルを順に起動する。
2. teleop_keyboard で w を数回押し、Gazebo の中でロボットが前に進むことを見る。s で止まることを見る。
3. RViz2 に、周りの柱の形に沿った /scan の点が表示されることを見る。
4. 正五角形の壁の世界では、Gazebo を開いたときに、正面の壁に「5garashi.com」が左から右へ読める向きで刻まれていること、5 つの頂点に緑の五角柱があり、どれも一辺を中心に向けていることを見る。
5. scripts/goal_demo.sh を実行し（省略時は正五角形の世界とルール gridmap）、Gazebo の赤い目印のところでロボットが止まり、時間が表示されることを見る。RViz2 に、ロボットが作った地図（黒い升目）と計画した道（線）が出ることを見る。
6. PowerShell で scripts/goal_demo.sh を実行し、Gazebo と RViz2 が開き直り、RViz2 にもゴールの目印（赤い円）が出て、ロボットが着いて止まることを見る。続けてもう一度実行し、起動し直してから次のゴールへ向かうことを見る。
7. goal_demo.sh を実行したときに「ロボットのログ」の窓が開き、`[開始]` から `[結果]`・`[終了]` までの行が走っている間に流れ、`[終了]` の後に「Enter を押すと、この窓を閉じます」と出て止まることを見る。ルール（`--nav`）や common/runlog.py・common/log_viewer.* を変えたときは、そのルールで見る。

## 4. 報告のしかた

報告には、流したもの（自動の確認・手の確認）、`RESULT:` の行、不合格の項目とそのログ（`/tmp/world.log`、`/tmp/rviz.log`）を書きます。

## 5. 既知の事象

| 事象 | 扱い |
| :--- | :--- |
| RViz2 を止めると `exit code -11`（セグメンテーション違反）で終わることがある | 止めた後だけで起こり、表示中には起きていない。自動の確認では、止める前のログだけで判定する（2026-12-13 確認） |
| Gazebo の画面が、止める信号（SIGINT）の後 5 秒以内に終わらず、SIGTERM で終わることがある | 同上 |
| `ros2 topic hz` を時間切れで止めると `failed to initialize wait set` と出ることがある | 測定の終わり方による表示で、不合格にはしない |
| 進みながら回ると、odom の向きが本当の向きよりずれる（8 秒で約 45°）。その場で回る・まっすぐ進むときは、ほとんどずれない。回る向きを急に逆にすると、10° ほどずれる | goal_navigator.py は、その場でゆっくり回ってから進み、速さの変化を滑らかにしている（2026-12-14 確認） |
| ゴールの目印の棒（Gazebo の見た目だけの物）を、ロボットのレーザーが障害物として見る | 各ルール（common/nav_base.py の `scan_points`）は、ゴールから 10 cm 以内の点を無視する。これがないと、ゴールの約 0.2 m 手前で回り続ける（2026-12-14 確認） |
| RViz2 は、終わるときに `-d` で渡した設定のファイルを書き換えることがある（ファイルヘッダーが消えた） | goal_demo.sh は、rviz/goal_demo.rviz の写しを /tmp/goal_demo/ に作って渡す（2026-12-14 確認） |
| reactive は、five の袋（行き止まり）の中や奥のゴールで、同じ袋に入っては下がるのを繰り返し、時間切れになる | ルールの性質（見たものを覚えない）。gridmap では着く（2026-12-14 確認） |
| 止めた後に `[rviz2] <defunct>` が残ることがある | 終わったプロセスの名残で、`wsl --shutdown` で消える |

## 6. 確かめた記録

| 日付 | 版 | 内容 | 結果 |
| :--- | :--- | :--- | :--- |
| 2026-12-13 | 1.0.0 | 自動の確認を 2 回続けて実行 | 2 回とも `RESULT: OK` |
| 2026-12-14 | 1.2.0 | 自動の確認を、元の世界と五角形の世界で 2 回ずつ（別のシミュレーションを開いたまま、通信を分けて） | 4 回とも `RESULT: OK`。待ち方を直す前は、負荷が高いと「前進しない」「購読していない」が 1 回ずつ出た |
| 2026-12-14 | 1.2.0 | 五角形の世界を画面なしで動かし、カメラで撮って確かめた | 文字が外から正しい向きで読める。上から見て五角形、柱と緑の六角形は元の位置 |
| 2026-12-14 | 1.3.0 | 頂点の五角柱: 画面なしで撮影。箱を落として、五角柱（polyline）がぶつかる相手として働くかを試験 | 5 本とも一辺を中心に向けている。箱は五角柱の上面（1.4 m）で止まった |
| 2026-12-14 | 1.3.0 | 自動の確認を、正五角形の世界と元の世界で 1 回ずつ（通信を分けて）。別の Gazebo が動いているときに止まるかも確認 | 2 回とも `RESULT: OK`。分けずに流すと、動いている Gazebo を示して止まった |
| 2026-12-14 | 1.4.0 | ゴールへ向かう確認: 正五角形の世界で種 1・2・3、元の世界で種 1・2（通信を分けて） | 5 回とも到着。本当の位置との差は 0.21・0.17・0.14・0.14・0.15 m。直す前（進みながら回る作り）は 0.91・0.84 m で不合格だった |
| 2026-12-14 | 1.4.1 | 使う人の画面で、ゴールの約 0.2 m 手前で回り続けた件。記録（本当の位置・向き、IMU、指令）を取って調べ、直した後に、正五角形の世界で種 1〜5、元の世界で種 1・2（通信を分けて） | 7 回とも到着。本当の位置との差は 0.133・0.093・0.123・0.135・0.159・0.129・0.142 m。直す前は種 1・3 がゴールの 0.15〜0.25 m 手前で回り続け、不合格だった |
| 2026-12-14 | 1.5.0 | PowerShell から goal_demo.sh を実行（使う人の画面で）。続けて `--again` | 2 回とも到着（シミュレーション時間 22.3 秒・15.0 秒）。2 回目の本当の位置との差は 0.22 m。RViz2 の記録に誤りなし。RViz2 の目印の見え方は、まだ人の目で見ていない |
| 2026-12-14 | 1.5.1 | `--again` で、それまでの odom のずれ（4.5 m）を引き継いで迷った件を受け、`--again` をなくした版を、使う人の画面で PowerShell から実行（迷っていた前の goal_navigator が動いたまま） | 前の goal_navigator・Gazebo・RViz2 を止めて起動し直し、到着（シミュレーション時間 17.5 秒、本当の位置との差 0.13 m） |
| 2026-12-14 | 1.6.0 | フォルダー分けの後: world.sdf を作り直して前のものと比べた。world.yaml から求めた形とゴールの選び方を前のコードと比べた。verify_sim（pentagon・hexagon）、verify_nav（pentagon 種 1〜3、hexagon 種 1・2）を通信を分けて流した。知らない世界・ルールの名前を渡した | world.sdf は見出しと `-0.0000`→`0.0000` の 1 か所だけが違い、中身は同じ。形は同じで、pentagon のゴールは種 1〜5 で同じ（hexagon は探す範囲を変えたため別のゴール）。verify_sim は 2 回とも `RESULT: OK`。verify_nav は 5 回とも到着（差 0.133・0.158・0.116・0.143・0.109 m）。知らない名前では、使える名前を示して終了コード 2 |
| 2026-12-14 | 1.7.0 | 世界 five: 画面なしで真上から撮影。verify_sim five（通信を分けて） | 上から見て「5」の形（+x が上）。`RESULT: OK` |
| 2026-12-14 | 1.7.0 | five で reactive と gridmap を比べた: 種 1〜6、袋の中のゴール goal:-0.55,-0.5 と goal:0.55,0.6（通信を分けて） | gridmap は 8 回とも到着（種 4・5・6・1・2・3 の差 0.130・0.202・0.164・0.039・0.056・0.120 m、袋の中は 72.4 秒で 0.111 m、54.1 秒で 0.148 m）。reactive は種 2・3 は到着、種 4 は 250 秒たっても 3.6 m 手前で行き来し、袋の中の 2 つは 300 秒で時間切れ（1.108・0.901 m） |
| 2026-12-14 | 1.7.0 | nav_base に書き直した後の回帰: reactive pentagon 種 1〜3、gridmap pentagon 種 1〜3、gridmap hexagon 種 1・2（通信を分けて） | 8 回とも到着。差は reactive 0.139・0.121・0.133 m（1.6.0 とほぼ同じ）、gridmap 0.136・0.089・0.131・0.137・0.106 m |
| 2026-12-14 | 1.8.0 | explore（ゴールの位置を教えない）: five で種 1・2・3〜6 と袋の中の 2 つ、pentagon で種 1・2。gridmap と nav_base を直したので、gridmap five 袋の中・gridmap pentagon 種 1・reactive pentagon 種 1（すべて通信を分けて） | explore は 10 回とも、自分で棒を見つけて着いた（見つけるまで 8.0〜42.1 秒、差 0.080〜0.132 m）。直す前は five 種 3 が、棒の位置の推定のずれ（7 cm）で棒の点を壁として書き、ゴールの 0.22 m 手前で止まった。回帰の 3 回も到着（差 0.123・0.138・0.139 m） |
| 2026-12-15 | 1.8.3 | 地図を測った時刻の位置で書くよう直した後の回帰: explore five 種 3・上の袋 goal:0.55,0.6、gridmap five 下の袋 goal:-0.55,-0.5（通信を分けて）。missions/two_goals の verify.sh も 6 回（missions/two_goals/TESTING.md） | 3 回とも到着（34.9・69.4・67.9 秒、差 0.107・0.116・0.111 m）。「地図を消して見直す」は起きなかった |
| 2026-12-15 | 1.9.0 | 使う人の画面で goal_demo.sh を、explore（five、ランダム）・reactive（pentagon 種 1）・gridmap（pentagon 種 1）で 1 回ずつ実行し、ログのファイルと「ロボットのログ」の窓を見た。python3 -m py_compile と bash -n を、変えたすべてのファイルにかけた | 3 つとも到着（explore 18.3 秒、reactive 23.3 秒、gridmap 22.1 秒）。どのログにも `[配置]` から `[終了]` まで書かれ、ルールごとの出来事（explore の `[境目]`・`[候補]`・`[発見]`・`[到着]`、reactive の `[回避]`、gridmap の `[計画]`）が出た。窓は `[終了]` で止まり、Enter 待ちになった。1 回目は、棒を見つけた後の `[計画]` の理由が「目指す点が変わった」と出たため、「棒を見つけた」を優先するよう直した。構文の誤り 0 |
| 2026-12-16 | 1.16.0 | ロボットの設定を足した後: verify_sim five、verify_nav（gridmap five 1・reactive pentagon 1・explore five 1）、three_goals の verify.sh five 3、goals の verify.sh（2 通り） | すべて OK。gridmap 24.9 秒、reactive 24.6 秒、explore 49.0 秒で到着。ログの `[配置]` に「ロボット TurtleBot3 burger (Gazebo)」と出た。Twist を送る所（ugv_rover）は、Gazebo では試せない |
| 2026-12-16 | 1.17.0 | 実物の形と mentorpi_m1 を足した後: 2-2.（verify_robot_profile.py）。すべての navigator.py の文法の確かめ | 30 項目すべて OK。同じ日に Gazebo の回帰も流した: verify_sim five OK、verify_nav（gridmap five 1: 25.2 秒、reactive pentagon 1: 23.9 秒、explore five 1: 43.9 秒で到着）、three_goals の verify.sh five 3 完了 110.4 秒、goals の verify.sh 2 通り完了。実物の形は、ロボットが届いてから確かめる |
| 2026-12-16 | 1.18.0 | Gazebo の MentorPi M1 を足した後: 2-2.（33 項目）。2-3.（ROBOT_PROFILE=mentorpi_m1_sim）の 4 つ。TurtleBot3 で verify_sim five、verify_nav gridmap five 1、three_goals の verify.sh five 3、goals の verify.sh `--count 3` five 3 | すべて OK。MentorPi: gridmap 32.8 秒、reactive 34.2 秒、explore 56.7 秒で到着（差 0.104 m）、goals 完了 135.0 秒。TurtleBot3: gridmap 24.8 秒、three_goals 完了 112.5 秒、goals 完了 109.6 秒。手で動かすと、MentorPi は前進 0.40 m（指令どおり）、その場で回る速さは指令の約 8 割（メカナムの滑り） |
| 2026-12-16 | 2.0.0 | 新しい置き場所（ros2GoalNavigation）で: verify_robot_profile、verify_sim five、gridmap（five、種 1）、three_goals（five、種 3）、gridmap（five、種 1、`ROBOT_PROFILE=mentorpi_m1_sim`） | すべて `RESULT: OK`。three_goals は審判の判定で完了（G1 → G2 → G3、110.4 秒） |
| 2026-12-16 | 2.2.0 | 表示の言語（英語が省略時、`--lang ja`）: verify_robot_profile、verify_sim five、gridmap・explore（five、種 1）、two_goals（種 1）、three_goals（種 3）を英語で。goals（種 3）を英語と日本語で | すべて RESULT: OK。ログの印・結果の行が英語と日本語で切り替わることを確かめた |
| 2026-12-16 | 2.2.1 | 訳の見直しの反映（表示の文言と README）: verify_robot_profile、Python のコンパイル、全シェルの bash -n、md の相対リンク | すべて OK（リンク切れ 0）。Gazebo は流していない（文言だけの変更のため） |
| 2026-12-16 | 2.2.2 | 英語のログの画面と、英語のログの文言（ゴールの並べ方・true distances）: three_goals・two_goals・goals（five、種 3、`--no-rviz`）、Python のコンパイル。ログに新しい文言が出ることを目で確かめた | すべて OK（3 つとも審判の結果 done） |
| 2026-12-16 | 2.3.0 | 「5」の世界の中の横棒のてっぺんの刻印: make_world.py で five と pentagon を作り直した（pentagon は変わらないこと、five は top_text の部品が足されただけで、ほかの行が変わらないことを差分で確かめた）、真上と近くのカメラの画面で文字が読めることを目で確かめた、verify_sim five、verify_robot_profile | すべて OK |
| 2026-12-17 | 2.4.0 | three_goals 1.3.0・goals 1.4.0（全域の判断を早めた、棒が隠れた目印の取り違えを直した）: 各区画の TESTING.md の記録のとおり Gazebo で 8 回（five、`--no-rviz`）、Python のコンパイル | すべて完了（審判の結果 done）。explore はメソッドを 1 つ足しただけで動きは変わらないため、Gazebo では流していない |
| 2026-12-17 | 2.5.0 | `--speed` を足した後: 2-2.（verify_robot_profile.py に `--speed` の確かめを 12 項目足した）、Python のコンパイル。Gazebo（five、`--no-rviz`、環境変数 `ROBOT_SPEED`）で three_goals 種 3 を 0.40・0.10 m/s、goals 種 3 を 0.40 m/s（gridmap）、goals `--count 2 --all-present --known --nav reactive` 種 1 を 0.40 m/s、verify_nav gridmap five 1 を 0.40 m/s | すべて OK。three_goals は 0.40 m/s で 66.1 秒（0.20 m/s で 109.6 秒）、0.10 m/s で 192.8 秒、どちらも 3 / 3。goals は 76.8 秒・29.3 秒で完了。gridmap は到着。`--speed max` を足した後、ROBOT_SPEED=max で three_goals 種 3 を流し、0.40 m/s で完了 3 / 3（68.2 秒）、ログの `[setup]` に `--speed max` とメーカーの公表値が出た。two_goals は、ログに速さの行を足しただけなので Gazebo では流していない |
| 2026-12-17 | 3.0.0 | two_goals・three_goals を goals の呼び出しにした後: 各区画の TESTING.md の記録のとおり Gazebo で 4 回（通信を分けて、`--no-rviz`）。run.sh・verify.sh の構文、md の相対リンク | 3 回は完了。mod_five（使う人が作った世界）の two_goals、`--speed max` の 1 回は未完了（位置のずれ）。構文 OK、リンク切れ 0 件 |
| 2026-12-17 | 3.1.0 | goals の目印の位置の推定を、新しい観測ほど重く見るようにした後（通信を分けて、`--no-rviz`）: two_goals mod_five（3.0.0 で未完了の配置、`--speed max`）、two_goals mod_five 種 1・2・3（`--speed max`）、three_goals five 種 3・ゴールなし、goals five 種 3（`--speed max`） | 7 回とも完了。3.0.0 で未完了の配置は 99.6 秒で 2/2 |
| 2026-12-27 | 3.4.1 | mentorpi_m1.yaml のレーザーを `/scan_raw` に、半径を実物で測った 0.135 m にした後（それぞれの後に 1 回ずつ）: 2-2.（verify_robot_profile.py、`/opt/ros/jazzy/setup.bash` を読み込んで）。実物の MentorPi M1 で、トピックの名前と型（`ros2 topic info -v`）、`/scan_raw` の点の数と近い点、真正面と左に置いた箱が映る角度を確かめた | 62 項目すべて OK、`RESULT: OK`。ROS の環境を読み込まずに流すと、多くの項目が NG になる（読み込むこと）。実物: 箱は真正面で 358°（0.388 m）、左で 86°（0.400 m）。実物で走らせるのは、まだ |
| 2026-12-27 | 3.4.2 | 実物で走らせる位置の原点を直した後: 2-2.（verify_robot_profile.py に位置の原点を 4 項目足した。直す前の nav_base.py に戻して NG になることも確かめた）、Python のコンパイル。Gazebo（通信を分けて）で verify_nav の gridmap・reactive・explore を pentagon 種 1 2 3、goals の `OPTS="--count 3" verify.sh five 3`。実物の MentorPi M1（room、gridmap、`--goal -0.4 0.0 --speed 0.08`）で、手で出発点に戻した後（`/odom` の向きが左 75°）に 1 回 | 66 項目すべて OK（直す前は 2 項目 NG）。Gazebo は 9 回とも到着、goals は G1 → G2 → G3 で完了。実物: 直す前は右へ 90° 回ってから進んだが、直した後は回らずに前へ進んだ。止まった位置は、推定 0.28 m に対し実測 約 0.22 m、向きは左へ約 30°、走る間に左右にふらついた（車輪の距離の係数か向きの推定のずれ。別に調べる） |
| 2026-12-27 | 3.5.0 | 進んだ距離を `/odom_rf2o` で測るようにした後: 2-2.（verify_robot_profile.py に 8 項目足した。3.4.2 の nav_base.py に戻して NG になることも確かめた）、Python のコンパイル。Gazebo（通信を分けて）で verify_nav の gridmap・reactive・explore を pentagon 種 1 2 3、goals の `OPTS="--count 3" verify.sh five 3`。実物の MentorPi M1（room、gridmap、`--goal -0.4 0.0 --speed 0.08`）で、`/odom_rf2o` を起動せずに 1 回、起動して 1 回。その前に、速さの指令だけでまっすぐ 0.08 m/s・4 秒進め、`/odom`・`/odom_rf2o`・実測を比べた | 74 項目すべて OK（3.4.2 のコードでは 8 項目 NG）。Gazebo は 9 回とも到着（ゴールとの差 0.10〜0.18 m）、goals は G1 → G2 → G3 で完了。実物: 起動しないときは、起動のコマンドを示して止まった（終了コード 2）。起動したときは到着し、推定で前へ 0.28 m・横 0.00 m・左へ 11° に対し、実測は前へ 約 0.28 m・左へ 約 3 cm・左へ 約 12°（3.4.2 では推定 0.28 m に対し実測 約 0.225 m）。まっすぐの試し: `/odom` 0.317 m・`/odom_rf2o` 0.279 m・実測 約 0.29 m。走る間に右へ約 12° 曲がってから左へ曲がる S 字は残る（別に調べる） |
| 2026-12-27 | 3.6.0 | missions/goals 1.12.0（候補の本数の数え方）。記録は missions/goals/TESTING.md の 1.12.0 | 同左 |
| 2026-12-27 | 3.7.0 | missions/goals 1.13.0（カメラで色を確かめる、繰り上げ、見直しに行く、ブザー、台のまわりを通らない）と、gridmap・reactive の後ろの確かめ・見えた点を覚える。記録は missions/goals/TESTING.md の 1.13.0 | 同左（Gazebo では白い目印を白と見ない問題が残る） |
| 2026-12-28 | 3.8.0 | missions/goals 1.14.0（色は複数の候補の並べ替えの補助、タッチの取り消し、見回り、タッチの写真、決まったゴールから先にタッチ）。記録は missions/goals/TESTING.md の 1.14.0 | 同左（Gazebo の回帰は最後のコードで 14 通りすべて完了。うち歩き方が乱数の 1 通りは、1 回目は G1 に近づけず、流し直して完了。実物は最後のコードの ac（白・白・黒）が G1 → G2 → G3 にタッチ。Gazebo は深さの直しの前のコード） |
| 2027-01-02 | 3.8.0 | missions/goals 1.14.0 の `--flow --mover nav2`、navigators/nav2、gridmap・explore の変更の後。記録は missions/goals/TESTING.md の 2027-01-02 | 同左（Gazebo の 13 通りは、直した後にすべて OK） |

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-27 JST
