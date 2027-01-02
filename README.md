<!--
  ファイル名 / File: README.md
  概要 / Description: ROS 2 でゴールを探して向かうロボットのルールを、WSL2 上の Gazebo シミュレーションで学ぶ環境の説明と使い方
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-13
  版 / Version: 3.8.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# ros2GoalNavigation — ROS 2 でゴールを探して向かうロボットを学ぶ（WSL2 + Gazebo）

日本語 | [English](README.en.md)

バージョン / Version: 3.8.0 ・ 変更の記録: [CHANGELOG.md](CHANGELOG.md)

ROS 2（Robot Operating System 2、ロボットのプログラムを部品に分けてつなぐ仕組み）を、シミュレーションで学ぶための環境です。Windows 11 の WSL2（Windows Subsystem for Linux 2、Windows の中で Linux を動かす仕組み）の Ubuntu 24.04 に、ROS 2 Jazzy、ロボットのシミュレーター Gazebo Harmonic、TurtleBot3（小さな車輪のロボット）を入れて使います。

この環境では、自分で作った世界（壁と柱の配置）の中で、ロボットが LiDAR（レーザーで周りの距離を測るセンサー）を使って地図を作り、障害物を避けながらゴールへ向かいます。ゴールの座標をロボットのルールに渡さずに、レーザーで目印の棒を見分けて探す課題もあります。ロボットのルール（地図、A*、境目の探索、棒の見分け）は Python で書き、実物のロボット（Hiwonder MentorPi M1）でも動かせるように、ロボットごとの設定を分けています。

初めて使うときは、次の「0. 準備する」で必要なものを入れてください。毎回の起動は、「1. 起動する」の 3 つのコマンドで行います。1 つのコマンドで世界からロボットのルールまで起動するスクリプトもあります（「使い方のまとめ」）。

## 画面の例

### 「5」の世界

正五角形の壁の中に、柱を壁でつないで上から見ると「5」の形にした世界です（[worlds/five](worlds/five/README.md)）。頂点の緑の五角柱と、外の壁に刻んだ「5garashi.com」の文字は、正五角形の世界（[worlds/pentagon](worlds/pentagon/README.md)）と同じです。中の横棒のてっぺんにも「5garashi.com」を刻んであり、真上から見ると読めます。

![真上から見た「5」の世界。正五角形の壁と頂点の緑の五角柱の中に、白い壁が数字の 5 の形に並び、中の横棒のてっぺんに「5garashi.com」の文字が刻まれている](docs/images/five_world.png)

### 3 つのゴールを順にタッチする（three_goals）

[missions/three_goals](missions/three_goals/README.md) の課題です（3.0.0 から、プログラムは [missions/goals](missions/goals/README.md) にまとめ、three_goals/run.sh は goals を呼ぶだけです）。G1（赤い棒 1 本）・G2（青い棒 2 本）・G3（黄の棒 3 本）を、ランダムな位置に置きます（置かないこともあります）。ロボットは、世界の配置もゴールの位置も知らない状態から、レーザーで棒の本数を見分けて、G1 → G2 → G3 の順にタッチします。順番より先に見つけたゴールは、位置を覚えておきます。

**Gazebo（シミュレーターの画面）**: 真上から見たところです。上の赤が G1、左の青が G2、右の黄が G3 です。ロボット（TurtleBot3）は、G1 にタッチしたところです。中の横棒のてっぺんに「5garashi.com」の刻印が見えます。

![Gazebo を真上から見た three_goals の途中。「5」の世界の中に、赤・青・黄のゴールの棒と、赤い棒にタッチしたロボットがあり、中の横棒のてっぺんに「5garashi.com」の文字が刻まれている](docs/images/three_goals_gazebo.png)

**RViz2（ロボットが受け取ったデータの画面）**: 同じ走行の途中を、ロボットの側から見たところです。

![RViz2 に表示した three_goals の途中。灰色の地図、黒い壁、赤い矢印の軌跡、青と黄のゴールの円が見える](docs/images/three_goals_rviz.png)

| 画面の中のもの | 意味 |
| :--- | :--- |
| 薄い灰色の所 | ロボットがレーザーで見て「通れる」と分かった所（ロボットが作った地図） |
| 黒い点の並び | レーザーで見つけた壁 |
| 濃い灰色の所 | まだ見ていない所 |
| 赤い矢印の並び | ロボットの位置と向きの記録（車輪とジャイロから求めたもの） |
| 青・黄の円 | 見つけたゴール（G2・G3）の位置。順番が来るまで覚えておく |

**ログの窓**: 走っているあいだ、ロボットが何を決めたかが、時刻とともに Windows の窓（PowerShell）に流れます。`[発見]` はゴールの棒を見つけたとき、`[計画]` は道を計画し直したとき、`[状態]` は 2 秒ごとの様子です。省略時のログは英語（`[found]`・`[plan]`・`[status]`）で、下の画面の例は `--lang ja` を付けて日本語にしたものです。ログはファイルにも残ります（[missions/three_goals](missions/three_goals/README.md) の「5. ログ（記録）」）。

![日本語のログの窓。時刻・経過秒・種類ごとに色分けされた行が並び、G3 を見つけた行が緑で表示されている](docs/images/three_goals_log.png)

## 使い方のまとめ

やりたいことごとに、使うコマンドをまとめます。詳しい説明は、右の欄の節にあります。

| やりたいこと | コマンド | 詳しくは |
| :--- | :--- | :--- |
| ロボットをランダムなゴールへ自動で向かわせる（いちばん簡単） | PowerShell かコマンド プロンプトで `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh` | 3. |
| 同じことを、決まったゴールへ | 上の末尾に `--goal 1.5 1.0`（x・y、単位 m） | 3. |
| 同じことを、元の六角形の世界で | 上の末尾に `--world hexagon` | 3. |
| 同じことを、柱を壁でつないだ「5」の世界で | 上の末尾に `--world five` | 8. |
| 同じことを、別のルールで | 上の末尾に `--nav reactive`（省略時は `gridmap`） | 3.・8. |
| ゴールの座標をロボットのルールに渡さずに、探させる | 上の末尾に `--world five --nav explore` | 8. |
| 2 つのゴール（G1 → G2 の順にタッチ）を探させる（goals を `--count 2 --all-present` で動かす） | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh` | [missions/two_goals](missions/two_goals/README.md) |
| 3 つまでのゴール（置かないこともある。G1 → G2 → G3 の順にタッチし、無いものは飛ばす。ログを残す）を探させる | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh` | [missions/three_goals](missions/three_goals/README.md) |
| ゴールの数（1〜3）・必ず置くか・ゴールの座標をロボットのルールに渡すか・地図を作るか（gridmap・reactive）を選んで走らせる（今までの課題をまとめた区画。塀で囲んだゴールは「行けない」と判断する） | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known` | [missions/goals](missions/goals/README.md) |
| キーボードで動かす（元の世界） | 3 つのターミナルで、Gazebo・teleop_keyboard・RViz2 を起動 | 1. |
| Gazebo・RViz2 の画面を拡大・回転・平行移動する | マウスのホイール・ボタンで操作（Gazebo と RViz2 で割り当てが違う） | 1. |
| キーボードで動かす（正五角形の世界） | 1. のターミナル 1 だけ、`ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py` に替える | 2. |
| 位置がずれた・おかしくなった | 起動し直す（goal_demo.sh は毎回起動し直す） | 7. |
| 終える | 各ターミナルで Ctrl+C。メモリーを返すときは PowerShell で `wsl --shutdown` | 4. |
| 世界やルールを足す | worlds/・navigators/ に、既存のフォルダーを写して作る | 9. |
| 正しく動くかを自動で確かめる | Ubuntu の中で `bash tools/verify_sim.sh pentagon`・`bash tools/verify_nav.sh pentagon 1 2 3` | [TESTING.md](TESTING.md) |

コマンドを入れる場所に気をつけてください。`wsl -d Ubuntu-24.04 ...` は Windows 側（プロンプトが `PS C:\...>` や `C:\...>`）で使います。Ubuntu の中（プロンプトが `ユーザー名@...$`）では、`wsl -d Ubuntu-24.04 --` を外して `bash ...` から入れます。

プログラムの組み立てと、各ファイルの意味は「8. プログラムの構成」に、世界とルールの足し方は「9. 世界とルールを足す」にまとめています。

## 0. 準備する

### 必要なもの

- Windows 11 と WSL2 の Ubuntu 24.04（WSL の名前 `Ubuntu-24.04`）。Ubuntu 24.04 を直接入れた PC でも、`wsl -d Ubuntu-24.04 --` を外せば同じように動きます。ただし、ログの窓（Windows の PowerShell で開く）は WSL2 のときだけ開きます。
- ROS 2 Jazzy、Gazebo Harmonic、TurtleBot3 のパッケージ（「6. 入っているもの」）。ROS 2 の入れ方は、ROS 2 の公式の説明（docs.ros.org の Jazzy の「Ubuntu (deb packages)」）に従います。そのうえで、Ubuntu の中で次を入れます。

  ```bash
  sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations
  ```

### このリポジトリを置く

この README のコマンドは、Windows の `C:\5garashi.com.programs\ros2GoalNavigation` に置いた場合のパスで書いています（Ubuntu の中からは `/mnt/c/5garashi.com.programs/ros2GoalNavigation`）。ほかの場所に置いたときは、パスを読み替えてください。スクリプトは、自分の置き場所を自分で調べるので、どこに置いても動きます。

```powershell
git clone https://github.com/5garashi/ros2GoalNavigation.git C:\5garashi.com.programs\ros2GoalNavigation
```

最後に、Ubuntu の中で、ROS 2 の設定を読み込むファイルをホームに写します（「5. 再開するとき」）。

```bash
cp /mnt/c/5garashi.com.programs/ros2GoalNavigation/ros2_env.sh ~/ros2_env.sh
```

## 1. 起動する

ターミナル（PowerShell か Windows Terminal）を 3 つ開き、それぞれで次を実行します。

### ターミナル 1: Gazebo で TurtleBot3 の世界を開く

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Gazebo の画面が開き、六角形の壁の中に柱が並ぶ世界に TurtleBot3 Burger が置かれます。作者の PC では、起動から10秒ほどで /scan が出始めました。

### ターミナル 2: キーボードで動かす（teleop_keyboard）

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 run turtlebot3_teleop teleop_keyboard
```

このターミナルを選んだ状態で、キーを押します。

| キー | 働き |
| :--- | :--- |
| w / x | 前進・後退の速さを上げる / 下げる |
| a / d | 左回り・右回りの速さを上げる / 下げる |
| s または Space | 止める |
| Ctrl+C | teleop_keyboard を終える |

### ターミナル 3: RViz2 で /scan（レーザー距離センサーの値）を見る

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch turtlebot3_bringup rviz2.launch.py
```

RViz2 の画面に、ロボットの模型と、周りの柱に当たった /scan の点が表示されます。表示の設定は TurtleBot3 の標準（`model.rviz`）で、LaserScan の表示が最初から入っています。

### 画面の操作（Gazebo Sim と RViz2）

どちらもマウスで視点を動かせます。ただし、同じボタンでも働きが違います。とくに、左ボタンでドラッグすると、Gazebo では平行移動、RViz2 では回転です。

#### Gazebo Sim（Gazebo Harmonic）

| したいこと | 操作 |
| :--- | :--- |
| 拡大・縮小 | マウスのホイールを回す。または、右ボタンを押したまま上下に動かす |
| 平行移動 | 左ボタンを押したまま動かす |
| 回転（見る向きを変える） | ホイールを押したまま動かす。または、Shift を押しながら左ボタンで動かす |
| 物を中心にして見る | 物を右クリックして「Move to」。「Follow」を選ぶと、その物を追いかけて見る |
| 決まった向きから見る | 上の道具の列の右にある、プラグインの一覧から「View Angle」を足す。上・前・横などのボタンで視点を切り替えられる。家の形のボタンで、初めの視点に戻る |
| 止める・進める | 左下の再生・一時停止のボタン |

- **物を動かしてしまわないように**: 上の道具の列で「移動（Translate、T キー）」か「回転（Rotate、R キー）」を選んでいるときにドラッグすると、ロボットや柱が動きます。ロボットを動かすと、位置のずれ（odom のずれ）が起きます。Esc キーで、初めの「選択」に戻ります。
- **一時停止**: 一時停止すると、シミュレーション時間も止まります。ルールのプログラムも止まって待ちます。

出典: Gazebo Harmonic の説明「GUI」と「Manipulating models」（2026-12-16 に確かめた）。

#### RViz2

視点の種類が Orbit のとき（初めはこれです）。右の「Views」の欄の Type で、視点の種類を変えられます。

| したいこと | 操作 |
| :--- | :--- |
| 拡大・縮小 | マウスのホイールを回す。または、右ボタンを押したまま上下に動かす |
| 回転（注目している点のまわりを回る） | 左ボタンを押したまま動かす |
| 平行移動 | ホイールを押したまま動かす。または、Shift を押しながら左ボタンで動かす |
| 初めの視点に戻す | 「Views」の欄の「Zero」 |
| 真上から見る | 「Views」の欄の Type を「TopDownOrtho」にする。地図と道が見やすくなる。マウスの操作は Orbit と同じ |
| 注目する点を変える | 上の道具の列の「Focus Camera」を選び、見たい所をクリックする |

- **指令を送る道具**: 上の道具の列の「2D Pose Estimate」と「2D Goal Pose」は、画面をクリックすると指令を送ります。このアプリのルールは、これらの指令を使わないので、押しても動きは変わりません。視点を動かすときは「Move Camera」を選んでおきます。
- **画面の下の説明**: 操作の説明は、RViz2 の画面の下の欄にも出ます。Shift を押すと、Shift を使う操作の説明に変わります。

出典: 作者の PC の RViz2（14.1.24）が画面の下に出す操作の説明（2026-12-16 に確かめた）。

#### マウスの中ボタンがないとき（タッチパッドなど）

Shift を押しながら左ボタンでドラッグします。Gazebo では回転、RViz2 では平行移動になります。

## 2. 正五角形の壁の世界で起動する

六角形の壁を正五角形に替え、−x 側の壁の外側の面に「5garashi.com」を刻んだ世界（[worlds/pentagon](worlds/pentagon/README.md)）も使えます。壁の 5 つの頂点には緑の五角柱を置き、どの柱も一辺（底辺）を中心に向けています。中の 9 本の円柱と、ロボットの出発点（x −2.0 m、y −0.5 m）は、元の世界と同じです。形の詳しい仕様と作り直し方は、[worlds/pentagon/README.md](worlds/pentagon/README.md) にあります。

「1. 起動する」と同じく、ターミナルを 3 つ使います。替えるのはターミナル 1（Gazebo）のコマンドだけで、次のように実行します。ターミナル 2（teleop_keyboard）とターミナル 3（RViz2）は、「1. 起動する」と同じコマンドを実行します。

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py
```

元の世界は、`ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/hexagon/launch.py` でも開けます（「1.」と同じ世界）。

## 3. ランダムなゴールへ自動で向かわせる

ロボットのルール（省略時は [navigators/gridmap](navigators/gridmap/README.md)）が、毎回ランダムにゴールを決め、レーザー（/scan）で見た壁を避けながらロボットを動かし、ゴールに着いたら止めて、かかった時間を表示します。どの世界でも使えます（動いている世界を自動で判定）。

### 1 つのコマンドで動かす（おすすめ）

Windows の PowerShell かコマンド プロンプトで、次の 1 行を実行します。

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh
```

[scripts/goal_demo.sh](scripts/goal_demo.sh) が、次の 4 つを順に行い、進み具合を時刻つきで表示します。

1. 動いている Gazebo・RViz2・teleop_keyboard・前のルールのプログラムを止める（odom のずれを消すため）。
2. 世界（省略時は正五角形）を起動する（Gazebo の窓が開く）。
3. RViz2 を、ゴールの目印・ロボットが作った地図（/nav_map）・計画した道（/nav_path）も表示する設定（[rviz/goal_demo.rviz](rviz/goal_demo.rviz)）で起動する。
4. 「ロボットのログ」の窓（Windows の PowerShell の窓）を開き、ルール（省略時は gridmap）で、ランダムなゴールへ向かう。着いたら止めて時間を表示する。窓には、ロボットの出来事が走っている間に流れる（「ログ」）。

終わった後も、Gazebo と RViz2 は開いたままです。次のゴールへ向かわせるときも、同じ 1 行を実行します。毎回起動し直すので、それまでに手で動かしたり、ぶつけたりしてたまった odom のずれは残りません（起動し直さずに続けると、ずれを引き継いで、ゴールと違う所へ向かうことがあります）。

すでに Ubuntu の中にいるとき（プロンプトが `ユーザー名@...:~$` のとき）は、`wsl -d Ubuntu-24.04 --` を付けずに、`bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh` を実行します。Ubuntu の中には `wsl` のコマンドがないためです。

後ろに付けられるもの:

| 付けるもの | 意味 |
| :--- | :--- |
| `--world 名前` | 世界（worlds/ のフォルダー名）。`pentagon`（省略時）・`five`・`hexagon` |
| `--nav 名前` | ロボットのルール（navigators/ のフォルダー名）。`gridmap`（省略時。建物の配置は知らない・ゴールの位置は知っている）・`explore`（建物の配置もゴールの位置も知らない）・`reactive`（建物の配置は知らない・ゴールの位置は知っている。地図を作らない）。違いは次の「ルールの違い」 |
| `--goal X Y` | ゴールを決める（世界の座標、m） |
| `--seed 番号` | 乱数の種。同じ番号で同じゴールになる |
| `--no-viewer` | ログの窓を開かない（ログのファイルは残る） |

例: `... goal_demo.sh --world hexagon --seed 3`。作者の PC では、起動から到着まで 1〜2 分でした。

### ログ

ロボットのルールは、走っている間の出来事を 1 行ずつ、時刻とともに書きます。goal_demo.sh は「ロボットのログ」の窓を開き、そこに流します。最後に `[終了]` の行が出ると、窓は「Enter を押すと、この窓を閉じます」と出して止まります。窓を閉じても、ロボットは止まりません。

表示の言語は、省略時は英語です。日本語で出すには、コマンドに `--lang ja` を付けるか、環境変数 `GOALNAV_LANG=ja` を設定します（例: `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --lang ja`）。ターミナル・ログの窓・ログのファイルの文と、行の頭の `[種類]` が切り替わります。下の例と表は、日本語で出したときのものです（表の括弧の中は、英語で出したときの `[種類]`）。

1 行は次の形です。`[種類]` ごとに色を変えていますが、色が見分けにくくても、行の頭の `[種類]` で分かります。

```text
17:27:16  経過    5.2 秒  [発見] ゴールの棒を見つけました: 世界の座標で (0.59, -2.25)、3 回見て、まわりに壁がないことを確かめました。棒へ向かいます
```

- 左から、PC の時刻、シミュレーション時間の経過（ロボットが動き始める前は `-`）、種類、中身です。座標は世界の座標（m）です。
- ログのファイルは `logs/ルール-日時.log`（例: `logs/explore-20261215-172656.log`）に残ります。git には入れません。

| 種類 | 書くとき | 書くルール |
| :--- | :--- | :--- |
| `[配置]`（`[setup]`）・`[記録]`（`[record]`） | 始める前。世界・ルール・ゴールの位置と、ログのファイルの場所 | すべて |
| `[開始]`（`[start]`） | ロボットが動き始めた | すべて |
| `[状態]`（`[status]`） | 2 秒ごと。推定した位置、本当のゴールまでの距離、ルールごとの様子（暗い灰色で、目立たない） | すべて |
| `[回避]`（`[avoid]`） | ゴールの方向がふさがってそれ始めた、ゴールの方向へ戻った、どの向きも狭くてその場で回る | reactive |
| `[行き詰まり]`（`[stuck]`） | 20 秒ゴールに近づけず、下がって向きを変える | reactive |
| `[計画]`（`[plan]`） | 道を計画した（最初、目指す点が変わった、道がふさがった、下がった後、地図を消した後、棒を見つけた） | gridmap・explore |
| `[道なし]`（`[no-path]`） | 今の地図では道が見つからない（止まって、地図が新しくなるのを待つ。3.8.0 までは回って周りを見た） | gridmap・explore |
| `[後退]`（`[back-off]`） | 近づけないので少し下がる | gridmap・explore |
| `[地図]`（`[map]`） | 45 秒で 0.5 m も進めず、地図を消して見直す | gridmap・explore |
| `[境目]`（`[frontier]`） | まだ見ていない所との境目へ向かう | explore |
| `[あきらめ]`（`[give-up]`） | 着けない・道のない境目をあきらめる | explore |
| `[見回し]`（`[look-around]`） | 向かえる境目がなく、その場で回って見回す | explore |
| `[候補]`（`[candidate]`） | 細い物を見た、壁の端と判断した（ゴールにしない） | explore |
| `[発見]`（`[found]`） | ゴールの棒を見つけた | explore |
| `[到着]`（`[arrived]`） | 着いた（gridmap・reactive はゴールまでの距離で、explore は見つけた棒までの距離で判断） | すべて |
| `[時間切れ]`（`[timeout]`）・`[中断]`（`[abort]`） | 時間内に着けなかった、Ctrl+C で止めた | すべて |
| `[結果]`（`[result]`）・`[終了]`（`[end]`） | かかった時間、走った距離、止まった位置。最後の行 | すべて |

missions（goals と、goals を呼ぶ two_goals・three_goals）も同じ窓にログを出します（種類は [three_goals の README](missions/three_goals/README.md) の「5.」と [goals の README](missions/goals/README.md) の「6.」）。

前のログを後から窓で見るときは、PowerShell で次を実行します。`-NoStatus` を付けると `[状態]` の行を出しません。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path C:\5garashi.com.programs\ros2GoalNavigation\logs\<ログのファイル>
```

### ルールの違い

「ルール」は、ロボットをどう動かすかを決めるプログラムです（`navigators/` の下の `navigator.py`）。どのルールでも、ロボット（TurtleBot3 burger）、センサー、世界は同じです。違うのは、**ロボットが前もって何を知っているか**と、**走りながら見たものを覚えるか**です。

#### 前もって知っていること（まとめ）

| ルール | 建物の配置（外壁・内壁・柱の位置と形）を前もって知っているか | ゴールの位置を前もって知っているか |
| :--- | :--- | :--- |
| reactive | 知らない。地図も作らず、その場で見えた物を避ける | 知っている（プログラムがゴールの座標をロボットのルールに渡す） |
| gridmap | 知らない。走りながら、見た壁を地図に書いていく | 知っている（プログラムがゴールの座標をロボットのルールに渡す） |
| explore | 知らない。走りながら、見た壁を地図に書いていく | 知らない。「細い棒が 1 本立っている」という見た目だけを知り、自分で探す |

- 3 つのルールのどれも、建物の配置を前もって知りません。world.yaml には壁と柱の位置が書いてありますが、ロボットのルールが読むのは出発点（`spawn`）だけです。壁と柱の位置は、Gazebo に世界を作るためと、ゴールを壁から離して置くためにだけ使います。
- 「ゴールの位置を知っている」とは、プログラムがゴールを決めて、その座標をロボットのルールに渡すことです。explore では、プログラムはゴールを決めて Gazebo に棒を置きますが、その座標をロボットのルールには渡しません（画面の「本当のゴールまで」の表示と、試験の判定にだけ使います）。

#### 比べる表

| 項目 | reactive（地図なしの反応型） | gridmap（地図を作りながら道を計画する、省略時） | explore（建物の配置もゴールの位置も知らずに探す） |
| :--- | :--- | :--- | :--- |
| 建物の配置を前もって知っているか | 知らない | 知らない | 知らない |
| ゴールの位置を前もって知っているか | 知っている（ゴールの座標を渡す） | 知っている（ゴールの座標を渡す） | 知らない。自分で探す |
| 見た壁 | 覚えない（その場で避けるだけ） | 升目の地図に覚える | 升目の地図に覚える（gridmap と同じ） |
| 進む向きの決め方 | 今見えている中で、ゴールに一番近い、通れる向き | 地図の上で、ゴールまでの一番短い道を計画する | ゴールを見つけるまでは、まだ見ていない所へ。見つけたら、ゴールまでの道を計画する |
| 行き止まり | 同じ行き止まりに何度も入ることがある | 一度入った行き止まりには、二度と入らない | gridmap と同じ |
| 着いたかの判断 | 渡されたゴールの座標まで 0.12 m 未満 | 渡されたゴールの座標まで 0.12 m 未満 | 自分で見つけた棒の位置まで 0.12 m 未満 |
| 向いている使い方 | ロボットの動き方の基本を知る。地図があると何が良くなるかを比べる | ゴールへ確実に向かわせる | ゴールの座標を渡さずに、目的の物を探す動きを試す |

3 つとも、自分の位置は、車輪の進んだ距離（/odom）とジャイロの向き（/imu）を足し合わせて求めます（推測航法）。地図と照らして位置を直すことはしないので、長く走らせたり、ぶつけたりすると、位置がずれていきます。また、どれも 1 回の実行が終わると覚えたことを消し、学習はしません。

#### reactive（地図なしの反応型）

**前もって知っていること**: 建物の配置は知らない。ゴールの位置は知っている（ゴールの座標をロボットのルールに渡す）。

見えた障害物に、その場で反応して動きます。人が、壁があれば避けながら、ゴールのある方角へ歩くのに似ています。

1. 0.1 秒ごとに、レーザー（/scan）で周り 360° の距離を測る。
2. ゴールの方角から順に、左右 120° まで 5° ずつ、ロボットが通れる幅（0.41 m）に障害物がない向きを探す。
3. 見つけた向きへ進む。向きが大きくずれていれば、その場で回ってから進む。
4. 20 秒ゴールに近づけなければ、少し下がって向きを変える。

- **良い所**: しくみが単純で、計算が軽い。開けた場所なら、まっすぐゴールへ向かう。
- **苦手な所**: 見たものを覚えないので、片側だけ開いた袋（行き止まり）にゴールがあると、袋に入る → 奥の壁で行き詰まる → 下がる → 壁が見えなくなって、また同じ袋に入る、を繰り返す。

仕様: [navigators/reactive/README.md](navigators/reactive/README.md)・[図解](navigators/reactive/ALGORITHM.md)

#### gridmap（地図を作りながら道を計画する。省略時のルール）

**前もって知っていること**: 建物の配置は知らない（走りながら地図を作る）。ゴールの位置は知っている（ゴールの座標をロボットのルールに渡す）。

見た壁を地図に覚え、地図の上でゴールまでの道を計画します。人が、歩きながら見取り図を書き足し、その図で行き方を考えるのに似ています。

1. 床を 5 cm 角の升目に分けた地図を持つ。初めは、どの升目も「まだ見ていない」。
2. レーザーが当たった升目を「壁らしい」、通り抜けた升目を「空いているらしい」として、点数を足し引きする。何度も見て点数が 4 以上になった升目を壁とする（1 回の見間違いで地図が崩れないように）。
3. 壁を、ロボットの半径に余裕を足した分だけ膨らませ、通れない所にする。
4. A*（エースター）という探し方で、ゴールまでの一番短い道を探す。まだ見ていない升目は、通れるものとして扱う。
5. 道の少し先（0.35 m）を目指して走る。新しく見た壁で道がふさがったら、計画し直す。

- **良い所**: 行き止まりの奥の壁を地図に覚えるので、次の計画では袋の外を回る道を選ぶ。reactive が着けなかった所にも着く。
- **苦手な所**: 地図は推測航法の位置に書くので、位置がずれると地図もずれる。まだ見ていない所を通れるとして計画するので、壁を見つけるたびに道が変わり、遠回りになることがある。

仕様: [navigators/gridmap/README.md](navigators/gridmap/README.md)・[図解](navigators/gridmap/ALGORITHM.md)

#### explore（建物の配置もゴールの位置も知らずに探す）

**前もって知っていること**: 建物の配置は知らない（走りながら地図を作る）。ゴールの位置も知らない（自分で探す）。

ゴールの座標はロボットのルールに渡さず、ロボットが自分で探します。ロボットが知っているのは、「ゴールには細い棒（太さ 3 cm）が 1 本立っている」という見た目だけです。人が、初めての建物で、目印を探して歩き回るのに似ています。地図の作り方と道のたどり方は gridmap をそのまま使います。

1. gridmap と同じ地図を作る。
2. 地図の「境目」（空いている升目のうち、まだ見ていない升目と接する所）のうち、一番近い所へ向かう。境目へ行くと、その先が見えて地図が広がる。これを繰り返して、建物の中を順に見て回る。
3. レーザーで、両側の光が奥まで抜けている細い物（幅 9 cm 以下）を探す。同じ所で 3 回見えて、まわりに壁がなければ、ゴールの棒と決める（壁の端や柱の角を取り違えないように）。
4. 棒と決めたら、棒へ向かう。棒まで 0.12 m 未満になったら、自分で「着いた」と判断して止まる。

- **良い所**: ゴールの座標を渡さなくても、建物の中を見て回って見つける。
- **苦手な所**: 見て回る順は「一番近い境目」なので、遠回りになることがある。棒と同じくらい細い物が立っていると取り違える（今の世界にはない）。レーザーが届く 3 m より遠い棒は探さない。

仕様: [navigators/explore/README.md](navigators/explore/README.md)・[図解](navigators/explore/ALGORITHM.md)

ゴールが複数あり、決まった順にタッチするルール（goals。two_goals・three_goals は goals を呼ぶだけ）は、explore を元にした別の区画です（[missions/](missions/)、「8. プログラムの構成」）。

#### 比べた結果（「5」の世界、2026-12-14）

| ゴール | reactive | gridmap |
| :--- | :--- | :--- |
| 種 4 (0.04, −2.13) | 250 秒たっても 3.6 m 手前で行き来していた | 15.4 秒で着いた |
| 下の袋の中 (−0.55, −0.5) | 300 秒で時間切れ（1.1 m 手前） | 72.4 秒で着いた |
| 上の袋の中 (0.55, 0.6) | 300 秒で時間切れ（0.9 m 手前） | 54.1 秒で着いた |

時間はシミュレーション時間です。比べ方の詳しいことは [navigators/gridmap/README.md](navigators/gridmap/README.md) にあります。

#### ルールを選ぶ

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five                 # gridmap（省略時）
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav reactive   # 地図なしの反応型
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore    # ゴールの座標を渡さずに探す
```

同じ `--seed` を付けると、ルールを替えても同じゴールになるので、動きを比べられます。

ここで使っている言葉（境目、升目の地図、推測航法など）と、ロボット工学の用語との対応は、「8. プログラムの構成」の「ロボット工学の用語との対応」にあります。

### 手順を分けて動かす

1. 世界（「1. 起動する」のターミナル 1、または「2.」）を起動しておきます。RViz2 も開いておくと、動きが見やすくなります。
2. **teleop_keyboard を Ctrl+C で止めます。** teleop_keyboard はキーを押さなくても止まれの指令を送り続けるため、動かしたままではロボットが進みません（プログラムは、ほかに指令を送っているものを見つけると、知らせて止まります）。
3. teleop_keyboard を止めたターミナル 2 で、続けて次を実行します（`wsl` と `source` は済んでいるので、やり直す必要はありません）。

```bash
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/gridmap/navigator.py
```

地図なしの反応型で試すときは、`gridmap` を `reactive` に替えます。

表示の例:

```text
世界: pentagon  ゴール: x 1.00 m, y 1.91 m
  経過    2.0 秒  ゴールまで  3.71 m
  ...
到着しました
  かかった時間: シミュレーション時間 27.2 秒 / 実際の時間 54.7 秒
  走った距離: 3.80 m (直線距離 3.85 m)
```

- ゴールには、Gazebo に赤い円と棒の目印を置きます（次に実行したときに置き直します）。手順を分けて動かすときは、RViz2 の左下の Add → By topic → `/goal_marker` の Marker を足すと、RViz2 にも出ます。
- 時間は 2 つ表示します。シミュレーション時間は Gazebo の中の時計で、実際の時間は PC の時計です。作者の PC では Gazebo が実時間より遅く動くため、実際の時間の方が長くなります。
- ロボットを手で動かした後や、ぶつけた後に実行すると、odom のずれが残っているため、ゴールからずれた所で止まります。そのときは「7. 動かないとき」の「やり直す（リセット）」で起動し直してから実行します。
- 終わったら、手で動かすときは teleop_keyboard を起動し直します。
- ルールの仕様（ロボットが何を知っていて何を知らないか、動き方、つまずいた点）は、[navigators/gridmap/README.md](navigators/gridmap/README.md) と [navigators/reactive/README.md](navigators/reactive/README.md) にあります。

## 4. 終える

1. 各ターミナルで Ctrl+C を押します。
2. `exit` で Ubuntu を抜けます。
3. WSL2 が使うメモリーをすぐに返したいときは、PowerShell で `wsl --shutdown` を実行します。

## 5. 再開するとき（Windows を再起動した後など）

入れたものは残っているので、「1. 起動する」をそのまま行えば再開できます。

- `source ~/ros2_env.sh` を毎回打つのを省きたいときは、Ubuntu の `~/.bashrc` の最後に、その 1 行を自分で書き足してください。この環境を作るときは、既存のファイルを変えない約束のため、`~/.bashrc` は変えていません。
- `~/ros2_env.sh` を消してしまったときは、このフォルダーの [ros2_env.sh](ros2_env.sh) を写します。

  ```bash
  cp /mnt/c/5garashi.com.programs/ros2GoalNavigation/ros2_env.sh ~/ros2_env.sh
  ```

## 6. 入っているもの

作者が確かめたときの版です。

| 項目 | 内容 |
| :--- | :--- |
| WSL | 3.0.5.0（WSL2）。作者の PC では `%USERPROFILE%\.wslconfig` で、メモリー 8GB、CPU 6 個にしている |
| Linux | Ubuntu 24.04.5 LTS（WSL の名前 `Ubuntu-24.04`） |
| ROS 2 | Jazzy（`ros-jazzy-desktop` 0.11.0、`ros-dev-tools`） |
| シミュレーター | Gazebo Harmonic（`gz sim` 8.15.0、`ros-jazzy-ros-gz` 1.0.25） |
| ロボット | TurtleBot3（`ros-jazzy-turtlebot3` 2.3.7、`ros-jazzy-turtlebot3-simulations`）、型は `burger` |
| 入手元 | ROS 公式（ros2-apt-source 1.3.0）と Ubuntu 公式の apt リポジトリだけ |

`~/ros2_env.sh` は、ROS 2 の設定を読み込み、`TURTLEBOT3_MODEL=burger` を設定します。

TurtleBot3 の Jazzy 版では、速度の指令 `/cmd_vel` の型が `geometry_msgs/msg/TwistStamped` です。自分で指令を出すときは、この型を使います。

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

## 7. 動かないとき

| 症状 | 確かめること・対処 |
| :--- | :--- |
| 画面（Gazebo・RViz2）が開かない | PowerShell で `wsl --shutdown` を実行し、もう一度起動します。WSLg（WSL の画面表示の仕組み）が止まっていることがあります。 |
| `ros2: command not found` | `source ~/ros2_env.sh` を忘れています。 |
| ロボットが動かない | teleop_keyboard のターミナルを選んでからキーを押します。Gazebo の画面の左下が一時停止になっていないかも確かめます。 |
| /scan が RViz2 に出ない | Gazebo を先に起動してから RViz2 を起動します。RViz2 の左の一覧の Fixed Frame が `odom`（標準の設定）になっているかを確かめます。 |
| 動きが遅い | WSL2 の画面表示は GPU を十分に使えないことがあり、シミュレーションが実時間より遅くなります（作者の PC では /scan が約 4 Hz。設定は 5 Hz）。学習には差し支えありません。 |
| 終えるときに RViz2 が `exit code -11` で落ちる | 止めるときだけ起こる既知の事象で、表示中の不具合ではありません（[TESTING.md](TESTING.md)）。 |
| 柱にぶつけた後、ロボットがその場で回り続け、RViz2 では建物が回って見える | ぶつかったロボットが傾き、指令が 0 でも Gazebo の中で回り続けることがあります。車輪は回っていないので odom は止まったままで、RViz2 では odom を基準にロボットを止めて描くため、レーザーで見た建物の方が回って見えます。シミュレーターの接触の計算による動きと考えられます（原因は未確認）。s で止めても止まらないときは、下の「やり直す（リセット）」を行います。ぶつけそうになったら、すぐに s で止めると起こりにくくなります。 |
| RViz2 で、ロボットの位置や向きが Gazebo とずれたまま戻らない | 車輪の回転から計算した位置（odom）は、空回りや上の回転でずれても、自分では直しません。これは ROS の決まり（REP-105）どおりの仕様です。ずれは、シミュレーションを起動し直すまで残ります（下の「やり直す（リセット）」）。 |
| 起動した世界と違う世界（前に開いた世界）が表示される | 前の Gazebo が止まり切らずに残っていて、新しい画面がそちらにつながっています。Ubuntu の中で `pgrep -a -f "gz sim"` を実行し、残っているもの（行の先頭の番号）を `kill 番号` で止めます。何も表示されなくなってから、起動し直します（2026-12-14 確認）。 |
| Gazebo のリセットを使ったら、ロボットが消えた | Gazebo のリセット（世界を最初の状態に戻す命令 `/world/default/control` の `reset`）は、起動の後に置いたロボットを消します。使わずに、下の「やり直す（リセット）」を行います（2026-12-14 確認）。 |

### やり直す（リセット）

ロボットを出発点に戻し、odom も 0 から数え直すには、Gazebo と RViz2 を起動し直します。

1. ターミナル 1（Gazebo）とターミナル 3（RViz2）で Ctrl+C を押します。
2. ターミナル 1 で、前と同じ世界を起動します（元の世界は `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`、正五角形の世界は `ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py`）。
3. Gazebo の画面にロボットが出たら、ターミナル 3 で `ros2 launch turtlebot3_bringup rviz2.launch.py` を起動します。
4. teleop_keyboard（ターミナル 2）は止めずに、そのまま使えます。動かす前に s を押して、速さを 0 にしておきます。

起動し直すと、ロボットは出発点（x −2.0 m、y −0.5 m）に置かれ、odom は 0 から数え直します（2026-12-14 確認）。

## 8. プログラムの構成

### フォルダー

世界は 1 つずつ worlds/ のフォルダーに、ロボットのルールは 1 つずつ navigators/ のフォルダーに分けています。どの世界とどのルールも、組み合わせて動かせます。

```text
ros2GoalNavigation/
├─ worlds/                世界（1 つの世界 = 1 つのフォルダー）
│   ├─ pentagon/          正五角形の壁の世界
│   │   ├─ README.md      この世界の仕様
│   │   ├─ world.yaml     形の数値の正本（壁・柱・出発点・刻印）
│   │   ├─ make_world.py  world.yaml から world.sdf を作る
│   │   ├─ world.sdf      作られた世界（生成物）
│   │   └─ launch.py      起動
│   ├─ five/              中の柱を壁でつないだ「5」の世界（pentagon と同じ 5 つのファイル）
│   ├─ hexagon/           TurtleBot3 の元の世界（world.yaml・launch.py・README.md）
│   └─ room/              実物のロボットを動かす部屋の囲い（world.yaml・README.md。Gazebo では使わない）
├─ navigators/            ロボットのルール（1 つのルール = 1 つのフォルダー）
│   ├─ gridmap/           地図を作りながら道を計画する（README.md・ALGORITHM.md（図解）・navigator.py）。省略時
│   ├─ explore/           ゴールの位置も知らずに探し、レーザーでゴールの棒を見分ける（README.md・ALGORITHM.md（図解）・navigator.py）
│   └─ reactive/          地図なしの反応型（README.md・ALGORITHM.md（図解）・navigator.py）
├─ missions/              今までのルールとは別に管理する課題（区画ごとに版・CHANGELOG・TESTING を持つ）
│   ├─ two_goals/         G1 にタッチしてから G2 にタッチする課題。run.sh・verify.sh は goals を --count 2 --all-present で動かすだけ（3.0.0 から）
│   ├─ three_goals/       置かれたゴール（最大 3 つ）に G1 → G2 → G3 の順にタッチし、無いものは飛ばす課題。run.sh・verify.sh は goals に引数を足さずに動かすだけ（3.0.0 から）
│   └─ goals/             上の課題のプログラム（navigator.py・markers.py・referee.py）。ゴールの数・座標を渡すか・地図を作るか・塀を引数で選ぶ。ALGORITHM.md（図解）
│                         （missions のログは goals/logs/ に残る）
├─ robots/                ロボットの設定（1 台 = 1 つの YAML。大きさ・速さ・トピック）。省略時は turtlebot3_burger。ugv_rover は実物用の仮の値。mentorpi_m1 は実物用で、トピックは実物で確かめた。mentorpi_m1_sim は Gazebo の MentorPi M1。README.md（実物で動かす手順）
│   └─ mentorpi_m1/       Gazebo の MentorPi M1 のモデル（model.sdf・bridge.yaml・Hiwonder の公式の 3D データ）
├─ common/                どのルールでも使う部品
│   ├─ nav_base.py        ルールの土台（位置の推定、目印、時間の表示、ログ、引数、終了コード）
│   ├─ world_spec.py      world.yaml を読み、壁の内側・障害物・出発点・ゴールの選び方を返す
│   ├─ make_polygon_world.py  正五角形の世界を world.yaml から作る（pentagon・five が使う）
│   ├─ goal_marker.py     Gazebo にゴールの目印を置く・消す
│   ├─ robot_profile.py   ロボットの設定（robots/<名前>.yaml）を、--robot か環境変数 ROBOT_PROFILE で選んで読む
│   ├─ robot_spawn.py     世界の起動のファイルから使う: 選んだロボットを Gazebo に置き、トピックを橋渡しする
│   ├─ robot_select.sh    起動のスクリプトから使う: ROBOT_PROFILE を確かめ、Gazebo の中のモデルの名前を決める
│   ├─ runlog.py          出来事のログを、時刻とともにファイルと画面に書く
│   ├─ log_viewer.ps1     ログを、走っている間に Windows の窓に流す
│   └─ log_viewer.sh      その窓を開く関数（goal_demo.sh・missions/*/run.sh が使う）
├─ scripts/goal_demo.sh   世界とルールを選んで、1 つのコマンドで動かす
├─ rviz/goal_demo.rviz    RViz2 の表示の設定（ゴールの目印を含む）
├─ tools/                 自動の確認（verify_sim.sh・verify_nav.sh・verify_robot_profile.py）
├─ logs/                  goal_demo.sh などで走らせたときのログ（git には入れない）
├─ ros2_env.sh            ROS 2 の環境を読み込む（~/ros2_env.sh の元）
└─ README.md・TESTING.md・CHANGELOG.md・VERSION
```

世界の形の数値は、world.yaml の 1 か所だけに書きます。世界を作る make_world.py、起動する launch.py、ゴールを選ぶルールのプログラムは、どれもそこを読みます（同じ数値を 2 か所に書くと、片方だけ直して食い違うため）。

### scripts/ と missions/ の使い分け

使い分けの軸は、ゴールの決まり（課題）が今までと同じか違うかです。

| | scripts/ | missions/ |
| :--- | :--- | :--- |
| 何を置くか | 動かすためのスクリプト。いまは goal_demo.sh だけ | 課題ごとの区画。いまは goals と、goals を呼ぶ two_goals・three_goals |
| 課題 | 1 つのゴールへ向かう（今までの課題） | ゴールが複数あり、決まった順にタッチする、など今までと違う課題 |
| ロボットのルールの置き場所 | 別の所（navigators/ の gridmap・explore・reactive）。goal_demo.sh は `--nav` で選んで動かすだけ | 区画の中（goals/navigator.py。two_goals・three_goals は goals を呼ぶ） |
| 版・変更の記録・確かめ方 | リポジトリ全体のもの（最上位の VERSION・CHANGELOG・TESTING） | 区画ごとに別に持つ（区画の中の VERSION・CHANGELOG・TESTING・README） |
| 区画だけで持つもの | なし | 審判（referee.py）、ゴールの目印（markers.py）、起動の run.sh、試験の verify.sh |
| ログ | 最上位の logs/ | 区画の中の logs/ |

- missions/ の区画は、navigators/ の explore・gridmap と common/ を読み込んで使いますが、それらのファイルは変えません。今までの課題と切り離して管理するための区画です。
- scripts/goal_demo.sh は、どの区画からも使いません。区画は、それぞれ自分の run.sh で起動します。
- 試験の道具は、scripts/ ではなく tools/ に置きます。

新しく足すときの目安:

| 変えたいこと | 置く場所 | 動かし方 |
| :--- | :--- | :--- |
| 同じ課題（1 つのゴールへ向かう）で、ロボットの動き方だけを変える | navigators/ に新しいルールのフォルダー | `goal_demo.sh --nav 新しい名前` |
| 課題の決まり（ゴールの数・順番、タッチの条件、判定のしかた）を変える | missions/ に新しい区画（既存の区画を写して作ると早い） | 区画の run.sh |
| どの課題にも属さない、リポジトリ全体で使う起動の道具 | scripts/ | そのスクリプト |

### 世界の一覧

| 名前 | 内容 | 仕様 |
| :--- | :--- | :--- |
| `pentagon` | 正五角形の壁に「5garashi.com」を刻み、頂点に緑の五角柱。中に円柱 9 本 | [worlds/pentagon/README.md](worlds/pentagon/README.md) |
| `five` | pentagon の中の 9 本の柱を壁でつなぎ、上から見て「5」の形にした。片側だけ開いた袋が 2 つある | [worlds/five/README.md](worlds/five/README.md) |
| `hexagon` | TurtleBot3 の元の世界（六角形の壁、円柱 9 本、緑の六角形） | [worlds/hexagon/README.md](worlds/hexagon/README.md) |
| `room` | 実物のロボットを動かす部屋の囲い（一辺 2.4 m の正方形）。Gazebo では使わない | [worlds/room/README.md](worlds/room/README.md) |

### ルールの一覧

| 名前 | 内容 | 仕様 |
| :--- | :--- | :--- |
| `gridmap` | 見た壁を升目の地図に覚え、地図の上でゴールまでの道を計画する（A*）。一度入った行き止まりには二度と入らない。省略時 | [navigators/gridmap/README.md](navigators/gridmap/README.md)・[図解](navigators/gridmap/ALGORITHM.md) |
| `explore` | ゴールの座標はロボットのルールに渡さない。gridmap の地図で、まだ見ていない所を順に見に行き、レーザーで細い棒（ゴールの目印）を見分けて向かい、自分で着いたと判断して止まる | [navigators/explore/README.md](navigators/explore/README.md)・[図解](navigators/explore/ALGORITHM.md) |
| `reactive` | 地図を持たず、レーザーでその場の障害物を避けてゴールへ向かう。行き止まりで同じ失敗を繰り返すことがある | [navigators/reactive/README.md](navigators/reactive/README.md)・[図解](navigators/reactive/ALGORITHM.md) |

周りを知っていく方法には、次の段階があります。gridmap は 1 と 2・3 の間で、地図は作りますが、自分の位置を地図で直しません。2 以降は、新しいルールとして navigators/ に足していく想定です（どれもまだ入れていません）。

| 段階 | 方法 | ROS 2 で使うもの |
| :--- | :--- | :--- |
| 1（reactive） | 地図なしで、見えたものを避ける | navigators/reactive |
| 1.5（gridmap） | 見た壁を地図に覚えて道を計画する。位置は推測航法のまま | navigators/gridmap |
| 1.5（explore） | gridmap に、ゴールを自分で探して見分けることを足した | navigators/explore |
| 2 | 走りながら建物の地図を作り、地図の中の自分の位置も求める（SLAM） | Cartographer、SLAM Toolbox |
| 3 | 地図の上でゴールまでの道を前もって計画し、自分の位置を地図と照らして直す | Nav2（AMCL を含む） |
| 4 | 何も知らない状態から、試行を繰り返して動き方を覚える（強化学習） | turtlebot3_machine_learning など |

### ロボット工学の用語との対応

この README と各ルールの文書は、ロボットの分野の言葉をなるべく使わず、ふだんの言葉で書いています。英語の資料や ROS 2 の文書を読むときのために、ロボット工学の用語（英語の術語と、その日本語訳）との対応を示します。A* やシミュレーション時間のように、計算機科学やシミュレーションの分野から来た用語も含めています。「近い」としたものは、考え方は同じですが、このアプリのやり方が一般的なものより簡単なものです。アルゴリズムの説明は、次の「使っている一般的なアルゴリズム」にあります。

#### ルールの名前

| このアプリの言葉 | ロボット工学の用語 | 補足 |
| :--- | :--- | :--- |
| ルール（navigators/ の下のプログラム） | ナビゲーション（navigation）。道を決める部分は planner、速さを決める部分は controller | このアプリでは、1 つのプログラムが両方を受け持つ |
| reactive | 反応型の移動（reactive navigation）、反応型の障害物回避（reactive obstacle avoidance） | ロボット工学で広く使われる用語。地図を持たず、いまのセンサーの値だけで動きを決める |
| gridmap | 占有格子地図（occupancy grid map）と A* による経路計画（path planning） | このアプリだけの名前。ROS の grid_map パッケージ（地面の高さなどを持つ地図）とは別のもの |
| explore | 境目に基づく探索（frontier-based exploration）に、物の探索（object search）を足したもの | 「探索（exploration）」は、ロボット工学で広く使われる用語 |
| missions/（two_goals・three_goals） | 決まった順に目的地を回る課題。目的地の位置が分かっていれば、Nav2 では waypoint following と呼ぶ | このアプリでは位置が分からないので、順番つきの物の探索に当たる |

#### 位置と地図

| このアプリの言葉 | ロボット工学の用語 | 補足 |
| :--- | :--- | :--- |
| 推測航法（車輪の進んだ距離とジャイロの向きを足し合わせる） | 推測航法（dead reckoning）、オドメトリ（odometry） | ROS 2 では robot_localization の EKF で、車輪と IMU を合わせることが多い |
| 位置のずれ | オドメトリのドリフト（drift） | 地図と照らして直すのが自己位置推定（localization）。このアプリではしていない |
| 升目の地図 | 占有格子地図（occupancy grid map） | ROS 2 の型は nav_msgs/OccupancyGrid |
| 壁らしさの点数（当たれば足し、通り抜ければ引く） | 占有の確からしさの更新。一般には対数オッズ（log-odds）で持つ | 近い。このアプリは整数の足し引きで簡単にしている |
| まだ見ていない升目 | 未知（unknown）の升目 | |
| 壁を膨らませる | 膨張（inflation）、コンフィギュレーション空間（configuration space） | Nav2 の costmap の inflation layer に当たる |
| 壁の近くを、なるべく通らない（重みを足す） | 膨張したコスト（inflation cost） | 近い |
| 地図を作りながら、自分の位置も地図で直す | SLAM（simultaneous localization and mapping） | このアプリではしていない（「ルールの一覧」の段階 2） |
| 世界 | ワールド（world）。Gazebo では SDF のファイルで書く | |
| 出発点 | スポーン位置（spawn pose） | |

#### 道の計画と走り方

| このアプリの言葉 | ロボット工学の用語 | 補足 |
| :--- | :--- | :--- |
| 道を計画する | 経路計画（path planning）、大域計画（global planning） | |
| A*（エースター） | A* 探索（A* search） | 計算機科学の用語。ロボットの経路計画で広く使われる |
| まだ見ていない所を通れるものとして計画する | 未知の環境での楽観的な計画（optimistic planning、free-space assumption） | |
| 計画し直す | 再計画（replanning） | 再計画を速くするやり方に D* Lite がある。このアプリは毎回 A* で計画し直す |
| 道の少し先の点を目指す | 先の点を追う制御（pure pursuit の lookahead point、carrot following） | 近い |
| その場で回ってから進む | 定位置旋回（rotate in place） | |
| 通れる向きを探す（reactive） | すき間の選択（gap following）、Vector Field Histogram（VFH） | 近い |
| 片側だけ開いた袋で、同じ失敗を繰り返す | 局所的な行き止まり（local minimum）、U 字の罠（U-shaped trap） | 反応型の弱点として知られている |
| 近づけないときに少し下がる | 回復動作（recovery behavior）。Nav2 では BackUp | |
| 地図が崩れたとみなして消す | Nav2 の回復動作の、コストマップの消去（clear costmap） | |
| 一定の時間で一定の距離を動けたかを見る | 進み具合の確認（progress checker） | Nav2 にも同じ名前の仕組みがある |
| 着いたかの判断（0.12 m 未満） | ゴールの許容範囲（goal tolerance） | Nav2 では xy_goal_tolerance |
| 速さの指令 | 速度指令（velocity command）。トピックは /cmd_vel | |

#### 探索と目印

| このアプリの言葉 | ロボット工学の用語 | 補足 |
| :--- | :--- | :--- |
| 境目（空いている升目のうち、まだ見ていない升目と接する所） | フロンティア（frontier） | ロボット工学で広く使われる用語。ROS には explore_lite というパッケージがある |
| 小さすぎる境目を無視する | 最小フロンティアの大きさ（minimum frontier size） | explore_lite にも同じ意味の設定がある |
| 着けない境目をあきらめる | フロンティアの除外（frontier blacklisting） | |
| 向かえる境目がなく、その場で回って見回す | 回転による観測（rotate to observe）。Nav2 の回復動作では Spin | |
| 全域を調べ終えた | 探索の完了（exploration complete） | |
| ゴールの目印（細い棒） | ランドマーク（landmark）、目標物（target object） | |
| レーザーの点を、距離の段差で物ごとに分ける | スキャンの分割（scan segmentation）、段差による区切り（breakpoint detection、jump distance） | |
| 細い物を棒と見分ける | 特徴の抽出（feature extraction）、物の検出（object detection） | |
| 3 回見たら棒と決める | 複数回の観測による確定（multi-frame confirmation） | |
| 壁の端や柱の角を棒と取り違える | 誤検出（false positive） | |
| 見つけた棒が、前に見たどの棒かを決める | データの対応づけ（data association） | |
| 本数を見直して番号を直す、タッチを取り消す | 検出の修正（re-identification） | 近い |
| 見つけたゴールの位置を覚えておく | 物の位置の記憶（object memory）、意味つきの地図（semantic map） | 近い |

#### 試験と記録

| このアプリの言葉 | ロボット工学の用語 | 補足 |
| :--- | :--- | :--- |
| 審判（Gazebo の本当の位置で判定する） | 真値による評価（ground truth evaluation） | |
| 本当の位置 | 真値（ground truth） | |
| シミュレーション時間 | シミュレーション時間（simulation time）。ROS 2 では use_sim_time | |
| 実際の時間の方が長い | 実時間比（real time factor）が 1 より小さい | Gazebo の画面の下に表示される |
| 種（`--seed`） | 乱数の種（random seed） | 同じ種なら同じゴールになる |
| 時間切れ | タイムアウト（timeout） | |
| 1 秒ごとの位置の記録（CSV） | 軌跡（trajectory）の記録 | |

### 使っている一般的なアルゴリズム

このアプリのルールが使っている、ロボットや計算機の分野で一般的なアルゴリズムを説明します。どれも、外部のライブラリーを使わず、ルールのプログラムの中に書いています（配列の計算に NumPy だけを使っています）。説明は、コードを読んで確かめた、このアプリでの使い方です。

| アルゴリズム | 使うルール | 場所 |
| :--- | :--- | :--- |
| 1. 推測航法（デッドレコニング） | すべて | common/nav_base.py の `on_odom` |
| 2. 時刻による位置の補間（二分探索と線形補間） | gridmap・explore・missions | common/nav_base.py の `pose_at` |
| 3. 占有格子地図の更新（光線に沿った升目の書き込み） | gridmap・explore・missions | navigators/gridmap/navigator.py の `update_map` |
| 4. 膨張（モルフォロジーの膨張処理） | gridmap・explore・missions | navigators/gridmap/navigator.py の `_dilate` |
| 5. A* 探索 | gridmap・explore・missions | navigators/gridmap/navigator.py の `plan` |
| 6. 先の点を追う経路追従 | gridmap・explore・missions | navigators/gridmap/navigator.py の `drive` |
| 7. 向きを順に試す障害物回避 | reactive | navigators/reactive/navigator.py の `control` |
| 8. フロンティアの検出と連結成分 | explore・missions | navigators/explore/navigator.py の `pick_frontier` |
| 9. 幅優先探索（BFS） | explore・missions | navigators/explore/navigator.py の `pick_frontier` |
| 10. スキャンの分割（距離の段差で区切る） | explore・missions | navigators/explore/navigator.py・missions/goals/navigator.py の `detect_pole` |
| 11. 近い観測をまとめて、複数回で確定する | explore・missions | navigators/explore/navigator.py の `add_candidate` |

#### 1. 推測航法（デッドレコニング、dead reckoning）

- **一般的には**: 動いた量（速さ × 時間）を少しずつ足し合わせて、今の位置を求める方法です。船や飛行機でも昔から使われています。ロボットでは、車輪の回転から求めたもの（オドメトリ）を使います。足すたびに誤差が残るので、走るほど位置がずれていきます。
- **このアプリでは**: /odom の前に進む速さに、時間の間隔を掛けて進んだ距離を求め、その距離を「向き」の方向に足します。向きは、車輪の値ではなくジャイロ（/imu）から取ります。回るときに車輪が滑り、車輪だけでは向きが大きくずれたためです（試験で 86° ずれた）。
- **一般的なものとの違い**: ROS 2 では、車輪とジャイロをカルマンフィルター（robot_localization の EKF）で合わせることが多いです。このアプリは、向きをジャイロ、進んだ距離を車輪と分けて使う簡単な形です。

#### 2. 時刻による位置の補間（二分探索と線形補間）

- **一般的には**: 並んだ記録から、ある時刻の前後の 2 つを二分探索（binary search）で探し、その間を直線で結んで値を求めます（線形補間、linear interpolation）。センサーの値と位置の時刻を合わせるときによく使います。
- **このアプリでは**: レーザーは、測ってから 0.02〜0.12 秒遅れて届きます。回っている間にその時刻の差があると、壁が扇のように広がった地図ができました。そこで、ロボットの位置を最大 150 件覚えておき、レーザーを測った時刻の位置を補間して使います。向きは、−180° と 180° の境目をまたいでも正しく補間します。

#### 3. 占有格子地図の更新（occupancy grid mapping）

- **一般的には**: 床を升目に分け、レーザーの光が当たった升目は「壁らしい」、光が通り抜けた升目は「空いているらしい」と、確からしさを少しずつ変えます（Elfes と Moravec が 1980 年代に示した方法）。確からしさは、対数オッズ（log-odds）という形で足し引きするのが一般的です。光が通る升目は、Bresenham の線分のアルゴリズムで求めることが多いです。
- **このアプリでは**: 5 cm 角の升目を、出発点を中心に ±6 m 持ちます。当たった升目に 3 を足し、通り抜けた升目から 1 を引き、値が 4 以上の升目を壁とします。値には上限と下限を付けています。通り抜けた升目は、光に沿って 4 cm ごとに点を取り、その点が入る升目として求めます。3.4 m より遠い点は書きません。
- **一般的なものとの違い**: 対数オッズを整数の足し引きにした簡単な形です。足す値を引く値より大きくして、1 回見えた壁が消えにくいようにしています。

#### 4. 膨張（モルフォロジーの膨張処理、dilation）

- **一般的には**: 画像処理の膨張（dilation）で、壁の升目を、決まった形（ここでは円）の分だけ太らせます。ロボットを点として扱えるようにするための考え方で、コンフィギュレーション空間（configuration space）と呼びます。Nav2 の costmap の inflation layer も同じ考え方です。
- **このアプリでは**: 2 段階で膨らませます。
  - ロボットの半径に 8 cm を足した所までは、通れない升目にします。
  - 壁から 0.35 m までは、通れますが、通るときの重みを 5 倍にします。そのため、道は壁から離れた所を選びます。
- 円の中の升目のずれの組を前もって作り、地図全体をそのずれの数だけずらして重ねる形で計算しています。

#### 5. A* 探索（A* search）

- **一般的には**: スタートからゴールまでの一番短い道を、地図の上で探す方法です（Hart・Nilsson・Raphael が 1968 年に示した）。「ここまでにかかった長さ」と「ここからゴールまでの見込みの長さ」の和が小さい所から順に調べます。見込みの長さが本当の長さを超えなければ、一番短い道が見つかることが分かっています。ダイクストラ法（Dijkstra's algorithm）に、見込みの長さを足して速くしたものです。
- **このアプリでは**: 升目の上下左右と斜めの 8 方向に進めるとし、斜めの 1 歩は 1.414 升とします。見込みの長さは、ゴールまでの直線の長さです。4 の重みも、かかった長さに掛けます。まだ見ていない升目は、通れるものとして計画します。0.5 秒ごとと、道が新しく見えた壁でふさがったときに、計画し直します。
- **一般的なものとの違い**: 計画し直すたびに、最初から探します。計画し直しを速くする D* Lite などは使っていません。

#### 6. 先の点を追う経路追従（pure pursuit に近い形）

- **一般的には**: 道の上の、ロボットから決まった距離だけ先の点（lookahead point）を目指して、ハンドルを切る方法です。pure pursuit がよく知られていて、先の点を通る円弧の曲がり具合を計算します。
- **このアプリでは**: 道の上で、ロボットに一番近い点から 0.35 m 先の点を目指します。向きが 25° より大きくずれていれば、その場で回ってから進みます。ずれが小さければ、進みながら向きを直します。
- **一般的なものとの違い**: 円弧の曲がり具合は計算せず、先の点の方向へ向きを合わせるだけの簡単な形です。

#### 7. 向きを順に試す障害物回避（reactive）

- **一般的には**: いまのレーザーの値だけで、ぶつからずに進める向きを選ぶ方法です。周りの向きごとに障害物の多さを数える Vector Field Histogram（VFH）や、すき間の真ん中を選ぶ Follow the Gap などが知られています。
- **このアプリでは**: −120° から 120° まで 5° ずつの向きを、ゴールの方角に近い順に並べ、ロボットの幅の通り道（半幅 0.21 m 程度）が 0.8 m 先まで空いている最初の向きを選びます。前回選んだ向きに近いものを少し優先し、左右に迷うのを防ぎます。どの向きも空いていなければ、一番遠くまで空いている向きへ回ります。20 秒ゴールに近づけなければ、少し下がって向きを変えます。
- **一般的なものとの違い**: 向きの候補を順に試すだけの簡単な形です。地図を持たないので、局所的な行き止まり（local minimum）から抜け出せないことがあります。

#### 8. フロンティアの検出と連結成分（connected component）

- **一般的には**: 地図の中で、空いている升目のうち、まだ見ていない升目と接する所をフロンティア（境目）と呼びます（Yamauchi が 1997 年に示した、フロンティアに基づく探索）。つながったフロンティアの升目を 1 つのかたまり（連結成分）にまとめ、小さすぎるかたまりは無視します。
- **このアプリでは**: 上下左右のどれかが「まだ見ていない」升目で、空いていて、膨らませた壁ではない升目をフロンティアとします。斜めを含む 8 方向でつながったものを、積み重ね（スタック）を使った深さ優先の探し方で 1 つのかたまりにまとめます。4 升より小さいかたまり（柱の影など）は無視します。

#### 9. 幅優先探索（BFS、breadth-first search）

- **一般的には**: スタートから近い所を先に、1 歩ずつ外側へ広げながら調べる探し方です。どの 1 歩も同じ長さなら、最初に見つかったものが一番近いものです。
- **このアプリでは**: ロボットの升目から、通れる升目だけを上下左右に広げて、8 の大きなかたまりに入る升目を探します。見つかった所が、通れる道で一番近いフロンティアです（直線の距離ではなく、壁を回り込む道の長さで近いもの）。近すぎる所（0.30 m 未満）と、前にあきらめた所の近く（0.4 m 未満）は飛ばします。

#### 10. スキャンの分割（scan segmentation、段差による区切り）

- **一般的には**: レーザーの点を順に見て、となりの点との距離の差が大きい所で区切り、1 つ 1 つの物に分ける方法です（breakpoint detection、jump distance による分割）。分けた物の幅や形から、何の物かを見分けます（特徴の抽出）。
- **このアプリでは**:
  - **explore**: となりの光との距離の差が 6 cm 以下なら同じ物とします。光の数が 4 本以下、見かけの幅が 9 cm 以下で、両どなりの光が 30 cm 以上奥まで抜けている物を、棒の候補とします。
  - **missions/goals（three_goals）**: 棒の間が 10 cm だと、手前の 2 本の間を通った光が奥の棒に当たり、explore のやり方では棒と見分けられません。そこで、近くにまとまった物を 1 つの目印として見つけ、その中を距離の段差で 1 本ずつの棒に分けて数えます。
- **一般的なものとの違い**: 物の形を線や円に当てはめる（line fitting、circle fitting）ことはせず、幅と奥行きだけで見分けます。

#### 11. 近い観測をまとめて、複数回で確定する（データの対応づけと確定）

- **一般的には**: 何度も見た物が同じ物かを決めることをデータの対応づけ（data association）と呼び、一番近いものと結びつける方法（nearest neighbor）が一番簡単です。1 回の見間違いで決めないよう、何回か見えたら確定する方法（multi-frame confirmation、M-of-N）もよく使います。
- **このアプリでは**: 新しく見えた棒の候補が、前の候補から 0.20 m 以内なら同じ候補とし、見えた回数を数えます。3 回見えて、まわり 0.25 m に地図の壁の升目がほとんどなければ（壁の端や柱の角でなければ）、ゴールの棒と決めます。missions/three_goals では、30° 以上違う向きから見てからタッチし、後で本数が増えたら番号を直します。

### 使っている出来合いのモジュール

このアプリが使っている、自分で書いていないもの（ROS 2・Gazebo・TurtleBot3 のパッケージ、Python のライブラリー、OS の道具）です。ロボットの動かし方（地図、道の計画、探索、棒の見分け）は、どれも自分で書いています。版は、作者の PC の WSL に入っているものです（2026-12-16 に確かめた）。入れ方と全体の版は「6. 入っているもの」にあります。

#### ROS 2・Gazebo・TurtleBot3 のパッケージ

| モジュール | 版 | 何をするものか | このアプリでの使い方 |
| :--- | :--- | :--- | :--- |
| Gazebo Harmonic（`gz sim`） | 8.15.0 | ロボットと世界の物理を計算するシミュレーター | 世界（world.sdf）とロボットを動かす。Gazebo の窓を開く |
| ros_gz_sim | 1.0.25 | ROS 2 から Gazebo を起動し、物を出し入れする | 世界の起動（`gz_sim.launch.py`）。ゴールの目印を置く（`ros2 run ros_gz_sim create`） |
| ros_gz_bridge | 1.0.25 | Gazebo のトピックと ROS 2 のトピックをつなぐ | /scan・/imu・/odom・/cmd_vel・/clock・/tf を、Gazebo と ROS 2 の間で受け渡す（turtlebot3_gazebo の起動のファイルの中で動く） |
| turtlebot3_gazebo | 2.3.7 | TurtleBot3 を Gazebo に置くための、ロボットのモデル・起動のファイル・元の世界 | ロボットの burger を置く（`spawn_turtlebot3.launch.py`）。六角形の世界（hexagon）は、このパッケージの元の世界 turtlebot3_world を使う。各世界の launch.py は、このパッケージの turtlebot3_world.launch.py を元に、世界のファイルだけを替えたもの |
| turtlebot3_description | 2.3.7 | TurtleBot3 の形（URDF） | robot_state_publisher が読む |
| robot_state_publisher | 3.3.4 | ロボットの形から、部品どうしの位置関係（/tf）を出す | RViz2 でロボットの形を表示するために動かす |
| turtlebot3_teleop | 2.3.7 | キーボードでロボットを動かす | 「1. 起動する」のターミナル 2（`teleop_keyboard`） |
| turtlebot3_bringup | 2.3.7 | 実機の起動と、RViz2 の設定 | 「1. 起動する」のターミナル 3 で RViz2 を開く。goal_demo.sh は、自分で用意した rviz/goal_demo.rviz を使う |
| RViz2 | 14.1.24 | ROS 2 のトピックを図で表示する | レーザーの点、地図、計画した道、ゴールの目印を表示する |

入っているが使っていないもの: turtlebot3_navigation2（Nav2）、turtlebot3_cartographer（SLAM）。ROS 2 の標準的な移動と地図作りの仕組みで、「ルールの一覧」の段階 2・3 で使う想定です。

#### ROS 2 の Python の部品とメッセージの型

| モジュール | 何をするものか | このアプリでの使い方 |
| :--- | :--- | :--- |
| rclpy（7.1.13） | ROS 2 を Python から使う | ルールのプログラムを ROS 2 のノードにし、トピックを受け取り・送る。`use_sim_time` で Gazebo の時計を使う。センサー向けの受け取り方（`qos_profile_sensor_data`）で /scan と /imu を受け取る |
| sensor_msgs（LaserScan・Imu） | センサーの値の型 | /scan（レーザーの距離）と /imu（ジャイロの向き）を受け取る |
| nav_msgs（Odometry・OccupancyGrid・Path） | 移動に関する型 | /odom（車輪の進み）を受け取る。作った地図と計画した道を RViz2 へ送る |
| geometry_msgs（TwistStamped・PoseStamped） | 位置と速さの型 | /cmd_vel で速さの指令を送る。道の点を表す |
| visualization_msgs（Marker） | RViz2 に図形を描く型 | /goal_marker でゴールの目印を RViz2 に表示する |
| launch・ament_index_python | 起動のファイルを書く・パッケージの場所を探す | 各世界の launch.py |
| gz.transport13・gz.msgs10 | Gazebo のトピックを Python から直接読む | missions の審判（referee.py）が、Gazebo の本当のロボットの位置を読む（ROS 2 を通さないので、ロボットのルールからは見えない） |

#### Python のライブラリー

| モジュール | 版 | 何をするものか | このアプリでの使い方 |
| :--- | :--- | :--- | :--- |
| NumPy | 1.26.4 | 配列の計算 | 升目の地図の書き込みと膨張を、升目ごとの繰り返しを使わずに速く計算する |
| PyYAML | 6.0.1 | YAML のファイルを読む | world.yaml（世界の数値）を読む（common/world_spec.py） |
| Pillow（PIL） | 10.2.0 | 画像を作る | 壁に刻む文字「5garashi.com」の形を、文字の画像から作る（common/make_polygon_world.py）。字体は Ubuntu の DejaVu Sans Bold |
| Python の標準ライブラリー | Python 3.12 | Python に付いてくる部品 | `heapq`（A* の順番待ちの列）、`collections.deque`（位置の履歴）、`math`、`random`（ゴールの場所）、`argparse`（コマンドの引数）、`subprocess`（gz・ros2 のコマンドを呼ぶ）、`threading`（ログの書き込みの排他）、`xml.etree.ElementTree`（world.sdf を組み立てる）、`itertools`、`time`、`os`、`sys`、`importlib` |

#### OS の道具

| モジュール | 何をするものか | このアプリでの使い方 |
| :--- | :--- | :--- |
| WSL2（`wsl`・`wslpath`・`cmd.exe` の呼び出し） | Windows の上で Ubuntu を動かす。Ubuntu から Windows のプログラムを呼ぶ | PowerShell から 1 行で起動する。Ubuntu の中から、Windows のログの窓を開く |
| Windows PowerShell 5.1 | Windows のスクリプト | ログの窓（common/log_viewer.ps1） |
| bash・`pgrep`・`pkill`・`setsid`・`nohup` | Ubuntu のシェルと、プロセスを探す・止める・切り離す道具 | goal_demo.sh・run.sh が、前の Gazebo・RViz2 を止め、新しく起動して裏で動かし続ける |
| `ros2` のコマンド（`ros2 topic`・`ros2 run`・`ros2 launch`・`ros2 daemon`） | ROS 2 の状態を見る・動かす | 起動を待つ（トピックが出たか）、試験の道具（tools/）で値を確かめる |
| `gz` のコマンド（`gz model`・`gz service`） | Gazebo の状態を見る・変える | ロボットの本当の位置を読む（試験）、ゴールの目印を消す |

### 全体の流れ

ROS 2 では、プログラム（ノード）どうしが「トピック」という名前つきの通り道で値をやり取りします。

```text
goal_demo.sh --world 世界 --nav ルール
 ├─ worlds/世界/launch.py ── Gazebo（シミュレーター）
 │     └─ 世界（world.sdf など）＋ TurtleBot3 Burger
 ├─ RViz2（rviz/goal_demo.rviz の設定で、ロボット・/scan・ゴールの目印・地図・道を表示）
 └─ navigators/ルール/navigator.py（ゴールへ向かわせるプログラム）

Gazebo のロボット ──/scan（レーザーで測った周りの距離）──→ navigator.py
                 ──/odom（車輪の回転から求めた位置と速さ）─→ navigator.py
                 ──/imu（ジャイロで測った向き）──────────→ navigator.py
navigator.py ──/cmd_vel（速さの指令）──────────────→ Gazebo のロボット
navigator.py ──/goal_marker（ゴールの目印）────────→ RViz2
navigator.py ──/nav_map・/nav_path（地図と道、gridmap）→ RViz2
```

### そのほかのファイル

| ファイル | 意味 |
| :--- | :--- |
| [scripts/goal_demo.sh](scripts/goal_demo.sh) | 止める → 世界の起動 → RViz2 の起動 → ルールでゴールへ向かう、を 1 つのコマンドで行う。進み具合を時刻つきで表示する |
| [rviz/goal_demo.rviz](rviz/goal_demo.rviz) | RViz2 の表示の設定。TurtleBot3 の標準の表示に、ゴールの目印（/goal_marker）・地図（/nav_map）・道（/nav_path）を足したもの。RViz2 は終わるときに設定のファイルを書き換えることがあるため、goal_demo.sh は写しを使う |
| [common/nav_base.py](common/nav_base.py) | ルールの土台。/odom と /imu から位置を求める、ゴールの目印を置く、2 秒ごとの表示とログ、引数、到着と時間切れの判定、終了コード。各ルールはこれを受け継ぎ、`control()` だけを書く。ゴールの位置を知らないルールは `KNOWS_GOAL = False` とし、着いたかを自分で決める |
| [common/world_spec.py](common/world_spec.py) | world.yaml を読む部品。世界の一覧、動いている世界の判定、壁の内側か、障害物、出発点、ゴールの選び方 |
| [common/make_polygon_world.py](common/make_polygon_world.py) | 正五角形の壁・頂点の五角柱・刻印・柱をつなぐ壁（`inner_walls`）を、world.yaml から world.sdf に書く部品 |
| [common/goal_marker.py](common/goal_marker.py) | Gazebo にゴールの目印（赤い円と棒）を置く・消す部品 |
| [common/runlog.py](common/runlog.py) | 出来事のログを書く部品。1 行に時刻・経過・`[種類]`・中身を書き、ファイルと画面に出す。最後の行は `[終了]` |
| [common/log_viewer.ps1](common/log_viewer.ps1) | ログのファイルを、走っている間に読んで、種類ごとに色を変えて流す窓（Windows PowerShell）。`[終了]` の行で止まる |
| [common/log_viewer.sh](common/log_viewer.sh) | WSL から、その窓を待たずに開く関数 `open_viewer`。`VIEWER=0`（`--no-viewer`）のときは開かない |
| [ros2_env.sh](ros2_env.sh) | ROS 2 を使えるようにし、ロボットの型を `burger` にする。Ubuntu の `~/ros2_env.sh` の元 |
| [tools/verify_sim.sh](tools/verify_sim.sh) | 世界の起動、/scan、前進、RViz2 を自動で確かめる（`bash tools/verify_sim.sh 世界`） |
| [tools/verify_nav.sh](tools/verify_nav.sh) | ルールが本当にゴールに着くかを、Gazebo の本当の位置で自動で確かめる（`bash tools/verify_nav.sh --nav ルール 世界 種...`） |
| [tools/verify_robot_profile.py](tools/verify_robot_profile.py) | ロボットの設定の選び方と、ルールが読む値・速さの指令の型を、Gazebo を使わずに確かめる（`python3 tools/verify_robot_profile.py`） |
| [TESTING.md](TESTING.md) | 確かめ方と、確かめた記録 |
| [CHANGELOG.md](CHANGELOG.md)・`VERSION` | 版ごとの変更と、今の版 |
| [LICENSE](LICENSE)・[NOTICE](NOTICE)・[LICENSES/](LICENSES/) | ライセンス（下の「ライセンス」） |
| `.github/workflows/` | GitHub で、版の番号がそろっているかを確かめ、版を上げたときにタグと Release を作る |

### ライセンス

TurtleBot3 の元のファイル（Apache-2.0）から作った worlds/pentagon・worlds/five の launch.py と world.sdf、rviz/goal_demo.rviz は Apache-2.0、Hiwonder の形のデータ（robots/mentorpi_m1/description）は Hiwonder の MIT、そのほかは MIT です。各ファイルの先頭に書いています。

| ファイル | 中身 |
| :--- | :--- |
| [LICENSE](LICENSE) | このリポジトリで書いた部分の MIT ライセンス |
| [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt) | Apache-2.0 の本文 |
| [NOTICE](NOTICE) | 他から作ったファイルと、その出典・ライセンスの一覧 |
| [robots/mentorpi_m1/description/LICENSE](robots/mentorpi_m1/description/LICENSE) | Hiwonder の MIT ライセンス |

## 9. 世界とルールを足す

### 世界を足す

1. 近い世界のフォルダーを写し、新しい名前を付けます（例: `cp -r worlds/pentagon worlds/square`）。名前は英小文字で、goal_demo.sh の `--world` に使います。
2. world.yaml の `name` をフォルダー名に、`gz_model` を世界のモデル名（ほかの世界と重ならない名前）に、形の数値（`wall`・`pillars` など）と `spawn` を直します。
3. make_world.py を実行して world.sdf を作ります。正五角形の外枠なら、共通の作り方（common/make_polygon_world.py）がそのまま使えます。柱を壁でつなぐときは、five のように world.yaml に `inner_walls` を書きます。別の形の外枠では、作り方を足す必要があります。
4. README.md に、この世界の仕様を書きます。
5. 確かめます: `bash tools/verify_sim.sh square`、`bash tools/verify_nav.sh square 1 2 3`。
6. この README の「世界の一覧」に 1 行足し、CHANGELOG と版を直します。

ルールのプログラムは直しません。ゴールの選び方と出発点は、world.yaml から読むためです。

### ロボットを切り替える・足す

ロボットの大きさ・速さ・トピックの名前と型は、[robots/](robots/README.md) の YAML に書いています。navigator.py に `--robot 名前` を付けるか、環境変数 `ROBOT_PROFILE` で選びます。省略すると、Gazebo の TurtleBot3 burger（`turtlebot3_burger`）です。Waveshare UGV Rover（`ugv_rover`）の設定は、実物で確かめていない仮の値です。Hiwonder MentorPi M1（`mentorpi_m1`）は、トピックとレーザーの向きを実物で確かめ、半径を実物で測りました（2026-12-27）。進んだ距離は、LiDAR から求める `/odom_rf2o` で測ります（3.5.0）。レーザーの位置・速さは、まだ仮の値です。

Gazebo でも MentorPi M1 を動かせます。起動のスクリプト（`scripts/goal_demo.sh`・`missions/goals/run.sh`）に `--robot mentorpi_m1_sim` を付けると、世界（pentagon・five）に TurtleBot3 の代わりに MentorPi M1 を置き、ルールも同じ設定で動きます。モデルの作りは [robots/mentorpi_m1/README.md](robots/mentorpi_m1/README.md) です。

実物のロボット（`simulated: false`）を選ぶと、ルールは実物で動かす形になります。世界は `--world` で指定し（例: `room`）、Gazebo の目印・塀・審判は使いません。ゴールの位置はログに「出発点から前へ ○ m、左へ ○ m」と出るので、人が棒を置き、結果も人が見て確かめます。対応しているのは navigators/ の 3 つと missions/goals です。MentorPi M1 で動かす手順は、[robots/README.md](robots/README.md) に書いています。

### ルールを足す・変える

- **小さな直し**（数値の調整、つまずいた点の対処）: 同じフォルダーで直し、README の「つまずいた点」と CHANGELOG に書きます。
- **考え方が変わるとき**（地図を使う、学習する など）: 新しいフォルダーを作ります（例: `navigators/slam_nav2/`）。前のルールは残し、同じ世界・同じ種で比べられるようにします。

新しいルールのフォルダーには、次を置きます。

1. `navigator.py`: common/nav_base.py の `BaseNavigator` を受け継ぎ、0.1 秒ごとに呼ばれる `control(t, dist)` に動き方を書く。最後に `sys.exit(nav_base.run(クラス, 説明))` とする。引数（`--seed`・`--goal X Y`・`--world`・`--time-limit`・`--log-dir`・`--log-name`）、位置の推定、ゴールの目印、表示、ログ（`[配置]`・`[開始]`・`[状態]`・`[到着]`・`[結果]`・`[終了]`）、終了コード（0 着いた、1 時間切れ、2 始められなかった）は nav_base が受け持つ。ルールの出来事は `self.log('種類', '中身')` で書き、新しい種類を使うときは common/log_viewer.ps1 に色を足す。
2. `README.md`: ロボットが知っていること・知らないこと、動き方、使い方、つまずいた点。

確かめるときは `bash tools/verify_nav.sh --nav 新しい名前 pentagon 1 2 3` を流し（種の代わりに `goal:X,Y` でゴールを決められる）、この README の「ルールの一覧」に 1 行足します。

## 10. コマンドの例（すべての引数）

使える引数をすべて付けた例と、それぞれの意味です。どれも Windows の PowerShell かコマンド プロンプトで、1 行で入れます。Ubuntu の中で使うときは、先頭の `wsl -d Ubuntu-24.04 --` を外し、`bash /mnt/c/...` から入れます。どの引数も省略でき、省略すると下の表の「省略時」になります。

どのスクリプトも、動いている Gazebo・RViz2・teleop_keyboard・前のルールのプログラムを止めてから、起動し直します。ログを見る窓も自動で開きます。

### 1 つのゴールへ向かう（scripts/goal_demo.sh）

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore --seed 3 --time-limit 300
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world pentagon --nav gridmap --goal 1.5 1.0 --time-limit 300 --no-viewer
```

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `--world 名前` | 世界。`pentagon`（正五角形）・`five`（柱を壁でつないだ「5」）・`hexagon`（TurtleBot3 の元の世界） | `pentagon` |
| `--nav 名前` | ロボットのルール。`gridmap`・`explore`・`reactive`（「3.」の「ルールの違い」） | `gridmap` |
| `--seed 番号` | 乱数の種。同じ番号なら、同じゴールになる。ルールを替えても同じゴールなので、比べられる | 毎回違うゴール |
| `--goal X Y` | ゴールを、ランダムではなく、この位置（世界の座標、単位 m）に置く。`--seed` より優先する。explore でも、目印の棒をここに置くだけで、座標はロボットのルールに渡さない | ランダム |
| `--time-limit 秒` | この時間（シミュレーション時間）で着かなければ、時間切れで止める | 300 |
| `--speed m/s` | 進む速さの上限 [m/s]（0.05 から設定の `speed_limit` まで。Gazebo の burger と MentorPi M1 では 0.40、実物は設定の `max_speed` まで）。`--speed max` で、その上限にする。0.20 m/s より遅くすると、着けないとあきらめるまでの時間などを、速さに反比例して伸ばす。環境変数 `ROBOT_SPEED` でも同じ | ロボットの設定の `max_speed`（burger 0.20、MentorPi M1 0.15） |
| `--no-viewer` | ログを見る窓を開かない | 開く |
| `--robot 名前` | Gazebo に置くロボット。`turtlebot3_burger` か `mentorpi_m1_sim`（Hiwonder MentorPi M1）。世界は pentagon か five | `turtlebot3_burger` |
| `--lang ja` | 表示（ターミナル・ログの窓・ログのファイル）を日本語にする。`--lang en` で英語。環境変数 `GOALNAV_LANG` でも同じ | 英語 |

- **例の 1 行目**: 「5」の世界で、explore が乱数の種 3 のゴールを探します。300 秒で着かなければ止めます。
- **例の 2 行目**: 正五角形の世界で、gridmap が (1.5, 1.0) のゴールへ向かいます。ログの窓は開きません。
- **ログ**: `C:\5garashi.com.programs\ros2GoalNavigation\logs\ルール-日時.log` に残ります。
- **世界の名前だけ**: `goal_demo.sh five` のように、`--world` を付けずに書くこともできます。

### 2 つのゴール（missions/two_goals/run.sh）

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh --world five --seed 1 --time-limit 600
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh --world five --g1 0.3 2.1 --g2 0.7 -2.0 --time-limit 600 --no-viewer
```

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `--world 名前` | 世界（上と同じ） | `five` |
| `--seed 番号` | 乱数の種。同じ番号なら、G1・G2 が同じ配置になる | 毎回違う配置 |
| `--g1 X Y`・`--g2 X Y` | G1・G2 を、この位置（世界の座標、単位 m）に置く。2 つは一緒に指定する。座標はロボットのルールに渡さない | ランダム |
| `--time-limit 秒` | この時間（シミュレーション時間）で完了しなければ、時間切れで止める | 600 |
| `--speed m/s` | 進む速さの上限 [m/s]（0.05 から設定の `speed_limit` まで。Gazebo の burger と MentorPi M1 では 0.40、実物は設定の `max_speed` まで）。`--speed max` で、その上限にする。0.20 m/s より遅くすると、着けないとあきらめるまでの時間などを、速さに反比例して伸ばす。環境変数 `ROBOT_SPEED` でも同じ | ロボットの設定の `max_speed`（burger 0.20、MentorPi M1 0.15） |
| `--no-viewer` | ログを見る窓を開かない | 開く |
| `--lang ja` | 表示（ターミナル・ログの窓・ログのファイル）を日本語にする。`--lang en` で英語。環境変数 `GOALNAV_LANG` でも同じ | 英語 |

- **例の 1 行目**: 「5」の世界で、乱数の種 1 の配置で、G1 → G2 の順にタッチさせます。
- **例の 2 行目**: G1 を (0.3, 2.1)、G2 を (0.7, −2.0) に置きます。ログの窓は開きません。
- **ログ**: `C:\5garashi.com.programs\ros2GoalNavigation\missions\goals\logs\日時.log` に残ります（3.0.0 から）。
- **中身**: two_goals/run.sh は、goals/run.sh を `--count 2 --all-present --time-limit 600` で動かすだけです。同じ引数を後ろにも書くと、後ろのほうが優先です（例: `--time-limit 900`）。goals のほかの引数（`--robot` など）も付けられます。

### 3 つまでのゴール（missions/three_goals/run.sh）

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --seed 3 --spacing 0.10 --time-limit 900
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --g1 0.3 2.1 --g3 0.5 -1.5 --spacing 0.20 --time-limit 900 --no-viewer
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --none
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --seed 3 --speed 0.40
```

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `--world 名前` | 世界（上と同じ） | `five` |
| `--seed 番号` | 乱数の種。同じ番号なら、どのゴールを置くかと、その位置が同じになる | 毎回違う配置 |
| `--g1 X Y`・`--g2 X Y`・`--g3 X Y` | そのゴールを、この位置（世界の座標、単位 m）に置く。1 つでも指定すると、指定したゴールだけを置き、ほかは置かない。座標はロボットのルールに渡さない | ランダム（それぞれ 70% の確率で置く） |
| `--none` | ゴールを 1 つも置かない。ロボットが全域を調べて「1 つもない」と判断し、止まるかを試す | ランダム |
| `--spacing m` | G2・G3 の棒の間（中心から中心、単位 m）。0.10〜0.25 | 0.20 |
| `--time-limit 秒` | この時間（シミュレーション時間）で終わらなければ、時間切れで止める | 900 |
| `--speed m/s` | 進む速さの上限 [m/s]（0.05 から設定の `speed_limit` まで。Gazebo の burger と MentorPi M1 では 0.40、実物は設定の `max_speed` まで）。`--speed max` で、その上限にする。0.20 m/s より遅くすると、着けないとあきらめるまでの時間などを、速さに反比例して伸ばす。環境変数 `ROBOT_SPEED` でも同じ | ロボットの設定の `max_speed`（burger 0.20、MentorPi M1 0.15） |
| `--no-viewer` | ログを見る窓を開かない | 開く |
| `--lang ja` | 表示（ターミナル・ログの窓・ログのファイル）を日本語にする。`--lang en` で英語。環境変数 `GOALNAV_LANG` でも同じ | 英語 |

- **例の 1 行目**: 「5」の世界で、乱数の種 3 の配置で、棒の間を 10 cm にして、置かれたゴールに順にタッチさせます。
- **例の 2 行目**: G1 を (0.3, 2.1)、G3 を (0.5, −1.5) に置き、G2 は置きません。G2 を飛ばして G1 → G3 の順にタッチするかを試せます。ログの窓は開きません。
- **例の 3 行目**: ゴールを 1 つも置かずに走らせます。
- **例の 4 行目**: 種 3 の配置で、進む速さの上限を 0.40 m/s（省略時の 2 倍）にして走らせます。`--speed max` と書いても同じです（burger の `speed_limit`）。
- **ログ**: `C:\5garashi.com.programs\ros2GoalNavigation\missions\goals\logs\日時.log` に残ります（3.0.0 から）。1 秒ごとの位置は、同じ名前の `.csv` に残ります。
- **中身**: three_goals/run.sh は、goals/run.sh に引数を足さずに動かすだけです（goals の `--count` の省略時は 3）。goals のほかの引数（`--robot` など）も付けられます。

### ゴールの数・座標を渡すか・動き方を選ぶ（missions/goals/run.sh）

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 2 --all-present --known --nav gridmap --fence 2 --seed 1 --spacing 0.20 --time-limit 900
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 2 --all-present --known --no-pole --seed 1
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 1 --all-present --nav reactive --wander wall --give-up 300 --seed 1 --no-viewer
```

1 行目は、2 つのゴールの座標をロボットのルールに渡し、G2 を塀で囲みます。ロボットは G1 にタッチした後、G2 には「行けない」と判断して止まります。2 行目は、棒を置かずに、渡された座標だけでタッチします。3 行目は、座標を渡さず、地図も作らずに、壁に沿って G1 を探します。

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `--count N` | ゴールの数（1〜3） | 3 |
| `--all-present` | ゴールを必ず置く | それぞれ 70% の確率で置く |
| `--known` | 置いたゴールの座標を、ロボットのルールに渡す | 渡さない（自分で探す） |
| `--no-pole` | 棒を置かず、床の円だけにする。`--known` と一緒に使う | 棒を置く |
| `--nav gridmap`・`--nav reactive` | 地図を作るか（gridmap）、作らないか（reactive） | gridmap |
| `--wander random`・`--wander wall` | reactive で探すときの歩き回り方（ランダムに進む・壁に沿って進む） | random |
| `--give-up 秒` | reactive で、1 つのゴールに使う時間の上限 | 300 |
| `--fence 番号` | 塀で囲むゴール（例: `2`、`1,3`） | 囲まない |
| `--g1 X Y`〜`--g3 X Y`・`--none`・`--seed`・`--spacing`・`--world`・`--no-viewer` | three_goals と同じ | three_goals と同じ |
| `--time-limit 秒` | 時間切れ | gridmap は 900、reactive は「ゴールの数 × `--give-up` + 300」 |
| `--speed m/s` | 進む速さの上限 [m/s]（0.05 から設定の `speed_limit` まで。Gazebo の burger と MentorPi M1 では 0.40、実物は設定の `max_speed` まで）。`--speed max` で、その上限にする。0.20 m/s より遅くすると、着けないとあきらめるまでの時間などを、速さに反比例して伸ばす。環境変数 `ROBOT_SPEED` でも同じ | ロボットの設定の `max_speed`（burger 0.20、MentorPi M1 0.15） |
| `--robot 名前` | Gazebo に置くロボット。`turtlebot3_burger` か `mentorpi_m1_sim`（Hiwonder MentorPi M1）。世界は pentagon か five | `turtlebot3_burger` |
| `--lang ja` | 表示（ターミナル・ログの窓・ログのファイル）を日本語にする。`--lang en` で英語。環境変数 `GOALNAV_LANG` でも同じ | 英語 |

今までの課題との対応と、くわしい決まりは [missions/goals/README.md](missions/goals/README.md) にあります。

### 前のログを窓で見る（common/log_viewer.ps1）

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path C:\5garashi.com.programs\ros2GoalNavigation\logs\explore-20261216-011729.log -NoStatus -AutoClose
```

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `-Path ファイル` | 見るログのファイル（必ず指定する） | — |
| `-NoStatus` | 2 秒ごとの `[状態]` の行を出さない | 出す |
| `-AutoClose` | `[終了]` の行まで出したら、15 秒で窓を閉じる | Enter を押すまで開いておく |
| `-Lang ja` | 窓そのものの案内を日本語にする（ログの行は書かれたとおりに出す） | `en` |

### 自動で確かめる（Ubuntu の中で）

試験の道具は、Ubuntu の中で、`/mnt/c/5garashi.com.programs/ros2GoalNavigation` に移ってから使います。何を確かめるかは [TESTING.md](TESTING.md) にあります。

```bash
bash tools/verify_sim.sh pentagon
bash tools/verify_nav.sh --nav gridmap five 1 2 3
SPACING=0.10 bash missions/three_goals/verify.sh --no-rviz five 1 2 3
OPTS="--count 2 --all-present --known" bash missions/goals/verify.sh --no-rviz five 1
```

| コマンド | 意味 |
| :--- | :--- |
| `tools/verify_sim.sh 世界` | 世界を起動し、ロボットが走ること、/scan が出ること、RViz2 が動くことを確かめる。世界を省くと `hexagon` |
| `tools/verify_nav.sh --nav ルール 世界 種…` | ルールを、並べた乱数の種のゴールで 1 回ずつ走らせ、着いたかを確かめる。省くと `--nav reactive pentagon 1 2 3` |
| `missions/three_goals/verify.sh --no-rviz 世界 種…` | three_goals（goals の verify.sh を、引数を足さずに呼ぶ）を、並べた種で 1 回ずつ走らせ、審判の判定を確かめる。`--no-rviz` で RViz2 とログの窓を開かない。前に付けた `SPACING=0.10` で棒の間を変える。省くと `five 1 2 3`（世界 five、種 1・2・3） |
| `missions/goals/verify.sh --no-rviz 世界 種…` | goals を同じように確かめる。前に付けた `OPTS="..."` で、ルールの引数（`--count`・`--known` など）を渡す |

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-27 JST
