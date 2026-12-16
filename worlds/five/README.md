<!--
  ファイル名 / File: worlds/five/README.md
  概要 / Description: 「5」の形の世界 (five) の仕様
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-14
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 世界: five（中の柱を壁でつないだ「5」の形）

日本語 | [English](README.en.md)

正五角形の世界（[pentagon](../pentagon/README.md)）と同じ外枠・頂点の五角柱・中の 9 本の柱・刻印に、柱と柱をつなぐ壁を足しました。上から見ると「5」の形になります。中の横棒（4-5-6）のてっぺんには「5garashi.com」を刻んであり、世界を真上から見ると読めます。

## 柱の番号とつなぎ方

番号は、Gazebo を開いたときのカメラ（−x 側の外）から見て、上の左端から右へ、上から下へ付けています。このカメラからは、上が +x、右が −y に見えます。

```text
        y = +1.1   0   −1.1
x = +1.1     1 ─── 2 ─── 3      1-2-3: 上の横棒
             │
x =  0       4 ─── 5 ─── 6      1-4: 左の縦棒、4-5-6: 中の横棒
                         │
x = −1.1     7 ─── 8 ─── 9      6-9: 右の縦棒、7-8-9: 下の横棒
```

| 項目 | 値 |
| :--- | :--- |
| 柱をつなぐ壁 | 柱の中心から中心まで。厚さ 0.30 m（柱の直径と同じ）、高さ 0.5 m（柱と同じ）、白 |
| 中の横棒のてっぺんの刻印 | 「5garashi.com」。柱 4 の縁から柱 6 の縁まで（1.9 m）、壁の上に厚さ 0.03 m の板を載せて刻む（柱 5 の上も覆う）。真上から見て読める向き（文字の上が +x）。文字の帯の高さ 0.24 m、刻みの底は暗い色。見た目だけの板で、ぶつかる形は変えないので、レーザーとロボットのルールには影響しない |
| 外枠・頂点の柱・中の柱・外枠の刻印 | 正五角形の世界（pentagon）と同じ |
| 出発点 | (−2.0, −0.5)、向き 0（+x） |
| Gazebo のモデル名 | `five_world` |

数値の正本は [world.yaml](world.yaml) です。

## ロボットにとっての難しさ

「5」の形の中に、片側だけが開いた袋のような場所が 2 つできます。

- 上の横棒と中の横棒の間（x が 0〜1.1）: 右（−y 側）だけが開いている
- 中の横棒と下の横棒の間（x が −1.1〜0）: 左（+y 側）だけが開いている

開き口の幅と、袋の中の幅は、どちらも 0.8 m です。地図を持たないルール（[reactive](../../navigators/reactive/README.md)）では、袋の中にゴールがあるとき、閉じた側から近づいて行き詰まることがあります。

## ファイル

| ファイル | 意味 |
| :--- | :--- |
| [world.yaml](world.yaml) | 形の数値の正本。`pillars` の並びが柱の番号、`inner_walls.connect` がつなぐ柱の組 |
| [make_world.py](make_world.py) | world.yaml から world.sdf を作る（作り方は [common/make_polygon_world.py](../../common/make_polygon_world.py)） |
| [world.sdf](world.sdf) | 作られた世界（生成物、手で直さない） |
| [launch.py](launch.py) | この世界で TurtleBot3 を起動する |

## 使い方

```text
# Windows の PowerShell かコマンド プロンプトで（ランダムなゴールへ向かわせる）
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five

# Ubuntu の中で（世界だけを開く）
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/five/launch.py

# つなぎ方や寸法を変えた後、Ubuntu の中で
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/five/make_world.py
```

## ライセンス

world.sdf と launch.py は、TurtleBot3（ROBOTIS）の turtlebot3_world から作ったため Apache-2.0、そのほかは MIT です。
