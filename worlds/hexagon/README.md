<!--
  ファイル名 / File: worlds/hexagon/README.md
  概要 / Description: TurtleBot3 の元の世界 (hexagon) の仕様
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-14
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 世界: hexagon（TurtleBot3 の元の世界）

日本語 | [English](README.en.md)

TurtleBot3 のシミュレーションに入っている世界（`turtlebot3_gazebo` の turtlebot3_world）です。世界そのものはこのフォルダーでは作らず、入っているものを起動します。

## 形

数値は [world.yaml](world.yaml) にあります。元の世界を測って写したもので、ロボットのルールがゴールを選ぶときに使います。

| 項目 | 値 |
| :--- | :--- |
| 壁 | 正六角形。中心から内側の面の頂点まで 2.93 m、頂点は ±x |
| 中の柱 | 円柱 9 本（半径 0.15 m、x・y が −1.1・0・1.1 の組み合わせ） |
| 緑のかたまり | 六角形のかたまり 5 つ。ゴールを選ぶときは円で近づける（(3.5, 0) 半径 1.17 m、(±1.8, ±2.7) 半径 0.81 m） |
| 出発点 | (−2.0, −0.5)、向き 0（+x） |
| Gazebo のモデル名 | `turtlebot3_world` |

## ファイル

| ファイル | 意味 |
| :--- | :--- |
| [world.yaml](world.yaml) | 形の数値。launch.py・ロボットのルールがここを読む |
| [launch.py](launch.py) | `turtlebot3_world.launch.py` を、world.yaml の出発点で呼ぶ |

## 使い方

```bash
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/hexagon/launch.py
```

`ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` と同じ世界が開きます。
