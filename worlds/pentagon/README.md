<!--
  ファイル名 / File: worlds/pentagon/README.md
  概要 / Description: 正五角形の世界 (pentagon) の仕様
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-14
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 世界: pentagon（正五角形の壁）

日本語 | [English](README.en.md)

TurtleBot3 の元の世界（[hexagon](../hexagon/README.md)）の六角形の壁を正五角形に替え、−x 側の壁の外側の面に「5garashi.com」を刻んだ世界です。

## 形

数値の正本は [world.yaml](world.yaml) です。ここには要点だけを書きます。

| 項目 | 値 |
| :--- | :--- |
| 壁 | 正五角形。中心から内側の面の頂点まで 3.3 m、厚さ 15 cm、高さ 1 m、明るい灰色。最初の頂点は +x |
| 頂点の柱 | 壁の 5 つの頂点に緑の五角柱（外接円の半径 0.6 m、高さ 1.4 m）。どれも一辺（底辺）を中心に向ける |
| 中の柱 | 円柱 9 本（半径 0.15 m、x・y が −1.1・0・1.1 の組み合わせ）。元の世界と同じ |
| 刻印 | 「5garashi.com」（DejaVu Sans Bold、高さ 30 cm、深さ 3 cm、底は暗い色）。Gazebo を開いたときのカメラ（−x 側の外）から正面に見える |
| 出発点 | (−2.0, −0.5)、向き 0（+x） |
| Gazebo のモデル名 | `pentagon_world`（動いている世界の見分けに使う） |

文字はふつうの書体で、5garashi.com のロゴタイプではありません。

## ファイル

| ファイル | 意味 |
| :--- | :--- |
| [world.yaml](world.yaml) | 形の数値の正本。make_world.py・launch.py・ロボットのルールがここを読む |
| [make_world.py](make_world.py) | world.yaml から world.sdf を作る。作り方は [common/make_polygon_world.py](../../common/make_polygon_world.py)（[five](../five/README.md) と共通）。中の円柱は元の世界から写し、world.yaml の `pillars` と合っているかを確かめる |
| [world.sdf](world.sdf) | 作られた世界（生成物、手で直さない） |
| [launch.py](launch.py) | この世界で TurtleBot3 を起動する。出発点は world.yaml から読む |

## 使い方

```bash
# 起動する（Ubuntu の中で、source ~/ros2_env.sh の後）
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py

# 形を変える: world.yaml の数値を変えてから
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/make_world.py
```

作り方（common/make_polygon_world.py）は、正五角形の壁と五角柱だけに対応しています（`sides` を 5 以外にすると止まります）。別の形の世界は、このフォルダーを写して新しい世界として作ります（トップの README の「9. 世界とルールを足す」）。

## ライセンス

world.sdf と launch.py は、TurtleBot3（ROBOTIS）の turtlebot3_world から作ったため Apache-2.0、そのほかは MIT です。
