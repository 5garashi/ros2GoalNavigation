<!--
  ファイル名 / File: worlds/room/README.md
  概要 / Description: 実物のロボットを動かす部屋の世界 (room) の仕様
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 世界: room（実物のロボットを動かす部屋）

日本語 | [English](README.en.md)

実物のロボット（例: MentorPi M1）を、部屋に作った囲いの中で動かすための世界です。Gazebo の世界はありません（world.sdf と launch.py を持ちません）。

## 1. 形

| 項目 | 値 |
| :--- | :--- |
| 囲い | 一辺 2.4 m の正方形（段ボールの壁など）。中心から角まで 1.70 m |
| 出発点 | 囲いの中心から 0.8 m 後ろ（x −0.8、y 0）。正面を +x に向けて置く |
| 障害物 | なし（`blocks` に `[x, y, 半径]` で足せる） |

座標の原点は囲いの中心、+x は出発点のロボットの正面の向き、+y はその左です。

## 2. ロボットのルールに渡すもの

ロボットのルールが [world.yaml](world.yaml) から読むのは、出発点と、ゴールを選んでよい範囲（囲いの内側で、`blocks` を避けた所）だけです。囲いと障害物の位置は、ロボットのルールに渡しません。ロボットは LiDAR で見ます。

## 3. 部屋に合わせる

- 囲いの大きさは `inner_circumradius`（中心から角まで）で変えます。一辺は、その √2 倍です。
- 壁は正多角形だけに対応しています。長方形の部屋では、内側に入る正方形で書きます。
- 壁と棒は、ロボットの LiDAR の高さ（`robots/<名前>.yaml` の `lidar_height`）より高くします。
- 出発点の向き（`yaw`）は 0 だけに対応しています。

## 4. 使い方

実物のロボットの設定と一緒に、`--world room` で指定します。手順は [robots/README.md](../../robots/README.md) の「4. MentorPi M1 で動かす手順」です。

```bash
python3 navigators/gridmap/navigator.py --robot mentorpi_m1 --world room --goal 0.8 0.0
```

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-16 JST
