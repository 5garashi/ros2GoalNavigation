<!--
  ファイル名 / File: robots/mentorpi_m1/README.md
  概要 / Description: Gazebo の MentorPi M1 のモデル (model.sdf) の作りと出典
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# Gazebo の MentorPi M1（robots/mentorpi_m1/）

日本語 | [English](README.en.md)

Hiwonder MentorPi M1（メカナムホイール）を Gazebo Harmonic で動かすためのモデルです。ロボットの設定 [mentorpi_m1_sim](../mentorpi_m1_sim.yaml) を選ぶと、世界の起動のファイル（pentagon・five）が、TurtleBot3 の代わりにこのモデルを置きます。

## 1. ファイル

| ファイル | 中身 |
| :--- | :--- |
| [model.sdf](model.sdf) | Gazebo のモデル。体・4 つの車輪・LiDAR・ジャイロと、車輪を回す部品（MecanumDrive） |
| [model.config](model.config) | モデルの情報 |
| [bridge.yaml](bridge.yaml) | Gazebo と ROS 2 のトピックの橋渡し。名前と型は実物に合わせる（速さの指令は `/controller/cmd_vel` の Twist） |
| description/meshes/ | 見た目の 3D データ（本体・LiDAR・カメラ）。Hiwonder の公式のもの |
| description/LICENSE | 3D データのライセンス（MIT、Hiwonder） |

RViz2 に出すロボットの形（URDF）は、[common/robot_spawn.py](../../common/robot_spawn.py) が model.sdf と同じ位置で作ります。

## 2. 作り

| 部分 | 値 | 出典 |
| :--- | :--- | :--- |
| 車輪の位置 | 前後 ±0.0673 m、左右 ±0.0759 m、半径 0.0325 m、幅 0.0344 m | 公式の形のファイル（mecanum.xacro） |
| LiDAR の位置 | 中心から後ろへ 0.012 m、床から 0.143 m | 同上 |
| LiDAR の性能 | 360°、400 本（0.9° ごと）、毎秒 10 回、0.12〜12 m | 商品ページの COIN-D6 の値 |
| 重さ | 1.2 kg（体 1.0 kg、車輪 0.05 kg × 4） | 商品ページ |
| ぶつかる形 | 体は 2 つの箱、車輪は円柱 | 実物の大きさ（212 × 171 × 147 mm）に合わせて書いた |

- **公式の形のファイルを、そのまま使わない理由**: 公式の形のファイル（URDF）は画面に描くためのもので、重さが実物より軽く（体 0.08 kg）、ぶつかる形も 3D データそのままです。そのため、物理の計算に使う重さとぶつかる形は、実物の大きさで書き直しました。
- **車輪の見た目**: 公式の車輪の 3D データは 1 つ 10 MB と重いので、使わずに円柱で描いています。
- **メカナムホイール**: 斜めのローラーは、車輪の摩擦の向き（fdir1）で表しています。ローラーの向きにだけ摩擦があり、それと直角には滑ります。

## 3. 確かめたこと（2026-12-16）

| 確かめたこと | 結果 |
| :--- | :--- |
| 前進（0.1 m/s で 4 秒） | 本当の位置も odom も 0.40 m 進んだ |
| その場で回る（0.8 rad/s で 4 秒） | 2.50 rad 回った（指令どおりなら 3.2 rad）。odom も 2.50 rad。メカナムの滑りで、指令より 2 割ほど遅い。ルールはジャイロを見ながら回るので、問題にならない |
| LiDAR | 毎秒約 7 回（PC の速さで、シミュレーションが実時間より遅いため） |

実物との違い: 実物の車輪の滑り方、モーターの反応の遅れ、LiDAR の雑音の出方は、Gazebo では同じになりません。

## 4. 出典

見た目の 3D データ（description/meshes の base_link.STL・lidar_Link.STL・cam_Link.STL）と、車輪・LiDAR・カメラの位置は、[Hiwonder/MentorPi-ROS](https://github.com/Hiwonder/MentorPi-ROS) の `simulations/mentorpi_description`（コミット ce87d36、MIT License、Copyright (c) 2026 Hiwonder）から取りました。ライセンスの本文は description/LICENSE です。

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-16 JST
