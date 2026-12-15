<!--
  ファイル名 / File: navigators/reactive/ALGORITHM.md
  概要 / Description: ルール reactive (地図なしの反応型) のアルゴリズムの図解
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-15
  版 / Version: 1.8.2
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# reactive のアルゴリズム（図解）

ルール reactive（[navigator.py](navigator.py)）が、地図を持たずに、その場のレーザーの値だけでゴールへ向かうしくみを、図で説明します。仕様と使い方は [README.md](README.md) にあります。

図は Mermaid で書いています。VS Code の Markdown のプレビュー（Ctrl+Shift+V）と GitHub で、図として表示されます。

## 目次

1. [全体の流れ（状態の移り変わり）](#1-全体の流れ状態の移り変わり)
2. [部品どうしのやり取り（シーケンス図）](#2-部品どうしのやり取りシーケンス図)
3. [0.1 秒ごとの処理（フローチャート）](#3-01-秒ごとの処理フローチャート)
4. [通れる向きの探し方](#4-通れる向きの探し方)
5. [速さの決め方](#5-速さの決め方)
6. [行き止まりで同じ失敗を繰り返すわけ](#6-行き止まりで同じ失敗を繰り返すわけ)
7. [プログラムの組み立て（クラス図）](#7-プログラムの組み立てクラス図)
8. [主な数値](#8-主な数値)

## 1. 全体の流れ（状態の移り変わり）

```mermaid
stateDiagram-v2
    state "ゴールの方へ進む" as Go
    state "その場で回る" as Turn
    state "一番空いている向きへ回る" as Open
    state "下がって向きを変える" as Escape
    state "到着" as Reached
    state "時間切れ" as Timeout
    [*] --> Go: (1)
    Go --> Turn: (2)
    Turn --> Go: (3)
    Go --> Open: (4)
    Open --> Go: (5)
    Go --> Escape: (6)
    Escape --> Go: (7)
    Go --> Reached: (8)
    Go --> Timeout: (9)
    Reached --> [*]
    Timeout --> [*]
```

| 番号 | 移るとき |
| :--- | :--- |
| (1) | 起動したとき |
| (2) | 選んだ向きが、今の向きから 10° より大きくずれている |
| (3) | 向きのずれが 10° 以内になった |
| (4) | 左右 120° のどの向きにも、通り道が空いていない |
| (5) | 空いている向きが見つかった |
| (6) | 20 秒たっても、ゴールに 5 cm 以上近づけない |
| (7) | 3 秒たった（1.5 秒下がり、1.5 秒回る） |
| (8) | ゴールまで 0.12 m 未満（共通の土台が止める） |
| (9) | 300 秒たった |

0.1 秒ごとに、その時のレーザーの値だけで状態を決め直します。前に何を見たかは覚えていません。

## 2. 部品どうしのやり取り（シーケンス図）

```mermaid
sequenceDiagram
    autonumber
    actor user as 人
    participant demo as goal_demo.sh
    participant gz as Gazebo（世界とロボット）
    participant nav as reactive（navigator.py）
    participant rviz as RViz2

    user->>demo: 実行（--nav reactive）
    demo->>gz: 前の世界を止め、世界を起動
    demo->>rviz: 起動
    demo->>nav: 起動
    nav->>nav: ゴールをランダムに決める
    nav->>gz: ゴールの目印（赤い円と細い棒）を置く
    loop 0.1 秒ごと（シミュレーション時間）
        gz-->>nav: /scan（周り 360° の距離）
        gz-->>nav: /odom（車輪の速さ）・/imu（向き）
        nav->>nav: 自分の位置を求める・通れる向きを探す
        nav->>gz: /cmd_vel（速さの指令）
        nav-->>rviz: /goal_marker（ゴールの目印）
    end
    nav->>gz: 止まれ（速さ 0）
    nav->>user: 「到着しました」と、かかった時間
```

reactive は地図を作らないので、RViz2 に地図（/nav_map）と道（/nav_path）は出ません。

## 3. 0.1 秒ごとの処理（フローチャート）

```mermaid
flowchart TD
    A(["0.1 秒ごと"]) --> B["自分の位置を求める<br/>（/odom の進んだ距離 × /imu の向き）"]
    B --> C{"ゴールまで<br/>0.12 m 未満？"}
    C -- はい --> Z1(["止まる（到着）"])
    C -- いいえ --> D{"300 秒を<br/>過ぎた？"}
    D -- はい --> Z2(["止まる（時間切れ）"])
    D -- いいえ --> E{"下がって向きを<br/>変えている途中？"}
    E -- "はい（最初の 1.5 秒）" --> E1["下がる（0.08 m/s）"]
    E -- "はい（後の 1.5 秒）" --> E2["左か右へ回る（左右はランダム）"]
    E -- いいえ --> F{"20 秒、ゴールに<br/>近づけていない？"}
    F -- はい --> F1["下がって向きを変え始める"]
    F -- いいえ --> G["通れる向きを探す（4 章）"]
    G --> H{"見つかった？"}
    H -- いいえ --> H1["一番空いている向きへ回る"]
    H -- はい --> I{"今の向きから<br/>10° よりずれている？"}
    I -- はい --> I1["その場で回る"]
    I -- いいえ --> J["進む（5 章）"]
    E1 --> S(["次の 0.1 秒へ"])
    E2 --> S
    F1 --> S
    H1 --> S
    I1 --> S
    J --> S
```

ゴールまでの距離と時間の判断（B〜D）は、共通の土台（`nav_base.BaseNavigator.step`）が行います。E 以降が reactive の `control()` です。

## 4. 通れる向きの探し方

### 4.1 通り道

ある向きへまっすぐ進んだときに、ロボットが通る帯を「通り道」と呼びます。幅はロボットの直径に余裕を足した 0.41 m、長さは 0.8 m（ゴールがそれより近ければ、ゴールまで）です。通り道にレーザーの点が 1 つもなければ、その向きは「通れる」とします。

```text
上から見た図（ロボットは下。● はレーザーの点）

        通り道（幅 0.41 m、長さ 0.8 m）
        ┌─────────┐
        │         │        ●
        │         │  ← この向きは通れる（点が帯の外）
        │         │
        └────R────┘

        ┌─────────┐
        │    ●    │  ← この向きは通れない（点が帯の中）
        │         │
        └────R────┘
```

ゴールの目印の棒もレーザーに映るので、ゴールから 10 cm 以内の点は数えません。

### 4.2 手順

```mermaid
flowchart TD
    A(["通れる向きを探す"]) --> B["ゴールの向きを求める"]
    B --> C["左右 120° を 5° ごとに、<br/>候補の向き（49 個）を作る"]
    C --> D["ゴールの向きに近い順に並べる<br/>（前回選んだ向きに近いものを少し優先）"]
    D --> E["先頭の候補を取る"]
    E --> F{"その向きの通り道に<br/>点がない？"}
    F -- はい --> G(["この向きに決める"])
    F -- いいえ --> H{"候補が<br/>まだ残っている？"}
    H -- はい --> E
    H -- いいえ --> I(["見つからない"])
```

「前回選んだ向きに近いものを少し優先」するのは、左右の向きが 0.1 秒ごとに入れ替わって、ロボットがふらつくのを防ぐためです。

## 5. 速さの決め方

進むときの速さは、前の空き具合と、ゴールまでの距離で決めます。

```text
速さ = 0.20 m/s × (前の空き ÷ 0.8 m、最大 1) × (ゴールまで ÷ 0.4 m、最大 1)
       （最低 0.03 m/s）

向きの直し = 1.5 × 向きのずれ（10° 以内なので、最大 0.26 rad/s）
```

速さは急に変えず、0.1 秒ごとに 0.05 m/s ずつ変えます。急に変えると車輪が滑り、自分の位置の計算がずれるためです（[README.md](README.md) の「つまずいた点」）。

## 6. 行き止まりで同じ失敗を繰り返すわけ

「5」の世界の袋（片側だけ開いた行き止まり）の奥にゴールがあると、reactive は次の流れを繰り返して、着けません（2026-12-14 の試験で、300 秒で時間切れ）。

```mermaid
sequenceDiagram
    participant r as reactive
    participant w as 袋の奥の壁
    loop 着くまで（着かない）
        r->>r: ゴールの方へ進み、袋に入る
        r->>w: 奥の壁で、どの向きも通れなくなる
        r->>r: 20 秒近づけない → 下がって向きを変える
        Note over r: 壁が見えなくなる。見たことは覚えていない
        r->>r: またゴールの方を向き、同じ袋に入る
    end
```

見た壁を地図に覚える [gridmap](../gridmap/ALGORITHM.md) では、2 回目から袋を避ける道を選ぶので、着きます。

## 7. プログラムの組み立て（クラス図）

```mermaid
classDiagram
    class BaseNavigator {
        <<common/nav_base.py>>
        KNOWS_GOAL = True
        pose（推測航法の位置）
        step() 0.1 秒ごと
        send(v, w) 速さの指令
        scan_points(ignore_near, radius)
        control(t, dist)*
    }
    class ReactiveNavigator {
        <<navigators/reactive>>
        best（一番近づいた距離）
        last_choice（前回選んだ向き）
        free_length(pts, th, limit)
        control(t, dist)
    }
    BaseNavigator <|-- ReactiveNavigator
```

位置の推定、着いたかの判断、表示、終了コードは、共通の土台が受け持ちます。reactive が書いているのは `control()`（3 章の E 以降）と、通り道の長さを測る `free_length()` だけです。

## 8. 主な数値

[navigator.py](navigator.py) の先頭の定数です。

| 定数 | 値 | 意味 |
| :--- | :--- | :--- |
| `V_MAX` | 0.20 m/s | 進む速さの上限 |
| `W_MAX` | 1.5 rad/s | 回る速さの上限（下がって向きを変えるとき） |
| `W_TURN` | 1.0 rad/s | その場で回るときの速さの上限 |
| `TURN_IN_PLACE` | 10° | これより向きがずれていたら、その場で回る |
| `CORRIDOR` | 0.205 m | 通り道の半分の幅（ロボットの半径 0.105 m + 0.10 m） |
| `LOOKAHEAD` | 0.8 m | 通り道を調べる長さ |

行き詰まりの判断（20 秒）と、下がって向きを変える時間（3 秒）は `control()` の中にあります。着いたとみなす距離（0.12 m）、時間切れ（300 秒）、速さを変える上限は [common/nav_base.py](../../common/nav_base.py) にあります。

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-15 JST
