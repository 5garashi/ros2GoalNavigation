<!--
  ファイル名 / File: missions/goals/README.md
  概要 / Description: 統合したゴールのルール (ゴールの数・置き方・座標を渡すか・動き方を選ぶ) の決まり・仕様・使い方
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  版 / Version: 1.10.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 統合したゴールのルール（goals）

日本語 | [English](README.en.md)

バージョン / Version: 1.10.0 ・ 変更の記録: [CHANGELOG.md](CHANGELOG.md) ・ 確かめ方: [TESTING.md](TESTING.md) ・ 図解: [ALGORITHM.md](ALGORITHM.md)

1 つのゴールへ向かう課題（navigators/ の gridmap・explore）と、複数のゴールに順にタッチする課題（[two_goals](../two_goals/README.md)・[three_goals](../three_goals/README.md)）を、1 つのプログラムにまとめた区画です。three_goals を土台にしています。次の 4 つをパラメーターで選びます。

| 選ぶこと | パラメーター |
| :--- | :--- |
| ゴールの数 | `--count 1`〜`3` |
| ゴールを必ず置くか | `--all-present` |
| ゴールの座標をロボットのルールに渡すか | `--known` |
| ロボットの動き方（地図を作るか） | `--nav gridmap`・`--nav reactive` |

ほかに、塀でゴールを囲む（`--fence`）、棒を置かない（`--no-pole`）、地図なしで探すときの歩き回り方（`--wander`）と見切りの時間（`--give-up`）を選べます。

全体の 3.0.0 から、two_goals と three_goals のプログラムは、この区画にまとめました。two_goals・three_goals の run.sh と verify.sh は、この区画のものを、下の表の引数で動かすだけです（課題の説明は、それぞれの README に残しています）。navigators/ は、そのまま残しています。この区画は、その部品（`navigators/explore`・`navigators/gridmap`・`navigators/reactive`・`common/`）を読み込んで使い、それらのファイルは変えません。

## 1. 今までのルールとの対応

| 今までのルール | この区画での引数 |
| :--- | :--- |
| three_goals（three_goals/run.sh） | （引数なし。`--count 3` が省略時） |
| two_goals（two_goals/run.sh） | `--count 2 --all-present --time-limit 600` |
| explore（1 つのゴールを探す） | `--count 1 --all-present` |
| gridmap（ゴールの座標を渡して向かう） | `--count 1 --all-present --known` |
| reactive（ゴールの座標を渡して、地図なしで向かう） | `--count 1 --all-present --known --nav reactive` |

違いが 1 つあります。着いたかの判断は、この区画ではどれも「ロボットが 0.06 m 未満と判断し、審判が 0.15 m 以内で数える」です（navigators/ の gridmap・explore・reactive は 0.12 m 未満）。

## 2. 決まり

| 項目 | 決まり |
| :--- | :--- |
| ゴール | G1〜GN（N は `--count`）。ランダムに置くときは、それぞれ 70% の確率で置く（`--all-present` なら必ず置く）。置くゴールは、出発点から 1.5 m 以上、互いにも 1.5 m 以上離す |
| G1 の目印 | 赤い円と、赤い細い棒（太さ 3 cm）1 本 |
| G2 の目印 | 青い円と、青い細い棒 2 本（20 cm 離して並べる。`--spacing` で 10〜25 cm に変えられる。向きはランダム） |
| G3 の目印 | 黄の円と、黄の細い棒 3 本（1 辺 20 cm の正三角形の頂点に立てる。向きはランダム） |
| `--no-pole` | 棒を置かず、床の円だけにする。レーザーは床を見られないので、ロボットは渡された座標だけで判断する（`--known` と一緒に使う） |
| 塀（`--fence`） | ゴールのまわり（半径 0.29 m、厚さ 3 cm）を、高さ 0.35 m の塀で閉じて囲む。ぶつかると通れない。レーザー（床から 0.171 m）より高いので、中の棒はロボットから見えない |
| タッチ | ロボットの中心が、ゴールの中心から 0.15 m 以内（床の円の中）に入ること |
| 順番 | 行けるゴール（置かれていて、塀のないゴール）に G1 → G2 → G3 の順でタッチする。順番より先にタッチしても数えない |
| 完了 | 行けるゴールすべてに順にタッチし、ロボットが終わりを判断したとき。飛ばしたゴールの判断（下の表）が本当の配置と違えば、未完了 |
| 判定 | 審判（[referee.py](referee.py)）が、Gazebo の本当の位置で判定する。ロボットの判断とは別 |
| 時間 | gridmap は 900 秒、reactive は「ゴールの数 × `--give-up` + 300」秒（シミュレーション時間）で終わらなければ時間切れ。`--time-limit` で変えられる |

ロボットがゴールを飛ばしたときの判断が正しいかは、次のように決めます。

| 本当の配置 | 正しい判断 |
| :--- | :--- |
| 置かれていない | 無い（`[欠落]`） |
| 塀で囲まれている | 無い（`[欠落]`）か、行けない（`[到達不能]`）のどちらでもよい。座標を渡さないときは、塀の中の棒が見えないので「無い」になる |
| 置かれていて、塀がない | 飛ばしてはいけない（タッチする） |

## 3. ロボットのルールに渡すもの

| 前もって知っているか | `--known` なし | `--known` あり |
| :--- | :--- | :--- |
| 建物の配置（外壁・内壁・柱の位置と形） | 知らない | 知らない |
| どのゴールが置かれたか | 知らない。探して、見つからなければ「無い」と判断する | 知っている（置いたゴールの座標だけを渡す。座標が渡されないゴールは、置かれていない） |
| ゴールの位置 | 知らない。自分で探す | 知っている（置いたゴールの座標を渡す） |
| ゴールの見た目 | 知っている（棒が 1 本なら G1、2 本なら G2、3 本なら G3） | 同じ |
| 塀があるか | 知らない | 知らない |

建物について前もって知っているのは、出発点の位置（world.yaml の `spawn`）だけです。world.yaml の壁と柱の位置は、ロボットのルールには渡しません。

### `--known` のとき、棒と座標のどちらを使うか

1. 渡された座標の近く（0.30 m 以内）に、そのゴールの本数の棒が 5 回（G2・G3 は 3 回）見えたら、見えた棒の位置に合わせます。ログには `[棒]` と書きます。
2. 見えなければ、渡された座標をそのまま使います（`--no-pole` のときは、いつもこちら）。
3. ロボットの推定位置が、使う位置から 0.06 m 未満になったら、タッチしたと判断します（実物では、ゴールの中心から「ロボットの半径 + 0.12 m」未満。下の「実物」）。ログの `[タッチ]` に「棒の位置で判断」か「渡された座標で判断」かを書きます。

棒に合わせる理由: 棒を見て向かうときは、見えた棒の位置もロボットの位置も、同じ推測航法のずれを含んだ座標で表されるので、ずれが打ち消し合います。渡された座標だけで向かうときは、ロボットの位置だけがずれるので、長く走るほど本当の位置から外れます。打ち消し合うには、棒の位置を、いまのずれを含んだ観測で持っている必要があります。そのため、棒の位置は新しい観測ほど重く見ます（最初の 10 回は平均し、その後は新しい観測を 1/10 の重さで混ぜる。1.7.0 から）。前に何度も見た棒でも、近づいて見直せば、棒の推定の位置がずれに付いてきます。

## 4. 動き方

| | `--nav gridmap`（省略時） | `--nav reactive` |
| :--- | :--- | :--- |
| 地図 | 作る（見た壁を升目の地図に覚える） | 作らない（いまのレーザーの値だけで動く） |
| ゴールへ向かう | A* で道を計画する | 通れる向きを、ゴールの方角に近い順に試す（reactive と同じ） |
| 探す（`--known` なし） | 地図の境目を、近い順にもれなく見て回る（explore と同じ） | 歩き回る。`--wander random`: まっすぐ進み、壁が近づくか 6〜14 秒たったら、ランダムに選んだ空いている向きへ変える（掃除ロボットの多くが使う動き方）。`--wander wall`: まっすぐ進んで壁を見つけ、左の壁から 0.35 m を保って壁に沿って進む（左手を壁につけて歩く迷路の解き方） |
| 「無い」と判断する | 全域を調べ終えても見つからない | `--give-up` 秒（省略時 300）探しても見つからない |
| 「行けない」と判断する | 位置の分かったゴールへ、まだ見ていない所を通れるとしても道がない状態が 10 秒続き、地図を作り直しても、また 10 秒続く | 位置の分かったゴールに、`--give-up` 秒たってもタッチできない |
| 棒の見分けの確かめ | 地図で、まわりに壁がないことを確かめる。G1・G2 は、30° 以上違う向きから見てからタッチする | 地図がないので、どのゴールも 30° 以上違う向きから見てからタッチする（壁の端との取り違えを防ぐ） |
| 順番がまだのゴール | まわり 0.40 m を通れない所にする | まわり 0.40 m に、見えない点を置いて避ける |

`--give-up` の時間は、そのゴールの順番になった時から数えます。

## 5. 使い方

```powershell
# PowerShell から（世界と RViz2 を起動し直してから走らせる）
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known --fence 2
```

| 引数 | 意味 | 省略時 |
| :--- | :--- | :--- |
| `--count N` | ゴールの数（1〜3） | 3 |
| `--all-present` | ゴールを必ず置く | それぞれ 70% の確率で置く |
| `--known` | 置いたゴールの座標を、ロボットのルールに渡す | 渡さない |
| `--no-pole` | 棒を置かず、床の円だけにする（`--known` と一緒に使う） | 棒を置く |
| `--nav gridmap`・`--nav reactive` | 動き方 | gridmap |
| `--wander random`・`--wander wall` | reactive で探すときの歩き回り方 | random |
| `--give-up 秒` | reactive で、1 つのゴールに使う時間の上限。過ぎたら「無い」か「行けない」とみなす | 300 |
| `--fence 番号` | 塀で囲むゴール（例: `2`、`1,3`）。置かれなかったゴールは囲まない | 囲まない |
| `--seed 番号` | 乱数の種。同じ番号なら同じ配置 | 毎回違う配置 |
| `--g1 X Y`・`--g2 X Y`・`--g3 X Y` | そのゴールを、この位置（世界の座標、単位 m）に置く。1 つでも指定すると、指定したゴールだけを置く | ランダム |
| `--none` | ゴールを 1 つも置かない | |
| `--spacing m` | G2・G3 の棒の間（0.10〜0.25） | 0.20 |
| `--marker-reach m` | 実物で、ゴールの中心から目印の台の縁までの上限 [m]（0〜0.30）。ロボットは「ロボットの半径 + これ + 0.03 m」の所で止まり、タッチとする。Gazebo では使わない（1.10.0） | 0.095 |
| `--world 名前` | 世界 | `five` |
| `--time-limit 秒` | 時間切れ | gridmap 900、reactive は上の式 |
| `--speed m/s` | 進む速さの上限 [m/s]（0.05 から設定の `speed_limit` まで。Gazebo の burger と MentorPi M1 では 0.40、実物は設定の `max_speed` まで）。`--speed max` で、その上限にする。0.20 m/s より遅くすると、着けないとあきらめるまでの時間などを、速さに反比例して伸ばす。環境変数 `ROBOT_SPEED` でも同じ | ロボットの設定の `max_speed`（burger 0.20、MentorPi M1 0.15） |
| `--no-viewer` | ログを見る窓を開かない | 開く |
| `--robot 名前` | Gazebo に置くロボット。`turtlebot3_burger` か `mentorpi_m1_sim`（Hiwonder MentorPi M1、[robots/mentorpi_m1](../../robots/mentorpi_m1/README.md)） | `turtlebot3_burger` |
| 環境変数 `POLE_SHAPE` | Gazebo の棒の形（試験用）。`round` は太さ 3 cm の円柱、`l18`・`l25`・`l30` は脚 18・25・30 mm、厚さ 2 mm の L 字の柱（向きは 1 本ずつランダム。配置が同じなら同じ向き）。実物の目印（goalMarker）は `l18`。脚 25 mm 以上は、斜めから見た奥行きが 1 本の棒の上限 3 cm を超える向きがある（1.9.0、`l18` は 1.9.1） | `round` |

実物のロボットで動かすときは、run.sh を使わず、navigator.py を直接動かします（[robots/README.md](../../robots/README.md) の「3. 実物で動かす形」）。

```bash
python3 missions/goals/navigator.py --robot mentorpi_m1 --world room --count 1 --all-present --known
```

- Gazebo の目印・塀・審判は使いません。ゴールの位置は、ログの `[配置]` に「出発点から前へ ○ m、左へ ○ m」と出るので、人が棒（と塀）を置いてから Enter を押します（`--no-wait` で待たない）。
- 実物の棒と台はぶつかるので、ロボットはゴールの中心まで行きません。中心から「ロボットの半径 + ゴールの中心から目印の台の縁までの上限 0.095 m + 0.03 m」（MentorPi M1 で 0.265 m）未満になった所で止まり、タッチとします（1.8.0、上限は 1.9.2 で 0.09 m から 0.095 m）。目印の台は、ゴールの中心から縁まで 95 mm 以内にします（goalMarker 0.2.0 の G2 は、2 本の棒の真ん中が台の中心からずれていて、最も遠い縁まで 92.9 mm）。ほかの台を使うときは、`--marker-reach` で変えます（1.10.0）。距離はログの `[配置]` に出ます。
- 結果は「結果（ロボットの判断）」として出ます。タッチできたかは、人が見て確かめます。
- 実物で使う引数は `--robot`・`--world`（必須）・`--no-wait` のほかは、上の表と同じです（`--no-viewer` は run.sh の引数なので使いません）。`--spacing` は、人が置く G2・G3 の棒の間に合わせます。

例:

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 1 --all-present --known                       # gridmap と同じ課題
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known --no-pole             # 棒なし、座標だけ
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --fence 2                     # G2 を塀で囲む（座標は渡さない）
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 1 --all-present --nav reactive --wander wall  # 地図なしで、壁に沿って探す
```

## 6. ログ（記録）

ログは `logs/日時.log`、1 秒ごとの位置は `logs/日時.csv` に残ります（git には入れません）。走っている間は、ログを見る窓（[common/log_viewer.ps1](../../common/log_viewer.ps1)）に流れます。three_goals のログの種類に、次を足しました。

| 種類 | 書くとき |
| :--- | :--- |
| `[棒]` | `--known` のとき、渡された座標の近くに、そのゴールの棒が見えて、棒の位置に合わせた |
| `[到達不能]` | 位置の分かったゴールに行けないと判断した（gridmap: 道がない。reactive: `--give-up` の時間を過ぎた）。gridmap では、地図を作り直すときにも書く |
| `[歩き回り]` | reactive で探すとき、向きを変えた（ファイルにだけ書く） |
| `[行き詰まり]` | reactive で、20 秒目指す点に近づけず、少し下がって向きを変えた |

`[配置]` には、ロボットのルールに渡したもの（座標を渡したか）、動き方、塀を置いたゴールも書きます。

## 7. ファイル

| ファイル | 内容 |
| :--- | :--- |
| [ALGORITHM.md](ALGORITHM.md) | 省略時の動き（`--nav gridmap`、座標を渡さない）の図解（three_goals から移した） |
| [navigator.py](navigator.py) | ロボットのルール（three_goals 1.4.0 の navigator.py を元に、引数と、座標・塀・地図なしの動き方を足した） |
| [markers.py](markers.py) | ゴールの目印と塀を Gazebo に置く・消す |
| [referee.py](referee.py) | 審判。塀で囲まれたゴールは、タッチしなくてよいゴールとして扱う |
| [run.sh](run.sh) | 世界と RViz2 を起動し直して、1 つのコマンドで走らせる |
| [verify.sh](verify.sh) | 種や配置を並べて続けて走らせ、審判の判定で確かめる（[TESTING.md](TESTING.md)） |

## 8. 使っている部品（今までのソフト）

| 部品 | 使い方 |
| :--- | :--- |
| `navigators/explore`（と、その元の `navigators/gridmap`） | 地図、A*、境目の探し方。ロボットのルールのクラスは、explore のクラスを受け継ぐ |
| `navigators/reactive` | 地図なしで向かうときの、通れる向きの選び方（`free_length` と速さの数値） |
| `common/nav_base.py`・`common/world_spec.py` | 位置の推定、速さの指令、世界の数値（建物の配置と出発点）の読み込み、ゴールの選び方 |
| `common/log_viewer.sh`・`common/log_viewer.ps1` | ログを見る窓 |

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-17 JST
