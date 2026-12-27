<!--
  ファイル名 / File: missions/goals/TESTING.md
  概要 / Description: 統合したゴールのルールの確かめ方
  作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
  作成日 / Created: 2026-12-16
  版 / Version: 1.13.0
  ライセンス / License: MIT
  SPDX-License-Identifier: MIT
-->

# 確かめ方（missions/goals）

この区画のファイルを変えたとき、または使っている部品（`navigators/explore`・`navigators/gridmap`・`navigators/reactive`・`common/`）を変えたときに流します。リポジトリ全体の確かめ方は、最上位の [TESTING.md](../../TESTING.md) にあります。

## 1. 構文と引数の確認（Gazebo を使わない）

```bash
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals
python3 -m py_compile navigator.py markers.py referee.py
bash -n run.sh && bash -n verify.sh
python3 navigator.py --no-pole          # エラー: --no-pole は --known と一緒に
python3 navigator.py --count 2 --g3 1 1 # エラー: --g3 は --count 2 では使えない
python3 navigator.py --fence 4          # エラー: --fence の番号
python3 navigator.py --marker-reach 0.5 # エラー: --marker-reach の範囲 (1.10.0)
```

## 1-2. 候補の本数の確認（test_classify.py、Gazebo を使わない）

目印の候補の本数の数え方・ゴールの番号の決め方・タッチの前の本数の確かめ・欠落のときの `[候補]` を、実物の走りで起きた場面（同じ順の観測）で確かめます。Ubuntu の中で、ROS 2 の環境を読み込んでから実行します。1 秒ほどで終わります。

```bash
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation
python3 missions/goals/test_classify.py    # 10 項目。失敗が 1 つでもあれば終了コード 1
```

navigator.py の `Cand`・`classify`・`checked`・`refine`・`skip` を変えたときは、必ず流します。

## 2. 自動の確認（verify.sh）

Ubuntu の中で、リポジトリの最上位から実行します。配置ごとに世界を起動し直し、走らせ、審判の判定（「結果（審判）: 完了」）を見ます。ルールの引数は、環境変数 `OPTS` で渡します。1 回 2〜6 分ほどかかります。

```bash
cd /mnt/c/5garashi.com.programs/ros2GoalNavigation
OPTS="--count 3" bash missions/goals/verify.sh five 3
OPTS="--count 1 --all-present --known" bash missions/goals/verify.sh five 1
OPTS="--count 3" bash missions/goals/verify.sh five g:-/2.31,-0.20/-0.64,-1.94   # G1 なし。G2 の 1 本が隠れて G1 と取り違えた配置 (1.4.0)
```

最低限、次の 9 通りを流します（すべて世界 five、種 1。1 だけ種 3）。

| 番号 | OPTS | 確かめること |
| :--- | :--- | :--- |
| 1 | `--count 3`（種 3） | three_goals と同じく、G1 → G2 → G3 の順にタッチする |
| 2 | `--count 1 --all-present --known` | 座標を渡したゴールに向かい、棒が見えたら `[棒]` で合わせてタッチする |
| 3 | `--count 2 --all-present --known --no-pole` | 棒がなくても、`[タッチ] ... (渡された座標で判断)` でタッチする |
| 4 | `--count 2 --all-present --known --fence 2` | G1 の後、G2 への道がなく、地図を作り直してから `[到達不能] G2` |
| 5 | `--count 2 --all-present --fence 2` | G1 の後、全域を調べて `[欠落] G2`（塀の中の棒は見えない） |
| 6 | `--count 2 --all-present --known --nav reactive` | 地図なしで、座標を渡したゴールに順にタッチする |
| 7 | `--count 1 --all-present --nav reactive --wander random --give-up 200` | 地図なしで、ランダムに進んで G1 を見つけ、30° 違う向きから確かめてタッチする |
| 8 | `--count 1 --all-present --nav reactive --wander wall --give-up 200` | 地図なしで、壁に沿って進んで G1 を見つけてタッチする |
| 9 | `--count 1 --all-present --known --nav reactive --fence 1 --give-up 120` | 120 秒で `[到達不能] G1` と判断し、`[停止]` |

棒の見分け（navigator.py の `detect_pole`）を変えたときは、three_goals の TESTING.md のとおり、棒の間 0.10 m（`SPACING=0.10`）でも流します。実物の目印に L 字の柱を使うので、`POLE_SHAPE=l18`（実物の目印の形）でも流します（1.9.0、1.9.1 から l18）。

全体の 3.0.0 から、two_goals と three_goals の verify.sh は、この verify.sh を呼ぶだけです。この区画の navigator.py を変えたときは、上の 9 通りに加えて、[three_goals の TESTING.md](../three_goals/TESTING.md) の最低限の 4 通り（three_goals/verify.sh）と、two_goals/verify.sh を 1 回流し、呼び出しの引数も確かめます。

## 3. 手で確かめること

自動の確認では、画面の見た目と窓の動きは確かめられません。run.sh・RViz2 の表示・ログの書き方を変えたときは、PowerShell で `run.sh`（引数なし）と `run.sh --count 2 --all-present --known --fence 2` を実行し、次を見ます。

1. Gazebo に、置かれたゴールの目印（G1 棒 1 本・G2 棒 2 本・G3 棒 3 本と、同じ色の床の円。色は `--colors` のとおりで、省略時は黒）が出ること。RViz2 の円は、目印の色によらず G1 赤・G2 青・G3 黄。`--fence` のときは、そのゴールのまわりに灰色の塀が出ること。
2. RViz2 に、地図・計画した道・ゴールの円と、ロボットが見つけた位置の球が出ること。`--nav reactive` のときは、地図と道が出ないこと。
3. 「ロボットのログ」の窓が開き、`[配置]`（ロボットのルールに渡すもの・動き方・ロボット）から `[結果]`・`[終了]` までの行が、走っている間に色分けされて流れること。`[終了]` の後に「Enter を押すと、この窓を閉じます」と出て止まること。
4. ロボットが、置かれたゴールに順に寄り、無いゴールは `[欠落]`、塀で囲んだゴールは `[到達不能]` と書いて飛ばし、「結果（審判）: 完了」が出ること。
5. もう一度 run.sh を実行すると、Gazebo と RViz2 が開き直り、前の目印と塀が残っていないこと。

## 4. 記録

| 日付 | 版 | 流したもの | 結果 |
| :--- | :--- | :--- | :--- |
| 2026-12-16 | 1.0.0 | 2. の 9 通り（RViz2 とログの窓を開いて） | 9 通りとも完了。1: 109.1 秒。2: 20.1 秒（棒に合わせた、ずれ 0.02 m）。3: 45.3 秒（2 つとも座標で判断）。4: 91.9 秒（68.2 秒で地図を作り直し、91.4 秒で `[到達不能] G2`）。5: 89.4 秒（全域を調べて `[欠落] G2`）。6: 46.8 秒。7: 169.8 秒（147.8 秒で発見）。8: 72.0 秒（51.8 秒で発見）。9: 120.2 秒（`[行き詰まり]` 3 回の後、120 秒で `[到達不能] G1`） |
| 2026-12-16 | 1.0.1 | ロボットの設定を足した後、2. の 1（`--count 3` 種 3）と `--count 2 --all-present --known --nav reactive`（種 1） | 2 つとも完了。104.7 秒・46.6 秒（1.0.0 では 109.1 秒・46.8 秒） |
| 2026-12-16 | 1.0.1 | 使う人の画面で run.sh（引数なし）を 2 回（3. の 1〜4 に当たる） | 2 回とも完了。1 回目: G1 → G2、G3 は無し、118.7 秒。2 回目: G2 だけ置かれ、G1・G3 は無し、119.2 秒 |
| 2026-12-16 | 1.1.0 | 実物の形を足した後: 1.（文法の確かめ）、最上位の 2-2.（gz が無くても読み込め、`--world` が無いと止まる）。`--robot mentorpi_m1 --world room --count 1 --time-limit 10 --no-wait` を、開いていた Gazebo の /odom を使って流した（速さの指令は /controller/cmd_vel に送るので、Gazebo のロボットには届かない） | 文法 OK。2-2. は OK。配置をログに出し、目印・審判を使わずに「結果（ロボットの判断）: 未完了」で終わった。同じ日に 2. の 1（`--count 3` 種 3）完了 111.0 秒、`--count 2 --all-present --known --nav reactive`（種 1）完了 46.3 秒 |
| 2026-12-16 | 1.2.0 | `--robot` を足した後: ROBOT_PROFILE=mentorpi_m1_sim で 2. の 1（`--count 3` 種 3）。TurtleBot3 で同じもの | MentorPi: 完了 135.0 秒（G1 → G2 → G3）。TurtleBot3: 完了 109.6 秒 |
| 2026-12-16 | 1.3.0 | 表示の言語: 種 3 を英語でと日本語で（verify.sh --no-rviz five 3） | 完了（G1 → G2 → G3、3 / 3）。結果の行 `Result (referee): done` で判定できた |
| 2026-12-17 | 1.4.0 | 全域の判断を早めた後と、棒が隠れた目印の取り違えを直した後: OPTS="--count 3" verify.sh --no-rviz five で g:-/2.31,-0.20/-0.64,-1.94（G1 なし）・3 | 2 つとも完了。G1 なし: 57.2 秒に「G1 は無い」と判断（使う人の画面の 1.3.2 では 78.7 秒）、G2 → G3、113.6 秒。種 3: 109.3 秒。途中の試験で G1 なしの配置が 1 回不合格: G2 の 1 本が隠れて「G1」の候補ができ、30° 違う向きから 2 本と数えたのに G1 としてタッチした（審判: G2 に順番より先）。番号を外す処理と、本数が多い目印にタッチしない確かめを足して、流し直して完了 |
| 2026-12-17 | 1.5.0 | `--speed`: ROBOT_SPEED=0.40 で OPTS="--count 3" verify.sh --no-rviz five 3 と OPTS="--count 2 --all-present --known --nav reactive" five 1 | 2 つとも完了（76.8 秒・29.3 秒） |
| 2026-12-17 | 1.6.0 | two_goals・three_goals の verify.sh から呼んだ（記録は two_goals・three_goals の TESTING.md）。navigator.py は変えていない | three_goals 2 回と two_goals five 種 2 は完了。two_goals mod_five（`--speed max`）は未完了（位置のずれ。two_goals の TESTING.md） |
| 2026-12-17 | 1.7.0 | 目印の位置の推定を、新しい観測ほど重く見るようにした後: two_goals・three_goals の verify.sh から 7 回（記録は全体の TESTING.md の 3.1.0）、goals five 種 3（`--speed max`） | 7 回とも完了 |
| 2026-12-23 | 1.8.0 | 実物のタッチの距離（ロボットの半径 + 0.12 m）を足した後: 設定ごとの距離を読み込んで確かめた。Gazebo で最低限の 9 通り、three_goals/verify.sh five 3 8 g:-/-0.69,1.99/1.13,-2.22 none、two_goals/verify.sh five 1（通信を分けて） | 距離は mentorpi_m1 0.26 m・ugv_rover 0.30 m（実物）、Gazebo の設定は 0.06 m のまま。14 回とも完了（9 通り: 106.8・20.4・45.4・90.4・75.1・47.0・174.7・72.0・120.1 秒。three_goals: 108.0・114.9 秒ほか。two_goals 69.8 秒）。実物のロボットでは、まだ確かめていない |
| 2026-12-23 | 1.9.0 | 棒の形（`POLE_SHAPE`）を足した後: MentorPi M1 の Gazebo（ROBOT_PROFILE=mentorpi_m1_sim）で verify.sh --no-rviz five 3 8 g:0.26,-1.63/1.98,0.36/-1.60,1.92 を、l25・l30・round × 棒の間 0.10・0.12 の 6 組、計 18 回（通信を分けて） | 18 回とも完了。かかった時間は形によらずほぼ同じ（種 3 は 136〜139 秒、種 8 は 117〜124 秒、取り違えの配置は 94〜95 秒）。見つけた位置と本当の位置の差は、L 字 0.01〜0.11 m、円柱 0.02〜0.11 m。本数の見直し（G2 と思った目印が G3）は L 字で 1〜3 回、円柱で 0〜1 回で、どれもタッチの前に直った。「別の G1 の候補」の注意が L 字で 3 回（円柱 0 回）出たが、どれも目印から離れた所で、先に見つけた G1 を使い、結果に響かなかった（原因は未確認）。実物の LiDAR の雑音は Gazebo に無いので、実物では確かめていない |
| 2026-12-23 | 1.9.1 | `POLE_SHAPE=l18`（実物の目印 goalMarker の形）を足した後: 1.9.0 と同じ条件（MentorPi M1 の Gazebo、five 3 8 g:0.26,-1.63/1.98,0.36/-1.60,1.92）で、棒の間 0.10・0.12 の 6 回 | 6 回とも完了（種 3 は 137〜138 秒、種 8 は 118〜120 秒、取り違えの配置は 95〜97 秒）。見つけた位置と本当の位置の差は 0.01〜0.09 m。本数の見直しは 3 回・2 回で、どれもタッチの前に直った（円柱は 1 回・0 回）。「別の G1 の候補」の注意は 0 回。実物では確かめていない |
| 2026-12-24 | 1.9.2 | `MARKER_BASE_R` を 0.095 m にした後: 「1. 構文と引数の確認」と、設定ごとのタッチの距離の読み込み（実物の値だけが変わる変更なので、Gazebo は流していない） | 構文・引数のエラーは 3 つとも期待どおり。距離は mentorpi_m1 0.265 m・ugv_rover 0.305 m（実物）、mentorpi_m1_sim・turtlebot3_burger は 0.06 m のまま。実物のロボットでは、まだ確かめていない |
| 2026-12-24 | 1.10.0 | `--marker-reach` を足した後: 「1. 構文と引数の確認」（`--marker-reach 0.5` のエラーを足した）。引数を読んだ後の止まる距離を、設定 3 つ × 値 3 つ（省略・0.12・0）で読んだ。MentorPi M1 の Gazebo で OPTS="--count 3" verify.sh --no-rviz five 3 を 1 回（通信を分けて） | エラーは 4 つとも期待どおり。止まる距離は、mentorpi_m1 0.265・0.29・0.17 m、ugv_rover 0.305・0.33・0.21 m、mentorpi_m1_sim は 0.06 m のまま。Gazebo は G1 → G2 → G3 で完了（136.0 秒、1.9.1 の種 3 と同じくらい）。引数の読み方だけの変更で、Gazebo の動きは変わらないため、最低限の 9 通りと three_goals・two_goals は流していない。実物では確かめていない |
| 2026-12-27 | 1.10.1 | 実物の出発点を部屋の世界の出発点にした後（全体の 3.4.2）: Python のコンパイル、全体の 2-2.、MentorPi M1 の代わりに TurtleBot3 の Gazebo で OPTS="--count 3" verify.sh five 3 を 1 回（通信を分けて） | コンパイル OK、2-2. は 66 項目すべて OK。Gazebo は G1 → G2 → G3 で完了（107.0 秒）。実物のロボットでは、まだ確かめていない |
| 2026-12-27 | 1.11.0 | 距離を測るトピックが無いときに止まるようにした後（全体の 3.5.0）: Python のコンパイル、全体の 2-2.、TurtleBot3 の Gazebo で OPTS="--count 3" verify.sh five 3 を 1 回（通信を分けて） | コンパイル OK、2-2. は 74 項目すべて OK。Gazebo は G1 → G2 → G3 で完了。止まるところは、実物の gridmap（同じ部品 position_missing を使う）で確かめた。goals を実物で走らせるのは、まだ |
| 2026-12-27 | 1.12.0 | 候補の本数を「決めるのに足りる回数見えた本数」で数えるようにした後: 1.、1-2.（test_classify.py）、2. の 9 通り、three_goals/verify.sh five 3 8 g:-/-0.69,1.99/1.13,-2.22 none、MentorPi M1 の Gazebo（`POLE_SHAPE=l18`・`SPACING=0.10`）で five 3 8 g:0.26,-1.63/1.98,0.36/-1.60,1.92（通信を分けずに 1 つずつ）。実物の MentorPi M1 で、座標を渡さずに 3 回（黒い L 字の棒、棒の間 0.10 m、0.08 m/s） | test_classify.py は 10 項目すべて合格（直す前のコードでは 3 項目が失敗: 先に G2 と思った目印が G3 と分かった後に本物の G2 を G2 にする・2 本に見えた回数が足りない G1 のログ・`[候補]`）。Gazebo 16 回のうち 14 回は完了。未完了の 2 回（2. の 7 の random 種 1: 200 秒で G1 を見つけられない。MentorPi の種 8: 推定位置が本当の位置から 0.57 m ずれ、審判は G3 を未タッチと判定）は、直す前のコードと直した後のコードで 1 回ずつ流し直し、4 回とも完了した（直した後 36.5・118.2 秒、直す前 157.8・119.9 秒）ため、回ごとに結果が変わるものと判断した。実物: 1 回目は、G2 を正しく G2 と決めたが、棒ではない細い物を G1 とし、その手前の G2 に近寄れず 300 秒で時間切れ。その物をどかした 2 回目は、G1・G3 にタッチし、箱の角に付けて置いた G2 を `[候補]` に「まわりに壁があり、壁の端とした」と書いて飛ばした。G2 を箱から離した 3 回目は、G1 → G2 → G3 にタッチした（ロボットの判断、40.7 秒、1.34 m）。所有者が目で見て、3 つとも棒のそばまで行ったことを確かめた |
| 2026-12-27 | 1.13.0 | カメラで色を確かめる（`--colors`）・繰り上げ・ブザー・台のまわりを通らない・下がる前に後ろを確かめる・見えた点を 3 秒覚える・色の合う候補を見直しに行く を足した後: 1-2.（test_classify.py）、MentorPi M1 の Gazebo（`POLE_SHAPE=l18`・`SPACING=0.10`）で five 3 8（既定の黒）と five 3（`--colors white,white,black`）。実物の MentorPi M1 で、座標を渡さずに `--colors white,white,black`（G1・G2 は黒い L 字の棒に白い紙を巻き、G3 は黒、黒い 1 本のダミーを置いた。0.08 m/s）で 8 回（g〜n）。文書を仕上げた後の回帰（通信を分けずに 1 つずつ）: 2. の 9 通り、three_goals/verify.sh five 3 8 g:-/-0.69,1.99/1.13,-2.22 none、two_goals/verify.sh five 1、MentorPi M1 の Gazebo で five 3 8 g:0.26,-1.63/1.98,0.36/-1.60,1.92（既定の黒）と five 3 8（`--colors white,white,black`）。test_classify.py を PC とロボットで | test_classify.py は PC とロボットで 15 場面すべて合格。回帰: 2. の 9 通りのうち 8 通りは完了。7 の random 種 1 は 200 秒で G1 を見つけられず未完了、流し直して完了（61.4 秒。1.12.0 でも同じ未完了と、流し直して完了があった。ランダムに進むので回ごとに変わる）。three_goals 4 回・two_goals 1 回・MentorPi の黒 3 回はすべて完了。MentorPi の白・白・黒 2 回は未完了（G1 の白を「色が合わない」とし、白い G1 を飛ばした。下の Gazebo の白の問題と同じ。違う物に触れることはなかった）。Gazebo の既定の黒 2 回は完了。Gazebo の白・白・黒 1 回は未完了（G1 の白を白と見なかった。原因は未調査。この後に足した帯を動かすしくみと深さの画像は Gazebo では使っていない）。実物: g〜l は、カメラに写す位置のずれ（その場で回って測り、`focal_scale: 1.06` を足した）、回りながら見た画像、近すぎる棒、白い棒の横の暗い背景（深さの画像で分けた）、箱のそばの G2 を壁の端とした判定（黒以外の色をカメラで確かめれば免除）で、G1 か G2 を飛ばすか時間切れになった。g の後に所有者が、黒いダミーの台と机の脚にぶつかったと報告した（台のまわりを通らない・下がる前に後ろを確かめる・見えた点を覚える、を足した）。m は G1 → G2 → G3 にタッチした（ロボットの判断、46.3 秒、1.66 m。G1 は 52 回のうち 51 回白、G2 は色を 1 回しか見られず本数で判断、G3 は 15 回のうち 14 回黒）。所有者が目で見て、3 つとも棒のそばまで行き、ブザーが鳴ったことを確かめた。置き場所を変えた n も G1 → G2 → G3 にタッチした（47.8 秒、1.94 m）。最初に G1 とした候補（家具のキャスター。保存した画像で確かめた）を「白でない（0/3）」と外して次の候補へ繰り上げた。G2 は 18 回のうち 17 回白、G1・G3 は色を確かめられないまま本数で判断した。所有者が目で見て、3 つとも棒のそばまで行き、ブザーが G1 1 回・G2 2 回・G3 3 回鳴ったことを確かめた |

---

**作成者 / Author**: 5garashi.com設計事務所 / 5garashi.com Design Office
**最終更新 / Last updated**: 2026-12-27 JST
