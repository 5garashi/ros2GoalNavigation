<!--
  File: missions/two_goals/README.en.md
  Description: English edition: rules, specification and usage of the two-goal task (touch G1, then G2)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  Version: 1.2.1
  License: MIT
  SPDX-License-Identifier: MIT
-->

# The two-goal task (two_goals)

[日本語](README.md) | English

Version: 1.2.1 · Changes: [CHANGELOG.md](CHANGELOG.md) · Testing: [TESTING.md](TESTING.md) (Japanese)

The robot knows neither the building layout (positions of walls and pillars) nor the positions of the two goals G1 and G2. It drives while searching, and **the task is complete when it touches G1 and then G2**.

| Known in advance? | Answer |
| :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No. It writes the walls it sees into a map while driving |
| Positions of goals G1 and G2 | No. It looks around the building and searches for the marker poles itself |
| What G1 and G2 look like | Yes (G1 is one thin pole, G2 two thin poles) |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are used only to build the world in Gazebo and to place the goals away from walls; they are not passed to the robot's rule. The goal positions are also chosen by the program, which places markers in Gazebo, but they are not passed to the robot's rule (they are used only by the referee and the display).

This task folder (`missions/two_goals/`) is managed separately from the original software (the original single-goal navigation software). Its version, change log and checks are kept in files inside this folder. Mapping, path planning and searching use parts of the original software (`navigators/explore`, `navigators/gridmap`, `common/`), which are loaded but not changed.

## 1. Rules

| Item | Rule |
| :--- | :--- |
| Goals | Two, G1 and G2, placed at random each time, at least 1.5 m from the start point and from each other |
| G1 marker | A red circle and one thin red pole (3 cm thick) |
| G2 marker | A blue circle and two thin blue poles (20 cm apart, with a randomly chosen orientation) |
| Touch | The robot's centre comes within 0.15 m of the goal centre (inside the circle on the floor) |
| Order | Complete when G1 is touched and then G2. Touching G2 before G1 does not count |
| Judging | The referee ([referee.py](referee.py)) uses the ground-truth positions in Gazebo to decide whether a goal was touched, independently of the robot's own judgement |
| Time | Time-out if not complete within 600 s (simulation time) |

## 2. What the robot knows and does not know

| Item | Known? | Explanation |
| :--- | :--- | :--- |
| Positions of G1 and G2 | Not in advance | It searches for them |
| What G1 and G2 look like | Yes | G1 is "one thin pole"; G2 is "two thin poles standing 20 cm apart" |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | Not in advance; learns it while driving | The same grid map as gridmap |
| Its current position | Estimated by the robot | Dead reckoning, using odometry from `/odom` and IMU data from `/imu` |
| Positions of goals found | Remembered | If it finds G2 before touching G1, it remembers where G2 is. After touching G1 it heads for the remembered G2 without searching again |
| Whether it touched | Determined by the robot | Considers a goal touched when its estimated distance to the goal position it found is less than 0.06 m (aiming inside the referee's 0.15 m) |
| The referee's verdict | No | The referee's result is not told to the robot |

## 3. How it moves

```mermaid
stateDiagram-v2
    state "Search for G1" as F1
    state "Head for G1" as T1
    state "Touch G1 (stop 1 s)" as P1
    state "Search for G2" as F2
    state "Head for G2" as T2
    state "Complete" as Done
    [*] --> F1
    F1 --> T1: found G1
    T1 --> P1: less than 0.06 m from G1
    P1 --> F2: G2 not found yet
    P1 --> T2: G2 remembered
    F2 --> T2: found G2
    T2 --> Done: less than 0.06 m from G2
    Done --> [*]
```

- **Search**: as in [explore](../../navigators/explore/README.en.md), head for the nearest frontier on the map (the border with places not yet seen).
- **Find poles**: as in explore, an object that is thin and stands out in front of both neighbours in the laser scan is a pole.
- **Separate within one scan**: in the same scan, two poles seen side by side 13 to 27 cm apart count as "a two-pole observation", and a pole with no other pole within 35 cm counts as "a one-pole observation". Pole positions from different times are not compared with each other (position-estimate errors would make one pole look like two).
- **Decide it is G2**: two-pole observations at the same place (within 15 cm) 3 times or more, with no wall around.
- **Decide it is G1**: one-pole observations at the same place 5 times or more, with no wall around, and no two-pole observation ever within 35 cm (so that a place where one pole of G2 was hidden and only one was seen is not mistaken for G1).
- **When G2 is found first**: remember its position, and until G1 has been touched, plan paths treating the area within 0.40 m of G2 as impassable (touching it early would not count, so it keeps away).
- **After touching G1**: stop for 1 s, then head for the remembered G2. If none is remembered, search the frontiers again.

## 4. Usage

```powershell
# From PowerShell (restarts the world and RViz2, then runs)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh
```

| Option | Meaning |
| :--- | :--- |
| `--world NAME` | World (a folder name in `worlds/`). Default `five` |
| `--seed NUMBER` | Random seed; the same number gives the same goals |
| `--g1 X Y --g2 X Y` | Set the positions of G1 and G2 in world coordinates (metres); give both |
| `--no-viewer` | Do not open the log window (the log file is still written) |

Before running, run.sh opens the "robot log" window and streams the events into it while the robot runs ([common/log_viewer.ps1](../../common/log_viewer.ps1), since 1.1.0). The log is kept as `logs/DATETIME.log` in the same folder (not in git). The types are `[setup]` (`[配置]`), `[start]` (`[開始]`), `[状態]` (status, every 2 s), `[plan]` (`[計画]`), `[no-path]` (`[道なし]`), `[back-off]` (`[後退]`), `[map]` (`[地図]`), `[found]` (`[発見]`), `[タッチ]` (touch, the robot's judgement), `[referee]` (`[審判]`), `[timeout]` (`[時間切れ]`), `[result]` (`[結果]`) and `[end]` (`[終了]`). The line format and how to view an earlier log in the window are in "Log" in the top-level README.

Example of the screen output (from 1.0.1; since 1.1.0 event lines are in the log format with `[type]`). This example shows the Japanese output of 1.0.1:

```text
世界: five  G1（赤い棒 1 本）: (1.00, 1.91)  G2（青い棒 2 本）: (2.22, -0.44)  (seed 1)
  経過   10.1 秒  G1を探す  (ロボットは知らない) 本当の G1 まで 4.10 m・G2 まで 3.20 m  計画 25 回
    12.3 秒  G2（棒 2 本）を見つけました: …。位置を覚えておきます（G1 の前には近づかない）
    30.5 秒  G1（棒 1 本）を見つけました: …
    40.2 秒  G1 にタッチしたと判断しました。覚えておいた G2 へ向かいます
  審判: G1 にタッチ (40.1 秒、本当の位置 (…))
  審判: G2 にタッチ (58.0 秒、本当の位置 (…))。完了
  結果（審判）: 完了
```

(World and goal positions; "searching for G1", distances to the true G1 and G2 (unknown to the robot); "found G2 (two poles), remembering its position (not approaching before G1)"; "found G1 (one pole)"; "judged that it touched G1, heading for the remembered G2"; referee: "touched G1", "touched G2, complete"; "result (referee): complete".)

RViz2 shows the map the robot built, the planned path, and circles for G1 (red) and G2 (blue). The circles are for the people watching; the robot does not use them.

## 5. Problems encountered during development

| What happened | Cause | Remedy |
| :--- | :--- | :--- |
| It confused G1 and G2 and touched G2 first (test seed 2) | Pole candidates seen at different times were merged if within 10 cm. One pole's position shifted by about 13 cm between sightings, so it split into two candidates and looked like "two poles (G2)" | Count a G2 observation only when two poles are seen side by side at the same time, within one scan |
| It repeated "turn → back up" every 30 s and could not move for minutes (two_goals 1.0.0, on a user's screen) | The map was updated with the robot's latest pose at processing time instead of its pose when the laser scan was acquired. A scan is used up to about 0.2 s after it was measured, and a turning robot's heading changes by 6 to 12° in that time. The walls were written several times, fanned out, and there was no path anywhere | Keep a history of the robot's poses and use its pose at the scan timestamp (`pose_at`) for both mapping and pole detection. Also, if it has not moved 0.5 m in 45 s, clear the map and look again |

## 6. Files

| File | Purpose |
| :--- | :--- |
| [navigator.py](navigator.py) | The robot rule, the log and the entry point (choosing goals, placing markers, running the referee, writing the result) |
| [referee.py](referee.py) | The referee. Judges touches with the true positions in Gazebo (gz-transport `/world/default/dynamic_pose/info`) |
| [markers.py](markers.py) | Places and removes the G1 (one red pole) and G2 (two blue poles) markers in Gazebo |
| [run.sh](run.sh) | Restarts the world and RViz2, opens the log window and runs (one command) |
| [verify.sh](verify.sh) | Runs with fixed seeds one after another and checks the referee's verdicts |
| [TESTING.md](TESTING.md), [CHANGELOG.md](CHANGELOG.md), `VERSION` | Testing, change log, and this task's version |

## 7. Reused components (from the original software)

| Part | How it is used |
| :--- | :--- |
| `ExploreNavigator` in `navigators/explore/navigator.py` | Inherited. Its pole recognition (`detect_pole`) and frontier choice (`pick_frontier`) are used as they are |
| `navigators/gridmap/navigator.py` | Used through explore: map, A* path planning, path following |
| `common/nav_base.py`, `common/world_spec.py` | Position estimation, velocity commands, loading the world parameters (building layout and start point), choosing goals |

When these parts change, also run this task's [verify.sh](verify.sh) to check that nothing is broken.

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-16 JST
