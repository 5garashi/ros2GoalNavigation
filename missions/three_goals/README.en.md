<!--
  File: missions/three_goals/README.en.md
  Description: English edition: rules, specification, usage and log of the three-goal task (touch the placed goals in the order G1 → G2 → G3)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  Version: 1.4.0
  License: MIT
  SPDX-License-Identifier: MIT
-->

# The three-goal task (three_goals)

[日本語](README.md) | English

Version: 1.4.0 · Changes: [CHANGELOG.md](CHANGELOG.md) · Testing: [TESTING.md](TESTING.md) (Japanese) · Diagrams: [ALGORITHM.md](ALGORITHM.md) (Japanese)

There are up to three goals, G1, G2 and G3, and **some may not be placed**. The robot knows neither the building layout (positions of walls and pillars), nor which goals exist, nor where they are. It drives while searching, and **the task is complete when it has touched the placed goals in the order G1 → G2 → G3**. A goal not found after checking the whole area is skipped. If there are no goals at all, it stops after checking the whole area.

| Known in advance? | Answer |
| :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No. It writes the walls it sees into a map while driving |
| Which goals (G1, G2, G3) are placed | No. It checks the whole area and judges a goal "absent" if it is not found |
| Goal positions | No. It looks around the building and searches for the marker poles itself |
| What the goals look like | Yes (one thin pole is G1, two are G2, three are G3) |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are used only to build the world in Gazebo and to place the goals away from walls; they are not passed to the robot's rule. The goal positions are also chosen by the program, which places markers in Gazebo, but they are not passed to the robot's rule (they are used only by the referee and the display).

This task folder (`missions/three_goals/`) is a separate task based on [the two-goal task](../two_goals/README.en.md) (two_goals), with its version, change log and checks managed inside this folder. two_goals is kept as it is. Mapping, path planning and searching use parts of the original software (`navigators/explore`, `navigators/gridmap`, `common/`), which are loaded but not changed.

## 1. Rules

| Item | Rule |
| :--- | :--- |
| Goals | G1, G2 and G3. When placed at random, each is placed with a 70% chance (it may be left out). Placed goals are at least 1.5 m from the start point and from each other |
| G1 marker | A red circle and one thin red pole (3 cm thick) |
| G2 marker | A blue circle and two thin blue poles (20 cm apart; `--spacing` changes this to 10–25 cm; randomly chosen orientation) |
| G3 marker | A yellow circle and three thin yellow poles (at the corners of an equilateral triangle with 20 cm sides, the same as the G2 spacing; randomly chosen orientation) |
| Touch | The robot's centre comes within 0.15 m of the goal centre (inside the circle on the floor) |
| Order | Touch the placed goals in the order G1 → G2 → G3, skipping goals not placed. Touching out of turn does not count |
| Complete | All placed goals have been touched in order. If no goals are placed, the task is complete when the robot judges that there are none and stops |
| Judging | The referee ([referee.py](referee.py)) uses the ground-truth positions in Gazebo to decide whether a goal was touched, independently of the robot's own judgement |
| Time | Time-out if not finished within 900 s (simulation time) |

## 2. What the robot knows and does not know

| Item | Known? | Explanation |
| :--- | :--- | :--- |
| Which goals are placed | Not in advance | It checks the whole area and judges a goal "absent" if it is not found |
| Goal positions | Not in advance | It searches for them |
| What the goals look like | Yes | One thin pole is G1, two are G2, three are G3 |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | Not in advance; learns it while driving | The same grid map as gridmap |
| Its current position | Estimated by the robot | Dead reckoning, using odometry from `/odom` and IMU data from `/imu` |
| Positions of goals found | Remembered | A goal found before its turn is remembered, and when its turn comes the robot heads there without searching again |
| Whether it touched | Determined by the robot | Considers a goal touched when its estimated distance to the goal position it found is less than 0.06 m (aiming inside the referee's 0.15 m) |
| The referee's verdict | No | The referee's result is not told to the robot |

## 3. How it moves

```mermaid
stateDiagram-v2
    state "Select the current goal, Gk" as Turn
    state "Search for Gk (head for frontiers)" as Search
    state "Head for Gk" as Go
    state "Touch Gk (stop 1 s)" as Touch
    state "Whole area checked" as All
    state "Skip Gk (missing)" as Skip
    state "Complete" as Done
    state "Stop (no goals)" as None
    [*] --> Turn
    Turn --> Go: 1. Gk already found
    Turn --> Search: 2. not found yet
    Search --> Go: 3. found Gk
    Search --> All: 4. no frontiers
    All --> Skip: 5. Gk is absent
    Go --> Touch: 6. less than 0.06 m from Gk
    Touch --> Turn: 7. next number
    Skip --> Turn: 8. next number
    Turn --> Done: 9. finished up to G3 (at least one touch)
    Turn --> None: 10. finished up to G3 (no touches)
    Done --> [*]
    None --> [*]
```

| Number | When it moves on |
| :--- | :--- |
| 1, 2 | Whether the current goal, Gk (G1 at first), has already been found |
| 3 | Gk was found while searching. If a goal with another number is found, its position is remembered and the search continues |
| 4 | There is no frontier (border with unexplored places) to go to, and none appears while the robot stops and waits for 2 s. If there are frontiers that were given up without being reached, it rechecks them once on the spot first (if none of them is a frontier any more, it does not wait again). Places not yet seen by the laser from within 3.0 m (seen only from farther away) also count as unexplored (1.3.0) |
| 5 | The whole area has been checked and Gk is not there. "Missing" is written to the log. Once the whole area has been checked, the next goal is skipped at once if it has not been found either |
| 6, 7 | It judged that it touched Gk. "Touch" is written to the log, and after stopping for 1 s it goes on to the next number |
| 9, 10 | Finished up to the turn of G3. With at least one touch it is complete; with none it stops as "there are no goals" |

- **Search**: as in [explore](../../navigators/explore/README.en.md), head for the nearest frontier on the map (the border with places not yet seen).
- **Find poles**: consecutive laser beams with no abrupt change in range are grouped into single objects, and objects lying close together with only background between them are grouped into one marker candidate. If the beams outside the candidate reach at least 30 cm farther and the candidate is no wider than a marker, it is split inside at jumps in distance (4 cm), and each piece that fits in 9 cm width and 3 cm depth is a pole. This also counts markers whose poles are close together, with the pole behind visible between the front poles (poles 10 cm apart) (1.1.0).
- **Count the poles**: within one scan, poles separated by no more than 1.35 × the pole spacing (27 cm for 20 cm) are grouped into one marker, and the number of poles is counted. Groups where the gap between poles is not 0.65–1.35 × the spacing, or where another pole is within 35 cm, are not counted because they do not have the marker's shape.
- **Merge sightings of the same marker**: markers seen in different scans are the same candidate if their centres are within 20 cm. For each candidate, the robot records the largest number of poles seen in a single scan, and its position is the average centre of the sightings with that largest number.
- **Decide it is a goal**: when the largest number has been seen 5 times for one pole, or 3 times or more for two or three poles, and there are almost no wall cells in the ring 20–30 cm from the centre (it is not a wall end), it is decided to be G1, G2 or G3.
- **Revise**: overlapping poles can make it count too few poles (for example, one pole of G3 may be hidden so that it looks like two poles). If it later sees more poles, it corrects the goal number assigned to the marker ("見直し", revise, in the log). If it had already touched the corrected marker, that touch is cancelled, and the search order goes back to that goal so it is searched for again ("取り消し", cancel, in the log). A candidate seen within 0.5 m of a marker with more poles, and having fewer poles itself, is taken as that marker seen with fewer poles because one is hidden, and is not used; any goal number previously assigned to it is cleared, and that goal is searched for again (1.3.0). A marker counted as having more poles than the goal has is not touched (1.3.0).
- **Check before touching**: for G1 and G2 it touches only after seeing the marker from within 1.0 m and from directions at least 30° apart. If the viewing directions are not yet far enough apart, it moves along an arc around the marker by 45° at 0.45 m from it and looks again ("確認", check, in the log). In 1.0.3, the pole behind could be missed at close range and this alone sometimes did not prevent confusion; in the tests after the pole detection was changed in 1.1.0, no confusion has occurred.
For the details in diagrams, open [ALGORITHM.md](ALGORITHM.md) (Japanese).

- **Goals to be visited later**: their positions are remembered, and until their turn comes, paths are planned treating the area within 0.40 m of them as impassable (touching early would not count, so the robot keeps away).

## 4. Usage

```powershell
# From PowerShell (restarts the world and RViz2, then runs)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh
```

| Option | Meaning |
| :--- | :--- |
| `--world NAME` | World (a folder name in `worlds/`). Default `five` |
| `--seed NUMBER` | Random seed; the same number gives the same placement (including which goals are placed) |
| `--g1 X Y`, `--g2 X Y`, `--g3 X Y` | Place the goal here (world coordinates, m). If any is given, the goals not given are not placed |
| `--none` | Place no goals at all |
| `--no-viewer` | Do not open the log window |
| `--spacing LENGTH` | Spacing of the poles of G2 and G3 (centre to centre, m), 0.10–0.25, default 0.20 |

Example: `run.sh --g2 -0.69 1.99 --g3 1.13 -2.22` places G2 and G3 but not G1.

On start-up, besides Gazebo and RViz2, a **log window** opens (a Windows PowerShell window titled "ロボットのログ", robot log). The log events appear there as they happen (section 5).

RViz2 shows the map the robot built, the planned path, circles for the placed goals (G1 red, G2 blue, G3 yellow) and the goal positions the robot found (spheres of the same colours). The circles are for the people watching; the robot does not use them.

## 5. Log

Each run creates two files in `logs/` in this folder (not in git), named after the start date and time (for example `20261215-034012_seed3.log`).

| File | Contents |
| :--- | :--- |
| `DATETIME.log` | One event per line. The same lines also appear on the screen |
| `DATETIME.csv` | Every second: the stage, the position and heading the robot estimated, the true position (from the referee) and the point it is aiming at |

Each `.log` line is "time, elapsed seconds (simulation time), [type] message". The messages are in English by default, and in Japanese with `--lang ja`.

### Watching while it runs (the log window)

Before running, run.sh opens a window called "ロボットのログ" (robot log) on the Windows side and shows the lines written to the `.log` as they appear ([common/log_viewer.ps1](../../common/log_viewer.ps1), shared with the other rules since 1.1.1).

- Each type has its own colour (`[found]` green, `[touch]` cyan, `[referee]` magenta, `[missing]`, `[recheck]` and `[cancel]` yellow, `[check]` the default colour, `[warning]` and `[stop]` red, `[status]` dark grey). The `[type]` at the start of the line also tells you.
- At the end it shows "Enter を押すと、この窓を閉じます" (press Enter to close this window). Closing the window does not stop the robot.
- To open just the window by hand (PowerShell): `powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path <log file>`. `-NoStatus` hides the `[status]` lines written every 2 seconds.
- The tests (verify.sh) also open it, and it closes 15 seconds after the end.

| Type | Written when |
| :--- | :--- |
| `[setup]` (`[配置]`) | At the start: the world, and which goals were placed where (the coordinates are not passed to the robot's rule) |
| `[start]` (`[開始]`) | The robot started moving |
| `[goal]` (`[目標]`) | What it aims for next changed ("searching for G2", "heading for G2: found position …") |
| `[found]` (`[発見]`) | A goal was found: number, position, how many poles and how many sightings, whether its turn has come |
| `[recheck]` (`[見直し]`) | The number of a found goal was corrected (for example, the marker thought to be G2 was G3) |
| `[cancel]` (`[取り消し]`) | The touch on a marker whose number was corrected is cancelled, and that goal is searched for again |
| `[check]` (`[確認]`) | Before touching, it moved sideways and checked the number of poles from another direction |
| `[explore]` (`[探索]`) | No frontiers left, rechecking frontiers given up earlier, the whole area checked |
| `[missing]` (`[欠落]`) | The current goal was not found after checking the whole area; that goal is skipped |
| `[touch]` (`[タッチ]`) | The robot judged that it touched a goal: its own estimated position and the goal's estimated position |
| `[referee]` (`[審判]`) | The referee judged a touch with the true positions (a touch out of turn is "not counted") |
| `[map]` (`[地図]`) | The map was cleared and rebuilt (when it moved less than 0.5 m in 45 s) |
| `[status]` (`[状態]`) | Every 2 s: stage, estimated position, goals found, distances to the true goals (unknown to the robot) |
| `[done]` (`[完了]`), `[stop]` (`[停止]`) | The robot finished (touched them all, no goals at all, time-out, interrupted) |
| `[result]` (`[結果]`) | The summary afterwards: time, distance, and for each goal the true position, the position found, the robot's judgement and the referee's verdict; the referee's result |

Reading without the `[status]` (`[状態]`) lines shows just the events.

```bash
grep -Ev '\[(status|状態)\]' /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/logs/DATETIME.log
```

## 6. Files

| File | Purpose |
| :--- | :--- |
| [ALGORITHM.md](ALGORITHM.md) | Algorithm diagrams, in Japanese (state transitions, sequence diagram, flowchart, grouping poles, deciding and revising numbers, judging the whole area checked, log, class diagram, main values, actual runs) |
| [navigator.py](navigator.py) | The robot rule, the log and the entry point (choosing goals, placing markers, running the referee, writing the result) |
| [referee.py](referee.py) | The referee. Judges touches on the placed goals, in order, with the true positions in Gazebo (gz-transport `/world/default/dynamic_pose/info`) |
| [markers.py](markers.py) | Places and removes the G1 (one red pole), G2 (two blue poles) and G3 (three yellow poles) markers in Gazebo |
| [run.sh](run.sh) | Restarts the world and RViz2, opens the log window and runs (one command) |
| [verify.sh](verify.sh) | Runs with fixed seeds or placements one after another and checks the referee's verdicts |
| `logs/` | Records of runs (not in git) |
| [TESTING.md](TESTING.md), [CHANGELOG.md](CHANGELOG.md), `VERSION` | Testing, change log, and this task's version |

## 7. Reused components (from the original software)

| Part | How it is used |
| :--- | :--- |
| `ExploreNavigator` in `navigators/explore/navigator.py` | Inherited. Its pole recognition (`detect_pole`) and frontier choice (`pick_frontier`) are used as they are |
| `navigators/gridmap/navigator.py` | Used through explore: map, A* path planning, path following, and the rule for clearing and rebuilding the map |
| `common/nav_base.py`, `common/world_spec.py` | Position estimation, velocity commands, loading the world parameters (building layout and start point), choosing goals |

When these parts change, also run this task's [verify.sh](verify.sh) to check that nothing is broken.

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-16 JST
