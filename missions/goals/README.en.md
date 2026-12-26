<!--
  File: missions/goals/README.en.md
  Description: English edition: rules, specification and usage of the combined goal task (choose the number of goals, how they are placed, whether coordinates are passed, and how to move)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  Version: 1.10.0
  License: MIT
  SPDX-License-Identifier: MIT
-->

# The combined goal task (goals)

[日本語](README.md) | English

Version: 1.10.0 · Changes: [CHANGELOG.md](CHANGELOG.md) · Testing: [TESTING.md](TESTING.md) (Japanese) · Diagrams: [ALGORITHM.md](ALGORITHM.md) (Japanese)

This program combines single-goal navigation (gridmap and explore in navigators/) with multi-goal navigation, in which the robot touches several goals in order ([two_goals](../two_goals/README.en.md), [three_goals](../three_goals/README.en.md)). It is built on three_goals. These four things are chosen with parameters:

| What to choose | Parameter |
| :--- | :--- |
| Number of goals | `--count 1` to `3` |
| Whether goals are always placed | `--all-present` |
| Whether the goal coordinates are passed to the robot's rule | `--known` |
| How the robot moves (whether it builds a map) | `--nav gridmap`, `--nav reactive` |

You can also surround goals with fences (`--fence`), leave out the poles (`--no-pole`), and choose how the robot wanders when searching without a map (`--wander`) and when it gives up (`--give-up`).

Since repository 3.0.0, the programs of two_goals and three_goals have been merged into this folder. The run.sh and verify.sh of two_goals and three_goals only run the ones in this folder with the options in the table below (the task descriptions remain in their READMEs). navigators/ is kept as it is. This folder loads and uses the components in `navigators/explore`, `navigators/gridmap`, `navigators/reactive` and `common/`, without changing those files.

## 1. How it maps to the earlier tasks

| Earlier task | Options in this folder |
| :--- | :--- |
| three_goals (three_goals/run.sh) | (no options; `--count 3` is the default) |
| two_goals (two_goals/run.sh) | `--count 2 --all-present --time-limit 600` |
| explore (search for one goal) | `--count 1 --all-present` |
| gridmap (head for the goal with its coordinates passed) | `--count 1 --all-present --known` |
| reactive (head for the goal with its coordinates passed, without a map) | `--count 1 --all-present --known --nav reactive` |

There is one difference. Here, in every mode, the robot considers a goal reached when its estimated distance is less than 0.06 m, and the referee counts a touch when the true distance is 0.15 m or less (gridmap, explore and reactive in navigators/ use under 0.12 m).

## 2. Rules

| Item | Rule |
| :--- | :--- |
| Goals | G1 to GN (N is `--count`). When placed at random, each is placed with a 70% chance (always with `--all-present`). Placed goals are at least 1.5 m from the start point and from each other |
| G1 marker | A red circle and one thin red pole (3 cm thick) |
| G2 marker | A blue circle and two thin blue poles (20 cm apart; `--spacing` changes this to 10–25 cm; randomly chosen orientation) |
| G3 marker | A yellow circle and three thin yellow poles (at the corners of an equilateral triangle with 20 cm sides; randomly chosen orientation) |
| `--no-pole` | No poles, only the circle on the floor. The laser cannot see the floor, so the robot judges only by the coordinates it was given (use with `--known`) |
| Fence (`--fence`) | A closed fence 0.35 m high around the goal (radius 0.29 m, 3 cm thick). It cannot be passed. It is higher than the laser (0.171 m above the floor), so the robot cannot see the pole inside |
| Touch | The robot's centre comes within 0.15 m of the goal centre (inside the circle on the floor) |
| Order | Touch the reachable goals (placed and not fenced) in the order G1 → G2 → G3. Touching out of turn does not count |
| Complete | All reachable goals have been touched in order and the robot has judged that it is finished. If its judgement on a skipped goal (table below) does not match the true placement, it is not complete |
| Judging | The referee ([referee.py](referee.py)) uses the ground-truth positions in Gazebo to decide whether a goal was touched, independently of the robot's own judgement |
| Time | Time-out if not finished within 900 s for gridmap, or "number of goals × `--give-up` + 300" s for reactive (simulation time). Change with `--time-limit` |

Whether the robot was right to skip a goal is decided as follows.

| True placement | Correct judgement |
| :--- | :--- |
| Not placed | Absent (`[missing]`) |
| Fenced | Either absent (`[missing]`) or unreachable (`[unreachable]`). Without the coordinates, the pole inside the fence cannot be seen, so the judgement is "absent" |
| Placed and not fenced | Must not be skipped (it must be touched) |

## 3. What is passed to the robot's rule

| Known in advance? | Without `--known` | With `--known` |
| :--- | :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No | No |
| Which goals are placed | No. It searches and judges a goal "absent" if not found | Yes (only the coordinates of placed goals are passed; a goal without coordinates is not placed) |
| Goal positions | No. It searches for them | Yes (the coordinates of placed goals are passed) |
| What the goals look like | Yes (one pole is G1, two are G2, three are G3) | Same |
| Whether there are fences | No | No |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are not passed to the robot's rule.

### With `--known`: poles or coordinates?

1. If the right number of poles for that goal is seen 5 times (3 times for G2 and G3) near the given coordinates (within 0.30 m), the robot uses the position of the poles it saw, and writes `[pole]` (`[棒]`) to the log.
2. If not, it uses the given coordinates as they are (always so with `--no-pole`).
3. When the robot's estimated position comes to less than 0.06 m from the position used, it judges that the goal has been touched (on a real robot, when it comes to less than "robot radius + 0.12 m" from the goal centre; see the real-robot notes below). `[touch]` in the log says whether it judged "by the pole position" or "by the given coordinates".

Why it uses the poles: when heading for a pole it can see, both the pole position and the robot position are expressed in coordinates with the same dead-reckoning drift, so the drift cancels out. When it heads only for coordinates it has been given, only the robot position drifts, so the longer it drives, the farther it ends up from the true position. For the drift to cancel out, the pole position has to come from observations that include the current drift. So newer observations of a pole count for more (the first 10 observations are averaged; after that, each new observation is blended in with a weight of 1/10; since 1.7.0). Even for a pole seen many times earlier, looking at it again up close makes its estimated position follow the drift.

## 4. How it moves

| | `--nav gridmap` (default) | `--nav reactive` |
| :--- | :--- | :--- |
| Map | Built (remembers the walls it sees in a grid map) | Not built (navigates using only the latest laser scan) |
| Heading for a goal | Plans a path with A* | Tries unobstructed directions in order of increasing angle from the direction to the goal (as reactive) |
| Searching (without `--known`) | Visits every frontier on the map, nearest first (as explore) | Wanders. `--wander random`: drives straight and, when a wall comes close or after 6–14 s, turns to a randomly chosen free direction (the way many robot vacuums move). `--wander wall`: drives straight until it finds a wall, then follows it keeping 0.35 m from the wall on its left (the maze method of keeping your left hand on the wall) |
| Judging "absent" | Not found after checking the whole area | Not found after searching for `--give-up` seconds (default 300) |
| Judging "unreachable" | For a goal whose position is known, there is no path for 10 s even treating unseen places as passable, and after rebuilding the map there is again no path for 10 s | It cannot touch a goal whose position is known within `--give-up` seconds |
| Confirming pole recognition | Checks on the map that there is no wall around. For G1 and G2, touches the goal only after observing its marker from directions at least 30° apart | No map, so for every goal it touches only after seeing from directions at least 30° apart (to avoid confusing a wall end with a pole) |
| Goals to be visited later | Makes the area within 0.40 m impassable | Avoids them by placing invisible points within 0.40 m |

The `--give-up` time is counted from when that goal's turn comes.

## 5. Usage

```powershell
# From PowerShell (restarts the world and RViz2, then runs)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known --fence 2
```

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `--count N` | Number of goals (1–3) | 3 |
| `--all-present` | Always place every goal | Each placed with a 70% chance |
| `--known` | Pass the coordinates of the placed goals to the robot's rule | Not passed |
| `--no-pole` | No poles, only the circle on the floor (use with `--known`) | Poles placed |
| `--nav gridmap`, `--nav reactive` | How it moves | gridmap |
| `--wander random`, `--wander wall` | How reactive wanders when searching | random |
| `--give-up SECONDS` | With reactive, the time limit for one goal; after it, the goal is treated as absent or unreachable | 300 |
| `--fence NUMBERS` | Goals to fence (for example `2`, `1,3`). Goals not placed are not fenced | None |
| `--seed NUMBER` | Random seed; the same number gives the same placement | A different placement each time |
| `--g1 X Y`, `--g2 X Y`, `--g3 X Y` | Place that goal here (world coordinates, m). If any is given, only the given goals are placed | Random |
| `--none` | Place no goals at all | |
| `--spacing METRES` | Distance between the poles of G2 and G3, in metres (0.10–0.25) | 0.20 |
| `--marker-reach M` | On a real robot, the upper limit of the distance from the goal centre to the edge of the marker base [m] (0 to 0.30). The robot stops at "robot radius + this + 0.03 m" and counts that as a touch. Not used in Gazebo (1.10.0) | 0.095 |
| `--world NAME` | World | `five` |
| `--time-limit SECONDS` | Time-out | 900 for gridmap; the formula above for reactive |
| `--speed SPEED` | Forward speed limit [m/s] (0.05 up to the profile's `speed_limit`, 0.40 for burger and MentorPi M1 in Gazebo; on a real robot, up to the profile's `max_speed`). `--speed max` uses that upper limit. Below 0.20 m/s, timeouts such as the unreachable-frontier timeout are stretched in proportion. The environment variable `ROBOT_SPEED` does the same | `max_speed` in the robot profile (burger 0.20, MentorPi M1 0.15) |
| `--no-viewer` | Do not open the log window | Opens |
| `--robot NAME` | The robot placed in Gazebo: `turtlebot3_burger` or `mentorpi_m1_sim` (Hiwonder MentorPi M1, [robots/mentorpi_m1](../../robots/mentorpi_m1/README.en.md)) | `turtlebot3_burger` |
| Environment variable `POLE_SHAPE` | Shape of the poles in Gazebo (for tests): `round` is a cylinder 3 cm in diameter; `l18`, `l25` and `l30` are L-shaped poles with 18, 25 or 30 mm legs, 2 mm thick (each pole is given a random orientation, which is reproduced when the same layout is used). The real markers (goalMarker) use `l18`. With legs of 25 mm or more, there are oblique viewing directions in which the depth of a single pole exceeds the 3 cm limit (1.9.0; `l18` from 1.9.1) | `round` |

On a real robot, run navigator.py directly instead of run.sh ("3. Real-robot mode" in [robots/README.en.md](../../robots/README.en.md)).

```bash
python3 missions/goals/navigator.py --robot mentorpi_m1 --world room --count 1 --all-present --known
```

- The Gazebo markers, fences and referee are not used. The goal positions appear in `[setup]` (`[配置]`) in the log as "○ m forward and ○ m left of the start point"; a person places the poles (and fences) and then presses Enter (`--no-wait` skips the wait).
- The real poles and base are solid, so the robot does not drive to the goal centre. It stops when its distance from the centre becomes less than "robot radius + the upper limit of the distance from the goal centre to the edge of the marker base, 0.095 m, + 0.03 m" (0.26 m for the MentorPi M1), and counts that as a touch (1.8.0; the limit was raised from 0.09 m to 0.095 m in 1.9.2). Keep every edge of the marker base within 95 mm of the goal centre (for G2 in goalMarker 0.2.0, the midpoint of the two poles is off the centre of the base, and the farthest edge is 92.9 mm away). For other bases, change it with `--marker-reach` (1.10.0). The distance is shown in `[setup]` in the log.
- The result is reported as "結果（ロボットの判断）" (result, the robot's own judgement). A person checks whether it really touched.
- On a real robot, use the options in the table above, with these differences: choose the robot with `--robot`, `--world` is required, and `--no-wait` is also available (`--no-viewer` belongs to run.sh and is not used). Set `--spacing` to match the spacing of the G2 and G3 poles you place.

Examples:

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 1 --all-present --known                       # the same task as gridmap
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known --no-pole             # no poles, coordinates only
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --fence 2                     # fence G2 (coordinates not passed)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 1 --all-present --nav reactive --wander wall  # no map, search along the walls
```

## 6. Log

The log is kept as `logs/DATETIME.log` and the position every second as `logs/DATETIME.csv` (not in git). While running, the log is streamed to the log window ([common/log_viewer.ps1](../../common/log_viewer.ps1)). These types are added to those of three_goals:

| Type | Written when |
| :--- | :--- |
| `[pole]` (`[棒]`) | With `--known`, poles for that goal were seen near the given coordinates, and their position is used |
| `[unreachable]` (`[到達不能]`) | It judged that it cannot reach a goal whose position is known (gridmap: no path; reactive: the `--give-up` time passed). With gridmap it is also written when the map is rebuilt |
| `[wander]` (`[歩き回り]`) | With reactive, it changed direction while searching (written to the file only) |
| `[stuck]` (`[行き詰まり]`) | With reactive, it could not get closer to its target point for 20 s, backed up a little and turned |

`[setup]` (`[配置]`) also records what was passed to the robot's rule (whether coordinates were passed), how it moves, and which goals have fences.

## 7. Files

| File | Contents |
| :--- | :--- |
| [ALGORITHM.md](ALGORITHM.md) | Diagrams of the default behaviour (`--nav gridmap`, no coordinates passed), in Japanese (moved from three_goals) |
| [navigator.py](navigator.py) | The robot rule (three_goals 1.4.0's navigator.py plus the options, and the behaviour for passed coordinates, fences and running without a map) |
| [markers.py](markers.py) | Places and removes goal markers and fences in Gazebo |
| [referee.py](referee.py) | The referee. A fenced goal is treated as one that need not be touched |
| [run.sh](run.sh) | Restarts the world and RViz2 and runs with one command |
| [verify.sh](verify.sh) | Runs listed seeds or placements one after another and checks the referee's verdicts ([TESTING.md](TESTING.md), Japanese) |

## 8. Reused components (from the original software)

| Part | How it is used |
| :--- | :--- |
| `navigators/explore` (and `navigators/gridmap`, which it builds on) | Map, A*, frontier search. The navigator class inherits the explore class |
| `navigators/reactive` | Choosing free directions when heading for a goal without a map (`free_length` and the speed values) |
| `common/nav_base.py`, `common/world_spec.py` | Position estimation, velocity commands, loading the world parameters (building layout and start point), choosing goals |
| `common/log_viewer.sh`, `common/log_viewer.ps1` | The log window |

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-17 JST
