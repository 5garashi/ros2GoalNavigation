<!--
  File: navigators/explore/README.en.md
  Description: English edition: specification of the robot rule explore (searches without prior knowledge of the building layout or the goal position)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# Rule: explore (searches without prior knowledge of the building layout or the goal position)

[日本語](README.md) | English

[navigator.py](navigator.py) is not given the goal coordinates, and it does not know the building layout (the positions of walls and pillars) either. While visiting places it has not yet seen, it recognises the goal marker pole (3 cm thick) with the laser and heads for it once found. The robot also decides by itself when it has arrived, and stops.

| Known in advance? | Answer |
| :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No. It writes the walls it sees into a map while driving |
| Goal position | No. It looks around the building and searches for the marker pole itself |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are not passed to the robot's rule.

Diagrams (state transitions, sequence diagram, flowchart, class diagram) are in [ALGORITHM.md](ALGORITHM.md) (Japanese).

Map building and path following are taken unchanged from [gridmap](../gridmap/README.en.md) (it inherits the gridmap class).

## What the robot knows and does not know

| Item | Known? | Explanation |
| :--- | :--- | :--- |
| Goal position | No | The robot searches for the goal on its own. The program picks the goal and places a marker in Gazebo, but does not pass the coordinates to the robot's rule (they are used only for the progress display and for judging tests) |
| What the goal looks like | Yes | It knows only that the goal is marked by a single thin upright pole |
| Start point | Yes | Read from `spawn` in the world's `world.yaml` file |
| Its current position | Estimated by the robot | Dead reckoning, using the distance travelled from `/odom` and the heading from `/imu`, as gridmap does |
| Shapes and positions of the building and pillars | Not at first; learns them while driving | The same grid map as gridmap |
| Whether it has arrived | Determined by the robot | Stops when it is less than 0.12 m from the position of the pole it found |

## How it moves

Every 0.1 s (simulation time) it repeats:

1. **Update the map**: as in gridmap. Until a pole is confirmed, the pole is also recorded on the map as an obstacle.
2. **Look for a pole**: group consecutive /scan beams whose adjacent range readings differ by no more than 6 cm. A group that meets all of the following is a pole candidate:
   - 4 beams or fewer, with an apparent width of 9 cm or less (the pole is 3 cm; ends of pillars and inner walls are 30 cm)
   - The beams on both sides reach at least 30 cm farther (a pole stands out from the background; a wall end connects to a wall on one side)
   - At a distance of 0.15 to 3.0 m
3. **Confirm the pole**: if it is seen 3 times at the same place (within 20 cm) and there are almost no wall cells within 25 cm of it in the map, it is the pole. After that, points within 20 cm of the pole are erased from the map and no longer treated as an obstacle. Each sighting refines the estimate of the pole position.
4. **Choose where to go**: to the pole if confirmed. If not yet, to the nearest "frontier" on the map (free cells adjacent to cells not yet seen), the one with the shortest path from the robot through the grid. Small frontiers (such as pillar shadows) are ignored. The choice is renewed every second; frontiers not reached within 20 s or without a path are given up. When there are no frontiers left, it turns on the spot to look around.
5. **Drive**: as in gridmap, plan a path with A* and follow it.
6. **Stop**: when less than 0.12 m from the pole, it stops by itself. If the robot has not found the goal pole within 300 s, it gives up and stops.

The main values can be changed with the constants at the top of navigator.py (`POLE_MAX_WIDTH`, `POLE_GAP`, `POLE_CONFIRM`, `FRONTIER_MIN` and so on).

## Progress display

This example shows the Japanese output of 1.0.1:

```text
世界: five  ゴール: x -0.55 m, y -0.50 m
  経過    2.0 秒  (ロボットは知らない) 本当のゴールまで  2.04 m  探しています (候補 0、最多 0 回)  計画 4 回
  ゴールの棒を見つけました: 世界の座標で (-0.55, -0.49)、経過 31.2 秒
  経過   34.0 秒  (ロボットは知らない) 本当のゴールまで  1.10 m  ゴールを見つけた (31.2 秒)。向かっています  計画 70 回
```

(Elapsed time; "(the robot does not know this) distance to the true goal"; "searching (candidates, most sightings)"; number of plans; "found the goal pole at (−0.55, −0.49) in world coordinates"; "found the goal, heading for it".)

"Distance to the true goal" is for the people watching. The robot's rule does not use this value.

## Usage

```bash
# From PowerShell (everything from starting the world)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore

# Inside Ubuntu, after starting a world and stopping teleop_keyboard
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/explore/navigator.py
```

`--seed`, `--goal`, `--world` and `--time-limit` are the same as in the other rules (`--goal` is where the marker is placed; its coordinates are not passed to the robot's rule).

## Problems encountered during development

| What happened | Cause | Remedy |
| :--- | :--- | :--- |
| After finding the pole, it stopped 0.22 m short of the goal for more than 2 minutes (five, seed 3) | The estimated pole position was 7 cm off, and pole points more than 10 cm from the estimate were written into the map as walls. The inflated walls surrounded the goal and there was no path | Points within 20 cm of the pole (`MARKER_R`) are not made walls. Each sighting refines the pole position estimate, and pole points written into the map are erased |
| It repeated "turn → back up" every 30 s and could not move for minutes (two_goals 1.0.0, on a user's screen) | The map was updated with the robot's latest pose at processing time instead of its pose when the laser scan was acquired. A scan is used up to about 0.2 s after it was measured, and a turning robot's heading changes by 6 to 12° in that time. The walls were written several times, fanned out, and there was no path anywhere | Keep a history of the robot's poses and use its pose at the scan timestamp (`pose_at`) for both mapping and pole detection. Also, if it has not moved 0.5 m in 45 s, clear the map and look again |

## What it cannot do

- An object as thin as the goal pole, standing out from the background, would be mistaken for it. There is no such object in the current worlds.
- The laser reaches only 3.5 m, and few beams hit a distant pole, so poles farther than 3 m are not searched for.
- It always visits the nearest frontier next, which can cause detours.
