<!--
  File: navigators/gridmap/README.en.md
  Description: English edition: specification of the robot rule gridmap (plans a path while building a map)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# Rule: gridmap (plans a path while building a map)

[日本語](README.md) | English

[navigator.py](navigator.py) sends the robot to a random (or given) goal, stops when it arrives and shows the time taken. Unlike [reactive](../reactive/README.en.md), it remembers the walls it sees in a map. It plans the path to the goal on that map, so it never enters a dead end it has already been in.

| Known in advance? | Answer |
| :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No. It writes the walls it sees into a map while driving |
| Goal position | Yes (the program passes the goal coordinates to the robot's rule) |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are not passed to the robot's rule.

This is the default rule of `goal_demo.sh` (since 1.7.0). Diagrams (state transitions, sequence diagram, flowchart, the A* steps, class diagram) are in [ALGORITHM.md](ALGORITHM.md) (Japanese).

## What the robot knows and does not know

| Item | Known? | Explanation |
| :--- | :--- | :--- |
| Goal position | Yes | Given as coordinates by the program (random, or `--goal`) |
| Start point | Yes | Read from `spawn` in the world's `world.yaml` file |
| Its current position | Estimated by the robot | Estimates its position by dead reckoning from the start point, using the distance travelled from `/odom` and the heading from `/imu`, as reactive does |
| Shapes and positions of the building and pillars | Not at first; learns them while driving | No map in advance. Walls detected with /scan are recorded on an occupancy grid with 5 cm × 5 cm cells |
| Places not yet seen | Treated as passable | So the first plan is a straight path to the goal |
| Experience | Remembered only within the run | The map disappears when a run ends; the next run starts knowing nothing again (no learning) |

The world geometry defined in `world.yaml` is used only when picking a goal (as in reactive), not while driving.

## How it moves

Every 0.1 s (simulation time) it repeats:

1. **Find its position**: as in reactive.
2. **Check for arrival**: when less than 0.12 m from the goal, stop, show the time and finish.
3. **Update the map**: using the robot's pose at the time the laser scan was acquired, for each /scan point the cell hit counts as "probably a wall" (+3) and the cells the beam passed through as "probably free" (−1). A cell at 4 or more is a wall. Because each cell is confirmed by repeated observations, one misreading does not spoil the map. The goal marker pole is not written.
4. **Plan a path**: walls inflated by 0.185 m are impassable, and cells within 0.35 m of a wall are weighted so that the path avoids them where possible; the shortest path to the goal is found with the A* ("A-star") search. It replans every 0.5 s and whenever newly seen walls block the path.
5. **Follow the path**: aim at a point 0.35 m ahead on the path. If the heading is more than 25° off, turn on the spot. If a wall appears right in front, stop and replan. For the check just ahead, besides the current laser scan, the points hit within 1 m in the last 3 s are used (for thin black objects that the laser hits only now and then, such as desk legs; overall version 3.7.0). The speed limit is 0.20 m/s.
6. **If stuck**: if it cannot get closer for 15 s, back up a little and replan (it does not back up if something is seen behind it; on a real robot it also leaves 0.10 m for marker bases, which the laser does not see; 3.7.0). If no path is found, stop and wait for the map to update (3.8.0: the laser sees all around, so turning adds little to the map; before that, the robot turned on the spot to look around). If it has not moved 0.5 m after 45 s, it treats the map as broken, clears it and looks again (the points hit in the last 3 s were seen from the current position, so they are written back into the map; 3.7.0). If it has not arrived after 300 s, it gives up and stops.

The main values can be changed with the constants at the top of navigator.py (`RES`, `INFLATE`, `SOFT`, `OCC_TH`, `LOOK`, `STUCK_TIME`, `LOST_TIME` and so on).

## What you can see in RViz2

When started with `goal_demo.sh`, RViz2 shows these two from the start ([rviz/goal_demo.rviz](../../rviz/goal_demo.rviz)):

- **/nav_map**: the map the robot built. Black cells are occupied (walls), white cells are free, and grey cells are unknown. Updated every second.
- **/nav_path**: the planned path (a line).

The origin of the map is the start point (odom coordinates). Restarting clears the map.

## Usage

```bash
# Inside Ubuntu, after starting a world and stopping teleop_keyboard
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/gridmap/navigator.py
python3 .../navigator.py --seed 3          # reproduce the same goal
python3 .../navigator.py --goal 1.5 1.0    # give the goal (world coordinates, m)
python3 .../navigator.py --world five      # give the world (detected automatically if omitted)
python3 .../navigator.py --time-limit 120  # seconds before giving up (simulation time)
```

Normally it is used from the top-level [scripts/goal_demo.sh](../../scripts/goal_demo.sh). The exit codes are the same as reactive (0 arrived, 1 timed out, 2 could not start).

## Compared with reactive (2026-12-14, five world)

| Goal | reactive | gridmap |
| :--- | :--- | :--- |
| seed 4 (0.04, −2.13) | Still going back and forth 3.6 m short after 250 s | Arrived in 15.4 s |
| Inside the lower pocket (−0.55, −0.5) | Timed out at 300 s (1.1 m short) | Arrived in 72.4 s |
| Inside the upper pocket (0.55, 0.6) | Timed out at 300 s (0.9 m short) | Arrived in 54.1 s |

When reactive gets stuck at the far wall of a pocket, it backs up and turns; once the wall is out of sight it heads for the goal again and enters the same pocket. gridmap remembers the far wall in its map, so its next plan goes around the outside of the pocket.

## What it cannot do

- The map is written at the dead-reckoning position, so when the position drifts, the map drifts too. After long runs or collisions, the same wall may be written twice. Correcting the position against the map needs SLAM (building a map while also correcting one's own position).
- Places not yet seen are treated as passable, so it replans a detour each time it finds a wall. With a map from the start, it would arrive sooner.
- Moving obstacles are not considered.
