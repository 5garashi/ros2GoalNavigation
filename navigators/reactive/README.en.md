<!--
  File: navigators/reactive/README.en.md
  Description: English edition: specification of the robot rule reactive (reactive, no map)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# Rule: reactive (reactive, no map)

[日本語](README.md) | English

[navigator.py](navigator.py) picks a random (or given) goal, drives the robot while avoiding obstacles with the laser, stops when it reaches the goal and shows the time taken. It keeps no map and does not learn; it follows hand-written rules using only the current sensor values.

| Known in advance? | Answer |
| :--- | :--- |
| Building layout (positions and shapes of the outer wall, inner walls and pillars) | No, and it builds no map |
| Goal position | Yes (the program passes the goal coordinates to the robot's rule) |

The only thing it knows in advance about the building is the start point (`spawn` in world.yaml). The wall and pillar positions in world.yaml are not passed to the robot's rule.

Diagrams (state transitions, sequence diagram, flowchart, how free directions are found, why it repeats itself in dead ends) are in [ALGORITHM.md](ALGORITHM.md) (Japanese).

## What the robot knows and does not know

| Item | Known? | Explanation |
| :--- | :--- | :--- |
| Goal position | Yes | Given as coordinates by the program (random, or `--goal`) |
| Start point | Yes | Read from `spawn` in the world's `world.yaml` file |
| Its current position | Estimated by the robot | Estimates its position by dead reckoning from the start point, using the distance travelled from `/odom` and the heading from `/imu`. Drift accumulates until restart |
| Shapes and positions of the building and pillars | No | No map is used while driving |
| Obstacles in front of it | Detected in real time | Every 0.1 s it measures the distances all around (360°) with /scan and looks for a free direction. What it sees is not remembered |
| Experience from earlier runs | Not kept | However often it runs, its behaviour does not change (no learning) |

The world geometry defined in `world.yaml` (inside of the walls, pillars) is used only when picking a goal, so that goals are not placed inside pillars or outside the walls. It is not used while driving.

## How it moves

Every 0.1 s (simulation time) it repeats:

1. **Find its position**: add up the distance from /odom and the heading from /imu to get the current position and heading.
2. **Check for arrival**: when less than 0.12 m from the goal, stop, show the time and finish.
3. **Look for a free direction**: from the /scan points, look for a direction in which a corridor as wide as the robot plus a margin (0.41 m) is free of obstacles, starting from the goal direction (up to 120° to each side, in 5° steps). Points belonging to the goal marker pole (within 10 cm of the goal) are ignored.
4. **Move**: if the chosen direction is more than 10° off, turn on the spot; otherwise drive at a speed suited to the free space ahead and the distance to the goal (at most 0.20 m/s). The speed is not changed abruptly (to avoid wheel slip).
5. **If stuck**: if it cannot get closer for 20 s, back up a little and turn (if something is seen behind it, it only turns; overall version 3.7.0). If it has not arrived after 300 s, give up and stop.

Position estimation (1), the arrival check (2), the display and the exit codes are handled by the shared base [common/nav_base.py](../../common/nav_base.py) (since 1.7.0). navigator.py contains only steps 3 to 5.

The main values can be changed with the constants at the top of navigator.py (`REACHED`, `V_MAX`, `CORRIDOR`, `TURN_IN_PLACE` and so on).

## Usage

```bash
# Inside Ubuntu, after starting a world and stopping teleop_keyboard
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/reactive/navigator.py
python3 .../navigator.py --seed 3          # reproduce the same goal
python3 .../navigator.py --goal 1.5 1.0    # give the goal (world coordinates, m)
python3 .../navigator.py --world hexagon   # give the world (detected automatically if omitted)
python3 .../navigator.py --time-limit 120  # seconds before giving up (simulation time)
```

From the top-level [scripts/goal_demo.sh](../../scripts/goal_demo.sh), add `--nav reactive` (the default is gridmap since 1.7.0).

Exit codes: 0 arrived, 1 timed out, 2 could not start (no world, no /odom, or something else is sending /cmd_vel).

## Problems encountered during development

| What happened | Cause | Remedy |
| :--- | :--- | :--- |
| The position judged as "arrived" was 0.9 m off the true position | Turning while driving made the wheels slip, so the odom heading drifted | Turn slowly on the spot for large heading changes; change speed gradually |
| It kept circling the goal (heading 86° off) | With wheels alone, slip during turns makes the heading drift | Take the heading from /imu |
| It kept circling about 0.2 m short of the goal | The laser saw the goal marker pole as an obstacle | Ignore points within 10 cm of the goal |
| Continuing without restarting, it headed somewhere other than the goal | It inherited the accumulated odom drift (4.5 m) | goal_demo.sh starts a fresh simulation for each run |

## What it cannot do

For goals inside or at the back of the pockets (dead ends open on one side) in the "5" world (five), it entered the pocket, got stuck at the far wall, backed up and turned, then entered the same pocket again once the wall was out of sight, and never arrived (2026-12-14). [gridmap](../gridmap/README.en.md), which remembers the walls it has seen, does arrive.

In dead ends and complicated places it may take detours or fail to arrive, because it does not remember what it saw. Building a map (SLAM), planning a path on a map (Nav2) and learning how to move from trials (reinforcement learning) are to be added as separate rules ("8. How the program is organised" in the top-level README).
