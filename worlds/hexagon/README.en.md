<!--
  File: worlds/hexagon/README.en.md
  Description: English edition: specification of the original TurtleBot3 world (hexagon)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# World: hexagon (the original TurtleBot3 world)

[日本語](README.md) | English

The world that comes with the TurtleBot3 simulation (turtlebot3_world in `turtlebot3_gazebo`). This folder does not build the world; it starts the installed one.

## Shape

The values are in [world.yaml](world.yaml). They were measured from the original world and are used by the robot rules when picking goals.

| Item | Value |
| :--- | :--- |
| Wall | Regular hexagon. 2.93 m from the centre to the corners of the inner face; corners at ±x |
| Inner pillars | 9 cylinders (radius 0.15 m, at all nine combinations of x and y taken from {−1.1, 0, 1.1} m) |
| Green blocks | 5 hexagonal blocks, approximated by circles when picking goals ((3.5, 0) radius 1.17 m, (±1.8, ±2.7) radius 0.81 m) |
| Start point | (−2.0, −0.5), heading 0 (+x) |
| Gazebo model name | `turtlebot3_world` |

## Files

| File | Purpose |
| :--- | :--- |
| [world.yaml](world.yaml) | Shape values, read by launch.py and the robot rules |
| [launch.py](launch.py) | Calls `turtlebot3_world.launch.py` with the start point from world.yaml |

## Usage

```bash
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/hexagon/launch.py
```

This opens the same world as `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`.
