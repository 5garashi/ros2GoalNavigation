<!--
  File: worlds/five/README.en.md
  Description: English edition: specification of the "5" world (five)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# World: five (the inner pillars joined by walls into a "5")

[日本語](README.md) | English

Walls joining the pillars are added to the same outer wall, pentagonal corner pillars, nine inner pillars and lettering as the regular pentagon world ([pentagon](../pentagon/README.en.md)). Seen from above, they form the digit "5". "5garashi.com" is cut into the top of the middle bar (4-5-6), so you can read it when you look at the world from directly above.

## Pillar numbers and how they are joined

The numbers run left to right and top to bottom, as seen from the camera position when Gazebo opens (outside, on the −x side). From this camera, up is +x and right is −y.

```text
        y = +1.1   0   −1.1
x = +1.1     1 ─── 2 ─── 3      1-2-3: top bar
             │
x =  0       4 ─── 5 ─── 6      1-4: left stroke, 4-5-6: middle bar
                         │
x = −1.1     7 ─── 8 ─── 9      6-9: right stroke, 7-8-9: bottom bar
```

| Item | Value |
| :--- | :--- |
| Walls joining pillars | From pillar centre to pillar centre. 0.30 m thick (the pillar diameter), 0.5 m high (the pillar height), white |
| Lettering on top of the middle bar | "5garashi.com", cut into a 0.03 m thick plate placed on top of the wall from the edge of pillar 4 to the edge of pillar 6 (1.9 m). The plate also covers the top of pillar 5. It reads correctly from directly above (the top of the letters points to +x). The letters are 0.24 m tall as seen from above, and the bottom of the cut is dark-coloured. The plate is visual only and the collision shapes are unchanged, so the laser and the robot rules are not affected |
| Outer wall, corner pillars, inner pillars, lettering on the outer wall | Same as in the pentagon world |
| Start point | (−2.0, −0.5), heading 0 (+x) |
| Gazebo model name | `five_world` |

The authoritative source for the dimensions is [world.yaml](world.yaml).

## What makes it hard for the robot

The "5" contains two pocket-like places open on one side only.

- Between the top bar and the middle bar (x from 0 to 1.1): open only on the right (−y side)
- Between the middle bar and the bottom bar (x from −1.1 to 0): open only on the left (+y side)

Both the opening and the inside of each pocket are 0.8 m wide. A rule without a map ([reactive](../../navigators/reactive/README.en.md)) may approach from the closed side and get stuck when the goal is inside a pocket.

## Files

| File | Purpose |
| :--- | :--- |
| [world.yaml](world.yaml) | Authoritative source for the world geometry. The order of `pillars` gives the pillar numbers; `inner_walls.connect` lists the pairs of pillars to join |
| [make_world.py](make_world.py) | Builds world.sdf from world.yaml (using [common/make_polygon_world.py](../../common/make_polygon_world.py)) |
| [world.sdf](world.sdf) | The generated world (do not edit by hand) |
| [launch.py](launch.py) | Starts TurtleBot3 in this world |

## Usage

```text
# In Windows PowerShell or Command Prompt (drive to a random goal)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five

# Inside Ubuntu (open only the world)
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/five/launch.py

# Inside Ubuntu, after changing the joins or the dimensions
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/five/make_world.py
```

## License

world.sdf and launch.py are derived from turtlebot3_world of TurtleBot3 (ROBOTIS) and are therefore under Apache-2.0; everything else is MIT.
