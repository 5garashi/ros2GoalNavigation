<!--
  File: worlds/pentagon/README.en.md
  Description: English edition: specification of the regular pentagon world (pentagon)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# World: pentagon (regular pentagon wall)

[日本語](README.md) | English

The hexagonal wall of the original TurtleBot3 world ([hexagon](../hexagon/README.en.md)) is replaced by a regular pentagon, and "5garashi.com" is cut into the outer face of the wall on the −x side.

## Shape

The authoritative source for the dimensions is [world.yaml](world.yaml); only the main points are given here.

| Item | Value |
| :--- | :--- |
| Wall | Regular pentagon. 3.3 m from the centre to the corners of the inner face, 15 cm thick, 1 m high, light grey. The first corner is at +x |
| Corner pillars | Green pentagonal pillars at the five corners of the wall (circumradius 0.6 m, height 1.4 m), each turned so that one of its five vertical faces points to the centre |
| Inner pillars | 9 cylinders (radius 0.15 m, at all nine combinations of x and y taken from {−1.1, 0, 1.1} m), as in the original world |
| Lettering | "5garashi.com" (DejaVu Sans Bold, 30 cm high, 3 cm deep, dark at the bottom). Seen head-on from the camera position when Gazebo opens (outside, on the −x side) |
| Start point | (−2.0, −0.5), heading 0 (+x) |
| Gazebo model name | `pentagon_world` (used to recognise the running world) |

The lettering uses an ordinary typeface; it is not the 5garashi.com logotype.

## Files

| File | Purpose |
| :--- | :--- |
| [world.yaml](world.yaml) | Authoritative source for the world geometry, read by make_world.py, launch.py and the robot rules |
| [make_world.py](make_world.py) | Builds world.sdf from world.yaml, using [common/make_polygon_world.py](../../common/make_polygon_world.py) (shared with [five](../five/README.en.md)). The inner cylinders are copied from the original world and checked against `pillars` in world.yaml |
| [world.sdf](world.sdf) | The generated world (do not edit by hand) |
| [launch.py](launch.py) | Starts TurtleBot3 in this world, with the start point read from world.yaml |

## Usage

```bash
# Start it (inside Ubuntu, after source ~/ros2_env.sh)
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py

# Change the shape: after editing the values in world.yaml
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/make_world.py
```

The builder (common/make_polygon_world.py) supports only the regular pentagon wall and pentagonal pillars (it stops if `sides` is not 5). For a world of another shape, copy this folder and make a new world ("9. Adding worlds and rules" in the top-level README).

## License

world.sdf and launch.py are derived from turtlebot3_world of TurtleBot3 (ROBOTIS) and are therefore under Apache-2.0; everything else is MIT.
