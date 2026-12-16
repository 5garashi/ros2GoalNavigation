<!--
  File: worlds/room/README.en.md
  Description: English edition: specification of the room world for real robots (room)
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# World: room (a room for the real robot)

[日本語](README.md) | English

A world for driving a real robot (for example the MentorPi M1) inside an enclosure built in a room. There is no Gazebo world (no world.sdf or launch.py).

## 1. Shape

| Item | Value |
| :--- | :--- |
| Enclosure | A square 2.4 m on each side (cardboard walls, for example). 1.70 m from the centre to the corners |
| Start point | 0.8 m behind the centre of the enclosure (x −0.8, y 0), with the robot facing +x |
| Obstacles | None (add them to `blocks` as `[x, y, radius]`) |

The origin is the centre of the enclosure; +x is the direction the robot faces at the start point, and +y is to its left.

## 2. What is passed to the robot's rule

From [world.yaml](world.yaml) the robot's rule reads only the start point and the area where goals may be chosen (inside the enclosure, avoiding `blocks`). The positions of the enclosure and the obstacles are not passed to the robot's rule; the robot sees them with its LiDAR.

## 3. Fitting it to your room

- Change the size of the enclosure with `inner_circumradius` (centre to corner). The side of the square is √2 times `inner_circumradius`.
- Only regular polygons are supported for the walls. For a rectangular room, describe a square that fits inside.
- Make the walls and poles taller than the robot's LiDAR (`lidar_height` in `robots/<name>.yaml`).
- Only heading (`yaw`) 0 is supported for the start point.

## 4. Usage

Give `--world room` together with a real robot's settings. The steps are in "4. Running on the MentorPi M1" in [robots/README.en.md](../../robots/README.en.md).

```bash
python3 navigators/gridmap/navigator.py --robot mentorpi_m1 --world room --goal 0.8 0.0
```

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-16 JST
