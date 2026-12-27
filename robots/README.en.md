<!--
  File: robots/README.en.md
  Description: English edition: the contents of the robot settings (robots/<name>.yaml) and how to switch between them
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  License: MIT
  SPDX-License-Identifier: MIT
-->

# Robot settings (robots/)

[日本語](README.md) | English

The robot-specific values and topics used by the robot rules (navigator.py in navigators/ and missions/) are written in one YAML file per robot. What the rules do (mapping, A*, frontier exploration, pole recognition) is the same for every robot.

| File | Robot | Status |
| :--- | :--- | :--- |
| [turtlebot3_burger.yaml](turtlebot3_burger.yaml) | TurtleBot3 burger (Gazebo simulation) | The default. The same values that used to be written directly in the programs |
| [ugv_rover.yaml](ugv_rover.yaml) | Waveshare UGV Rover (real robot, D500 LiDAR, ROS 2 Humble) | Provisional values, not checked on the real robot |
| [mentorpi_m1.yaml](mentorpi_m1.yaml) | Hiwonder MentorPi M1 (real robot, mecanum wheels, LiDAR, ROS 2 Humble) | Topics and laser orientation checked on the real robot (2026-12-27). Radius measured on the real robot. Laser position and speeds are still provisional |
| [mentorpi_m1_sim.yaml](mentorpi_m1_sim.yaml) | Hiwonder MentorPi M1 in Gazebo simulation (model in [mentorpi_m1/](mentorpi_m1/README.en.md)) | Same topics, size and speeds as the real-robot settings; only the time is simulation time |

## 1. Keys

| Key | Meaning | Used for |
| :--- | :--- | :--- |
| `label` | Display name | `[setup]` in the log |
| `simulated` | true: use Gazebo's simulation time (/clock). false: use real time | use_sim_time of the node |
| `gz_model` | Model name inside Gazebo (`burger` or `mentorpi`). Only when simulated is true. Default `burger` | The robot placed by the world launch file; the model whose position the referee and tests read |
| `radius` | Robot radius [m], from the centre to the farthest corner seen from above | Distance kept from walls (gridmap: radius + 0.08 m), whether the way ahead is free, corridor width (reactive: radius + 0.10 m) |
| `lidar_x` | Mounting position of the laser, forward of the robot centre [m] (negative is behind) | Transforming laser scan points into the robot's coordinate frame |
| `lidar_height` | Height of the laser above the floor [m] | Recorded for reference (fences and poles lower than this are invisible to the laser) |
| `max_speed`, `max_turn` | Upper limits of driving speed [m/s] and turning speed [rad/s] | Speeds of gridmap and reactive. The wandering speed in goals is 0.9 × `max_speed` |
| `speed_limit` | Upper limit [m/s] for `--speed` (the fastest this program may drive the robot). `--speed max` uses this value. If omitted, `max_speed` remains the cap (the robot can be slowed down but not sped up). 0.40 for burger and mentorpi_m1_sim (Gazebo) | Checking the range of `--speed` |
| `hw_max_speed` | The manufacturer's stated top forward speed [m/s]. For reference only; not used for driving (optional). burger 0.22, MentorPi M1 0.6. Not given for UGV Rover, because the value has not been verified against a source | `[setup]` in the log |
| `accel`, `turn_accel` | Maximum linear acceleration [m/s²] and angular acceleration [rad/s²] | Changing the velocity command gradually (abrupt changes make the wheels slip) |
| `topics.cmd_vel` | Topic for velocity commands | |
| `topics.cmd_vel_type` | `TwistStamped` (TurtleBot3 on ROS 2 Jazzy) or `Twist` | |
| `topics.odom`, `topics.scan`, `topics.imu` | Topics for wheel odometry, laser scans and IMU data | Position estimation, mapping, pole recognition |
| `topics.position`, `position_start` | Topic that measures the distance moved, and the command that starts it (optional; `/odom_rf2o` on the MentorPi M1) | Position estimation. If it is not published, the rule shows the start command and stops (3.5.0) |
| `camera.image`, `camera.info` | Topics for the camera's colour image and its calibration (focal length etc.) (optional; without them, colours are not checked) | goals: checks the colour of markers (3.7.0) |
| `camera.depth` | Topic for the depth image aligned to the colour image (optional; 16UC1 in mm or 32FC1 in m) | Separates poles from the background (3.7.0) |
| `camera.x`, `camera.y`, `camera.z` | Camera position: forward and left offsets from the robot centre, and height above the floor [m] | Projecting a candidate's position into the image |
| `camera.focal_scale` | Factor applied to the focal length (default 1.0); 1.06 on the MentorPi M1, measured on the real robot | Same as above |
| `buzzer.topic`, `buzzer.type`, `buzzer.freq`, `buzzer.on_time`, `buzzer.off_time` | Topic and type for the buzzer, pitch [Hz], and on and off times [s] (optional; on the MentorPi M1, the buzzer on Hiwonder's controller board) | goals: on a touch, beeps as many times as the goal number (3.7.0) |

## 2. How to switch

Choose with either of the following. If both are specified, `--robot` takes precedence. The default is `turtlebot3_burger`.

```bash
python3 navigators/gridmap/navigator.py --robot ugv_rover --goal 1.0 0.5 --world five
ROBOT_PROFILE=ugv_rover python3 missions/goals/navigator.py --count 1 --all-present --known
```

`--robot` can be given to any navigator.py ([common/robot_profile.py](../common/robot_profile.py) removes it before the other options are read). The chosen robot is written to `[setup]` in the log.

### Changing the forward speed (--speed)

Add, for example, `--speed 0.30` to change the forward speed limit (`max_speed`) for that run only. The environment variable `ROBOT_SPEED` does the same (if both are given, `--speed` wins). Like `--robot`, it can be given to any navigator.py and to the start scripts (`scripts/goal_demo.sh`, `missions/*/run.sh`).

- The range is from 0.05 m/s up to the profile's `speed_limit`. Outside the range, the program stops and shows the range.
- `--speed max` uses that upper limit (`speed_limit`): 0.40 m/s for burger and MentorPi M1 in Gazebo. It does not use the manufacturer's stated value (`hw_max_speed`), because above the speeds tested with this program, mapping and pole detection may not keep pace, and the stopping distance grows.
- The real-robot profiles (`mentorpi_m1`, `ugv_rover`) have no `speed_limit`, so `max_speed` in the profile remains the cap: the robot can be slowed down but not made faster (`--speed max` also gives `max_speed`). After testing a real robot at low speed, add `speed_limit` to its profile and raise it step by step.
- Below 0.20 m/s, the time before giving up on an unreachable frontier (20 s) and the timeout before giving up on reaching a viewpoint for re-checking a marker (25 s) are stretched accordingly (doubled at 0.10 m/s).
- The turning speed (`max_turn`) and the acceleration limits are not changed.
- The speed used and the profile value are written to `[setup]` in the log.

### Running the MentorPi M1 in Gazebo

Add `--robot mentorpi_m1_sim` to a start script (`scripts/goal_demo.sh`, `missions/goals/run.sh`). Both the world and the robot rule are started with that robot.

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --robot mentorpi_m1_sim
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore --robot mentorpi_m1_sim
```

- The worlds that can be used are pentagon and five (hexagon uses the original TurtleBot3 launch file, so burger only).
- Since 3.0.0, two_goals and three_goals call goals, so the robot can also be chosen there with `--robot`.
- To start only the world inside Ubuntu: `ROBOT_PROFILE=mentorpi_m1_sim ros2 launch .../worlds/five/launch.py`.

## 3. Real-robot mode

Choosing a robot with `simulated: false` puts the robot rules into "real-robot mode". The parts that use Gazebo change as follows.

| | Gazebo (simulated: true) | Real robot (simulated: false) |
| :--- | :--- | :--- |
| World | Detected automatically from the running Gazebo | Given with `--world` (for example [worlds/room](../worlds/room/README.en.md)); stops if missing |
| Goal markers and fences | Placed in Gazebo | The program does not place them. It logs their positions relative to the start point ("○ m forward and ○ m left"), so that you place the pole (and fence) by hand and press Enter (`--no-wait` skips the wait) |
| Referee (goals) | Judges with the true position in Gazebo | Not used. The result is reported as "結果（ロボットの判断）" (result, the robot's own judgement), for a person to check |
| Time | Simulation time | Real time |

`scripts/goal_demo.sh` and `missions/*/run.sh` start Gazebo and TurtleBot3, so they are not used with a real robot; run navigator.py directly. Real-robot mode is supported by the three rules in navigators/ (gridmap, explore, reactive) and by missions/goals. two_goals and three_goals run only in Gazebo.

Only a start heading of +x in the world (`yaw: 0` in world.yaml) is supported. Place the robot facing +x.

## 4. Running on the MentorPi M1

These steps were written from Hiwonder's documentation (MentorPi on wiki.hiwonder.com, read 2026-12-16). On 2026-12-27, steps 4-2 and 4-4, and a single gridmap goal in step 4-6 (at 0.08 m/s), were checked and corrected on the real robot (robot software V2.0.2). Step 4-3, the git clone in step 4-5, and missions/goals have not yet been checked on the real robot.

**4-1. Connect**

1. Turn the robot on and connect the PC to the same network (the robot's own Wi-Fi, or your home Wi-Fi; joining the home Wi-Fi is the "LAN mode" in Hiwonder's documentation).
2. SSH from the PC into the robot's Raspberry Pi and enter the Docker container that contains ROS 2. Find the container name with `docker ps`.

   ```bash
   docker ps
   docker exec -it <container name> bash
   ```

**4-2. Stop the robot's auto-started app**

When powered on, the robot automatically runs Hiwonder's app (handheld control and so on). Five of its nodes have publishers for velocity commands (`/controller/cmd_vel`). If anything else publishes velocity commands, the rule stops without driving. Inside the container, stop only these five nodes. The nodes that run the motors, the LiDAR and `/odom` keep running, so in step 4-3 only the last part, the node that measures the distance moved from the LiDAR, needs to be started (checked with robot software V2.0.2, 2026-12-27).

```bash
for p in lidar_controller line_following object_tracking hand_gesture joystick_control; do
  pkill -INT -f "install/.*/lib/.*/$p --ros-args"
done
ros2 topic info /controller/cmd_vel   # check that Publisher count is 0
```

You can also stop them with `~/.stop_ros.sh`, but it stops every ROS node, so the bringup in step 4-3 has to be started again. To bring the app back afterwards, run `sudo systemctl restart start_node.service` outside the container (on the robot's Raspberry Pi).

**4-3. Start the parts that run the robot (bringup)**

Start the nodes for the motors, wheel distance, gyro and LiDAR. These are the launch files given in the documentation; start each in its own terminal.

```bash
ros2 launch ros_robot_controller ros_robot_controller.launch.py   # motor board and gyro
ros2 launch controller controller.launch.py                        # velocity commands to the wheels; wheel odometry
ros2 launch controller odom_publisher.launch.py                    # /odom (wheels and gyro combined with an EKF)
ros2 launch peripherals lidar.launch.py                            # LiDAR
```

Next, start the node that measures the distance moved from the LiDAR (it publishes `/odom_rf2o`). Hiwonder's auto-started app does not run it, so start it in either case (from 3.5.0).

```bash
ros2 launch controller rf2o_laser_odometry.launch.py
```

On the MentorPi M1, the `/odom` speed is the commanded speed itself, not a measured value (Hiwonder's `odom_publisher_node.py`). Driving straight at 0.08 m/s for 4 s, `/odom` said 0.317 m while the robot actually moved 0.28 m. `/odom_rf2o` said 0.279 m (actual 0.29 m), so the rule measures the distance moved with `/odom_rf2o` (`topics.position` in the profile). The heading still comes from the gyro (`/imu`). If `/odom_rf2o` is not being published, the rule shows the command to start it and stops. Because it is computed from the LiDAR, it is more prone to error in open spaces with no walls or objects around.

**4-4. Check the topics and fix the settings**

```bash
ros2 topic list
ros2 topic info -v /controller/cmd_vel
ros2 topic echo --once /odom --field pose.pose.position
```

- Update the topic names and the velocity command message type (Twist or TwistStamped) in [mentorpi_m1.yaml](mentorpi_m1.yaml) to match those on the robot. On the real robot (robot software V2.0.2, 2026-12-27), velocity commands go to `/controller/cmd_vel` as Twist, and the laser is `/scan_raw`. In Hiwonder's `lidar.launch.py`, the node that removes the points hitting the robot's body and publishes `/scan` is commented out, so `/scan` is not published. Laser angle 0 points forward and angles increase counter-clockwise (the ROS convention).
- Measure the LiDAR mounting position and height and the robot radius with a tape measure, and fix `lidar_x`, `lidar_height` and `radius`.

**4-5. Install the program**

Inside the robot, get this repository with `git clone https://github.com/5garashi/ros2GoalNavigation.git`. Copying only the folders needed (`common`, `navigators`, `missions/goals`, `robots`, `worlds`) from the PC also works. Also check that `python3 -c "import numpy, yaml"` succeeds inside the container. This program was written for ROS 2 Jazzy and has not yet been run on Humble.

**4-6. Run**

Build an enclosure in the room (a 2.4 m square in the [worlds/room](../worlds/room/README.en.md) example) and place the robot at the start point facing +x. Start with a single goal whose coordinates are passed to the robot's rule.

- The rule takes the position and heading where the run starts as its origin. You can run it as it is after an earlier run or after carrying the robot by hand (since 3.4.2).
- `--goal` takes room coordinates. The start point in the room world is (-0.80, 0.00), so `--goal 0.8 0.0` is 1.60 m ahead of the start point and `--goal -0.4 0.0` is 0.40 m ahead of it. The `[setup]` line in the log shows it as "the goal is X m ahead of and Y m to the left of the start".

```bash
python3 navigators/gridmap/navigator.py --robot mentorpi_m1 --world room --goal 0.8 0.0
python3 missions/goals/navigator.py --robot mentorpi_m1 --world room --count 1 --all-present --known
```

- Ctrl+C stops it at any time; on stopping, the rule sends a zero-velocity command. To be safe, stay where you can switch the robot off at once.
- Make the goal pole taller than the LiDAR (`lidar_height`). A pole 3 cm in diameter can be hard to detect at a distance; a diameter of about 5 cm is more reliable.
- On a real robot, the robot does not drive to the goal centre: it stops short of the goal centre, at less than "robot radius + 0.12 m" from it, and counts that as a touch, so that it does not hit the poles and base (missions/goals 1.8.0). Keep the marker base 180 mm or less in diameter.
- To see the robot's map and laser in RViz2 on the PC, give the PC and the robot the same `ROS_DOMAIN_ID`. The PC runs Jazzy and the robot Humble, so if they do not connect, check the robot's log (its terminal).

## 5. Adding a new robot

1. Copy `turtlebot3_burger.yaml` to make `robots/<name>.yaml`.
2. On the robot, run `ros2 topic list` and `ros2 topic info -v /cmd_vel`, and write down the topic names and types.
3. Measure the radius and the laser position and height, and write them down. Start with slow speeds.

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-27 JST
