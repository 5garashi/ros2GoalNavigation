<!--
  File: README.en.md
  Description: English edition of README.md: a learning environment for robot rules that search for goals and drive to them, using ROS 2 and Gazebo on WSL2
  Author: 5garashi.com Design Office
  Created: 2026-12-16
  Version: 3.8.0
  License: MIT
  SPDX-License-Identifier: MIT
-->

# ros2GoalNavigation — learn ROS 2 with robots that search for goals and drive to them (WSL2 + Gazebo)

[日本語](README.md) | English

Version: 3.8.0 · Changes: [CHANGELOG.md](CHANGELOG.md)

This is an environment for learning ROS 2 (Robot Operating System 2, a framework that splits robot software into parts that talk to each other) in simulation. It runs on Ubuntu 24.04 inside WSL2 (Windows Subsystem for Linux 2) on Windows 11, with ROS 2 Jazzy, the Gazebo Harmonic robot simulator and TurtleBot3 (a small wheeled robot).

In worlds of your own design (walls and pillars), the robot uses its LiDAR (a laser sensor that measures the distance to its surroundings) to build a map and drive to a goal while avoiding obstacles. In some tasks the goal coordinates are not passed to the robot's rule at all: the robot searches for marker poles and recognises them with the laser. The robot rules (mapping, A*, frontier exploration, pole recognition) are written in Python, and the robot-specific settings are kept separate so that the same rules can run on a real robot (Hiwonder MentorPi M1).

The detailed documents in the subfolders have English editions (`README.en.md`). The algorithm diagrams (`ALGORITHM.md`) and the test records (`TESTING.md`) are in Japanese only. The messages that the programs print (the terminal, the log window and the log files) are in English by default; add `--lang ja`, or set the environment variable `GOALNAV_LANG=ja`, to get them in Japanese.

Before the first use, install what is needed in "0. Setup". After that, each session starts with the three commands in "1. Start". There is also a script that starts everything, from the world to the robot rule, with one command ("Usage summary").

## Screenshots

### The "5" world

Inside a regular pentagon wall, the pillars are joined by walls so that, seen from above, they form the digit "5" ([worlds/five](worlds/five/README.en.md)). The green pentagonal pillars at the corners and the "5garashi.com" lettering cut into the outer wall are the same as in the pentagon world ([worlds/pentagon](worlds/pentagon/README.en.md)). "5garashi.com" is also cut into the top of the middle bar, so you can read it from directly above.

![The "5" world seen from directly above. Within the regular pentagon wall, which has green pentagonal pillars at its corners, white walls form the digit 5, and "5garashi.com" is cut into the top of the middle bar](docs/images/five_world.png)

### Touching three goals in order (three_goals)

This is the task in [missions/three_goals](missions/three_goals/README.en.md) (since 3.0.0 its program has been merged into [missions/goals](missions/goals/README.en.md), and three_goals/run.sh only calls goals). G1 (one red pole), G2 (two blue poles) and G3 (three yellow poles) are placed at random positions; each may also be left out. Knowing neither the layout of the world nor the goal positions, the robot counts the poles with its laser and touches the goals in the order G1 → G2 → G3. A goal found before its turn is remembered.

**Gazebo (the simulator)**: seen from directly above. The red pole at the top is G1, the blue poles on the left are G2, and the yellow poles on the right are G3. The robot (TurtleBot3) is shown just as it touches G1. "5garashi.com" can be seen cut into the top of the middle bar.

![The three_goals task in progress, seen from directly above in Gazebo. The "5" world shows red, blue and yellow goal poles and the robot touching the red pole; "5garashi.com" is cut into the top of the middle bar](docs/images/three_goals_gazebo.png)

**RViz2 (the data the robot received)**: the same run, as the robot sees it (its map and sensor data).

![three_goals in progress in RViz2. A grey map, black walls, red arrows for the trajectory, and blue and yellow circles for the goals](docs/images/three_goals_rviz.png)

| On the screen | Meaning |
| :--- | :--- |
| Light grey areas | Places the robot has seen with its laser and found free (the map the robot built) |
| Rows of black dots | Walls found with the laser |
| Dark grey areas | Places not yet seen |
| Rows of red arrows | The record of the robot's position and heading (from the wheels and the gyro) |
| Blue and yellow circles | Positions of goals found (G2, G3), remembered until their turn |

**Log window**: while the robot runs, what it decided appears in a separate window (PowerShell) with time stamps. `[found]` is written when it finds a goal pole, `[plan]` when it replans its path, and `[status]` every 2 seconds. With `--lang ja` the log is in Japanese, and the tags become `[発見]`, `[計画]` and `[状態]`. The log is also saved to a file ("5. Log" in [missions/three_goals](missions/three_goals/README.en.md)).

![The log window in English. Lines coloured by type, with time and elapsed seconds; the line reporting that G1 was found is shown in green](docs/images/three_goals_log_en.png)

## Usage summary

The commands for each thing you may want to do. The right-hand column points to the section with the details.

| What you want to do | Command | Details |
| :--- | :--- | :--- |
| Send the robot to a random goal automatically (the easiest) | In PowerShell or Command Prompt: `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh` | 3. |
| The same, to a fixed goal | Append `--goal 1.5 1.0` (x and y, in m) | 3. |
| The same, in the original hexagon world | Append `--world hexagon` | 3. |
| The same, in the "5" world, where pillars are joined by walls | Append `--world five` | 8. |
| The same, with another rule | Append `--nav reactive` (default `gridmap`) | 3., 8. |
| Make the robot search without passing it the goal coordinates | Append `--world five --nav explore` | 8. |
| Search for two goals (touch G1, then G2) (runs goals with `--count 2 --all-present`) | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh` | [missions/two_goals](missions/two_goals/README.en.md) |
| Search for up to three goals (some may be absent; touch G1 → G2 → G3 and skip missing ones; keep a log) | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh` | [missions/three_goals](missions/three_goals/README.en.md) |
| Choose the number of goals (1–3), whether they are always placed, whether their coordinates are passed to the robot's rule and whether a map is built (gridmap or reactive); this task combines the earlier ones, and a goal inside a fence is judged unreachable | `wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --count 2 --all-present --known` | [missions/goals](missions/goals/README.en.md) |
| Drive with the keyboard (original world) | Start Gazebo, teleop_keyboard and RViz2 in three terminals | 1. |
| Zoom, rotate and pan the Gazebo and RViz2 views | Mouse wheel and buttons (Gazebo and RViz2 assign them differently) | 1. |
| Drive with the keyboard (pentagon world) | Only in terminal 1 of section 1, use `ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py` instead | 2. |
| The position drifted or something went wrong | Restart (goal_demo.sh starts a fresh simulation for each run) | 7. |
| Stop | Ctrl+C in each terminal. To give the memory back, run `wsl --shutdown` in PowerShell | 4. |
| Add worlds or rules | Copy an existing folder in worlds/ or navigators/ | 9. |
| Check automatically that everything works | Inside Ubuntu: `bash tools/verify_sim.sh pentagon`, `bash tools/verify_nav.sh pentagon 1 2 3` | [TESTING.md](TESTING.md) (Japanese) |

Mind where you type the commands. `wsl -d Ubuntu-24.04 ...` is for the Windows side (the prompt looks like `PS C:\...>` or `C:\...>`). Inside Ubuntu (the prompt looks like `username@...$`), drop `wsl -d Ubuntu-24.04 --` and start from `bash ...`.

How the program is organised and what each file is for is in "8. How the program is organised"; how to add worlds and rules is in "9. Adding worlds and rules".

## 0. Setup

### What you need

- Windows 11 with WSL2 and Ubuntu 24.04 (WSL distribution name `Ubuntu-24.04`). On a PC with Ubuntu 24.04 installed directly, the same commands work without `wsl -d Ubuntu-24.04 --`. The log window, however, is opened with Windows PowerShell and appears only under WSL2.
- ROS 2 Jazzy, Gazebo Harmonic and the TurtleBot3 packages ("6. What is installed"). Install ROS 2 by following the official ROS 2 instructions (the Jazzy "Ubuntu (deb packages)" page on docs.ros.org). Then install the following inside Ubuntu:

  ```bash
  sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations
  ```

### Where to put this repository

The commands in this README use the paths for `C:\5garashi.com.programs\ros2GoalNavigation` on Windows (`/mnt/c/5garashi.com.programs/ros2GoalNavigation` from inside Ubuntu). If you put it elsewhere, change the paths accordingly. The scripts find their own location, so they work wherever the repository is.

```powershell
git clone https://github.com/5garashi/ros2GoalNavigation.git C:\5garashi.com.programs\ros2GoalNavigation
```

Finally, inside Ubuntu, copy the file that loads the ROS 2 settings to your home folder ("5. Resuming").

```bash
cp /mnt/c/5garashi.com.programs/ros2GoalNavigation/ros2_env.sh ~/ros2_env.sh
```

## 1. Start

Open three terminals (PowerShell or Windows Terminal) and run the following in each.

### Terminal 1: open the TurtleBot3 world in Gazebo

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

The Gazebo window opens, with TurtleBot3 Burger in a world of pillars inside a hexagonal wall. On the author's PC, /scan started about 10 seconds after launch.

### Terminal 2: drive with the keyboard (teleop_keyboard)

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 run turtlebot3_teleop teleop_keyboard
```

Press the keys with this terminal selected.

| Key | Action |
| :--- | :--- |
| w / x | Increase / decrease the forward speed (negative is backward) |
| a / d | Increase / decrease the turning speed (left / right) |
| s or Space | Stop |
| Ctrl+C | Quit teleop_keyboard |

### Terminal 3: see /scan (the laser distance sensor values) in RViz2

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch turtlebot3_bringup rviz2.launch.py
```

RViz2 shows the robot model and the /scan points that hit the surrounding pillars. The display settings are the TurtleBot3 defaults (`model.rviz`), which already include the LaserScan display.

### Moving the view (Gazebo Sim and RViz2)

Both let you move the view with the mouse, but the same button does different things. In particular, dragging with the left button pans in Gazebo but rotates in RViz2.

#### Gazebo Sim (Gazebo Harmonic)

| To | Do |
| :--- | :--- |
| Zoom | Turn the mouse wheel, or drag up and down with the right button held |
| Pan | Drag with the left button held |
| Rotate (change the viewing direction) | Drag with the wheel held, or drag with the left button while holding Shift |
| Look at an object | Right-click the object and choose "Move to". "Follow" keeps following it |
| View from a fixed direction | From the plugin list at the right of the top toolbar, add "View Angle". Its buttons switch to top, front, side and other views; the house button returns to the initial view |
| Pause / resume | The play / pause button at the bottom left |

- **Do not move objects by accident**: if "Translate" (T key) or "Rotate" (R key) is selected in the top toolbar, dragging moves the robot or the pillars. Moving the robot causes position drift (odom drift). Esc returns to the initial "Select" mode.
- **Pausing**: pausing also stops the simulation time; the rule programs stop and wait as well.

Source: the Gazebo Harmonic documentation "GUI" and "Manipulating models" (checked 2026-12-16).

#### RViz2

For the Orbit view type (the default). The view type can be changed with Type in the "Views" panel on the right.

| To | Do |
| :--- | :--- |
| Zoom | Turn the mouse wheel, or drag up and down with the right button held |
| Rotate (orbit around the focus point) | Drag with the left button held |
| Pan | Drag with the wheel held, or drag with the left button while holding Shift |
| Return to the initial view | "Zero" in the "Views" panel |
| View from directly above | Set Type in the "Views" panel to "TopDownOrtho". The map and the path are easier to see; the mouse works as in Orbit |
| Change the focus point | Choose "Focus Camera" in the top toolbar and click where you want to look |

- **Tools that send commands**: "2D Pose Estimate" and "2D Goal Pose" in the top toolbar send a command when you click in the view. The rules in this repository do not use these commands, so clicking them changes nothing. Keep "Move Camera" selected when moving the view.
- **Help at the bottom**: RViz2 also shows how to operate it in the bar at the bottom of its window. Holding Shift switches the text to the operations that use Shift.

Source: the operation help that RViz2 (14.1.24) on the author's PC shows at the bottom of its window (checked 2026-12-16).

#### Without a middle mouse button (touchpads and so on)

Drag with the left button while holding Shift. This rotates in Gazebo and pans in RViz2.

## 2. Start in the regular pentagon world

You can also use a world in which the hexagonal wall is replaced by a regular pentagon and "5garashi.com" is cut into the outer face of the wall on the −x side ([worlds/pentagon](worlds/pentagon/README.en.md)). Green pentagonal pillars stand at the five corners of the wall, each turned so that one of its five vertical faces points to the centre. The nine cylinders inside and the robot's start point (x −2.0 m, y −0.5 m) are the same as in the original world. The detailed specification and how to rebuild the world are in [worlds/pentagon/README.en.md](worlds/pentagon/README.en.md).

As in "1. Start", use three terminals. Only terminal 1 (Gazebo) changes; run the following. Terminal 2 (teleop_keyboard) and terminal 3 (RViz2) use the same commands as in "1. Start".

```bash
wsl -d Ubuntu-24.04
source ~/ros2_env.sh
ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py
```

The original world can also be opened with `ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/hexagon/launch.py` (the same world as in section 1).

## 3. Send the robot to a random goal automatically

The robot rule ([navigators/gridmap](navigators/gridmap/README.en.md) by default) picks a random goal each time, drives the robot while avoiding the walls it sees with the laser (/scan), stops when it reaches the goal and shows how long it took. It works in any world (the running world is detected automatically).

### Run it with one command (recommended)

In Windows PowerShell or Command Prompt, run this one line:

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh
```

[scripts/goal_demo.sh](scripts/goal_demo.sh) does the following four steps in order and prints its progress with time stamps.

1. Stops any running Gazebo, RViz2, teleop_keyboard and earlier rule program (to clear odom drift).
2. Starts the world (the regular pentagon by default); the Gazebo window opens.
3. Starts RViz2 with settings that also show the goal marker, the map built by the robot (/nav_map) and the planned path (/nav_path) ([rviz/goal_demo.rviz](rviz/goal_demo.rviz)).
4. Opens the "robot log" window (a Windows PowerShell window) and drives to a random goal with the rule (gridmap by default). On arrival it stops and shows the time. What happens to the robot appears in the window while it runs (the "log").

Gazebo and RViz2 stay open afterwards. To go to the next goal, run the same line again. Because everything restarts each time, odom drift accumulated by driving by hand or bumping into things does not carry over (if you continue without restarting, the drift carries over and the robot may head somewhere other than the goal).

If you are already inside Ubuntu (the prompt looks like `username@...:~$`), run `bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh` without `wsl -d Ubuntu-24.04 --`; the `wsl` command does not exist inside Ubuntu.

Options you can append:

| Option | Meaning |
| :--- | :--- |
| `--world NAME` | The world (a folder name in worlds/): `pentagon` (default), `five`, `hexagon` |
| `--nav NAME` | The robot rule (a folder name in navigators/): `gridmap` (default; does not know the building layout, knows the goal position), `explore` (knows neither the layout nor the goal position) or `reactive` (does not know the layout, knows the goal position, builds no map). See "How the rules differ" below |
| `--goal X Y` | Fix the goal (world coordinates, m) |
| `--seed NUMBER` | Random seed; the same number gives the same goal |
| `--no-viewer` | Do not open the log window (the log file is still written) |

Example: `... goal_demo.sh --world hexagon --seed 3`. On the author's PC, it took 1 to 2 minutes from start to arrival.

### Log

While running, a robot rule writes what happens, one line per event, with the time. goal_demo.sh opens the "robot log" window and shows the lines there. When the final `[end]` line appears, the window shows "Finished. Press Enter to close this window." and waits. Closing the window does not stop the robot.

Each line has the form below. Each `[type]` has its own colour, but the `[type]` at the start of the line tells you the type even if the colours are hard to distinguish. The messages are in English by default, and in Japanese with `--lang ja` (the Japanese tags are shown in brackets in the table below).

```text
17:27:16  elapsed    5.2 s  [found] Found the goal pole at world coordinates (0.59, -2.25): seen 3 times, with no wall around it. Heading for the pole
```

- From the left: the PC time, the elapsed simulation time (`-` before the robot starts moving), the type and the message. Coordinates are world coordinates (m).
- The log file is kept as `logs/RULE-DATETIME.log` (for example `logs/explore-20261215-172656.log`). It is not committed to git.

| Type | Written when | Rules |
| :--- | :--- | :--- |
| `[setup]` (`[配置]`), `[record]` (`[記録]`) | Before starting: the world, the rule, the goal position and where the log file is | All |
| `[start]` (`[開始]`) | The robot started moving | All |
| `[status]` (`[状態]`) | Every 2 seconds: estimated position, distance to the true goal, rule-specific state (dark grey, unobtrusive) | All |
| `[avoid]` (`[回避]`) | Began to deviate because the goal direction is blocked, returned to the goal direction, or every direction is too narrow so it turns on the spot | reactive |
| `[stuck]` (`[行き詰まり]`) | Could not get closer to the goal for 20 seconds; backs up and turns | reactive |
| `[plan]` (`[計画]`) | Planned a path (first time, target point changed, path blocked, after backing up, after clearing the map, after finding a pole) | gridmap, explore |
| `[no-path]` (`[道なし]`) | No path found on the current map (stops and waits for the map to update; before 3.8.0 it turned to look around) | gridmap, explore |
| `[back-off]` (`[後退]`) | Cannot get closer, so backs up a little | gridmap, explore |
| `[map]` (`[地図]`) | Moved less than 0.5 m in 45 seconds; clears the map and looks again | gridmap, explore |
| `[frontier]` (`[境目]`) | Heads for a frontier (the border with places not yet seen) | explore |
| `[give-up]` (`[あきらめ]`) | Gives up a frontier that cannot be reached or has no path | explore |
| `[look-around]` (`[見回し]`) | No reachable frontier; turns on the spot to look around | explore |
| `[candidate]` (`[候補]`) | Saw a thin object, or judged it to be a wall edge (not taken as the goal) | explore |
| `[found]` (`[発見]`) | Found the goal pole | explore |
| `[arrived]` (`[到着]`) | Arrived (gridmap and reactive judge by the distance to the goal; explore by the distance to the pole it found) | All |
| `[timeout]` (`[時間切れ]`), `[abort]` (`[中断]`) | Did not arrive in time; stopped with Ctrl+C | All |
| `[result]` (`[結果]`), `[end]` (`[終了]`) | Time taken, distance driven, stop position; the last line | All |

The missions (goals, and two_goals and three_goals, which call goals) write their logs to the same window (the types are in section "5" of the [three_goals README](missions/three_goals/README.en.md) and section "6" of the [goals README](missions/goals/README.en.md)).

To view an earlier log in the window later, run the following in PowerShell. `-NoStatus` hides the `[status]` (`[状態]`) lines.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path C:\5garashi.com.programs\ros2GoalNavigation\logs\<log file>
```

### How the rules differ

A "rule" is the program that decides how the robot moves (`navigator.py` under `navigators/`). Every rule uses the same robot (TurtleBot3 burger), sensors and world. What differs is **what the robot knows in advance** and **whether it remembers what it sees while driving**.

#### What the robot knows in advance (summary)

| Rule | Does it know the building layout (positions and shapes of the outer wall, inner walls and pillars) in advance? | Does it know the goal position in advance? |
| :--- | :--- | :--- |
| reactive | No. It builds no map and avoids what it sees at the moment | Yes (the program passes the goal coordinates to the robot's rule) |
| gridmap | No. It writes the walls it sees into a map while driving | Yes (the program passes the goal coordinates to the robot's rule) |
| explore | No. It writes the walls it sees into a map while driving | No. It only knows what the goal looks like ("one thin pole standing") and searches for it |

- None of the three rules knows the building layout in advance. world.yaml lists the positions of the walls and pillars, but the robot's rule reads only the start point (`spawn`) from it. The wall and pillar positions are used only to build the world in Gazebo and to place goals away from walls.
- "Knows the goal position" means that the program picks the goal and passes its coordinates to the robot's rule. With explore, the program picks the goal and places a pole in Gazebo, but does not pass its coordinates to the robot's rule (they are used only for the "distance to the true goal" display and for judging tests).

#### Comparison

| Item | reactive (reactive, no map) | gridmap (plans a path while building a map; default) | explore (searches without prior knowledge of the layout or the goal position) |
| :--- | :--- | :--- | :--- |
| Knows the building layout in advance | No | No | No |
| Knows the goal position in advance | Yes (goal coordinates are passed) | Yes (goal coordinates are passed) | No; searches for it |
| Walls it has seen | Not remembered (only avoided at the moment) | Remembered in a grid map | Remembered in a grid map (as gridmap) |
| How it chooses where to go | Among the directions visible now, the free one closest to the goal | Plans the shortest path to the goal on the map | Until it finds the goal, to places not yet seen; then plans a path to the goal |
| Dead ends | May enter the same dead end again and again | Never enters a dead end it has already been in | Same as gridmap |
| Arrival | Less than 0.12 m from the goal coordinates it was given | Less than 0.12 m from the goal coordinates it was given | Less than 0.12 m from the pole position it found itself |
| Good for | Learning the basics of robot motion; seeing what a map improves | Reliably reaching a goal | Trying a robot that searches for an object without being given its coordinates |

All three estimate their own position by combining the distance travelled, from wheel odometry (/odom), with the heading from the gyro (/imu). This is called dead reckoning. They do not correct the position against the map, so after long runs or collisions the position drifts. All of them also discard what they collected at the end of each run; none of them learns from earlier runs.

#### reactive (reactive, no map)

**Known in advance**: the goal position (the goal coordinates are passed to the robot's rule), but not the building layout.

It reacts on the spot to the obstacles it sees, much as a person walks towards the goal and steps around any wall in the way.

1. Every 0.1 seconds, measure the distances all around (360°) with the laser (/scan).
2. Starting from the goal direction, look in 5° steps up to 120° to each side for a direction in which a corridor as wide as the robot needs (0.41 m) is free of obstacles.
3. Drive in the direction found. If the heading is far off, turn on the spot first.
4. If it cannot get closer to the goal for 20 seconds, back up a little and turn.

- **Strengths**: simple and light to compute. In open spaces it goes straight to the goal.
- **Weaknesses**: it does not remember what it saw. If the goal is in a pocket open on one side only (a dead end), it repeats: enter the pocket → get stuck at the far wall → back up → lose sight of the wall → enter the same pocket again.

Specification: [navigators/reactive/README.en.md](navigators/reactive/README.en.md), [diagrams](navigators/reactive/ALGORITHM.md) (Japanese)

#### gridmap (plans a path while building a map; the default rule)

**Known in advance**: the goal position (the goal coordinates are passed to the robot's rule), but not the building layout (it builds a map while driving).

It remembers the walls it sees in a map and plans a path to the goal on that map, much as a person sketches a floor plan while walking and works out the way from it.

1. It keeps a map that divides the floor into 5 cm cells. At first every cell is "not yet seen".
2. A cell hit by the laser counts as "probably a wall" and a cell the beam passes through as "probably free"; points are added or subtracted accordingly. A cell whose score reaches 4 or more after repeated observations becomes a wall (so that one misreading does not spoil the map).
3. Walls are inflated by the robot radius plus a margin and become impassable.
4. A search method called A* ("A-star") finds the shortest path to the goal. Cells not yet seen are treated as passable.
5. It drives towards a point a little ahead on the path (0.35 m). If newly seen walls block the path, it replans.

- **Strengths**: it remembers the far wall of a dead end, so the next plan goes around the pocket. It reaches places that reactive could not.
- **Weaknesses**: the map is written at the dead-reckoning position, so when the position drifts, the map drifts too. Because unseen places are planned as passable, the path changes each time a wall is found, which can cause detours.

Specification: [navigators/gridmap/README.en.md](navigators/gridmap/README.en.md), [diagrams](navigators/gridmap/ALGORITHM.md) (Japanese)

#### explore (searches without prior knowledge of the layout or the goal position)

**Known in advance**: neither the building layout (it builds a map while driving) nor the goal position (it searches for it).

The goal coordinates are not passed to the robot's rule; the robot searches by itself. All it knows is what the goal looks like: "one thin pole (3 cm thick) standing". It is like a person walking around an unfamiliar building looking for a landmark. The map building and path following of gridmap are used as they are.

1. Build the same map as gridmap.
2. Head for the nearest "frontier" on the map (free cells adjacent to cells not yet seen). Reaching a frontier reveals what lies beyond and extends the map. Repeating this visits the building part by part.
3. With the laser, look for a thin object (9 cm wide or less) with beams passing far beyond it on both sides. If it is seen at the same place 3 times and there is no wall around it, decide that it is the goal pole (so as not to mistake a wall end or a pillar corner for it).
4. Once the pole is identified, head for it. When the distance falls below 0.12 m, the robot judges that it has arrived and stops.

- **Strengths**: it finds the goal by looking around the building, without being given its coordinates.
- **Weaknesses**: it always visits the nearest frontier next, which can cause detours. A standing object as thin as the pole would be mistaken for it (there is none in the current worlds). It does not look for poles beyond 3 m, the range the laser reaches.

Specification: [navigators/explore/README.en.md](navigators/explore/README.en.md), [diagrams](navigators/explore/ALGORITHM.md) (Japanese)

The robot rule for several goals that must be touched in a fixed order (goals; two_goals and three_goals only call goals) is in a separate task folder based on explore ([missions/](missions/), "8. How the program is organised").

#### Results compared ("5" world, 2026-12-14)

| Goal | reactive | gridmap |
| :--- | :--- | :--- |
| Seed 4 (0.04, −2.13) | Still going back and forth 3.6 m short after 250 s | Arrived in 15.4 s |
| Inside the lower pocket (−0.55, −0.5) | Timed out at 300 s (1.1 m short) | Arrived in 72.4 s |
| Inside the upper pocket (0.55, 0.6) | Timed out at 300 s (0.9 m short) | Arrived in 54.1 s |

Times are simulation time. How they were compared is described in [navigators/gridmap/README.en.md](navigators/gridmap/README.en.md).

#### Choosing a rule

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five                 # gridmap (default)
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav reactive   # reactive, no map
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore    # search without being given the goal coordinates
```

With the same `--seed`, the goal stays the same when you change the rule, so you can compare how they move.

How the words used here (frontier, grid map, dead reckoning and so on) correspond to robotics terms is shown in "Robotics terms used here" in "8. How the program is organised".

### Running the steps separately

1. Start a world (terminal 1 of "1. Start", or section 2). Opening RViz2 too makes the motion easier to follow.
2. **Stop teleop_keyboard with Ctrl+C.** teleop_keyboard keeps sending "stop" commands even when no key is pressed, so the robot does not move while it runs (the program reports and stops when it finds another node sending commands).
3. In terminal 2, where you stopped teleop_keyboard, run the following (`wsl` and `source` are already done, so there is no need to repeat them).

```bash
python3 /mnt/c/5garashi.com.programs/ros2GoalNavigation/navigators/gridmap/navigator.py
```

To try the reactive rule without a map, replace `gridmap` with `reactive`.

Example output (with `--lang ja`, so the messages are in Japanese):

```text
世界: pentagon  ゴール: x 1.00 m, y 1.91 m
  経過    2.0 秒  ゴールまで  3.71 m
  ...
到着しました
  かかった時間: シミュレーション時間 27.2 秒 / 実際の時間 54.7 秒
  走った距離: 3.80 m (直線距離 3.85 m)
```

(World, goal; elapsed time and distance to the goal; "arrived"; time taken in simulation time and real time; distance driven and straight-line distance.)

- A red circle and pole are placed in Gazebo as the goal marker (they are replaced on the next run). When running the steps separately, click Add at the bottom left of RViz2, then By topic, then Marker under `/goal_marker`, to see it in RViz2 too.
- Two times are shown. Simulation time is Gazebo's internal clock; real time is the PC clock. On the author's PC Gazebo runs slower than real time, so the real time is longer.
- If you run it after driving the robot by hand or bumping into something, the remaining odom drift makes the robot stop away from the goal. In that case, restart as described in "Starting over (reset)" in "7. Troubleshooting" and run it again.
- When finished, restart teleop_keyboard if you want to drive by hand.
- The rule specifications (what the robot knows and does not know, how it moves, problems encountered along the way) are in [navigators/gridmap/README.en.md](navigators/gridmap/README.en.md) and [navigators/reactive/README.en.md](navigators/reactive/README.en.md).

## 4. Stop

1. Press Ctrl+C in each terminal.
2. Leave Ubuntu with `exit`.
3. To give the memory used by WSL2 back right away, run `wsl --shutdown` in PowerShell.

## 5. Resuming (after restarting Windows, for example)

Everything installed is still there, so just follow "1. Start" again.

- To avoid typing `source ~/ros2_env.sh` every time, add that line to the end of `~/.bashrc` in Ubuntu yourself. This environment was set up without changing existing files, so `~/.bashrc` was left untouched.
- If you deleted `~/ros2_env.sh`, copy [ros2_env.sh](ros2_env.sh) from this folder.

  ```bash
  cp /mnt/c/5garashi.com.programs/ros2GoalNavigation/ros2_env.sh ~/ros2_env.sh
  ```

## 6. What is installed

The versions the author checked.

| Item | Details |
| :--- | :--- |
| WSL | 3.0.5.0 (WSL2). On the author's PC, `%USERPROFILE%\.wslconfig` sets 8 GB of memory and 6 CPUs |
| Linux | Ubuntu 24.04.5 LTS (WSL name `Ubuntu-24.04`) |
| ROS 2 | Jazzy (`ros-jazzy-desktop` 0.11.0, `ros-dev-tools`) |
| Simulator | Gazebo Harmonic (`gz sim` 8.15.0, `ros-jazzy-ros-gz` 1.0.25) |
| Robot | TurtleBot3 (`ros-jazzy-turtlebot3` 2.3.7, `ros-jazzy-turtlebot3-simulations`), model `burger` |
| Sources | Only the official ROS apt repository (ros2-apt-source 1.3.0) and the official Ubuntu apt repositories |

`~/ros2_env.sh` loads the ROS 2 settings and sets `TURTLEBOT3_MODEL=burger`.

In the Jazzy version of TurtleBot3, the velocity command `/cmd_vel` has the type `geometry_msgs/msg/TwistStamped`. Use this type when you send commands yourself.

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

## 7. Troubleshooting

| Symptom | What to check / what to do |
| :--- | :--- |
| The windows (Gazebo, RViz2) do not open | Run `wsl --shutdown` in PowerShell and start again. WSLg (the WSL display system) may have stopped. |
| `ros2: command not found` | You forgot `source ~/ros2_env.sh`. |
| The robot does not move | Select the teleop_keyboard terminal before pressing keys. Also check that Gazebo is not paused (bottom left). |
| /scan does not appear in RViz2 | Start Gazebo first, then RViz2. Check that Fixed Frame in the list on the left of RViz2 is `odom` (the default). |
| Everything is slow | The WSL2 display may not use the GPU fully, so the simulation runs slower than real time (on the author's PC /scan runs at about 4 Hz against a setting of 5 Hz). This does not matter for learning. |
| RViz2 exits with `exit code -11` when stopping | A known issue that occurs only when stopping, not a display fault ([TESTING.md](TESTING.md)). |
| After hitting a pillar, the robot keeps spinning on the spot and in RViz2 the building appears to rotate | The robot may tilt in the collision and keep turning inside Gazebo even with a zero command. The wheels are not turning, so odom stays still; RViz2 draws the robot fixed relative to odom, so the building seen by the laser appears to rotate instead. This is thought to come from the simulator's contact calculation (cause not confirmed). If pressing s does not stop it, do "Starting over (reset)" below. Pressing s as soon as a collision looks likely makes it less frequent. |
| The robot's position or heading in RViz2 stays different from Gazebo | The position computed from wheel rotation (odom) does not correct itself after wheel slip or the spinning above. This is the specified behaviour under the ROS convention (REP-105). The offset stays until the simulation is restarted ("Starting over (reset)" below). |
| A different world (one opened earlier) is shown | A previous Gazebo did not shut down fully, and the new window connected to it. Inside Ubuntu, run `pgrep -a -f "gz sim"` and stop what is left with `kill NUMBER` (the number at the start of each line). When nothing is listed any more, start again (checked 2026-12-14). |
| Using Gazebo's reset made the robot disappear | Gazebo's reset (the `reset` of `/world/default/control`, which returns the world to its initial state) removes the robot that was placed after start-up. Do not use it; use "Starting over (reset)" below (checked 2026-12-14). |

### Starting over (reset)

To put the robot back at the start point and restart odom from zero, restart Gazebo and RViz2.

1. Press Ctrl+C in terminal 1 (Gazebo) and terminal 3 (RViz2).
2. In terminal 1, start the same world as before (the original world with `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`, the pentagon world with `ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py`).
3. When the robot appears in Gazebo, start `ros2 launch turtlebot3_bringup rviz2.launch.py` in terminal 3.
4. teleop_keyboard (terminal 2) can keep running. Press s before driving to set the speed to zero.

After the restart, the robot is placed at the start point (x −2.0 m, y −0.5 m) and odom counts from zero again (checked 2026-12-14).

## 8. How the program is organised

### Folders

Each world has its own folder in worlds/, and each robot rule has its own folder in navigators/. Any world can be combined with any rule.

```text
ros2GoalNavigation/
├─ worlds/                Worlds (one world = one folder)
│   ├─ pentagon/          The regular pentagon wall world
│   │   ├─ README.md      Specification of this world
│   │   ├─ world.yaml     The authoritative source for the world geometry (walls, pillars, start point, lettering)
│   │   ├─ make_world.py  Builds world.sdf from world.yaml
│   │   ├─ world.sdf      The generated world
│   │   └─ launch.py      Launch file
│   ├─ five/              The "5" world, where the inner pillars are joined by walls (same five files as pentagon)
│   ├─ hexagon/           The original TurtleBot3 world (world.yaml, launch.py, README.md)
│   └─ room/              The enclosure of the room for the real robot (world.yaml, README.md; not used in Gazebo)
├─ navigators/            Robot rules (one rule = one folder)
│   ├─ gridmap/           Plans a path while building a map (README.md, ALGORITHM.md (diagrams), navigator.py). Default
│   ├─ explore/           Searches without knowing the goal position and recognises the goal pole with the laser (README.md, ALGORITHM.md, navigator.py)
│   └─ reactive/          Reactive, no map (README.md, ALGORITHM.md, navigator.py)
├─ missions/              Tasks managed separately from the rules above (each has its own version, CHANGELOG and TESTING)
│   ├─ two_goals/         The task of touching G1, then G2. Since 3.0.0, run.sh and verify.sh only run goals with --count 2 --all-present
│   ├─ three_goals/       The task of touching the placed goals (up to 3) in the order G1 → G2 → G3, skipping missing ones. Since 3.0.0, run.sh and verify.sh only run goals without adding any arguments of its own
│   └─ goals/             The program for the tasks above (navigator.py, markers.py, referee.py). Number of goals, whether coordinates are passed, whether a map is built, and fences are chosen by options. ALGORITHM.md (diagrams)
│                         (mission logs are kept in goals/logs/)
├─ robots/                Robot settings (one robot = one YAML: size, speed, topics). Default turtlebot3_burger. ugv_rover holds provisional values for a real robot; mentorpi_m1 is for the real robot, with its topics checked on the real robot; mentorpi_m1_sim is the MentorPi M1 in Gazebo. README.md (how to run on a real robot)
│   └─ mentorpi_m1/       The MentorPi M1 model for Gazebo (model.sdf, bridge.yaml, Hiwonder's official meshes)
├─ common/                Parts used by every rule
│   ├─ nav_base.py        Base of the rules (position estimate, markers, time display, log, options, exit codes)
│   ├─ world_spec.py      Reads world.yaml and returns the inside of the walls, obstacles, the start point and how to pick goals
│   ├─ make_polygon_world.py  Builds a regular pentagon world from world.yaml (used by pentagon and five)
│   ├─ goal_marker.py     Places and removes the goal marker in Gazebo
│   ├─ robot_profile.py   Reads the robot settings (robots/<name>.yaml), chosen with --robot or the ROBOT_PROFILE environment variable
│   ├─ robot_spawn.py     Used by the world launch files: places the chosen robot in Gazebo and bridges its topics
│   ├─ robot_select.sh    Used by the start scripts: checks ROBOT_PROFILE and decides the model name in Gazebo
│   ├─ runlog.py          Writes the event log, with times, to a file and to the screen
│   ├─ log_viewer.ps1     Streams the log into a Windows window while the robot runs
│   └─ log_viewer.sh      The function that opens that window (used by goal_demo.sh and missions/*/run.sh)
├─ scripts/goal_demo.sh   Runs a chosen world and rule with one command
├─ rviz/goal_demo.rviz    RViz2 display settings (including the goal marker)
├─ tools/                 Automatic checks (verify_sim.sh, verify_nav.sh, verify_robot_profile.py)
├─ logs/                  Logs of runs started with goal_demo.sh and others (not in git)
├─ ros2_env.sh            Loads the ROS 2 environment (the source of ~/ros2_env.sh)
└─ README.md, README.en.md, TESTING.md, CHANGELOG.md, VERSION, LICENSE, NOTICE, LICENSES/
```

The shape values of a world are written in one place only, world.yaml. make_world.py, which builds the world, launch.py, which starts it, and the rule programs that pick goals all read it from there (writing the same values in two places invites fixing one and not the other).

### scripts/ and missions/

The dividing line is whether the goal rules (the task) are the same as before or different.

| | scripts/ | missions/ |
| :--- | :--- | :--- |
| What goes there | Scripts for running things; at present only goal_demo.sh | One folder per task; at present goals, and two_goals and three_goals, which call goals |
| Task | Go to a single goal (the original task) | Different tasks, such as several goals touched in a fixed order |
| Where the robot rule lives | Elsewhere (gridmap, explore and reactive in navigators/); goal_demo.sh just chooses one with `--nav` and runs it | Inside the task folder (goals/navigator.py; two_goals and three_goals call goals) |
| Version, change log and checks | Those of the whole repository (top-level VERSION, CHANGELOG, TESTING) | Separate for each task (VERSION, CHANGELOG, TESTING and README in the folder) |
| Only in the task folder | Nothing | The referee (referee.py), the goal markers (markers.py), run.sh to start, verify.sh to test |
| Logs | Top-level logs/ | logs/ inside the task folder |

- The task folders in missions/ load and use explore and gridmap from navigators/ and the parts in common/, but do not change those files. They exist to manage the tasks apart from the original one.
- No task uses scripts/goal_demo.sh; each starts with its own run.sh.
- Test tools go in tools/, not scripts/.

When adding something new:

| What you want to change | Where to put it | How to run it |
| :--- | :--- | :--- |
| Only how the robot moves, for the same task (go to one goal) | A new rule folder in navigators/ | `goal_demo.sh --nav NEW_NAME` |
| The task rules (number and order of goals, touch conditions, judging) | A new task folder in missions/ (copying an existing one is quickest) | The task's run.sh |
| A start-up tool for the whole repository, not tied to any task | scripts/ | That script |

### Worlds

| Name | Description | Specification |
| :--- | :--- | :--- |
| `pentagon` | "5garashi.com" cut into a regular pentagon wall, green pentagonal pillars at the corners, 9 cylinders inside | [worlds/pentagon/README.en.md](worlds/pentagon/README.en.md) |
| `five` | The 9 pillars of pentagon joined by walls into a "5" seen from above. It has two pockets open on one side | [worlds/five/README.en.md](worlds/five/README.en.md) |
| `hexagon` | The original TurtleBot3 world (hexagonal wall, 9 cylinders, green hexagons) | [worlds/hexagon/README.en.md](worlds/hexagon/README.en.md) |
| `room` | The enclosure of the room for the real robot (a 2.4 m square). Not used in Gazebo | [worlds/room/README.en.md](worlds/room/README.en.md) |

### Rules

| Name | Description | Specification |
| :--- | :--- | :--- |
| `gridmap` | Remembers the walls it sees in a grid map and plans a path to the goal on the map (A*). Never enters a dead end twice. Default | [navigators/gridmap/README.en.md](navigators/gridmap/README.en.md), [diagrams](navigators/gridmap/ALGORITHM.md) (Japanese) |
| `explore` | The goal coordinates are not passed to the robot's rule. Using gridmap's map, it visits unseen places one by one, recognises the thin pole (the goal marker) with the laser, heads for it and decides by itself that it has arrived | [navigators/explore/README.en.md](navigators/explore/README.en.md), [diagrams](navigators/explore/ALGORITHM.md) (Japanese) |
| `reactive` | Keeps no map; avoids the obstacles in view with the laser and heads for the goal. May repeat the same mistake in a dead end | [navigators/reactive/README.en.md](navigators/reactive/README.en.md), [diagrams](navigators/reactive/ALGORITHM.md) (Japanese) |

Ways of getting to know the surroundings come in stages. gridmap sits between stage 1 and stages 2 and 3: it builds a map but does not correct its own position with it. Stages 2 and above are meant to be added to navigators/ as new rules (none are included yet).

| Stage | Method | What to use in ROS 2 |
| :--- | :--- | :--- |
| 1 (reactive) | No map; avoid what is in view | navigators/reactive |
| 1.5 (gridmap) | Remember seen walls in a map and plan a path; position by dead reckoning | navigators/gridmap |
| 1.5 (explore) | gridmap plus searching for and recognising the goal | navigators/explore |
| 2 | Build a map of the building while driving and also find one's own position in it (SLAM) | Cartographer, SLAM Toolbox |
| 3 | Plan the path to the goal on a map in advance and correct the position against the map | Nav2 (including AMCL) |
| 4 | Learn how to move by repeated trials, starting from nothing (reinforcement learning) | turtlebot3_machine_learning and others |

### Robotics terms used here

This README and the rule documents use everyday words where possible instead of robotics jargon. To help when reading English material or the ROS 2 documentation, the tables below map the wording used here to the robotics terms. Some terms, such as A* and simulation time, come from computer science or simulation. "Close" means the idea is the same but this repository does it more simply than usual. The algorithms are explained in the next section, "Common algorithms used".

#### Rule names

| Wording here | Robotics term | Notes |
| :--- | :--- | :--- |
| Rule (a program under navigators/) | Navigation. The part that decides the path is the planner; the part that decides the speed is the controller | Here one program does both |
| reactive | Reactive navigation, reactive obstacle avoidance | A widely used term. Decides the motion from the current sensor values only, without a map |
| gridmap | Occupancy grid map with A* path planning | A name used only here; not the ROS grid_map package (maps holding ground height and so on) |
| explore | Frontier-based exploration plus object search | "Exploration" is a widely used term |
| missions/ (two_goals, three_goals) | Visiting targets in a fixed order. With known positions, Nav2 calls this waypoint following | Here the positions are unknown, so it is ordered object search |

#### Position and map

| Wording here | Robotics term | Notes |
| :--- | :--- | :--- |
| Dead reckoning (combining the distance travelled from wheel odometry with the heading from the gyro) | Dead reckoning, odometry | In ROS 2 wheel odometry and IMU measurements are often fused with the EKF (extended Kalman filter) of robot_localization |
| Position drift | Odometry drift | Correcting it against a map is localization; not done here |
| Grid map | Occupancy grid map | ROS 2 type nav_msgs/OccupancyGrid |
| Wall score (add when hit, subtract when passed through) | Occupancy probability update, usually kept as log-odds | Close; simplified here to integer addition and subtraction |
| Cells not yet seen | Unknown cells | |
| Inflating the walls | Inflation, configuration space | The inflation layer of the Nav2 costmap |
| Keeping away from walls where possible (adding weight) | Inflation cost | Close |
| Building a map while correcting one's own position with it | SLAM (simultaneous localization and mapping) | Not done here (stage 2 in "Rules") |
| World | World; written as an SDF file in Gazebo | |
| Start point | Spawn pose | |

#### Path planning and driving

| Wording here | Robotics term | Notes |
| :--- | :--- | :--- |
| Planning a path | Path planning, global planning | |
| A* | A* search | A computer science term, widely used for robot path planning |
| Planning through unseen places as if passable | Optimistic planning in unknown environments, free-space assumption | |
| Planning again | Replanning | D* Lite is a way to make replanning faster; here A* is simply run again |
| Aiming at a point a little ahead on the path | Lookahead point of pure pursuit, carrot following | Close |
| Turning on the spot before driving | Rotate in place | |
| Looking for a free direction (reactive) | Gap following, Vector Field Histogram (VFH) | Close |
| Repeating the same mistake in a pocket open on one side | Local minimum, U-shaped trap | A known weakness of reactive methods |
| Backing up a little when it cannot get closer | Recovery behaviour; BackUp in Nav2 | |
| Clearing the map when it is judged broken | Clear costmap, a Nav2 recovery behaviour | |
| Checking that it moved a certain distance in a certain time | Progress checker | Nav2 has a mechanism with the same name |
| Arrival test (less than 0.12 m) | Goal tolerance | xy_goal_tolerance in Nav2 |
| Speed command | Velocity command; topic /cmd_vel | |

#### Exploration and landmarks

| Wording here | Robotics term | Notes |
| :--- | :--- | :--- |
| Frontier (free cells adjacent to cells not yet seen) | Frontier | A widely used term; ROS has the explore_lite package |
| Ignoring frontiers that are too small | Minimum frontier size | explore_lite has a setting with the same meaning |
| Giving up frontiers that cannot be reached | Frontier blacklisting | |
| No reachable frontier, so turning on the spot to look around | Rotate to observe; Spin in Nav2 recovery behaviours | |
| Finished checking the whole area | Exploration complete | |
| Goal marker (thin pole) | Landmark, target object | |
| Splitting laser points into objects at jumps in distance | Scan segmentation, breakpoint detection, jump distance | |
| Identifying a thin object as a pole | Feature extraction, object detection | |
| Deciding it is a pole after seeing it 3 times | Multi-frame confirmation | |
| Mistaking a wall end or a pillar corner for a pole | False positive | |
| Matching a newly seen pole to a pole seen earlier | Data association | |
| Recounting the poles and correcting the goal number, cancelling a recorded touch | Re-identification | Close |
| Remembering the positions of goals found | Object memory, semantic map | Close |

#### Testing and records

| Wording here | Robotics term | Notes |
| :--- | :--- | :--- |
| Referee (judges with the true position in Gazebo) | Ground truth evaluation | |
| True position | Ground truth | |
| Simulation time | Simulation time; use_sim_time in ROS 2 | |
| Real time is longer | Real-time factor (RTF) below 1 | Shown at the bottom of the Gazebo window |
| Seed (`--seed`) | Random seed | The same seed gives the same goal |
| Time out | Timeout | |
| Position recorded every second (CSV) | Trajectory record | |

### Common algorithms used

These are the algorithms, common in robotics and computing, that the rules here use. None of them uses an external library; they are written inside the rule programs (only NumPy is used, for array computation). The descriptions are of how they are used here, checked against the code.

| Algorithm | Rules | Where |
| :--- | :--- | :--- |
| 1. Dead reckoning | All | `on_odom` in common/nav_base.py |
| 2. Interpolating the position by time (binary search and linear interpolation) | gridmap, explore, missions | `pose_at` in common/nav_base.py |
| 3. Occupancy grid update (writing cells along each beam) | gridmap, explore, missions | `update_map` in navigators/gridmap/navigator.py |
| 4. Inflation (morphological dilation) | gridmap, explore, missions | `_dilate` in navigators/gridmap/navigator.py |
| 5. A* search | gridmap, explore, missions | `plan` in navigators/gridmap/navigator.py |
| 6. Path following towards a point ahead | gridmap, explore, missions | `drive` in navigators/gridmap/navigator.py |
| 7. Obstacle avoidance by trying directions in turn | reactive | `control` in navigators/reactive/navigator.py |
| 8. Frontier detection and connected components | explore, missions | `pick_frontier` in navigators/explore/navigator.py |
| 9. Breadth-first search (BFS) | explore, missions | `pick_frontier` in navigators/explore/navigator.py |
| 10. Scan segmentation (splitting at jumps in distance) | explore, missions | `detect_pole` in navigators/explore/navigator.py and missions/goals/navigator.py |
| 11. Grouping nearby observations and confirming after several | explore, missions | `add_candidate` in navigators/explore/navigator.py |

#### 1. Dead reckoning

- **In general**: the current position is found by adding up small amounts of movement (speed × time). Ships and aircraft have long used it; robots use the movement computed from wheel rotation (odometry). Each addition leaves some error, so the position drifts the longer the robot drives.
- **Here**: the forward speed from /odom is multiplied by the time step to get the distance moved, which is added in the direction of the heading. The heading comes from the gyro (/imu), not from the wheels, because the wheels slip when turning and a wheel-only heading drifted a lot (86° in a test).
- **Difference from the usual approach**: in ROS 2 the wheels and the gyro are often fused with a Kalman filter (the EKF of robot_localization). Here the heading comes from the gyro and the distance from the wheels, a simpler arrangement.

#### 2. Interpolating the position by time (binary search and linear interpolation)

- **In general**: in a sequence of records, the two on either side of a given time are found by binary search, and the value is obtained by joining them with a straight line (linear interpolation). It is often used to match the times of sensor readings and positions.
- **Here**: a laser scan arrives 0.02 to 0.12 seconds after it was measured. While the robot was turning, this delay made the walls fan out on the map. So up to 150 robot positions are kept, and the position at the time of the scan is interpolated. The heading is interpolated correctly across the −180°/180° boundary.

#### 3. Occupancy grid mapping

- **In general**: the floor is divided into cells; a cell hit by a laser beam becomes a little more "probably a wall", and a cell the beam passes through a little more "probably free" (the method shown by Elfes and Moravec in the 1980s). The probabilities are usually added and subtracted in log-odds form. The cells along a beam are often found with Bresenham's line algorithm.
- **Here**: 5 cm cells cover ±6 m around the start point. A hit cell gains 3, a cell passed through loses 1, and a cell at 4 or more is a wall. Values are clamped at upper and lower limits. Cells passed through are found by taking points every 4 cm along the beam. Points farther than 3.4 m are not written.
- **Difference from the usual approach**: a simplified form with integer addition and subtraction instead of log-odds. The amount added is larger than the amount subtracted, so a wall seen once does not easily disappear.

#### 4. Inflation (morphological dilation)

- **In general**: image-processing dilation thickens the wall cells by a fixed shape (here a circle), so that the robot can be treated as a point. This is the idea of the configuration space; the inflation layer of the Nav2 costmap works the same way.
- **Here**: inflation is done in two steps.
  - Up to the robot radius plus 8 cm, cells become impassable.
  - Up to 0.35 m from a wall, cells are passable, but passing them costs 5 times as much, so paths keep away from walls.
- The set of cell offsets inside the circle is prepared in advance, and the whole map is shifted by each offset and overlaid.

#### 5. A* search

- **In general**: a way to find the shortest path from start to goal on a map (shown by Hart, Nilsson and Raphael in 1968). It examines places in order of the smallest sum of "length so far" and "estimated length from here to the goal". If the estimate never exceeds the true length, the shortest path is guaranteed. It is Dijkstra's algorithm sped up with the estimate.
- **Here**: moves go in 8 directions (up, down, left, right and the diagonals), with a diagonal step counting as 1.414 cells. The estimate is the straight-line distance to the goal. The cost of each cell from step 4 is included in the accumulated path cost. Cells not yet seen are planned as passable. It replans every 0.5 seconds and whenever newly seen walls block the path.
- **Difference from the usual approach**: each replan searches from scratch; faster replanning methods such as D* Lite are not used.

#### 6. Path following towards a point ahead (close to pure pursuit)

- **In general**: the robot steers towards a point on the path a fixed distance ahead (the lookahead point). Pure pursuit is the well-known example; it computes the curvature of the arc through that point.
- **Here**: the robot aims at the point 0.35 m beyond the point on the path nearest to it. If the heading is off by more than 25°, it turns on the spot first; if less, it corrects the heading while driving.
- **Difference from the usual approach**: no arc curvature is computed; it simply turns towards the point ahead.

#### 7. Obstacle avoidance by trying directions in turn (reactive)

- **In general**: a direction in which the robot can move without collision is chosen from the current laser values only. Well-known examples are the Vector Field Histogram (VFH), which counts obstacles per direction, and Follow the Gap, which picks the middle of a gap.
- **Here**: directions from −120° to 120° in 5° steps are sorted by closeness to the goal direction, and the first one whose robot-wide corridor (half-width about 0.21 m) is free for 0.8 m ahead is chosen. Directions close to the previous choice are slightly preferred, to avoid dithering left and right. If no direction is free, it turns towards the direction with the most clearance. If it cannot get closer to the goal for 20 seconds, it backs up a little and turns.
- **Difference from the usual approach**: it simply tries candidate directions in turn. Without a map it may be unable to escape a local minimum.

#### 8. Frontier detection and connected components

- **In general**: free cells adjacent to cells not yet seen are called the frontier (frontier-based exploration, shown by Yamauchi in 1997). Connected frontier cells are grouped into clusters (connected components), and clusters that are too small are ignored.
- **Here**: a frontier cell is a free cell, not part of an inflated wall, with an unseen cell directly above, below, left or right. Cells connected in 8 directions (including diagonals) are grouped into one cluster by a stack-based depth-first search. Clusters smaller than 4 cells (such as pillar shadows) are ignored.

#### 9. Breadth-first search (BFS)

- **In general**: a search that examines places near the start first, spreading outward one step at a time. If every step has the same length, the first thing found is the nearest.
- **Here**: from the robot's cell, only passable cells are expanded up, down, left and right until a cell belonging to a large cluster from step 8 is found. That is the frontier nearest along a passable route (nearest by the length of the route around the walls, not by straight-line distance). Places too close (under 0.30 m) and places near frontiers given up earlier (under 0.4 m) are skipped.

#### 10. Scan segmentation (splitting at jumps in distance)

- **In general**: the laser points are examined in order and split where the measured range changes sharply between neighbouring laser beams, separating individual objects (breakpoint detection, jump-distance segmentation). The width and shape of each object tell what it is (feature extraction).
- **Here**:
  - **explore**: neighbouring beams whose distances differ by 6 cm or less belong to the same object. An object of 4 beams or fewer, with an apparent width of 9 cm or less and with the beams on both sides reaching at least 30 cm farther, is a pole candidate.
  - **missions/goals (three_goals)**: with poles 10 cm apart, beams passing between the two front poles hit the pole behind, and the method of explore cannot tell that rear pole apart as a separate pole. So a group of nearby objects is first found as one marker, and then split into individual poles at jumps in distance and counted.
- **Difference from the usual approach**: shapes are not fitted to lines or circles (line fitting, circle fitting); only width and depth are used.

#### 11. Grouping nearby observations and confirming after several (data association and confirmation)

- **In general**: deciding whether objects seen at different times are the same one is called data association; linking to the nearest one (nearest neighbour) is the simplest method. To avoid deciding on one misreading, confirming after several sightings (multi-frame confirmation, M-of-N) is also common.
- **Here**: a newly seen pole candidate within 0.20 m of an earlier candidate is treated as the same one, and the sightings are counted. After 3 sightings, if there are almost no wall cells in the map within 0.25 m (that is, it is not a wall end or a pillar corner), it is decided to be the goal pole. missions/three_goals also looks at the marker from a second direction at least 30° apart before touching it, and corrects the goal number if more poles turn up later.

### External packages, libraries and tools used

These are the things used here that were not written for this repository (ROS 2, Gazebo and TurtleBot3 packages, Python libraries, OS tools). How the robot moves (mapping, path planning, exploration, pole recognition) is all written here. The versions are those installed in WSL on the author's PC (checked 2026-12-16). How to install them and the overall versions are in "6. What is installed".

#### ROS 2, Gazebo and TurtleBot3 packages

| Module | Version | What it does | How it is used here |
| :--- | :--- | :--- | :--- |
| Gazebo Harmonic (`gz sim`) | 8.15.0 | Simulator that computes the physics of the robot and the world | Runs the world (world.sdf) and the robot; opens the Gazebo window |
| ros_gz_sim | 1.0.25 | Starts Gazebo from ROS 2 and adds or removes objects | Starting the world (`gz_sim.launch.py`); placing the goal marker (`ros2 run ros_gz_sim create`) |
| ros_gz_bridge | 1.0.25 | Connects Gazebo topics and ROS 2 topics | Passes /scan, /imu, /odom, /cmd_vel, /clock and /tf between Gazebo and ROS 2 (runs inside the turtlebot3_gazebo launch file) |
| turtlebot3_gazebo | 2.3.7 | Robot model, launch files and the original world for TurtleBot3 in Gazebo | Places the burger robot (`spawn_turtlebot3.launch.py`). The hexagon world is this package's original turtlebot3_world. Each world's launch.py is this package's turtlebot3_world.launch.py with only the world file changed |
| turtlebot3_description | 2.3.7 | The shape of TurtleBot3 (URDF) | Read by robot_state_publisher |
| robot_state_publisher | 3.3.4 | Publishes the coordinate transforms between the robot's parts (/tf) from its model (URDF) | Run so that RViz2 can show the robot |
| turtlebot3_teleop | 2.3.7 | Drives the robot with the keyboard | Terminal 2 of "1. Start" (`teleop_keyboard`) |
| turtlebot3_bringup | 2.3.7 | Starting the real robot, and RViz2 settings | Opens RViz2 in terminal 3 of "1. Start". goal_demo.sh uses its own rviz/goal_demo.rviz |
| RViz2 | 14.1.24 | Shows ROS 2 topics graphically | Shows the laser points, the map, the planned path and the goal marker |

Installed but not used: turtlebot3_navigation2 (Nav2) and turtlebot3_cartographer (SLAM), the standard ROS 2 tools for navigation and mapping, intended for stages 2 and 3 in "Rules".

#### ROS 2 Python parts and message types

| Module | What it does | How it is used here |
| :--- | :--- | :--- |
| rclpy (7.1.13) | Uses ROS 2 from Python | Makes each rule program a ROS 2 node that subscribes to and publishes messages on topics. `use_sim_time` uses Gazebo's clock. /scan and /imu are received with the sensor QoS (`qos_profile_sensor_data`) |
| sensor_msgs (LaserScan, Imu) | Types for sensor values | Receives /scan (laser distances) and /imu (gyro heading) |
| nav_msgs (Odometry, OccupancyGrid, Path) | Types for navigation | Receives wheel odometry on /odom; sends the map and the planned path to RViz2 |
| geometry_msgs (TwistStamped, PoseStamped) | Message types for poses and velocities | Sends velocity commands on /cmd_vel; represents path points |
| visualization_msgs (Marker) | Type for drawing shapes in RViz2 | Shows the goal marker in RViz2 on /goal_marker |
| launch, ament_index_python | Writing launch files, finding package locations | Each world's launch.py |
| gz.transport13, gz.msgs10 | Reads Gazebo topics directly from Python | The mission referee (referee.py) reads the robot's true position in Gazebo (not through ROS 2, so the robot's rule cannot see it) |

#### Python libraries

| Module | Version | What it does | How it is used here |
| :--- | :--- | :--- | :--- |
| NumPy | 1.26.4 | Array computation | Writes and inflates the grid map quickly, without per-cell loops |
| PyYAML | 6.0.1 | Reads YAML files | Reads world.yaml (the world's values) in common/world_spec.py |
| Pillow (PIL) | 10.2.0 | Creates images | Builds the shape of the "5garashi.com" lettering cut into the wall from an image of the text (common/make_polygon_world.py). The font is Ubuntu's DejaVu Sans Bold |
| Python standard library | Python 3.12 | The parts that come with Python | `heapq` (the A* queue), `collections.deque` (position history), `math`, `random` (goal positions), `argparse` (command options), `subprocess` (calling gz and ros2), `threading` (exclusive log writing), `xml.etree.ElementTree` (assembling world.sdf), `itertools`, `time`, `os`, `sys`, `importlib` |

#### OS tools

| Module | What it does | How it is used here |
| :--- | :--- | :--- |
| WSL2 (`wsl`, `wslpath`, calling `cmd.exe`) | Runs Ubuntu on Windows; calls Windows programs from Ubuntu | Starting everything with one line from PowerShell; opening the Windows log window from inside Ubuntu |
| Windows PowerShell 5.1 | Windows scripting | The log window (common/log_viewer.ps1) |
| bash, `pgrep`, `pkill`, `setsid`, `nohup` | Ubuntu's shell and tools to find, stop and detach processes | goal_demo.sh and run.sh stop the previous Gazebo and RViz2, start new ones and keep them running in the background |
| `ros2` commands (`ros2 topic`, `ros2 run`, `ros2 launch`, `ros2 daemon`) | Inspect and run ROS 2 | Waiting for start-up (whether a topic has appeared); checking values in the test tools (tools/) |
| `gz` commands (`gz model`, `gz service`) | Inspect and change Gazebo | Reading the robot's true position (tests); removing the goal marker |

### Overall flow

In ROS 2, programs (nodes) exchange values through named channels called "topics".

```text
goal_demo.sh --world WORLD --nav RULE
 ├─ worlds/WORLD/launch.py ── Gazebo (simulator)
 │     └─ the world (world.sdf and so on) + TurtleBot3 Burger
 ├─ RViz2 (with rviz/goal_demo.rviz: robot, /scan, goal marker, map, path)
 └─ navigators/RULE/navigator.py (the program that drives to the goal)

Robot in Gazebo ──/scan (distances measured by the laser)──→ navigator.py
                ──/odom (position and speed from the wheels)─→ navigator.py
                ──/imu (heading measured by the gyro)───────→ navigator.py
navigator.py ──/cmd_vel (velocity cmd)──────────────────→ robot in Gazebo
navigator.py ──/goal_marker (goal marker)───────────────→ RViz2
navigator.py ──/nav_map, /nav_path (map and path, gridmap)→ RViz2
```

### Other files

| File | Purpose |
| :--- | :--- |
| [scripts/goal_demo.sh](scripts/goal_demo.sh) | Stop → start the world → start RViz2 → drive to the goal with the rule, in one command, printing progress with times |
| [rviz/goal_demo.rviz](rviz/goal_demo.rviz) | RViz2 display settings: the TurtleBot3 defaults plus the goal marker (/goal_marker), the map (/nav_map) and the path (/nav_path). RViz2 may rewrite its settings file on exit, so goal_demo.sh uses a copy |
| [common/nav_base.py](common/nav_base.py) | Base of the rules: position from /odom and /imu, placing the goal marker, the 2-second display and the log, options, arrival and time-out judging, exit codes. Each rule inherits it and writes only `control()`. A rule that does not know the goal position sets `KNOWS_GOAL = False` and decides arrival by itself |
| [common/world_spec.py](common/world_spec.py) | Reads world.yaml: list of worlds, detecting the running world, inside-the-walls test, obstacles, start point, how to pick goals |
| [common/make_polygon_world.py](common/make_polygon_world.py) | Writes the regular pentagon wall, the corner pillars, the lettering and the walls joining pillars (`inner_walls`) from world.yaml into world.sdf |
| [common/goal_marker.py](common/goal_marker.py) | Places and removes the goal marker (red circle and pole) in Gazebo |
| [common/runlog.py](common/runlog.py) | Writes the event log: time, elapsed time, `[type]` and message on each line, to a file and the screen. The last line is `[end]` (`[終了]`) |
| [common/log_viewer.ps1](common/log_viewer.ps1) | A window (Windows PowerShell) that reads the log file while the robot runs and streams it, coloured by type. It stops at the `[end]` (`[終了]`) line |
| [common/log_viewer.sh](common/log_viewer.sh) | `open_viewer`, a function that opens that window from WSL without waiting. Does nothing when `VIEWER=0` (`--no-viewer`) |
| [ros2_env.sh](ros2_env.sh) | Makes ROS 2 usable and sets the robot model to `burger`. The source of `~/ros2_env.sh` in Ubuntu |
| [tools/verify_sim.sh](tools/verify_sim.sh) | Checks automatically that the world starts, messages arrive on /scan, the robot drives forward and RViz2 works (`bash tools/verify_sim.sh WORLD`) |
| [tools/verify_nav.sh](tools/verify_nav.sh) | Checks automatically, with the true position in Gazebo, that a rule really reaches the goal (`bash tools/verify_nav.sh --nav RULE WORLD SEED...`) |
| [tools/verify_robot_profile.py](tools/verify_robot_profile.py) | Checks without Gazebo how robot settings are chosen, the values the rules read and the type of the velocity command (`python3 tools/verify_robot_profile.py`) |
| [TESTING.md](TESTING.md) | How to check, and the records of checks (Japanese) |
| [CHANGELOG.md](CHANGELOG.md), `VERSION` | Changes in each version, and the current version |
| [LICENSE](LICENSE), [NOTICE](NOTICE), [LICENSES/](LICENSES/) | Licences ("License" below) |
| `.github/workflows/` | On GitHub, checks that the version numbers agree, and creates a tag and a Release when the version is raised |

### License

The launch.py and world.sdf files of worlds/pentagon and worlds/five, and rviz/goal_demo.rviz, made from original TurtleBot3 files (Apache-2.0), are under Apache-2.0. Hiwonder's shape data (robots/mentorpi_m1/description) is under Hiwonder's MIT licence. Everything else is MIT. Each file states its licence at the top.

| File | Contents |
| :--- | :--- |
| [LICENSE](LICENSE) | The MIT licence for the parts written in this repository |
| [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt) | The text of Apache-2.0 |
| [NOTICE](NOTICE) | Files derived from other projects, with their sources and licences |
| [robots/mentorpi_m1/description/LICENSE](robots/mentorpi_m1/description/LICENSE) | Hiwonder's MIT licence |

## 9. Adding worlds and rules

### Adding a world

1. Copy the folder of a similar world and give it a new name (for example `cp -r worlds/pentagon worlds/square`). Use lower-case letters; the name is what goal_demo.sh takes with `--world`.
2. In world.yaml, set `name` to the folder name and `gz_model` to the world's model name (not used by any other world), and change the shape values (`wall`, `pillars` and so on) and `spawn`.
3. Run make_world.py to build world.sdf. For a regular pentagon outer wall, the shared builder (common/make_polygon_world.py) works as it is. To join pillars with walls, write `inner_walls` in world.yaml as in five. Other outer shapes need a new builder.
4. Write the world's specification in README.md.
5. Check it: `bash tools/verify_sim.sh square`, `bash tools/verify_nav.sh square 1 2 3`.
6. Add a line to "Worlds" in this README, and update the CHANGELOG and the version.

The rule programs need no changes: they read the goal choice and the start point from world.yaml.

### Switching and adding robots

The robot's size, speed and topic names and types are written in the YAML files in [robots/](robots/README.en.md). Choose one with `--robot NAME` on navigator.py or with the `ROBOT_PROFILE` environment variable. The default is TurtleBot3 burger in Gazebo (`turtlebot3_burger`). The settings for the Waveshare UGV Rover (`ugv_rover`) are provisional values not yet checked on the real robot. For the Hiwonder MentorPi M1 (`mentorpi_m1`), the topics and laser orientation were checked and the radius was measured on the real robot (2026-12-27), and the distance moved is measured with `/odom_rf2o`, which is computed from the LiDAR (3.5.0); the laser position and speeds are still provisional.

The MentorPi M1 can also run in Gazebo. Add `--robot mentorpi_m1_sim` to a start script (`scripts/goal_demo.sh`, `missions/goals/run.sh`) to place a MentorPi M1 instead of TurtleBot3 in the world (pentagon or five); the rules then use the same settings. How the model is built is in [robots/mentorpi_m1/README.en.md](robots/mentorpi_m1/README.en.md).

Choosing a real robot (`simulated: false`) switches the rules to real-robot mode. The world is given with `--world` (for example `room`), and the Gazebo markers, fences and referee are not used. The goal position is written to the log as "○ m forward and ○ m left of the start point"; a person places the pole and also checks the result. The three rules in navigators/ and missions/goals support this mode. How to run on the MentorPi M1 is in [robots/README.en.md](robots/README.en.md).

### Adding or changing a rule

- **Small fixes** (tuning values, dealing with a problem): fix it in the same folder and note it in the README's "problems encountered" section and the CHANGELOG.
- **When the approach changes** (using a map, learning and so on): make a new folder (for example `navigators/slam_nav2/`). Keep the old rule so that both can be compared in the same world with the same seeds.

A new rule folder contains:

1. `navigator.py`: inherits `BaseNavigator` from common/nav_base.py and describes the motion in `control(t, dist)`, which is called every 0.1 seconds. It ends with `sys.exit(nav_base.run(CLASS, DESCRIPTION))`. nav_base handles the options (`--seed`, `--goal X Y`, `--world`, `--time-limit`, `--log-dir`, `--log-name`), position estimation, the goal marker, the display, the log (`[setup]`, `[start]`, `[status]`, `[arrived]`, `[result]`, `[end]`; written in Japanese in the code and translated by common/i18n.py) and the exit codes (0 arrived, 1 timed out, 2 could not start). Write rule events with `self.log('type', 'message')`; when using a new type, add its colour to common/log_viewer.ps1.
2. `README.md`: what the robot knows and does not know, how it moves, how to use it, problems encountered.

To check it, run `bash tools/verify_nav.sh --nav NEW_NAME pentagon 1 2 3` (`goal:X,Y` can be given instead of a seed to fix the goal) and add a line to "Rules" in this README.

## 10. Command examples (all options)

Examples with the available options, and what each means. Type each as one line in Windows PowerShell or Command Prompt. Inside Ubuntu, drop the leading `wsl -d Ubuntu-24.04 --` and start from `bash /mnt/c/...`. Every option can be omitted unless marked as required; the "Default" column shows what is used then.

Every script stops any running Gazebo, RViz2, teleop_keyboard and earlier rule program, then starts again. The log window opens automatically.

### Go to one goal (scripts/goal_demo.sh)

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world five --nav explore --seed 3 --time-limit 300
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/scripts/goal_demo.sh --world pentagon --nav gridmap --goal 1.5 1.0 --time-limit 300 --no-viewer
```

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `--world NAME` | The world: `pentagon` (regular pentagon), `five` (the "5" with pillars joined by walls), `hexagon` (the original TurtleBot3 world) | `pentagon` |
| `--nav NAME` | The robot rule: `gridmap`, `explore` or `reactive` ("How the rules differ" in section 3) | `gridmap` |
| `--seed NUMBER` | Random seed. The same number gives the same goal, even with another rule, so rules can be compared | A different goal each time |
| `--goal X Y` | Place the goal here (world coordinates, m) instead of at random. Takes priority over `--seed`. With explore, only the marker pole is placed here; the coordinates are not passed to the robot's rule | Random |
| `--time-limit SECONDS` | Stop with a time-out if the goal is not reached within this time (simulation time) | 300 |
| `--speed SPEED` | Forward speed limit [m/s] (0.05 up to the profile's `speed_limit`, 0.40 for burger and MentorPi M1 in Gazebo; on a real robot, up to the profile's `max_speed`). `--speed max` uses that upper limit. Below 0.20 m/s, timeouts such as the unreachable-frontier timeout are stretched in proportion. The environment variable `ROBOT_SPEED` does the same | `max_speed` in the robot profile (burger 0.20, MentorPi M1 0.15) |
| `--no-viewer` | Do not open the log window | Opens |
| `--robot NAME` | The robot placed in Gazebo: `turtlebot3_burger` or `mentorpi_m1_sim` (Hiwonder MentorPi M1). The world must be pentagon or five | `turtlebot3_burger` |
| `--lang ja` | Show the messages (terminal, log window, log file) in Japanese. `--lang en` for English. The environment variable `GOALNAV_LANG` does the same | English |

- **First example**: in the "5" world, explore searches for the goal of seed 3, stopping if it does not arrive within 300 seconds.
- **Second example**: in the regular pentagon world, gridmap drives to the goal at (1.5, 1.0). No log window is opened.
- **Log**: kept in `C:\5garashi.com.programs\ros2GoalNavigation\logs\RULE-DATETIME.log`.
- **World name only**: `goal_demo.sh five` also works, without `--world`.

### Two goals (missions/two_goals/run.sh)

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh --world five --seed 1 --time-limit 600
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/two_goals/run.sh --world five --g1 0.3 2.1 --g2 0.7 -2.0 --time-limit 600 --no-viewer
```

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `--world NAME` | The world (as above) | `five` |
| `--seed NUMBER` | Random seed. The same number places G1 and G2 the same way | A different placement each time |
| `--g1 X Y`, `--g2 X Y` | Place G1 and G2 here (world coordinates, m). Give both together. The coordinates are not passed to the robot's rule | Random |
| `--time-limit SECONDS` | Stop with a time-out if not completed within this time (simulation time) | 600 |
| `--speed SPEED` | Forward speed limit [m/s] (0.05 up to the profile's `speed_limit`, 0.40 for burger and MentorPi M1 in Gazebo; on a real robot, up to the profile's `max_speed`). `--speed max` uses that upper limit. Below 0.20 m/s, timeouts such as the unreachable-frontier timeout are stretched in proportion. The environment variable `ROBOT_SPEED` does the same | `max_speed` in the robot profile (burger 0.20, MentorPi M1 0.15) |
| `--no-viewer` | Do not open the log window | Opens |
| `--lang ja` | Show the messages (terminal, log window, log file) in Japanese. `--lang en` for English. The environment variable `GOALNAV_LANG` does the same | English |

- **First example**: in the "5" world, with the placement of seed 1, touch G1 → G2 in order.
- **Second example**: place G1 at (0.3, 2.1) and G2 at (0.7, −2.0). No log window is opened.
- **Log**: kept in `C:\5garashi.com.programs\ros2GoalNavigation\missions\goals\logs\DATETIME.log` (since 3.0.0).
- **What it does**: two_goals/run.sh only runs goals/run.sh with `--count 2 --all-present --time-limit 600`. If the same argument is given more than once, the last one takes precedence (for example `--time-limit 900`). The other options of goals (such as `--robot`) can also be given.

### Up to three goals (missions/three_goals/run.sh)

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --seed 3 --spacing 0.10 --time-limit 900
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --g1 0.3 2.1 --g3 0.5 -1.5 --spacing 0.20 --time-limit 900 --no-viewer
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --none
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/three_goals/run.sh --world five --seed 3 --speed 0.40
```

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `--world NAME` | The world (as above) | `five` |
| `--seed NUMBER` | Random seed. The same number places the same goals at the same positions | A different placement each time |
| `--g1 X Y`, `--g2 X Y`, `--g3 X Y` | Place that goal here (world coordinates, m). If any is given, only the given goals are placed. The coordinates are not passed to the robot's rule | Random (each placed with a 70% chance) |
| `--none` | Place no goal at all, to test whether the robot checks the whole area, concludes there are none and stops | Random |
| `--spacing M` | Centre-to-centre spacing of the poles within the G2 and G3 markers (centre to centre, m), 0.10 to 0.25 | 0.20 |
| `--time-limit SECONDS` | Stop with a time-out if not finished within this time (simulation time) | 900 |
| `--speed SPEED` | Forward speed limit [m/s] (0.05 up to the profile's `speed_limit`, 0.40 for burger and MentorPi M1 in Gazebo; on a real robot, up to the profile's `max_speed`). `--speed max` uses that upper limit. Below 0.20 m/s, timeouts such as the unreachable-frontier timeout are stretched in proportion. The environment variable `ROBOT_SPEED` does the same | `max_speed` in the robot profile (burger 0.20, MentorPi M1 0.15) |
| `--no-viewer` | Do not open the log window | Opens |
| `--lang ja` | Show the messages (terminal, log window, log file) in Japanese. `--lang en` for English. The environment variable `GOALNAV_LANG` does the same | English |

- **First example**: in the "5" world, with the placement of seed 3 and poles 10 cm apart, touch the placed goals in order.
- **Second example**: place G1 at (0.3, 2.1) and G3 at (0.5, −1.5), and no G2, to test whether the robot skips G2 and touches G1 → G3. No log window is opened.
- **Third example**: run with no goals placed.
- **Fourth example**: with the placement of seed 3, run with the forward speed limit at 0.40 m/s (twice the default). `--speed max` does the same (burger's `speed_limit`).
- **Log**: kept in `C:\5garashi.com.programs\ros2GoalNavigation\missions\goals\logs\DATETIME.log` (since 3.0.0). The position every second is kept in a `.csv` file of the same name.
- **What it does**: three_goals/run.sh only runs goals/run.sh without adding any arguments of its own (`--count` defaults to 3 in goals). The other options of goals (such as `--robot`) can also be given.

### Choose the number of goals, whether coordinates are passed, and how to move (missions/goals/run.sh)

```powershell
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 2 --all-present --known --nav gridmap --fence 2 --seed 1 --spacing 0.20 --time-limit 900
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 2 --all-present --known --no-pole --seed 1
wsl -d Ubuntu-24.04 -- bash /mnt/c/5garashi.com.programs/ros2GoalNavigation/missions/goals/run.sh --world five --count 1 --all-present --nav reactive --wander wall --give-up 300 --seed 1 --no-viewer
```

The first line passes the coordinates of two goals to the robot's rule and surrounds G2 with a fence; after touching G1, the robot judges G2 unreachable and stops. In the second line no poles are placed; the robot touches each goal using only the coordinates given. The third line passes no coordinates and builds no map, and searches for G1 by following the walls.

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `--count N` | Number of goals (1 to 3) | 3 |
| `--all-present` | Always place every goal | Each placed with a 70% chance |
| `--known` | Pass the coordinates of the placed goals to the robot's rule | Not passed (the robot searches) |
| `--no-pole` | Place no poles, only the circles on the floor. Use with `--known` | Poles placed |
| `--nav gridmap`, `--nav reactive` | Build a map (gridmap) or not (reactive) | gridmap |
| `--wander random`, `--wander wall` | How reactive wanders when searching (moving randomly or following a wall) | random |
| `--give-up SECONDS` | With reactive, the time limit for one goal | 300 |
| `--fence NUMBERS` | Goals to surround with a fence (for example `2`, `1,3`) | None |
| `--g1 X Y` to `--g3 X Y`, `--none`, `--seed`, `--spacing`, `--world`, `--no-viewer` | As in three_goals | As in three_goals |
| `--time-limit SECONDS` | Time-out | 900 for gridmap; for reactive, "number of goals × `--give-up` + 300" |
| `--speed SPEED` | Forward speed limit [m/s] (0.05 up to the profile's `speed_limit`, 0.40 for burger and MentorPi M1 in Gazebo; on a real robot, up to the profile's `max_speed`). `--speed max` uses that upper limit. Below 0.20 m/s, timeouts such as the unreachable-frontier timeout are stretched in proportion. The environment variable `ROBOT_SPEED` does the same | `max_speed` in the robot profile (burger 0.20, MentorPi M1 0.15) |
| `--robot NAME` | The robot placed in Gazebo: `turtlebot3_burger` or `mentorpi_m1_sim` (Hiwonder MentorPi M1). The world must be pentagon or five | `turtlebot3_burger` |
| `--lang ja` | Show the messages (terminal, log window, log file) in Japanese. `--lang en` for English. The environment variable `GOALNAV_LANG` does the same | English |

How this relates to the earlier tasks, and the detailed rules, are in [missions/goals/README.en.md](missions/goals/README.en.md).

### View an earlier log in the window (common/log_viewer.ps1)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path C:\5garashi.com.programs\ros2GoalNavigation\logs\explore-20261216-011729.log -NoStatus -AutoClose
```

| Option | Meaning | Default |
| :--- | :--- | :--- |
| `-Path FILE` | The log file to view (required) | — |
| `-NoStatus` | Hide the `[status]` (`[状態]`) lines written every 2 seconds | Shown |
| `-AutoClose` | Close the window 15 seconds after the `[end]` (`[終了]`) line | Stays open until Enter is pressed |
| `-Lang ja` | Show the window's own messages in Japanese (the log lines are shown as written) | `en` |

### Automatic checks (inside Ubuntu)

Use the test tools inside Ubuntu after moving to `/mnt/c/5garashi.com.programs/ros2GoalNavigation`. What they check is in [TESTING.md](TESTING.md) (Japanese).

```bash
bash tools/verify_sim.sh pentagon
bash tools/verify_nav.sh --nav gridmap five 1 2 3
SPACING=0.10 bash missions/three_goals/verify.sh --no-rviz five 1 2 3
OPTS="--count 2 --all-present --known" bash missions/goals/verify.sh --no-rviz five 1
```

| Command | Meaning |
| :--- | :--- |
| `tools/verify_sim.sh WORLD` | Starts the world and checks that the robot drives, messages arrive on /scan and RViz2 works. Without a world, `hexagon` |
| `tools/verify_nav.sh --nav RULE WORLD SEED…` | Runs the rule once for each listed seed's goal and checks that it arrives. Without arguments, `--nav reactive pentagon 1 2 3` |
| `missions/three_goals/verify.sh --no-rviz WORLD SEED…` | Runs three_goals (calls the verify.sh of goals without adding any arguments of its own) once for each listed seed and checks the referee's verdict. `--no-rviz` opens neither RViz2 nor the log window. A leading `SPACING=0.10` changes the pole spacing. If omitted, it defaults to `five 1 2 3` (world five, seeds 1, 2 and 3) |
| `missions/goals/verify.sh --no-rviz WORLD SEED…` | Checks goals the same way. A leading `OPTS="..."` passes the rule options (`--count`, `--known` and so on) |

---

**Author**: 5garashi.com Design Office
**Last updated**: 2026-12-27 JST
