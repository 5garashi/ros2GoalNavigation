# ファイル名 / File: worlds/pentagon/launch.py
# 概要 / Description: 正五角形の壁の世界 (world.sdf) でロボットを起動する (環境変数 ROBOT_PROFILE で選ぶ。省略時は TurtleBot3 burger)。出発点は world.yaml から読む
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: Apache-2.0
# SPDX-License-Identifier: Apache-2.0
# 元 / Based on: turtlebot3_gazebo の turtlebot3_world.launch.py (ROBOTIS, Apache-2.0)。世界のファイルだけを替えた。
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py
#   ROBOT_PROFILE=mentorpi_m1_sim ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/pentagon/launch.py   # MentorPi M1

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'common'))
import robot_spawn  # noqa: E402
import world_spec  # noqa: E402


def generate_launch_description():
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    sx, sy, _ = world_spec.spawn(world_spec.load(os.path.basename(HERE)))
    x_pose = LaunchConfiguration('x_pose', default=str(sx))
    y_pose = LaunchConfiguration('y_pose', default=str(sy))

    world = os.path.join(HERE, 'world.sdf')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s -v2 ', world], 'on_exit_shutdown': 'true'}.items()
    )
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g -v2 ', 'on_exit_shutdown': 'true'}.items()
    )
    ld = LaunchDescription()
    # ロボットの部品を探す場所は、gz sim が動き出す前に足す
    ld.add_action(robot_spawn.resource_path())
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    # ロボット: 環境変数 ROBOT_PROFILE で選ぶ (省略時は TurtleBot3 burger)。ロボットのルールと同じ変数
    for action in robot_spawn.actions(x_pose, y_pose, use_sim_time):
        ld.add_action(action)
    return ld
