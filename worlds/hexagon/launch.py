# ファイル名 / File: worlds/hexagon/launch.py
# 概要 / Description: TurtleBot3 の元の世界 (turtlebot3_world、六角形の壁) を起動する。出発点は world.yaml から読む
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):
#   ros2 launch /mnt/c/5garashi.com.programs/ros2GoalNavigation/worlds/hexagon/launch.py
# turtlebot3_gazebo の turtlebot3_world.launch.py をそのまま呼ぶ (世界はこのフォルダーでは作らない)。

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'common'))
import world_spec  # noqa: E402


def generate_launch_description():
    sx, sy, _ = world_spec.spawn(world_spec.load(os.path.basename(HERE)))
    tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch',
                       'turtlebot3_world.launch.py')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(tb3),
        launch_arguments={'x_pose': str(sx), 'y_pose': str(sy)}.items())])
