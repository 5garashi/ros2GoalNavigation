# ファイル名 / File: navigators/nav2/bringup.launch.py
# 概要 / Description: 実機 MentorPi M1 で、slam_toolbox (地図作り) と Nav2 (道の計画と走行) を起動する (段階 1)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-30
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (ロボットのコンテナの中。ロボットの起動 (センサー・EKF) が動いていること):
#   ros2 launch /home/ubuntu/shared/ros2GoalNavigation/navigators/nav2/bringup.launch.py
# 速さの指令は /controller/cmd_vel に出す (ロボットが受け取るのはここだけ。robots/mentorpi_m1.yaml)。
# 遅い指令は cmd_lift.py が、車輪が回り出す速さまで引き上げてから渡す (2027-01-02)。
"""Start slam_toolbox and the Nav2 servers for the real MentorPi M1, sending velocities to /controller/cmd_vel."""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = os.path.join(HERE, 'nav2_params.yaml')
SLAM = os.path.join(HERE, 'slam_params.yaml')


def generate_launch_description():
    nav = [('cmd_vel', 'cmd_vel_nav')]
    return LaunchDescription([
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[SLAM]),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[PARAMS], remappings=nav),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[PARAMS]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=[PARAMS], remappings=nav),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[PARAMS]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=[PARAMS],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_lift')]),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'cmd_lift.py')], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[PARAMS]),
    ])
