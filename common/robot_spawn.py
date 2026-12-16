# ファイル名 / File: common/robot_spawn.py
# 概要 / Description: 世界の起動のファイルから使う、Gazebo にロボットを置く部分 (環境変数 ROBOT_PROFILE で選ぶ)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Launch actions that put the selected robot into Gazebo.

The robot is chosen with the ROBOT_PROFILE environment variable (robots/<name>.yaml), the same
variable the robot's rules read, so the world and the rules use the same robot.
  - gz_model burger:   TurtleBot3 burger from turtlebot3_gazebo (as before)
  - gz_model mentorpi: robots/mentorpi_m1 (model.sdf, bridge.yaml, and a URDF for RViz2)
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from i18n import tr

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
ROBOTS = os.path.join(ROOT, 'robots')


def profile():
    name = os.environ.get('ROBOT_PROFILE') or 'turtlebot3_burger'
    path = os.path.join(ROBOTS, name + '.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(tr(f'ロボットの設定 {name} がありません (ROBOT_PROFILE)', f'There is no robot profile {name} (ROBOT_PROFILE)'))
    with open(path, encoding='utf-8') as f:
        p = yaml.safe_load(f)
    if not p.get('simulated'):
        raise RuntimeError(tr(f'{name} は実物のロボットの設定です。Gazebo では、simulated: true の設定を選んでください', f'{name} is a profile for a real robot. In Gazebo, choose a profile with simulated: true'))
    p['name'] = name
    return p


def _mentorpi_urdf():
    """URDF for robot_state_publisher (RViz2). Same frames and positions as model.sdf."""
    mesh = 'file://' + os.path.join(ROBOTS, 'mentorpi_m1', 'description', 'meshes')

    def wheel(n, x, y):
        return f'''
  <link name="wheel_{n}_Link"><visual><origin rpy="1.5708 0 0"/>
    <geometry><cylinder radius="0.0325" length="0.0344"/></geometry></visual></link>
  <joint name="wheel_{n}_Joint" type="continuous"><parent link="base_link"/><child link="wheel_{n}_Link"/>
    <origin xyz="{x} {y} -0.0184"/><axis xyz="0 1 0"/></joint>'''
    return f'''<?xml version="1.0"?>
<robot name="mentorpi">
  <link name="base_footprint"/>
  <link name="base_link"><visual><geometry><mesh filename="{mesh}/base_link.STL"/></geometry></visual></link>
  <joint name="base_joint" type="fixed"><parent link="base_footprint"/><child link="base_link"/>
    <origin xyz="0 0 0.0509"/></joint>
  <link name="lidar_frame"><visual><geometry><mesh filename="{mesh}/lidar_Link.STL"/></geometry></visual></link>
  <joint name="lidar_joint" type="fixed"><parent link="base_link"/><child link="lidar_frame"/>
    <origin xyz="-0.012242 0 0.0925"/></joint>
  <link name="depth_cam"><visual><geometry><mesh filename="{mesh}/cam_Link.STL"/></geometry></visual></link>
  <joint name="cam_joint" type="fixed"><parent link="base_link"/><child link="depth_cam"/>
    <origin xyz="0.061376 0 0.051154"/></joint>
  <link name="imu_link"/>
  <joint name="imu_joint" type="fixed"><parent link="base_link"/><child link="imu_link"/></joint>
  {wheel('lf', 0.0673, 0.0759)}{wheel('rf', 0.0673, -0.0759)}{wheel('lb', -0.0673, 0.0759)}{wheel('rb', -0.0673, -0.0759)}
</robot>'''


def actions(x, y, use_sim_time):
    """Launch actions that spawn the robot at (x, y) and bridge its topics to ROS 2."""
    p = profile()
    model = p.get('gz_model', 'burger')
    if model == 'burger':
        tb3 = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
        return [
            # ロボットの部品 (model://turtlebot3_...) を探す場所。元の起動のファイルと同じ
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                      os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(tb3, 'spawn_turtlebot3.launch.py')),
                launch_arguments={'x_pose': x, 'y_pose': y}.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(tb3, 'robot_state_publisher.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time}.items()),
        ]
    if model == 'mentorpi':
        d = os.path.join(ROBOTS, 'mentorpi_m1')
        return [
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'mentorpi', '-file', os.path.join(d, 'model.sdf'),
                            '-x', x, '-y', y, '-z', '0.01']),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['--ros-args', '-p', f'config_file:={os.path.join(d, "bridge.yaml")}']),
            Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                 parameters=[{'use_sim_time': True, 'robot_description': _mentorpi_urdf()}]),
        ]
    raise RuntimeError(tr(f'gz_model {model} を置く方法がありません (common/robot_spawn.py)', f'No spawn method for gz_model {model} (common/robot_spawn.py)'))


def resource_path():
    """GZ_SIM_RESOURCE_PATH entry so that model://mentorpi_m1/... resolves. Must be set before gz sim starts."""
    return AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ROBOTS)
