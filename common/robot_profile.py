# ファイル名 / File: common/robot_profile.py
# 概要 / Description: robots/<名前>.yaml (ロボットの設定) を読む。--robot 名前 か、環境変数 ROBOT_PROFILE で選ぶ
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Robot profiles: topics, message types, size and speed limits of one robot.

The profile is chosen once, when this module is first imported, so that the
navigators can keep module-level constants (ROBOT_R, V_MAX ...):
  1. --robot NAME on the command line (removed from sys.argv here, so the
     navigators' own argument parsers do not see it),
  2. else the environment variable ROBOT_PROFILE,
  3. else DEFAULT (turtlebot3_burger, the Gazebo robot).
"""
import os
import sys

import yaml

from i18n import tr

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
ROBOTS_DIR = os.path.join(ROOT, 'robots')
DEFAULT = 'turtlebot3_burger'
KEYS = ('label', 'simulated', 'radius', 'lidar_x', 'lidar_height', 'max_speed', 'max_turn',
        'accel', 'turn_accel', 'topics')
TOPIC_KEYS = ('cmd_vel', 'cmd_vel_type', 'odom', 'scan', 'imu')


def names():
    """Names of the robot profiles (robots/<name>.yaml)."""
    return sorted(f[:-5] for f in os.listdir(ROBOTS_DIR) if f.endswith('.yaml'))


def load(name):
    path = os.path.join(ROBOTS_DIR, name + '.yaml')
    if not os.path.isfile(path):
        sys.exit(tr(f'中止: ロボットの設定 {name} がありません。選べるもの: {", ".join(names())}', f'Aborted: there is no robot profile {name}. Profiles: {", ".join(names())}'))
    with open(path, encoding='utf-8') as f:
        p = yaml.safe_load(f)
    missing = [k for k in KEYS if k not in p] + [f'topics.{k}' for k in TOPIC_KEYS if k not in p.get('topics', {})]
    if missing:
        sys.exit(tr(f'中止: ロボットの設定 {path} に、次の項目がありません: {", ".join(missing)}', f'Aborted: the robot profile {path} lacks these items: {", ".join(missing)}'))
    if p['topics']['cmd_vel_type'] not in ('Twist', 'TwistStamped'):
        sys.exit(tr(f'中止: {path} の topics.cmd_vel_type は Twist か TwistStamped にしてください', f'Aborted: topics.cmd_vel_type in {path} must be Twist or TwistStamped'))
    p.setdefault('gz_model', 'burger' if p['simulated'] else None)   # Gazebo の中のモデルの名前
    p['name'] = name
    return p


def _select():
    name = os.environ.get('ROBOT_PROFILE') or DEFAULT
    argv = sys.argv
    for i, a in enumerate(argv[1:], 1):
        if a == '--robot' and i + 1 < len(argv):
            name = argv[i + 1]
            del argv[i:i + 2]
            break
        if a.startswith('--robot='):
            name = a.split('=', 1)[1]
            del argv[i]
            break
    return load(name)


PROFILE = _select()
