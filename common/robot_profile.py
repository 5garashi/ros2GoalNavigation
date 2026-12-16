# ファイル名 / File: common/robot_profile.py
# 概要 / Description: robots/<名前>.yaml (ロボットの設定) を読む。--robot 名前 か、環境変数 ROBOT_PROFILE で選ぶ。--speed で進む速さの上限を変える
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

--speed V (or the environment variable ROBOT_SPEED; --speed wins) sets the
forward speed limit max_speed [m/s] for this run. It is removed from sys.argv
in the same way. V must be between SPEED_MIN and the profile's speed_limit
(max_speed when the profile has no speed_limit, so a real robot can only be
slowed down unless its profile allows more). --speed max uses speed_limit.
hw_max_speed (optional) is the manufacturer's stated top speed, for reference only.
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
SPEED_MIN = 0.05            # --speed の下限 [m/s]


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


def _take(argv, opt):
    """Remove --opt VALUE or --opt=VALUE from argv and return VALUE (None if absent)."""
    for i, a in enumerate(argv[1:], 1):
        if a == opt and i + 1 < len(argv):
            v = argv[i + 1]
            del argv[i:i + 2]
            return v
        if a.startswith(opt + '='):
            del argv[i]
            return a.split('=', 1)[1]
    return None


def set_speed(p, text):
    """Set the forward speed limit from --speed / ROBOT_SPEED (checked against the profile)."""
    limit = p.get('speed_limit', p['max_speed'])
    if text.strip().lower() == 'max':
        v = limit                                       # このロボットで走らせてよい上限
        p['speed_max'] = True
    else:
        try:
            v = float(text)
        except ValueError:
            v = None
    if v is None or not SPEED_MIN <= v <= limit:
        sys.exit(tr(f'中止: --speed は {SPEED_MIN:.2f}〜{limit:.2f} m/s の数か max で指定してください（{p["name"]} の上限は {limit:.2f}）: {text}',
                    f'Aborted: --speed must be a number from {SPEED_MIN:.2f} to {limit:.2f} m/s, or max (the limit for {p["name"]} is {limit:.2f}): {text}'))
    p['max_speed'] = v
    p['speed_set'] = True


def _select():
    argv = sys.argv
    name = _take(argv, '--robot') or os.environ.get('ROBOT_PROFILE') or DEFAULT
    speed = _take(argv, '--speed') or os.environ.get('ROBOT_SPEED')
    p = load(name)
    p['default_speed'] = p['max_speed']
    p['speed_set'] = False
    p['speed_max'] = False
    p.setdefault('hw_max_speed', None)                  # メーカーの公表値 (参考。走りには使わない)
    if speed:
        set_speed(p, speed)
    return p


PROFILE = _select()
