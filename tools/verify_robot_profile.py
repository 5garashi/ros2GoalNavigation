# ファイル名 / File: tools/verify_robot_profile.py
# 概要 / Description: ロボットの設定 (robots/<名前>.yaml) の選び方と、ルールが読む値を、Gazebo を使わずに確かめる
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内、source ~/ros2_env.sh の後 / in Ubuntu after sourcing ROS 2):
#   python3 tools/verify_robot_profile.py
# 最後に RESULT: OK か RESULT: NG を出す。終了コードは OK なら 0、NG なら 1。
"""Checks of the robot profiles without Gazebo.

Each case runs in a fresh Python process (the profile is chosen once, at import):
  - the default profile gives the values (nav_base, gridmap, reactive and
    missions/goals) that were written in the code before
    the profiles existed (so the Gazebo behaviour does not change),
  - --robot NAME, --robot=NAME and ROBOT_PROFILE choose the profile, --robot wins,
    and --robot is removed from the arguments the navigators parse,
  - an unknown name stops with the list of profiles,
  - the velocity command is built as TwistStamped or Twist, as the profile says.
"""
import json
import os
import subprocess
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

# これまでプログラムに直接書いていた値 (1.15.0 まで) / values before the profiles
BURGER = {'radius': 0.105, 'lidar_x': -0.032, 'acc_v': 0.5, 'acc_w': 1.0, 'grid_v': 0.20,
          'inflate': 0.185, 'react_v': 0.20, 'react_w': 1.5, 'corridor': 0.205, 'wander_v': 0.18,
          'topics': {'cmd_vel': '/cmd_vel', 'cmd_vel_type': 'TwistStamped', 'odom': '/odom',
                     'scan': '/scan', 'imu': '/imu'},
          'sim': True, 'msg': 'TwistStamped'}

PROBE = r'''
import importlib.util, json, os, sys
ROOT = sys.argv.pop(1)
sys.path.insert(0, os.path.join(ROOT, 'common'))
def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); sys.modules[name] = m; spec.loader.exec_module(m); return m
import nav_base
g = load('gridmap_nav', os.path.join(ROOT, 'navigators/gridmap/navigator.py'))
r = load('reactive_nav', os.path.join(ROOT, 'navigators/reactive/navigator.py'))
gl = load('goals_nav', os.path.join(ROOT, 'missions/goals/navigator.py'))
import rclpy
rclpy.init()
class Probe(nav_base.BaseNavigator):
    def control(self, t, dist):
        pass
n = Probe((1.0, 0.0), (0.0, 0.0), 10)
sent = []
n.pub = type('P', (), {'publish': lambda self, m: sent.append(m)})()
n.send(0.1, 0.2, ramp=False)
m = sent[0]
tw = m.twist if hasattr(m, 'twist') else m
sim = n.get_parameter('use_sim_time').value
n.destroy_node(); rclpy.shutdown()
print('JSON' + json.dumps({
    'name': nav_base.ROBOT['name'], 'radius': nav_base.ROBOT_R, 'lidar_x': nav_base.SCAN_X,
    'acc_v': nav_base.ACC_V, 'acc_w': nav_base.ACC_W, 'grid_v': g.V_MAX, 'inflate': round(g.INFLATE, 3),
    'react_v': r.V_MAX, 'react_w': r.W_MAX, 'corridor': round(r.CORRIDOR, 3),
    'wander_v': round(gl.WANDER_V, 3), 'topics': nav_base.TOPICS, 'sim': sim,
    'msg': type(m).__name__, 'v': tw.linear.x, 'w': tw.angular.z, 'argv': sys.argv[1:]}))
'''

failures = []


def check(label, ok, detail=''):
    print(('OK: ' if ok else 'NG: ') + label + (f'  ({detail})' if detail and not ok else ''), flush=True)
    if not ok:
        failures.append(label)


def probe(args, env_profile=None):
    env = dict(os.environ)
    env.pop('ROBOT_PROFILE', None)
    if env_profile:
        env['ROBOT_PROFILE'] = env_profile
    p = subprocess.run([sys.executable, '-c', PROBE, ROOT] + args, env=env, capture_output=True, text=True, timeout=60)
    for line in p.stdout.splitlines():
        if line.startswith('JSON'):
            return json.loads(line[4:]), p
    return None, p


def main():
    # 1. 省略時は burger で、これまでと同じ値
    d, p = probe([])
    if d is None:
        check('省略時の設定を読める', False, (p.stderr or p.stdout).strip()[-300:])
    else:
        check('省略時は turtlebot3_burger', d['name'] == 'turtlebot3_burger', d['name'])
        for k, v in BURGER.items():
            check(f'burger の {k} がこれまでと同じ ({v})', d[k] == v, d[k])
        check('速さの指令に、渡した値が入る', abs(d['v'] - 0.1) < 1e-9 and abs(d['w'] - 0.2) < 1e-9, (d['v'], d['w']))

    # 2. 選び方
    d, _ = probe(['--robot', 'ugv_rover', '--seed', '1'])
    check('--robot ugv_rover で選べる', d is not None and d['name'] == 'ugv_rover', d and d['name'])
    if d:
        check('--robot は、ルールの引数から取り除かれる', d['argv'] == ['--seed', '1'], d['argv'])
        check('ugv_rover は Twist を送る', d['msg'] == 'Twist', d['msg'])
        check('ugv_rover は実際の時間を使う', d['sim'] is False, d['sim'])
        check('ugv_rover の速さの指令に、渡した値が入る', abs(d['v'] - 0.1) < 1e-9 and abs(d['w'] - 0.2) < 1e-9,
              (d['v'], d['w']))
        check('ugv_rover の半径が、壁から離れる距離に入る', abs(d['inflate'] - (d['radius'] + 0.08)) < 1e-9,
              (d['radius'], d['inflate']))
    d, _ = probe(['--robot=ugv_rover'])
    check('--robot=名前 でも選べる', d is not None and d['name'] == 'ugv_rover' and d['argv'] == [], d)
    d, _ = probe([], env_profile='ugv_rover')
    check('環境変数 ROBOT_PROFILE で選べる', d is not None and d['name'] == 'ugv_rover', d and d['name'])
    d, _ = probe(['--robot', 'turtlebot3_burger'], env_profile='ugv_rover')
    check('--robot が環境変数より優先される', d is not None and d['name'] == 'turtlebot3_burger', d and d['name'])

    # 3. 知らない名前
    d, p = probe(['--robot', 'no_such_robot'])
    msg = (p.stdout + p.stderr)
    check('知らない名前は、選べるものを示して止まる',
          d is None and p.returncode != 0 and 'turtlebot3_burger' in msg and 'ugv_rover' in msg, msg.strip()[-200:])

    # 4. すべての設定ファイルを読める
    sys.path.insert(0, os.path.join(ROOT, 'common'))
    saved = sys.argv
    sys.argv = [saved[0]]
    import robot_profile
    sys.argv = saved
    for name in robot_profile.names():
        try:
            robot_profile.load(name)
            check(f'robots/{name}.yaml の項目がそろっている', True)
        except SystemExit as e:
            check(f'robots/{name}.yaml の項目がそろっている', False, str(e))

    # 4-2. Gazebo のロボット: simulated: true の設定は、common/robot_spawn.py が置けるモデルを指す
    spawn_src = open(os.path.join(ROOT, 'common', 'robot_spawn.py'), encoding='utf-8').read()
    for name in robot_profile.names():
        p = robot_profile.load(name)
        if p['simulated']:
            check(f'robots/{name}.yaml の gz_model ({p["gz_model"]}) を Gazebo に置ける',
                  f"model == '{p['gz_model']}'" in spawn_src, p['gz_model'])

    # 5. 実物の形 (simulated: false): --world が要る。Gazebo の gz の部品が無くても読み込める
    nogz = ("import sys, runpy\n"
            "for m in ('gz', 'gz.transport13', 'gz.msgs10', 'gz.msgs10.pose_v_pb2'):\n"
            "    sys.modules[m] = None\n"
            "path = sys.argv[1]; sys.argv = sys.argv[1:]\n"
            "runpy.run_path(path, run_name='__main__')\n")
    for rule in ('navigators/gridmap/navigator.py', 'missions/goals/navigator.py'):
        for lang, want in (('en', 'specify the room world with --world'), ('ja', '--world で部屋の世界')):
            p = subprocess.run([sys.executable, '-c', nogz, os.path.join(ROOT, rule), '--robot', 'mentorpi_m1',
                                '--lang', lang], capture_output=True, text=True, timeout=60, cwd=ROOT)
            msg = p.stdout + p.stderr
            check(f'{rule}: 実物で --world が無いと、部屋の世界の指定を求めて止まる (gz なし、{lang})',
                  p.returncode != 0 and want in msg and 'Traceback' not in msg, msg.strip()[-200:])

    # 6. 表示の言語: 省略時は英語。--lang・--lang=・環境変数 GOALNAV_LANG で選べ、--lang は引数から取り除かれる
    code = ("import sys, json; sys.path.insert(0, sys.argv[1]); sys.argv = sys.argv[1:]\n"
            "import i18n\n"
            "print('JSON' + json.dumps({'lang': i18n.LANG, 'argv': sys.argv[1:], 'tag': i18n.tag('発見'),\n"
            "                           'msg': i18n.tr('日本語', 'English')}))\n")

    def lang_probe(args, env_lang=None):
        env = dict(os.environ)
        env.pop('GOALNAV_LANG', None)
        if env_lang:
            env['GOALNAV_LANG'] = env_lang
        q = subprocess.run([sys.executable, '-c', code, os.path.join(ROOT, 'common')] + args,
                           env=env, capture_output=True, text=True, timeout=60)
        for line in q.stdout.splitlines():
            if line.startswith('JSON'):
                return json.loads(line[4:]), q
        return None, q

    d, q = lang_probe(['--seed', '1'])
    check('表示の言語は、省略時は英語', d is not None and d['lang'] == 'en' and d['msg'] == 'English'
          and d['tag'] == 'found', d or q.stderr[-200:])
    d, q = lang_probe(['--lang', 'ja', '--seed', '1'])
    check('--lang ja で日本語になり、--lang は引数から取り除かれる', d is not None and d['lang'] == 'ja'
          and d['msg'] == '日本語' and d['tag'] == '発見' and d['argv'] == ['--seed', '1'], d or q.stderr[-200:])
    d, q = lang_probe(['--lang=ja'])
    check('--lang=ja でも選べる', d is not None and d['lang'] == 'ja' and d['argv'] == [], d or q.stderr[-200:])
    d, q = lang_probe([], 'ja')
    check('環境変数 GOALNAV_LANG で選べる', d is not None and d['lang'] == 'ja', d or q.stderr[-200:])
    d, q = lang_probe(['--lang', 'en'], 'ja')
    check('--lang が環境変数より優先される', d is not None and d['lang'] == 'en', d or q.stderr[-200:])
    d, q = lang_probe(['--lang', 'fr'])
    check('知らない言語は、選べるものを示して止まる', d is None and q.returncode != 0 and 'en, ja' in q.stderr,
          q.stderr[-200:])

    print('RESULT: ' + ('OK' if not failures else f'NG ({len(failures)} 件)'), flush=True)
    return 0 if not failures else 1


if __name__ == '__main__':
    sys.exit(main())
