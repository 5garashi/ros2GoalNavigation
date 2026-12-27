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
  - the velocity command is built as TwistStamped or Twist, as the profile says,
  - --speed / ROBOT_SPEED set the forward speed limit within the profile's speed_limit,
  - on a real robot the pose where the run starts is the origin, whatever /odom says,
  - with topics.position (MentorPi M1: /odom_rf2o), the distance moved comes from that topic.
"""
import json
import math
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
    'msg': type(m).__name__, 'v': tw.linear.x, 'w': tw.angular.z, 'argv': sys.argv[1:],
    'scale': nav_base.TIME_SCALE, 'speed_line': nav_base.speed_text()}))
'''

failures = []


def check(label, ok, detail=''):
    print(('OK: ' if ok else 'NG: ') + label + (f'  ({detail})' if detail and not ok else ''), flush=True)
    if not ok:
        failures.append(label)


def probe(args, env_profile=None, env_speed=None):
    env = dict(os.environ)
    env.pop('ROBOT_PROFILE', None)
    env.pop('ROBOT_SPEED', None)
    if env_profile:
        env['ROBOT_PROFILE'] = env_profile
    if env_speed:
        env['ROBOT_SPEED'] = env_speed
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

    # 7. 進む速さ: --speed・--speed=・環境変数 ROBOT_SPEED。ルールの速さの上限に入り、--speed は引数から取り除かれる
    d, p = probe(['--speed', '0.3', '--seed', '1'])
    check('--speed 0.3 で、gridmap・reactive の速さの上限が 0.3、goals の歩き回る速さが 0.27 になる',
          d is not None and d['grid_v'] == 0.3 and d['react_v'] == 0.3 and d['wander_v'] == 0.27, d or p.stderr[-200:])
    if d:
        check('--speed は、ルールの引数から取り除かれる', d['argv'] == ['--seed', '1'], d['argv'])
        check('0.20 m/s 以上では、時間の閾値は伸ばさない', d['scale'] == 1.0, d['scale'])
        check('ログの [配置] に、--speed の値と設定の値が出る', '0.30' in d['speed_line'] and '0.20' in d['speed_line'],
              d['speed_line'])
    d, p = probe(['--speed=0.1'])
    check('--speed=0.1 でも選べ、遅いときは時間の閾値を 2 倍に伸ばす',
          d is not None and d['grid_v'] == 0.1 and d['scale'] == 2.0, d or p.stderr[-200:])
    d, p = probe([], env_speed='0.15')
    check('環境変数 ROBOT_SPEED で選べる', d is not None and d['grid_v'] == 0.15, d or p.stderr[-200:])
    d, p = probe(['--speed', '0.25'], env_speed='0.15')
    check('--speed が環境変数より優先される', d is not None and d['grid_v'] == 0.25, d or p.stderr[-200:])
    d, p = probe([])
    check('--speed が無いときは、設定の値 (0.20) のまま', d is not None and d['grid_v'] == 0.2 and d['scale'] == 1.0,
          d or p.stderr[-200:])
    for args, why in ((['--speed', '0.5'], 'burger の上限 0.40 より速い'), (['--speed', '0.01'], '下限 0.05 より遅い'),
                      (['--speed', 'abc'], '数でない'), (['--robot', 'mentorpi_m1', '--speed', '0.2'], '実物は設定の値 0.15 より速くできない')):
        d, p = probe(args)
        msg = p.stdout + p.stderr
        check(f'--speed が範囲の外なら、範囲を示して止まる ({why})',
              d is None and p.returncode != 0 and '--speed' in msg and 'Traceback' not in msg, msg.strip()[-200:])

    # 8. --speed max: 設定の speed_limit (無ければ max_speed)。メーカーの公表値 (hw_max_speed) は参考として出すだけ
    d, p = probe(['--speed', 'max'])
    check('--speed max で、burger は speed_limit の 0.40 になる', d is not None and d['grid_v'] == 0.4, d or p.stderr[-200:])
    if d:
        check('ログの [配置] に、--speed max とメーカーの公表値 (0.22) が出る',
              '--speed max' in d['speed_line'] and '0.22' in d['speed_line'], d['speed_line'])
    d, p = probe(['--speed=MAX'])
    check('--speed=MAX (大文字) でも選べる', d is not None and d['grid_v'] == 0.4, d or p.stderr[-200:])
    d, p = probe([], env_speed='max')
    check('環境変数 ROBOT_SPEED=max でも選べる', d is not None and d['grid_v'] == 0.4, d or p.stderr[-200:])
    d, p = probe(['--robot', 'mentorpi_m1', '--speed', 'max', '--world', 'room'])
    check('実物 (mentorpi_m1) の --speed max は、設定の max_speed (0.15) のまま。メーカーの公表値 0.6 にはならない',
          d is not None and d['grid_v'] == 0.15, d or p.stderr[-200:])
    for name in robot_profile.names():
        q = robot_profile.load(name)
        hw = q.get('hw_max_speed')
        check(f'robots/{name}.yaml: 速さの値の大小が正しい (max_speed <= speed_limit' + (' <= hw_max_speed)' if hw and not q['simulated'] else ')'),
              q['max_speed'] <= q.get('speed_limit', q['max_speed']) and (not hw or q['simulated'] or q.get('speed_limit', q['max_speed']) <= hw),
              (q['max_speed'], q.get('speed_limit'), hw))

    # 9. 位置の原点: 実物では、走り始めた所と向きが原点 (odom の原点は、前に走った後や手で動かした後は出発点と違う。3.4.2)
    #    Gazebo では、これまでどおり odom の値をそのまま使う (odom の原点 = 出発点)
    origin = r'''
import json, math, os, sys
ROOT = sys.argv.pop(1)
sys.path.insert(0, os.path.join(ROOT, 'common'))
import nav_base
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
rclpy.init()
class Probe(nav_base.BaseNavigator):
    def control(self, t, dist):
        pass
def odom(t, x, y, yaw, v):
    m = Odometry(); m.header.stamp.sec = int(t); m.header.stamp.nanosec = int(round((t % 1) * 1e9))
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.twist.twist.linear.x = v
    return m
def imu(yaw):
    m = Imu(); m.orientation.z, m.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m
out = {}
for use_imu in (True, False):
    n = Probe((1.0, 0.0), (0.0, 0.0), 10)
    if use_imu:
        n.on_imu(imu(math.pi / 2))
    n.on_odom(odom(10.0, 1.0, 0.5, math.pi / 2, 0.0))   # odom の原点から (1.0, 0.5)、左へ 90 度の所から走り始める
    first = n.pose
    if nav_base.POSITION:                               # 距離を測るトピックがある設定 (mentorpi_m1): それも 0.1 m 動かす
        n.odom_v = 1.0
        n.on_position(Odometry()); p = Odometry(); p.pose.pose.position.x = 0.1; n.on_position(p)
    n.on_odom(odom(10.1, 1.0, 0.5, math.pi / 2, 1.0))   # 前へ 1 m/s で 0.1 s
    out['imu' if use_imu else 'noimu'] = {'first': first, 'after': n.pose}
    n.destroy_node()
rclpy.shutdown()
print('ORIGIN ' + json.dumps(out))
'''
    def near(a, b):
        return all(abs(u - v) < 1e-6 for u, v in zip(a, b))
    for args, real in ((['--robot', 'mentorpi_m1'], True), ([], False)):
        q = subprocess.run([sys.executable, '-c', origin, ROOT] + args, capture_output=True, text=True, timeout=60)
        line = next((ln for ln in q.stdout.splitlines() if ln.startswith('ORIGIN ')), None)
        d = json.loads(line[7:]) if line else None
        who = 'mentorpi_m1 (実物)' if real else 'turtlebot3_burger (Gazebo)'
        for k, how in (('imu', 'IMU あり'), ('noimu', 'IMU なし')):
            if real:
                want_first, want_after = (0, 0, 0), (0.1, 0, 0)
                text = f'{who}・{how}: odom の (1.0, 0.5)・左 90 度から走り始めても、そこが原点 (0, 0, 0) になり、前へ進むと +x へ進む'
            else:
                want_first, want_after = (1.0, 0.5, math.pi / 2), (1.0, 0.6, math.pi / 2)
                text = f'{who}・{how}: これまでどおり odom の値を使う (原点 = 出発点)'
            check(text, d is not None and near(d[k]['first'], want_first) and near(d[k]['after'], want_after),
                  d[k] if d else (q.stdout + q.stderr)[-300:])

    # 10. 進んだ距離を測るトピック (topics.position。3.5.0): MentorPi M1 の /odom の速さは指令そのもので、測った値ではない。
    #     LiDAR の /odom_rf2o の 1 歩の大きさを、/odom の速さの符号の向き (前・後ろ) に、IMU の向きで進める
    for name in robot_profile.names():
        q = robot_profile.load(name)
        want = '/odom_rf2o' if name == 'mentorpi_m1' else None
        check(f'robots/{name}.yaml: topics.position は {want or "無い (/odom の速さから距離を出す)"}',
              q['topics'].get('position') == want and (want is None or bool(q.get('position_start'))), q['topics'].get('position'))
    pos = r'''
import json, math, os, sys
ROOT = sys.argv.pop(1)
sys.path.insert(0, os.path.join(ROOT, 'common'))
import nav_base
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
rclpy.init()
class Probe(nav_base.BaseNavigator):
    def control(self, t, dist):
        pass
def odom(t, v, x=0.0, y=0.0):
    m = Odometry(); m.header.stamp.sec = int(t); m.header.stamp.nanosec = int(round((t % 1) * 1e9))
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.w = 1.0
    m.twist.twist.linear.x = v
    return m
def at(x, y):
    m = Odometry(); m.pose.pose.position.x, m.pose.pose.position.y = x, y
    return m
imu = Imu(); imu.orientation.z, imu.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)   # 左 90 度
n = Probe((1.0, 0.0), (0.0, 0.0), 10)
n.on_imu(imu)
out = {'position': nav_base.POSITION}
n.on_odom(odom(10.00, 0.0))                     # 原点
n.on_odom(odom(10.05, 0.08))                    # 前へ進み始める (速さの指令 0.08 m/s)
n.on_position(at(5.00, 5.00)); n.on_position(at(5.06, 5.08))   # LiDAR: 0.10 m 動いた (軸の向きは関係ない)
n.on_odom(odom(10.10, 0.08))
out['forward'] = n.pose
n.on_odom(odom(10.15, 0.0))                     # その場で回る・止まる: LiDAR の値が動いても進まない
n.on_position(at(5.07, 5.10))
n.on_odom(odom(10.20, 0.0))
out['still'] = n.pose
n.on_odom(odom(10.25, -0.08))                   # 後ろへ
n.on_position(at(5.10, 5.14))                   # 0.05 m
n.on_odom(odom(10.30, -0.08))
out['back'] = n.pose
n.on_odom(odom(10.35, 0.08))
n.on_position(at(9.0, 9.0))                     # 飛んだ値 (0.3 m より大きい 1 歩) は数えない
n.on_odom(odom(10.40, 0.08))
out['jump'] = n.pose
n.destroy_node(); rclpy.shutdown()
print('POS ' + json.dumps(out))
'''
    q = subprocess.run([sys.executable, '-c', pos, ROOT, '--robot', 'mentorpi_m1'], capture_output=True, text=True, timeout=60)
    line = next((ln for ln in q.stdout.splitlines() if ln.startswith('POS ')), None)
    d = json.loads(line[4:]) if line else None
    def at_x(k, x):
        return d is not None and abs(d[k][0] - x) < 1e-6 and abs(d[k][1]) < 1e-6 and abs(d[k][2]) < 1e-6
    check('mentorpi_m1: /odom_rf2o の 1 歩の大きさ (0.10 m) だけ前へ進む。/odom の速さ (指令) は足さない。軸の向きは関係ない',
          d is not None and d['position'] == '/odom_rf2o' and at_x('forward', 0.10), d or (q.stdout + q.stderr)[-300:])
    check('mentorpi_m1: /odom の速さが 0 (止まる・その場で回る) のあいだは、/odom_rf2o が動いても進まない', at_x('still', 0.10), d and d['still'])
    check('mentorpi_m1: /odom の速さが負なら、後ろへ進む (0.05 m)', at_x('back', 0.05), d and d['back'])
    check('mentorpi_m1: 0.3 m より大きい 1 歩 (飛んだ値) は数えない', at_x('jump', 0.05), d and d['jump'])

    print('RESULT: ' + ('OK' if not failures else f'NG ({len(failures)} 件)'), flush=True)
    return 0 if not failures else 1


if __name__ == '__main__':
    sys.exit(main())
