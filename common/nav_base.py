# ファイル名 / File: common/nav_base.py
# 概要 / Description: ロボットのルールに共通の部品: 位置の推定 (車輪 + IMU)、速さの指令、ゴールの目印、実行と結果の表示、出来事のログ
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Shared base for the navigators in navigators/<name>/navigator.py.

A navigator subclasses BaseNavigator, implements control(), and calls run().
BaseNavigator keeps the pose (dead reckoning: /odom distance along the /imu
heading, in odom coordinates whose origin is the spawn point), publishes
/cmd_vel with acceleration limits, shows the goal in RViz2, checks for arrival
and the time limit, and prints progress. run() parses the common arguments,
picks the goal, places the Gazebo marker, runs the node and prints the result.

Exit codes of run(): 0 reached the goal, 1 gave up (time limit), 2 could not start.

Events go to self.log(kind, text) (common/runlog.py): the terminal and logs/<rule>-<date>.log
in the repository (--log-dir, --log-name). The progress line every 2 s is written as [状態].
"""
import argparse
import collections
import math
import os
import random
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from visualization_msgs.msg import Marker

import goal_marker
import robot_profile
import world_spec
from runlog import RunLog

ROBOT = robot_profile.PROFILE   # ロボットの設定 (robots/<名前>.yaml) / robot profile
TOPICS = ROBOT['topics']
REAL = not ROBOT['simulated']   # 実物: Gazebo の目印を置かず、世界は --world で指定する
ROBOT_R = ROBOT['radius']   # ロボットの半径 / robot radius [m]
GOAL_MARGIN = 0.35          # ゴールと壁・柱の間 / clearance around goals [m]
GOAL_MIN_DIST = 1.5         # 今の位置からゴールまでの最短 / minimum goal distance [m]
REACHED = 0.12              # これより近づいたら到着 / goal tolerance [m]
ACC_V, ACC_W = ROBOT['accel'], ROBOT['turn_accel']   # 加速の上限 (急な変化は車輪を滑らせる) / accel limits [m/s^2, rad/s^2]
SCAN_X = ROBOT['lidar_x']   # レーザーの取り付け位置 (ロボットの中心から) / lidar offset [m]
MARKER_IGNORE = 0.10        # ゴールの目印の棒をレーザーが見るため、ゴールのこの範囲の点は障害物にしない [m]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class BaseNavigator(Node):
    """Pose, velocity output, goal check and progress. Subclasses implement control().

    KNOWS_GOAL: True when the rule is told where the goal is. Then step() stops
    the robot when it comes within REACHED of the goal. A rule that has to find
    the goal by itself sets it to False and sets self.done = 'reached' when it
    believes it has arrived; the goal position is then used only for display.
    """

    KNOWS_GOAL = True

    def __init__(self, goal_world, spawn, time_limit):
        super().__init__('goal_navigator',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(ROBOT['simulated']))])
        self.spawn = spawn
        self.goal_w = goal_world
        self.goal_o = (goal_world[0] - spawn[0], goal_world[1] - spawn[1])   # odom の座標
        self.time_limit = time_limit
        self.pose = None          # (x, y, yaw) in odom
        self.scan = None
        self.path_len = 0.0
        self.t0_sim = None
        self.t0_wall = None
        self.done = None          # 'reached' / 'timeout' / 'interrupted'
        self.last_print = 0.0
        self.v_out = 0.0
        self.w_out = 0.0
        self.imu_yaw = None       # /imu の向き / heading from the gyro
        self.yaw_offset = None    # odom の向きと IMU の向きの差 (最初に1回決める)
        self.odom_t = None
        self.log = RunLog(None)   # run() が、ファイルにも書くログに差し替える / replaced by run()
        self.pose_hist = collections.deque(maxlen=150)   # (時刻, x, y, yaw): レーザーを測った時刻の位置を求める
        self.stamped = TOPICS['cmd_vel_type'] == 'TwistStamped'
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, TOPICS['cmd_vel'], 10)
        self.mpub = self.create_publisher(Marker, '/goal_marker', 1)
        self.create_subscription(Odometry, TOPICS['odom'], self.on_odom, 10)
        self.create_subscription(LaserScan, TOPICS['scan'], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, TOPICS['imu'], self.on_imu, qos_profile_sensor_data)
        self.create_timer(0.1, self.step)

    # ---- センサー / sensors -------------------------------------------------------
    @staticmethod
    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_imu(self, m):
        self.imu_yaw = self.yaw_of(m.orientation)

    def on_odom(self, m):
        """Dead reckoning: wheel speed from /odom along the IMU heading.

        Wheel odometry alone loses its heading when the wheels slip while
        turning (86 degrees in one test), so the heading comes from the IMU.
        """
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.pose is None:
            # 最初の位置と向きは odom から (起動直後は odom も正しい)
            self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                         self.yaw_of(m.pose.pose.orientation))
            self.odom_t = t
            self.pose_hist.append((t,) + self.pose)
            return
        dt = t - self.odom_t
        self.odom_t = t
        if not 0 < dt < 0.5:
            return
        if self.imu_yaw is None:
            yaw = self.yaw_of(m.pose.pose.orientation)   # IMU がまだ: odom の向きを使う
        else:
            if self.yaw_offset is None:
                self.yaw_offset = self.pose[2] - self.imu_yaw
            yaw = self.imu_yaw + self.yaw_offset
        ds = m.twist.twist.linear.x * dt
        x = self.pose[0] + ds * math.cos(yaw)
        y = self.pose[1] + ds * math.sin(yaw)
        if self.t0_sim is not None and self.done is None:
            self.path_len += abs(ds)
        self.pose = (x, y, wrap(yaw))
        self.pose_hist.append((t,) + self.pose)

    def pose_at(self, t):
        """The pose at sim time t, interpolated from the history.

        The scan arrives 0.02-0.12 s after it was measured and is used up to 0.1 s later. While the
        robot turns at 0.5-1 rad/s, the latest pose is then 6-12 degrees off, and the map gets the
        walls in the wrong place (1.0.0 of missions/two_goals: the walls fanned out and every path
        was blocked). So the map and the pole detection use the pose at the scan's own time.
        """
        h = self.pose_hist
        if not h or t >= h[-1][0]:
            return self.pose
        if t <= h[0][0]:
            return h[0][1:]
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if h[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        t0, x0, y0, a0 = h[lo]
        t1, x1, y1, a1 = h[hi]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return (x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, wrap(a0 + wrap(a1 - a0) * f))

    @staticmethod
    def stamp_of(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_scan(self, m):
        self.scan = m

    def scan_points(self, ignore_near=None, radius=MARKER_IGNORE):
        """Scan points in the robot frame (x forward) as (x, y).

        ignore_near: a point (robot frame) whose surroundings within MARKER_IGNORE
        are dropped. The lidar sees the goal marker's pole; without this the
        goal itself becomes an obstacle.
        """
        s = self.scan
        pts = []
        for i, r in enumerate(s.ranges):
            if not (s.range_min < r < s.range_max):
                continue
            a = s.angle_min + i * s.angle_increment
            px, py = SCAN_X + r * math.cos(a), r * math.sin(a)
            if ignore_near and math.hypot(px - ignore_near[0], py - ignore_near[1]) < radius:
                continue
            pts.append((px, py))
        return pts

    def to_robot(self, p):
        """A point in odom coordinates, seen from the robot (x forward)."""
        x, y, yaw = self.pose
        dx, dy = p[0] - x, p[1] - y
        return (dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw))

    # ---- 出力 / output ------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, w, ramp=True):
        """Publish a velocity. With ramp, the change is limited by ACC_V / ACC_W per 0.1 s step."""
        if ramp:
            v = max(self.v_out - ACC_V * 0.1, min(self.v_out + ACC_V * 0.1, v))
            w = max(self.w_out - ACC_W * 0.1, min(self.w_out + ACC_W * 0.1, w))
        self.v_out, self.w_out = v, w
        if self.stamped:
            t = TwistStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'base_link'
            tw = t.twist
        else:
            t = tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.pub.publish(t)

    def publish_marker(self):
        mk = Marker()
        mk.header.frame_id = 'odom'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'goal', 0, Marker.CYLINDER, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = self.goal_o[0], self.goal_o[1], 0.05
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = 2 * REACHED
        mk.scale.z = 0.1
        mk.color.r, mk.color.a = 0.9, 1.0
        self.mpub.publish(mk)

    # ---- 毎回の処理 / every step ----------------------------------------------------
    def step(self):
        if self.done or self.pose is None or self.scan is None:
            return
        t = self.now()
        if t == 0.0:
            return                                       # /clock を待つ
        if self.t0_sim is None:
            self.t0_sim, self.t0_wall = t, time.time()
            self.log('開始', f'スタート: 世界の座標で ({self.pose[0] + self.spawn[0]:.2f}, '
                           f'{self.pose[1] + self.spawn[1]:.2f}) → '
                           f'ゴール ({self.goal_w[0]:.2f}, {self.goal_w[1]:.2f})'
                           + ('' if self.KNOWS_GOAL else '。ロボットにはゴールの位置を教えていません'))
            self.on_start(t)
        self.publish_marker()
        x, y, _ = self.pose
        dist = math.hypot(self.goal_o[0] - x, self.goal_o[1] - y)
        el = t - self.t0_sim
        if self.KNOWS_GOAL and dist < REACHED:
            self.send(0, 0, ramp=False)
            self.done = 'reached'
            self.log('到着', f'ゴールまで {dist:.2f} m になったので止まりました')
            return
        if el > self.time_limit:
            self.send(0, 0, ramp=False)
            self.done = 'timeout'
            self.log('時間切れ', f'{self.time_limit:.0f} 秒たっても着けなかったので、あきらめて止まりました')
            return
        if t - self.last_print >= 2.0:
            self.last_print = t
            label = 'ゴールまで' if self.KNOWS_GOAL else '(ロボットは知らない) 本当のゴールまで'
            print(f'  経過 {el:6.1f} 秒  {label} {dist:5.2f} m{self.status()}', flush=True)
            self.log('状態', f'推定位置 ({x + self.spawn[0]:.2f}, {y + self.spawn[1]:.2f})  {label} {dist:.2f} m'
                           f'{self.status()}', echo=False)
        self.control(t, dist)

    def on_start(self, t):
        """Called once at the first step. Override if needed."""

    def status(self):
        """Extra text for the progress line. Override if needed."""
        return ''

    def control(self, t, dist):
        raise NotImplementedError


ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def run(navigator_cls, description):
    """Parse the common arguments, pick the goal, run navigator_cls and print the result."""
    rule = os.path.basename(os.path.dirname(os.path.abspath(sys.argv[0])))   # navigators/<rule>/navigator.py
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument('--seed', type=int, help='乱数の種 (同じ値で同じゴール)')
    ap.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'), help='ゴール (世界の座標 [m])')
    ap.add_argument('--world', choices=world_spec.names(), help='世界 (省略時は、動いている世界を自動で判定)')
    ap.add_argument('--time-limit', type=float, default=300.0, help='あきらめるまでの秒数 (シミュレーション時間)')
    ap.add_argument('--log-dir', default=os.path.join(ROOT, 'logs'), help='ログを書くフォルダー')
    ap.add_argument('--log-name', help='ログのファイル名 (拡張子なし)。省略時は「ルール-始めた日時」')
    ap.add_argument('--no-wait', action='store_true', help='実物で、ゴールの棒を置くのを待たない')
    args = ap.parse_args()
    if REAL and not args.world:
        ap.error('実物のロボットでは、--world で部屋の世界 (例: room) を指定してください')

    world = args.world or world_spec.detect()
    if world is None:
        print('中止: Gazebo の世界を見つけられませんでした。先に世界を起動してください。')
        return 2
    spec = world_spec.load(world)
    sx, sy, syaw = world_spec.spawn(spec)
    if abs(syaw) > 1e-9:
        print('中止: 出発点の向き (world.yaml の spawn.yaw) が 0 以外の世界には、まだ対応していません。')
        return 2
    spawn = (sx, sy)

    rclpy.init()
    probe = Node('goal_navigator_probe')
    got = {}
    probe.create_subscription(Odometry, TOPICS['odom'], lambda m: got.setdefault('odom', m), 10)
    t_end = time.time() + 20
    while 'odom' not in got and time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.5)
    others = probe.count_publishers(TOPICS['cmd_vel'])
    if 'odom' not in got:
        print(f'中止: {TOPICS["odom"]} を受け取れませんでした。'
              + ('ロボットを動かす部分 (bringup) を起動してください。' if REAL else 'ロボットのいる世界を起動してください。'))
        return 2
    if others > 0:
        print(f'中止: ほかに {TOPICS["cmd_vel"]} を送っているものがあります ({others} 個)。'
              + ('ロボットのアプリの自動起動などを止めてから実行してください (robots/README.md)。' if REAL
                 else 'teleop_keyboard を Ctrl+C で止めてから実行してください。'))
        return 2
    p = got['odom'].pose.pose.position
    start_w = (p.x + spawn[0], p.y + spawn[1])
    probe.destroy_node()

    if args.goal:
        goal = tuple(args.goal)
    else:
        goal = world_spec.random_goal(spec, start_w, random.Random(args.seed), GOAL_MARGIN, GOAL_MIN_DIST)
    print(f'世界: {world}  ゴール: x {goal[0]:.2f} m, y {goal[1]:.2f} m'
          + (f'  (seed {args.seed})' if args.seed is not None else ''), flush=True)
    log = RunLog(os.path.join(args.log_dir, (args.log_name or f'{rule}-' + time.strftime('%Y%m%d-%H%M%S')) + '.log'))
    log('配置', f'ロボット {ROBOT["label"]} (robots/{ROBOT["name"]}.yaml)', echo=False)
    log('配置', f'世界 {world}、ルール {rule}、ゴール ({goal[0]:.2f}, {goal[1]:.2f})'
               + (f'、乱数の種 {args.seed}' if args.seed is not None else ''), echo=False)
    log('記録', f'このログ: {log.path}')
    if REAL:
        dx, dy = goal[0] - start_w[0], goal[1] - start_w[1]
        log('配置', f'実物: ゴールは、出発点から前へ {dx:.2f} m、左へ {dy:.2f} m'
                   + ('。そこにゴールの棒を立ててください' if not navigator_cls.KNOWS_GOAL else ''))
        if not navigator_cls.KNOWS_GOAL and not args.no_wait:
            input('ゴールの棒を立て、ロボットを出発点に正面を前へ向けて置いてから、Enter を押してください: ')
    else:
        goal_marker.remove()
        if not goal_marker.spawn(goal, REACHED):
            log('注意', 'Gazebo にゴールの目印を置けませんでした (移動は続けます)')

    nav = navigator_cls(goal, spawn, args.time_limit)
    nav.log = log
    log.clock = lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None
    try:
        while rclpy.ok() and nav.done is None:
            rclpy.spin_once(nav, timeout_sec=0.1)
    except KeyboardInterrupt:
        nav.done = 'interrupted'
        log('中断', 'Ctrl+C で止めました', echo=False)
    for _ in range(5):
        nav.send(0, 0, ramp=False)
        time.sleep(0.05)
    el_sim = nav.now() - nav.t0_sim if nav.t0_sim else 0.0
    el_wall = time.time() - nav.t0_wall if nav.t0_wall else 0.0
    x, y, _ = nav.pose
    msg = {'reached': '到着しました', 'timeout': '時間切れで止めました', 'interrupted': '中断しました'}[nav.done]
    print(f'\n{msg}')
    print(f'  かかった時間: シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒' if not REAL
          else f'  かかった時間: {el_wall:.1f} 秒')
    print(f'  走った距離: {nav.path_len:.2f} m (直線距離 '
          f'{math.hypot(goal[0] - start_w[0], goal[1] - start_w[1]):.2f} m)')
    print(f'  止まった位置 (車輪と IMU から): x {x + spawn[0]:.2f} m, y {y + spawn[1]:.2f} m', flush=True)
    if nav.imu_yaw is None:
        print('  注意: /imu を受け取れなかったため、向きは odom だけから求めました (ずれやすい)。')
        log('注意', '/imu を受け取れなかったため、向きは odom だけから求めました', echo=False)
    straight = math.hypot(goal[0] - start_w[0], goal[1] - start_w[1])
    log('結果', f'{msg}。シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒、'
               f'走った距離 {nav.path_len:.2f} m (直線距離 {straight:.2f} m)、'
               f'止まった位置 (推定) ({x + spawn[0]:.2f}, {y + spawn[1]:.2f})', echo=False)
    log('終了', f'このログ: {log.path}')
    log.close()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if nav.done == 'reached' else 1
