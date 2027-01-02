# ファイル名 / File: common/nav_base.py
# 概要 / Description: ロボットのルールに共通の部品: 位置の推定 (車輪 + IMU)、速さの指令、ゴールの目印、実行と結果の表示、出来事のログ
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Shared base for the navigators in navigators/<name>/navigator.py.

A navigator subclasses BaseNavigator, implements control(), and calls run().
BaseNavigator keeps the pose (dead reckoning: /odom distance along the /imu
heading, in odom coordinates whose origin is the spawn point; on a real robot the
pose where the run starts becomes the origin, whatever /odom says), publishes
/cmd_vel with acceleration limits, shows the goal in RViz2, checks for arrival
and the time limit, and prints progress. run() parses the common arguments,
picks the goal, places the Gazebo marker, runs the node and prints the result.

Exit codes of run(): 0 reached the goal, 1 gave up (time limit), 2 could not start.

Events go to self.log(kind, text) (common/runlog.py): the terminal and logs/<rule>-<date>.log
in the repository (--log-dir, --log-name). The progress line every 2 s is written as [状態].
"""
import argparse
import collections
import importlib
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
from i18n import tr
from runlog import RunLog

ROBOT = robot_profile.PROFILE   # ロボットの設定 (robots/<名前>.yaml) / robot profile
TOPICS = ROBOT['topics']
REAL = not ROBOT['simulated']   # 実物: Gazebo の目印を置かず、世界は --world で指定する
POSITION = TOPICS.get('position')   # 進んだ距離を測るトピック (無ければ /odom の速さから) / topic that measures the distance moved
ROBOT_R = ROBOT['radius']   # ロボットの半径 / robot radius [m]
HALF_W = ROBOT.get('half_width', ROBOT_R)   # 体の幅の半分。前と後ろの物を調べる帯の半幅に使う (3.8.0。2026-12-29 所有者の依頼: 0.3 m の間を通る。
                                            # 半径 (体の対角の半分) の帯では、0.3 m の間の両側の壁を前の物とみなして止まる) / half the body width [m]
GOAL_MARGIN = 0.35          # ゴールと壁・柱の間 / clearance around goals [m]
GOAL_MIN_DIST = 1.5         # 今の位置からゴールまでの最短 / minimum goal distance [m]
REACHED = 0.12              # これより近づいたら到着 / goal tolerance [m]
ACC_V, ACC_W = ROBOT['accel'], ROBOT['turn_accel']   # 加速の上限 (急な変化は車輪を滑らせる) / accel limits [m/s^2, rad/s^2]
REF_SPEED = 0.20            # 時間の閾値 (着けないとあきらめる秒数など) を決めたときの速さ / speed the time thresholds were tuned at [m/s]
TIME_SCALE = max(1.0, REF_SPEED / ROBOT['max_speed'])   # 遅いときは、その分だけ時間の閾値を伸ばす / stretch time thresholds when slower
SCAN_X = ROBOT['lidar_x']   # レーザーの取り付け位置 (ロボットの中心から) / lidar offset [m]
MARKER_IGNORE = 0.10        # ゴールの目印の棒をレーザーが見るため、ゴールのこの範囲の点は障害物にしない [m]


def make_beeper(node):
    """A function beep(times) that sounds the robot's buzzer (profile item buzzer), or None when the robot has none.
    The message type comes from the robot's own software (for the MentorPi M1, ros_robot_controller_msgs)."""
    b = ROBOT.get('buzzer')
    if not b:
        return None
    try:
        pkg, _, name = b['type'].split('/')
        cls = getattr(importlib.import_module(pkg + '.msg'), name)
    except (ImportError, AttributeError, ValueError, KeyError):
        print(tr(f'注意: ブザーの型 {b.get("type")} を読めないため、ブザーを鳴らしません（ロボットのソフトの setup.bash を読み込んだか確かめてください）',
                 f'Warning: cannot load the buzzer type {b.get("type")}, so the buzzer is not used (check that the robot software\'s setup.bash is sourced)'))
        return None
    pub = node.create_publisher(cls, b['topic'], 10)

    def beep(times, on_time=None, freq=None):
        m = cls()
        m.freq = int(freq if freq is not None else b.get('freq', 2000))
        m.on_time = float(on_time if on_time is not None else b.get('on_time', 0.1))
        m.off_time = float(b.get('off_time', 0.15))
        m.repeat = int(times)
        pub.publish(m)
    return beep


def position_missing(probe, wait=5.0):
    """True (after printing how to start it) when topics.position is set but nothing arrives on it."""
    if not POSITION:
        return False
    got = []
    sub = probe.create_subscription(Odometry, POSITION, lambda m: got.append(1), 10)
    t_end = time.time() + wait
    while not got and time.time() < t_end:
        rclpy.spin_once(probe, timeout_sec=0.2)
    probe.destroy_subscription(sub)
    if got:
        return False
    start = ROBOT.get('position_start', '')
    print(tr(f'中止: 進んだ距離を測る {POSITION} を受け取れませんでした。'
             + (f'先に起動してください: {start}' if start else 'それを出す部品を起動してください。') + ' (robots/README.md)',
             f'Aborted: no messages received on {POSITION}, which measures the distance moved. '
             + (f'Start it first: {start}' if start else 'Start the node that publishes it.') + ' (robots/README.en.md)'))
    return True


def speed_text():
    """The speed limit line for [setup] in the log."""
    v = ROBOT['max_speed']
    hw = ROBOT.get('hw_max_speed')
    hw_ja = f'。メーカーの公表値は {hw:.2f} m/s' if hw else ''
    hw_en = f'; the manufacturer\'s stated top speed is {hw:.2f} m/s' if hw else ''
    if ROBOT.get('speed_set'):
        how = '--speed max' if ROBOT.get('speed_max') else '--speed'
        return tr(f'進む速さの上限: {v:.2f} m/s（{how}。設定の値は {ROBOT["default_speed"]:.2f}{hw_ja}）',
                  f'forward speed limit: {v:.2f} m/s ({how}; the profile value is {ROBOT["default_speed"]:.2f}{hw_en})')
    return tr(f'進む速さの上限: {v:.2f} m/s（ロボットの設定の値{hw_ja}）', f'forward speed limit: {v:.2f} m/s (from the robot profile{hw_en})')


REAR_CLEAR = 0.05            # 下がる前に、後ろのこの距離 (ロボットの後端から) にものがないかを確かめる [m]
REAR_BASE = 0.10            # 実物: さらに、レーザーに写らない目印の台の分 (棒から台の縁まで) を足す [m]


def rear_blocked(node):
    """True if the scan sees something right behind the robot, so backing up would hit it.
    On the real robot the low base of a marker pole is not in the scan, so its reach is added
    (2026-12-27: the robot hit a dummy marker while moving around it)."""
    if node.scan is None:
        return False
    gap = ROBOT_R + REAR_CLEAR + (REAR_BASE if REAL else 0.0)
    return any(px < 0 and abs(py) < HALF_W + 0.03 and -px < gap for px, py in node.scan_points())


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
        self.odom_yaw0 = 0.0      # 実物: 走り始めた時の odom の向き (これを 0 とする) / odom heading at the start on a real robot
        self.odom_v = 0.0         # /odom の前へ進む速さ (position を使うとき、前か後ろかを決める) / forward speed from /odom
        self.pos_prev = None      # position の前の値 (x, y) / previous position from the position topic
        self.pos_pending = 0.0    # position で測り、まだ位置に足していない距離 [m] / distance measured but not yet applied
        self.odom_t = None
        self.log = RunLog(None)   # run() が、ファイルにも書くログに差し替える / replaced by run()
        self.pose_hist = collections.deque(maxlen=150)   # (時刻, x, y, yaw): レーザーを測った時刻の位置を求める
        self.stamped = TOPICS['cmd_vel_type'] == 'TwistStamped'
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, TOPICS['cmd_vel'], 10)
        self.mpub = self.create_publisher(Marker, '/goal_marker', 1)
        self.create_subscription(Odometry, TOPICS['odom'], self.on_odom, 10)
        self.create_subscription(LaserScan, TOPICS['scan'], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, TOPICS['imu'], self.on_imu, qos_profile_sensor_data)
        if POSITION:
            self.create_subscription(Odometry, POSITION, self.on_position, 10)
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
        With topics.position (on_position), the distance comes from that topic instead.
        """
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odom_v = m.twist.twist.linear.x
        if self.pose is None:
            if REAL:
                # 実物: odom の原点は、ロボットを動かす部分 (bringup) が起動した所で、出発点とは限らない
                # (前に走った後や、手で動かした後)。走り始めた所と向きを原点にする
                # Real robot: the odom origin is where the bringup started, not necessarily the start
                # (after an earlier run, or after the robot was carried). The start pose becomes the origin.
                self.odom_yaw0 = self.yaw_of(m.pose.pose.orientation)
                self.pose = (0.0, 0.0, 0.0)
            else:
                # Gazebo: odom の原点は出発点 (世界の起動のたびに出発点から始まる)
                self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                             self.yaw_of(m.pose.pose.orientation))
            self.odom_t = t
            self.pose_hist.append((t,) + self.pose)
            return
        dt = t - self.odom_t
        self.odom_t = t
        if not 0 < dt < 0.5:
            return
        if POSITION:              # 距離は on_position で測った分 (向きはここで、/odom の周期で更新する)
            ds, self.pos_pending = self.pos_pending, 0.0
        else:
            ds = m.twist.twist.linear.x * dt
        self.advance(t, ds, self.yaw_of(m.pose.pose.orientation))

    def on_position(self, m):
        """Distance moved, measured by the position topic (topics.position, e.g. /odom_rf2o from the LiDAR).

        On the MentorPi M1 the /odom speed is the commanded speed, not a measurement, so on the
        real robot it said 0.317 m where the robot moved 0.28 m (2026-12-27); /odom_rf2o said 0.279 m.
        Only the size of each step is used: forward or backward comes from the sign of the /odom
        speed, and the heading from the IMU, so the axes of the topic do not matter (on the robot,
        the /odom_rf2o position moved opposite to its heading). No step while /odom says the robot
        is not driving forward or backward (turning in place, standing). The steps are applied at
        the next /odom message, so the pose keeps one clock and the /odom rate.
        """
        if self.pose is None:
            return                # 原点は on_odom で決める / the origin is set in on_odom
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        prev, self.pos_prev = self.pos_prev, p
        if prev is None:
            return
        step = math.hypot(p[0] - prev[0], p[1] - prev[1])
        if abs(self.odom_v) < 1e-3 or step > 0.3:   # 止まっている・その場で回る / 飛んだ値 / standing, turning in place, or a jump
            step = 0.0
        self.pos_pending += math.copysign(step, self.odom_v)   # 次の /odom で位置に足す / applied at the next /odom

    def advance(self, t, ds, odom_yaw):
        """Move the pose ds metres along the heading (IMU; odom_yaw until the IMU has spoken)."""
        if self.imu_yaw is None:
            yaw = odom_yaw - self.odom_yaw0   # IMU がまだ: odom の向きを使う
        else:
            if self.yaw_offset is None:
                self.yaw_offset = self.pose[2] - self.imu_yaw
            yaw = self.imu_yaw + self.yaw_offset
        x = self.pose[0] + ds * math.cos(yaw)
        y = self.pose[1] + ds * math.sin(yaw)
        if self.t0_sim is not None and self.done is None:
            self.path_len += abs(ds)
        self.pose = (x, y, wrap(yaw))
        self.pose_hist.append((t,) + self.pose)
        self.pose_wall = time.monotonic()      # 位置を最後に更新した時刻 (止まった位置の更新を、空回りと取り違えないため)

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
        are dropped. The lidar sees the goal markerer's pole; without this the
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
            self.log('開始', tr(f'スタート: 世界の座標で ({self.pose[0] + self.spawn[0]:.2f}, '
                              f'{self.pose[1] + self.spawn[1]:.2f}) → '
                              f'ゴール ({self.goal_w[0]:.2f}, {self.goal_w[1]:.2f})'
                              + ('' if self.KNOWS_GOAL else '。ゴールの座標はロボットのルールに渡していません'),
                              f'Start: world coordinates ({self.pose[0] + self.spawn[0]:.2f}, '
                              f'{self.pose[1] + self.spawn[1]:.2f}) -> '
                              f'goal ({self.goal_w[0]:.2f}, {self.goal_w[1]:.2f})'
                              + ('' if self.KNOWS_GOAL else '. The goal coordinates are not passed to the rule')))
            self.on_start(t)
        self.publish_marker()
        x, y, _ = self.pose
        dist = math.hypot(self.goal_o[0] - x, self.goal_o[1] - y)
        el = t - self.t0_sim
        if self.KNOWS_GOAL and dist < REACHED:
            self.send(0, 0, ramp=False)
            self.done = 'reached'
            self.log('到着', tr(f'ゴールまで {dist:.2f} m になったので止まりました', f'Stopped: {dist:.2f} m from the goal'))
            return
        if el > self.time_limit:
            self.send(0, 0, ramp=False)
            self.done = 'timeout'
            self.log('時間切れ', tr(f'{self.time_limit:.0f} 秒たっても着けなかったので、あきらめて止まりました', f'Stopped: goal not reached after {self.time_limit:.0f} s'))
            return
        if t - self.last_print >= 2.0:
            self.last_print = t
            label = tr('ゴールまで', 'to the goal') if self.KNOWS_GOAL else tr('(ロボットは知らない) 本当のゴールまで', 'to the true goal (unknown to the robot)')
            print(tr(f'  経過 {el:6.1f} 秒  {label} {dist:5.2f} m{self.status()}', f'  elapsed {el:6.1f} s  {label} {dist:5.2f} m{self.status()}'), flush=True)
            self.log('状態', tr('推定位置', 'estimated position') + f' ({x + self.spawn[0]:.2f}, {y + self.spawn[1]:.2f})  {label} {dist:.2f} m'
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
    ap.add_argument('--seed', type=int, help=tr('乱数の種 (同じ値で同じゴール)', 'random seed (the same value gives the same goal)'))
    ap.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'), help=tr('ゴール (世界の座標 [m])', 'goal (world coordinates [m])'))
    ap.add_argument('--world', choices=world_spec.names(), help=tr('世界 (省略時は、動いている世界を自動で判定)', 'world (default: detect the running world)'))
    ap.add_argument('--time-limit', type=float, default=300.0, help=tr('あきらめるまでの秒数 (シミュレーション時間)', 'seconds before giving up (simulation time)'))
    ap.add_argument('--log-dir', default=os.path.join(ROOT, 'logs'), help=tr('ログを書くフォルダー', 'folder for the log'))
    ap.add_argument('--log-name', help=tr('ログのファイル名 (拡張子なし)。省略時は「ルール-始めた日時」', 'log file name without extension (default: <rule>-<start date and time>)'))
    ap.add_argument('--no-wait', action='store_true', help=tr('実物で、ゴールの棒を置くのを待たない', 'on a real robot, do not wait for the goal pole to be placed'))
    args = ap.parse_args()
    if REAL and not args.world:
        ap.error(tr('実物のロボットでは、--world で部屋の世界 (例: room) を指定してください', 'On a real robot, specify the room world with --world (for example --world room)'))

    world = args.world or world_spec.detect()
    if world is None:
        print(tr('中止: Gazebo の世界を見つけられませんでした。先に世界を起動してください。', 'Aborted: no Gazebo world found. Start a world first.'))
        return 2
    spec = world_spec.load(world)
    sx, sy, syaw = world_spec.spawn(spec)
    if abs(syaw) > 1e-9:
        print(tr('中止: 出発点の向き (world.yaml の spawn.yaw) が 0 以外の世界には、まだ対応していません。', 'Aborted: worlds with a nonzero initial heading (spawn.yaw in world.yaml) are not supported yet.'))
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
        print(tr(f'中止: {TOPICS["odom"]} を受け取れませんでした。'
                 + ('ロボットを動かす部分 (bringup) を起動してください。' if REAL else 'ロボットのいる世界を起動してください。'),
                 f'Aborted: no messages received on {TOPICS["odom"]}. '
                 + ('Start the robot bringup.' if REAL else 'Start a world with the robot in it.')))
        return 2
    if others > 0:
        print(tr(f'中止: ほかに {TOPICS["cmd_vel"]} を送っているものがあります ({others} 個)。'
                 + ('ロボットのアプリの自動起動などを止めてから実行してください (robots/README.md)。' if REAL
                    else 'teleop_keyboard を Ctrl+C で止めてから実行してください。'),
                 f'Aborted: another publisher is sending on {TOPICS["cmd_vel"]} ({others}). '
                 + ('Stop the app of the robot (and its automatic start), then run again (robots/README.en.md).' if REAL
                    else 'Stop teleop_keyboard with Ctrl+C, then run again.')))
        return 2
    if position_missing(probe):
        return 2
    p = got['odom'].pose.pose.position
    start_w = spawn if REAL else (p.x + spawn[0], p.y + spawn[1])   # 実物は、走り始めた所が出発点
    probe.destroy_node()

    if args.goal:
        goal = tuple(args.goal)
    else:
        goal = world_spec.random_goal(spec, start_w, random.Random(args.seed), GOAL_MARGIN, GOAL_MIN_DIST)
    print(tr(f'世界: {world}  ゴール: x {goal[0]:.2f} m, y {goal[1]:.2f} m', f'World: {world}  Goal: x {goal[0]:.2f} m, y {goal[1]:.2f} m')
          + (f'  (seed {args.seed})' if args.seed is not None else ''), flush=True)
    log = RunLog(os.path.join(args.log_dir, (args.log_name or f'{rule}-' + time.strftime('%Y%m%d-%H%M%S')) + '.log'))
    log('配置', tr('ロボット', 'robot') + f' {ROBOT["label"]} (robots/{ROBOT["name"]}.yaml)', echo=False)
    log('配置', speed_text(), echo=False)
    log('配置', tr(f'世界 {world}、ルール {rule}、ゴール ({goal[0]:.2f}, {goal[1]:.2f})'
                  + (f'、乱数の種 {args.seed}' if args.seed is not None else ''),
                  f'world {world}, rule {rule}, goal ({goal[0]:.2f}, {goal[1]:.2f})'
                  + (f', random seed {args.seed}' if args.seed is not None else '')), echo=False)
    log('記録', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    if REAL:
        dx, dy = goal[0] - start_w[0], goal[1] - start_w[1]
        log('配置', tr(f'実物: ゴールは、出発点から前へ {dx:.2f} m、左へ {dy:.2f} m'
                      + ('。そこにゴールの棒を立ててください' if not navigator_cls.KNOWS_GOAL else ''),
                      f'Real robot: the goal is {dx:.2f} m ahead of and {dy:.2f} m to the left of the start'
                      + ('. Set up the goal pole there' if not navigator_cls.KNOWS_GOAL else '')))
        if not navigator_cls.KNOWS_GOAL and not args.no_wait:
            input(tr('ゴールの棒を立て、ロボットを出発点に正面を前へ向けて置いてから、Enter を押してください: ', 'Set up the goal pole, put the robot at the start facing forward, then press Enter: '))
    else:
        goal_marker.remove()
        if not goal_marker.spawn(goal, REACHED):
            log('注意', tr('Gazebo にゴールの目印を置けませんでした (移動は続けます)', 'Could not place the goal marker in Gazebo (the robot keeps going)'))

    nav = navigator_cls(goal, spawn, args.time_limit)
    nav.log = log
    log.clock = lambda: (nav.now() - nav.t0_sim) if nav.t0_sim else None
    try:
        while rclpy.ok() and nav.done is None:
            rclpy.spin_once(nav, timeout_sec=0.1)
    except KeyboardInterrupt:
        nav.done = 'interrupted'
        log('中断', tr('Ctrl+C で止めました', 'Stopped with Ctrl+C'), echo=False)
    for _ in range(5):
        nav.send(0, 0, ramp=False)
        time.sleep(0.05)
    el_sim = nav.now() - nav.t0_sim if nav.t0_sim else 0.0
    el_wall = time.time() - nav.t0_wall if nav.t0_wall else 0.0
    x, y, _ = nav.pose
    msg = {'reached': tr('到着しました', 'Arrived'), 'timeout': tr('時間切れで止めました', 'Stopped: time limit reached'), 'interrupted': tr('中断しました', 'Interrupted')}[nav.done]
    print(f'\n{msg}')
    print(tr(f'  かかった時間: シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒',
             f'  Time taken: simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s') if not REAL
          else tr(f'  かかった時間: {el_wall:.1f} 秒', f'  Time taken: {el_wall:.1f} s'))
    print(tr(f'  走った距離: {nav.path_len:.2f} m (直線距離 ', f'  Distance driven: {nav.path_len:.2f} m (straight-line distance ')
          + f'{math.hypot(goal[0] - start_w[0], goal[1] - start_w[1]):.2f} m)')
    print(tr('  止まった位置 (車輪と IMU から)', '  Stop position (estimated from wheel odometry and the IMU)') + f': x {x + spawn[0]:.2f} m, y {y + spawn[1]:.2f} m', flush=True)
    if nav.imu_yaw is None:
        print(tr('  注意: /imu を受け取れなかったため、向きは odom だけから求めました (ずれやすい)。', '  Warning: no messages received on /imu, so the heading was estimated from odometry alone (it drifts easily).'))
        log('注意', tr('/imu を受け取れなかったため、向きは odom だけから求めました', 'No messages received on /imu, so the heading was estimated from odometry alone'), echo=False)
    straight = math.hypot(goal[0] - start_w[0], goal[1] - start_w[1])
    log('結果', tr(f'{msg}。シミュレーション時間 {el_sim:.1f} 秒 / 実際の時間 {el_wall:.1f} 秒、'
                  f'走った距離 {nav.path_len:.2f} m (直線距離 {straight:.2f} m)、'
                  f'止まった位置 (推定) ({x + spawn[0]:.2f}, {y + spawn[1]:.2f})',
                  f'{msg}. Simulation time {el_sim:.1f} s / wall-clock time {el_wall:.1f} s, '
                  f'distance driven {nav.path_len:.2f} m (straight-line distance {straight:.2f} m), '
                  f'stop position (estimated) ({x + spawn[0]:.2f}, {y + spawn[1]:.2f})'), echo=False)
    log('終了', tr(f'このログ: {log.path}', f'This log: {log.path}'))
    log.close()
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if nav.done == 'reached' else 1
