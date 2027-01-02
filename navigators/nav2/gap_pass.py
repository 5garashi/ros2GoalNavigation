#!/usr/bin/env python3
# ファイル名 / File: navigators/nav2/gap_pass.py
# 概要 / Description: 狭い隙間を、前進だけで往復して通る試験 (段階 2 の作り直しの 1 歩目。位置を教え、ほかの動きはしない)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-30
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (ロボットのコンテナの中。bringup.launch.py を先に起動しておく):
#   python3 gap_pass.py --a -0.30 0.40 --b -0.435 0.11 --inside -0.25 0.70 --rounds 3
# 位置は出発点から [m]: x が前、y が左 (出発のときのロボットの向きで)。--a・--b は隙間の両端のおよその位置、--inside は隙間の奥の側の 1 点。
# 1 回目だけ Nav2 で隙間の手前へ行き、あとは次の 1 本の流れを繰り返す (同時に動かすのは 1 つだけ):
#   測る (止まって LiDAR で隙間の両端を測り直す) → 合わせる (手前の点へ 2 cm 以内) → 向く (0.03 rad 以内) → 通る (前進だけ、
#   LiDAR で左右の真ん中を保つ) → 向こう側で測る → 戻る向きで同じことをする。
# 所有者の決まり: 壁には LiDAR の中心から 16 cm、前後に進むときは横 14 cm より近づかない。横向きには進まない。
# 安全: LiDAR か位置を読めないときは止まる。決まりより近い物が見えたら止めて、その回は失敗として終える。
"""Pass a narrow gap back and forth, forward only (stage 2 rebuild, step 1: the gap position is given)."""
import argparse
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator
from tf2_ros import Buffer, TransformListener

T0 = time.monotonic()
LIDAR_BACK = 0.012          # LiDAR は車体の中心から後ろへ 0.012 m (robots/mentorpi_m1.yaml)
SCAN_OLD = 0.5              # これより古い LiDAR は使わない [s]
MAX_TRIES = 2               # 安全に関わらない失敗で、同じ回をやり直す数
EDGE_R = 0.18               # 教えた端の位置から、この距離以内の点を端とみなす [m]


def log(tag, text):
    print(f'{time.monotonic() - T0:6.1f} s  [{tag}] {text}', flush=True)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--a', nargs=2, type=float, required=True, metavar=('X', 'Y'), help='隙間の一方の端 (出発点から) [m]')
    ap.add_argument('--b', nargs=2, type=float, required=True, metavar=('X', 'Y'), help='隙間のもう一方の端 [m]')
    ap.add_argument('--inside', nargs=2, type=float, required=True, metavar=('X', 'Y'), help='隙間の奥の側の 1 点 [m]')
    ap.add_argument('--rounds', type=int, default=3, help='往復の回数')
    ap.add_argument('--pre', type=float, default=0.40, help='隙間の中心から手前の点まで [m]')
    ap.add_argument('--post', type=float, default=0.30, help='隙間の中心をこれだけ越えたら、通り抜けたとする [m]')
    ap.add_argument('--v', type=float, default=0.05, help='通るときの速さ [m/s]')
    ap.add_argument('--side', type=float, default=0.14, help='前後に進むとき、横の物まで LiDAR からこれより近づかない [m]')
    ap.add_argument('--front', type=float, default=0.16, help='前の物と、その場で回るときのまわりの物まで、これより近づかない [m]')
    ap.add_argument('--lat-tol', type=float, default=0.02, help='手前の点に合わせる位置の許し [m]')
    ap.add_argument('--yaw-tol', type=float, default=0.03, help='隙間へ向く向きの許し [rad]')
    ap.add_argument('--step-time', type=float, default=30.0, help='1 つの段 (合わせる・向く・通る) の時間の上限 [s]')
    ap.add_argument('--time-limit', type=float, default=600.0)
    ap.add_argument('--log-name', default=time.strftime('gap-%Y%m%d-%H%M%S'))
    a = ap.parse_args()

    rclpy.init()
    nav = BasicNavigator()
    buf = Buffer()
    node = rclpy.create_node('gap_pass_io')
    TransformListener(buf, node, spin_thread=True)
    cmd_pub = nav.create_publisher(Twist, '/controller/cmd_vel', 10)
    latest = {}
    node.create_subscription(LaserScan, '/scan_raw', lambda m: latest.update(scan=m, t=time.monotonic()), qos_profile_sensor_data)

    def send(v, w, vy=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(v), float(vy), float(w)
        cmd_pub.publish(t)

    def robot():
        """(x, y, yaw) in the map, or None when it cannot be read."""
        try:
            t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2))
        except Exception:                                   # noqa: BLE001
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def scan_local():
        """Laser points (x forward, y left) from the robot centre, or None when the scan is missing or old."""
        sc = latest.get('scan')
        if sc is None or time.monotonic() - latest.get('t', 0.0) > SCAN_OLD:
            return None
        r = np.asarray(sc.ranges, float)
        ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        ok = np.isfinite(r) & (r > sc.range_min) & (r < 3.0)
        return np.c_[r[ok] * np.cos(ang[ok]) - LIDAR_BACK, r[ok] * np.sin(ang[ok])]

    def to_map(P, rp):
        x, y, th = rp
        c, s = math.cos(th), math.sin(th)
        return np.c_[x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]]

    log('準備', 'Nav2 の起動を待ちます')
    nav._waitForNodeToActivate('bt_navigator')
    while robot() is None or scan_local() is None:
        time.sleep(0.2)
    x0, y0, th0 = robot()

    def from_start(p):
        return (x0 + p[0] * math.cos(th0) - p[1] * math.sin(th0), y0 + p[0] * math.sin(th0) + p[1] * math.cos(th0))

    def rel(p):
        dx, dy = p[0] - x0, p[1] - y0
        return (dx * math.cos(th0) + dy * math.sin(th0), -dx * math.sin(th0) + dy * math.cos(th0))

    A0, B0, IN = np.array(from_start(a.a)), np.array(from_start(a.b)), np.array(from_start(a.inside))
    log('準備', f'出発点 (地図の座標) ({x0:.2f}, {y0:.2f})。隙間の端 {tuple(a.a)} と {tuple(a.b)}、奥の側 {tuple(a.inside)}')

    def measure():
        """The gap from the latest scans: (centre, unit normal towards the inside, width, edge A, edge B), or None. Each
        edge is a laser point near its taught end (within EDGE_R); the pair is the one closest to each other (the narrowest place)."""
        rp, P = robot(), scan_local()
        if rp is None or P is None:
            return None
        M = to_map(P, rp)
        ea = M[np.hypot(M[:, 0] - A0[0], M[:, 1] - A0[1]) <= EDGE_R]
        eb = M[np.hypot(M[:, 0] - B0[0], M[:, 1] - B0[1]) <= EDGE_R]
        if not len(ea) or not len(eb):
            return None
        # 一番狭い所: 端 A の点と端 B の点のうち、互いに一番近い組
        dd = np.hypot(ea[:, None, 0] - eb[None, :, 0], ea[:, None, 1] - eb[None, :, 1])
        i, j = np.unravel_index(np.argmin(dd), dd.shape)
        pa, pb = ea[i], eb[j]
        C, ab = (pa + pb) / 2, pb - pa
        w = float(np.hypot(*ab))
        n = np.array([-ab[1], ab[0]]) / w
        if np.dot(n, IN - C) < 0:
            n = -n
        return C, n, w, pa, pb

    def stop(why=None):
        send(0.0, 0.0)
        if why:
            log('止める', why)

    # 1 回目: Nav2 で外の手前の点へ (向きは隙間の方)
    g = measure()
    C, n = ((A0 + B0) / 2, None) if g is None else (g[0], g[1])
    if n is None:
        ab = B0 - A0
        n = np.array([-ab[1], ab[0]]) / np.hypot(*ab)
        n = n if np.dot(n, IN - C) > 0 else -n
    pre = C - a.pre * n
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = nav.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = float(pre[0]), float(pre[1])
    hd = math.atan2(n[1], n[0])
    goal.pose.orientation.z, goal.pose.orientation.w = math.sin(hd / 2), math.cos(hd / 2)
    log('移動', f'Nav2 で隙間の外の手前の点 {tuple(round(v, 2) for v in rel(pre))} へ行きます')
    nav.goToPose(goal)
    t1 = time.monotonic()
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
        rp = robot()
        if rp is not None and math.hypot(rp[0] - pre[0], rp[1] - pre[1]) <= 0.10:
            nav.cancelTask()
            break
        if time.monotonic() - t1 > 60.0:
            nav.cancelTask()
            break
    stop()
    time.sleep(1.0)

    start = time.monotonic()
    results = []
    # 前の回に測った隙間。はじめは教えた両端から作る (測れないときの代わり。通る間は LiDAR で真ん中を保つ)
    ab0 = B0 - A0
    n0 = np.array([-ab0[1], ab0[0]]) / np.hypot(*ab0)
    n0 = n0 if np.dot(n0, IN - (A0 + B0) / 2) > 0 else -n0
    last = ((A0 + B0) / 2, n0, float(np.hypot(*ab0)), None, None)
    passes = 2 * a.rounds
    dirn = +1                                               # +1: 奥へ入る、-1: 外へ出る
    k, tries = 0, 0                                         # tries: 同じ回のやり直しの数
    while k < passes:
        name = f'{k + 1}/{passes} ' + ('入る' if dirn > 0 else '出る') + (f' (やり直し {tries})' if tries else '')
        if time.monotonic() - start > a.time_limit:
            log('時間切れ', f'{a.time_limit:.0f} 秒をこえました')
            break
        # 測る: 止まって 1 秒、測れた分の中央値
        gs = []
        t1 = time.monotonic()
        while time.monotonic() - t1 < 1.5:
            stop()
            g = measure()
            if g is not None:
                gs.append(g)
            time.sleep(0.1)
        if not gs:
            # どちらの端が見えないかを記録する
            rp, P = robot(), scan_local()
            if rp is not None and P is not None:
                M = to_map(P, rp)
                da = float(np.min(np.hypot(M[:, 0] - A0[0], M[:, 1] - A0[1])))
                db = float(np.min(np.hypot(M[:, 0] - B0[0], M[:, 1] - B0[1])))
                log('測る', f'{name}: 端に一番近い LiDAR の点は、端 A から {da * 100:.0f} cm、端 B から {db * 100:.0f} cm')
            if last is None:
                log('失敗', f'{name}: 隙間の両端が LiDAR で見えません。終えます')
                results.append((name, False, '端が見えない', None, None))
                break
            log('測る', f'{name}: 両端が見えないため、' + ('教えた両端の位置' if k == 0 else '前の回に測った隙間') + 'を使います（通る間は LiDAR で真ん中を保ちます）')
            gs = [last]
        C = np.median([g[0] for g in gs], axis=0)
        n = np.median([g[1] for g in gs], axis=0)
        # 前の回の隙間から中心が 10 cm より、向きが 20° より変わったら、測り違いとみなして前の回の隙間を使う
        if k > 0 and gs[0] is not last:
            nn = n / np.hypot(*n)
            dC = float(np.hypot(*(C - last[0])))
            dA = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(nn, last[1]))))))
            if dC > 0.10 or dA > 20.0:
                log('測る', f'{name}: 測った隙間が前の回と違いすぎます（中心 {dC * 100:.0f} cm、向き {dA:.0f}°）。前の回の隙間を使います')
                gs = [last]
                C, n = last[0], last[1]
        n = n / np.hypot(*n) * dirn                         # 進む向き
        w = float(np.median([g[2] for g in gs]))
        last = (C, n * dirn, w, None, None)
        pre = C - a.pre * n
        rp0 = robot()
        if rp0 is not None:
            log('測る', f'{name}: ロボット {tuple(round(v, 2) for v in rel(rp0[:2]))}、手前の点 {tuple(round(v, 2) for v in rel(pre))}、'
                f'そこまで {math.hypot(pre[0] - rp0[0], pre[1] - rp0[1]) * 100:.0f} cm')
        log('測る', f'{name}: 隙間の幅 {w:.3f} m、中心 {tuple(round(v, 2) for v in rel(C))}。'
            f'横 {a.side * 100:.0f} cm ずつ離れると、中心のずれの許しは ±{max(0.0, w / 2 - a.side) * 100:.1f} cm')
        if w / 2 - a.side < 0.005:
            log('失敗', f'{name}: 隙間が狭すぎます（幅 {w:.3f} m）。終えます')
            results.append((name, False, '狭すぎる', w, None))
            break
        state, t_state = 'align', time.monotonic()
        aligned_yaw, t_dbg, redo = False, 0.0, 0
        t_prog, last_err, boost_x, boost_y = time.monotonic(), (9.0, 9.0), 0.0, 0.0
        min_side, max_lat, ok, why = 9.0, 0.0, False, ''
        while True:
            time.sleep(0.1)
            rp, P = robot(), scan_local()
            if rp is None or P is None:
                stop()                                      # 読めない: 止まって待つ
                if time.monotonic() - t_state > a.step_time:
                    why = '位置か LiDAR を読めない'
                    break
                continue
            x, y, th = rp
            if time.monotonic() - t_state > a.step_time:
                why = f'{state} の段が {a.step_time:.0f} 秒で終わらない'
                break
            rng = np.hypot(P[:, 0], P[:, 1])
            if state == 'align':
                # 先に隙間の向きへ向き、向きを保ったまま前後と横で手前の点へ合わせる
                e = wrap(math.atan2(n[1], n[0]) - th)
                if abs(e) > (a.yaw_tol if not aligned_yaw else 2 * a.yaw_tol):
                    aligned_yaw = False
                    if rng.min() < a.front:
                        why = f'回る前に、まわりの物が {rng.min():.2f} m'
                        break
                    send(0.0, math.copysign(max(0.12, min(0.4, 1.2 * abs(e))), e))
                    continue
                aligned_yaw = True
                dx, dy = pre[0] - x, pre[1] - y
                fwd = dx * math.cos(th) + dy * math.sin(th)          # 前 (+) 後ろ (-)
                lft = -dx * math.sin(th) + dy * math.cos(th)         # 左 (+) 右 (-)
                # 通るのに効くのは横のずれ。前後は 5 cm まで許す。横は、手前の点から隙間までの 40 cm で
                # 中心線に沿って直せるため、まず 2 cm を狙い、5 秒たっても詰め切れないときは 4 cm まで許す
                # (右への横の動きが床で効かないことがあった)
                lat_ok = a.lat_tol if time.monotonic() - t_state < 5.0 else 0.04
                if abs(lft) <= lat_ok and abs(fwd) <= 0.05:
                    state, t_state = 'face', time.monotonic()
                    stop()
                    continue
                # モーターが動き出す速さより遅くしない
                # 2 秒で 5 mm も縮まなければ (床の段差などで動けない)、その向きの速さを 1 cm/s ずつ上げる (6 cm/s まで)
                now = time.monotonic()
                if now - t_prog > 2.0:
                    boost_x = boost_x + 0.01 if abs(fwd) > 0.01 and abs(fwd) > last_err[0] - 0.005 else 0.0
                    boost_y = boost_y + 0.01 if abs(lft) > 0.01 and abs(lft) > last_err[1] - 0.005 else 0.0
                    boost_x, boost_y = min(boost_x, 0.03), min(boost_y, 0.03)
                    t_prog, last_err = now, (abs(fwd), abs(lft))
                vx = 0.0 if abs(fwd) <= 0.005 else math.copysign(max(0.02 + boost_x, min(0.04 + boost_x, 0.6 * abs(fwd))), fwd)
                vy = 0.0 if abs(lft) <= 0.005 else math.copysign(max(0.02 + boost_y, min(0.03 + boost_y, 0.6 * abs(lft))), lft)
                if time.monotonic() - t_dbg > 2.0:
                    t_dbg = time.monotonic()
                    log('合わせる', f'{name}: 前 {fwd * 100:+.1f} cm・左 {lft * 100:+.1f} cm、向きの差 {math.degrees(e):+.1f}°'
                        f'（速さの上乗せ 前後 {boost_x * 100:.0f}・横 {boost_y * 100:.0f} cm/s）')
                if abs(fwd) > 0.005:
                    zone = P[(np.sign(P[:, 0]) == np.sign(fwd)) & (np.abs(P[:, 1]) < a.side)]
                    if len(zone) and np.abs(zone[:, 0]).min() < a.front:
                        why = f'合わせる途中、{"前" if fwd > 0 else "後ろ"}の物が {np.abs(zone[:, 0]).min():.2f} m'
                        break
                if abs(lft) > 0.005:
                    zone = P[(np.sign(P[:, 1]) == np.sign(lft)) & (np.abs(P[:, 0]) < 0.14)]
                    if len(zone) and np.abs(zone[:, 1]).min() < 0.16:
                        why = f'合わせる途中、{"左" if lft > 0 else "右"}の物が {np.abs(zone[:, 1]).min():.2f} m'
                        break
                send(vx, 1.0 * e, vy)
            elif state == 'face':
                e = wrap(math.atan2(n[1], n[0]) - th)
                if abs(e) <= a.yaw_tol:
                    stop()
                    time.sleep(0.3)
                    lft_now = -(pre[0] - x) * math.sin(th) + (pre[1] - y) * math.cos(th)
                    if abs(lft_now) > 0.045:
                        state, t_state = 'align', time.monotonic()      # 回る間にずれた: 合わせ直す
                        continue
                    state, t_state = 'pass', time.monotonic()
                    log('通る', f'{name}: 手前の点から {math.hypot(pre[0] - x, pre[1] - y) * 100:.1f} cm、向きの差 {math.degrees(e):.1f}° で通り始めます')
                    continue
                if rng.min() < a.front:
                    why = f'回る前に、まわりの物が {rng.min():.2f} m'
                    break
                send(0.0, math.copysign(max(0.12, min(0.4, 1.2 * abs(e))), e))
            elif state == 'pass':
                along = (x - C[0]) * n[0] + (y - C[1]) * n[1]
                lat = -(x - C[0]) * n[1] + (y - C[1]) * n[0]
                max_lat = max(max_lat, abs(lat))
                if along >= a.post:
                    ok = True
                    break
                side = P[np.abs(P[:, 0]) <= 0.12]
                left, right = side[side[:, 1] > 0], side[side[:, 1] < 0]
                dl = float(left[:, 1].min()) if len(left) else 9.0
                dr = float(-right[:, 1].max()) if len(right) else 9.0
                min_side = min(min_side, dl, dr)
                if min(dl, dr) < a.side:
                    why = f'横の物が LiDAR から {min(dl, dr) * 100:.1f} cm（左 {dl * 100:.1f}・右 {dr * 100:.1f}）'
                    break
                ahead = P[(P[:, 0] > 0) & (np.abs(P[:, 1]) < 0.10)]
                if len(ahead) and ahead[:, 0].min() < a.front:
                    q = ahead[np.argmin(ahead[:, 0])]
                    why = f'前の物が {q[0]:.2f} m（左右 {q[1] * 100:+.1f} cm、そのときの中心線からのずれ {lat * 100:+.1f} cm）'
                    break
                # 隙間に入る前に中心線から許しを超えてずれたら、止まって合わせ直す (2 回まで)
                if -0.20 < along < -0.05 and abs(lat) > max(0.0, w / 2 - a.side) and redo < 2:
                    redo += 1
                    stop()
                    log('合わせ直す', f'{name}: 隙間の手前で中心線から {lat * 100:+.1f} cm ずれたため、手前の点へ戻ります（{redo} 回目）')
                    state, t_state = 'align', time.monotonic()
                    aligned_yaw, t_prog, last_err, boost_x, boost_y = False, time.monotonic(), (9.0, 9.0), 0.0, 0.0
                    continue
                # 真ん中へ: 隙間の両側の物 (左右とも 30 cm 以内) が見えていれば LiDAR で、見えなければ隙間の中心線で
                # (手前では、隙間とは別の物が左右に見え、それに引かれてずれたため)
                off = (dl - dr) / 2 if dl < 0.30 and dr < 0.30 else -lat   # 正: 左に余裕がある = 左へ寄せたい
                he = wrap(math.atan2(n[1], n[0]) - th)
                send(a.v, max(-0.3, min(0.3, 1.2 * he + 4.0 * off)))
        stop()
        dt = time.monotonic() - t_state
        if ok:
            log('通った', f'■ {name}: 通り抜けました（{dt:.1f} 秒、横の物まで最小 {min_side * 100:.1f} cm、中心線からのずれ最大 {max_lat * 100:.1f} cm）')
        results.append((name, ok, why, w, min_side if ok else None))
        if not ok:
            # 安全に関わらない失敗 (隙間に入る前の、寄せる・向く段の時間切れ) は、同じ回を 2 回までやり直す。
            # 物が近すぎたときと、隙間の中での失敗は、その場で終える
            if state in ('align', 'face') and why.endswith('で終わらない') and tries < MAX_TRIES:
                tries += 1
                log('やり直す', f'{name}: {why}。測るところから、やり直します（{tries}/{MAX_TRIES} 回目）')
                continue
            log('失敗', f'{name}: {why}。終えます')
            break
        k, tries = k + 1, 0
        time.sleep(1.0)
        dirn = -dirn

    stop()
    n_ok = sum(1 for r in results if r[1])
    log('まとめ', f'{n_ok}/{len(results)} 回通り抜けました（予定 {passes} 回）。' +
        '、'.join(f'{r[0]}: ' + ('○' if r[1] else f'× {r[2]}') for r in results))

    # 出発点へ戻る (所有者の依頼 2026-12-31): Nav2 で近くへ、それから向き、向きを保ったまま前後と横で合わせ、ずれを記録する
    def home_err():
        rp = robot()
        if rp is None:
            return None
        x, y, th = rp
        c, s_ = math.cos(th0), math.sin(th0)
        return c * (x - x0) + s_ * (y - y0), -s_ * (x - x0) + c * (y - y0), wrap(th - th0)

    if dirn < 0:
        log('戻る', '隙間の奥にいるため、出発点へは戻りません（Nav2 では隙間を抜けにくい）')
    else:
        t_home = time.monotonic()
        e0 = home_err()
        if e0 is not None and math.hypot(e0[0], e0[1]) > 0.08:
            hg = PoseStamped()
            hg.header.frame_id = 'map'
            hg.header.stamp = nav.get_clock().now().to_msg()
            hg.pose.position.x, hg.pose.position.y = float(x0), float(y0)
            hg.pose.orientation.z, hg.pose.orientation.w = math.sin(th0 / 2), math.cos(th0 / 2)
            log('戻る', f'出発点へ Nav2 で戻ります（いま 前 {e0[0] * 100:+.0f} cm・左 {e0[1] * 100:+.0f} cm）')
            nav.goToPose(hg)
            while not nav.isTaskComplete():
                rclpy.spin_once(nav, timeout_sec=0.1)
                e = home_err()
                if e is not None and math.hypot(e[0], e[1]) <= 0.08 or time.monotonic() - t_home > 90.0:
                    nav.cancelTask()
                    break
            stop()
            time.sleep(0.5)
        why, ok_yaw, t_f = '', False, time.monotonic()
        t_prog, last_err, bx, by = t_f, (9.0, 9.0), 0.0, 0.0
        while True:
            time.sleep(0.1)
            e, P = home_err(), scan_local()
            if e is None or P is None:
                stop()
                if time.monotonic() - t_f > 25.0:
                    why = '位置か LiDAR を読めない'
                    break
                continue
            f, l, ay = e
            if time.monotonic() - t_f > 25.0:
                why = '25 秒で合わせきれなかった'
                break
            if abs(ay) > (2 * a.yaw_tol if ok_yaw else a.yaw_tol):
                ok_yaw = False
                if np.hypot(P[:, 0], P[:, 1]).min() < a.front:
                    why = 'まわりの物が近く、回れない'
                    break
                send(0.0, math.copysign(max(0.12, min(0.4, 1.2 * abs(ay))), -ay))
                continue
            ok_yaw = True
            fwd, lft = -f, -l
            tol = 0.02 if time.monotonic() - t_f < 10.0 else 0.03
            if abs(fwd) <= tol and abs(lft) <= tol:
                if abs(ay) <= a.yaw_tol:
                    break
                continue
            if time.monotonic() - t_prog > 2.0:
                bx = min(0.03, bx + 0.01) if abs(fwd) > 0.01 and abs(fwd) > last_err[0] - 0.005 else 0.0
                by = min(0.03, by + 0.01) if abs(lft) > 0.01 and abs(lft) > last_err[1] - 0.005 else 0.0
                t_prog, last_err = time.monotonic(), (abs(fwd), abs(lft))
            vx = 0.0 if abs(fwd) <= 0.005 else math.copysign(max(0.02 + bx, min(0.04 + bx, 0.6 * abs(fwd))), fwd)
            vy = 0.0 if abs(lft) <= 0.005 else math.copysign(max(0.02 + by, min(0.03 + by, 0.6 * abs(lft))), lft)
            if vx:
                zone = P[(np.sign(P[:, 0]) == np.sign(fwd)) & (np.abs(P[:, 1]) < a.side)]
                if len(zone) and np.abs(zone[:, 0]).min() < a.front:
                    why = '合わせる途中に物が近い'
                    break
            if vy:
                zone = P[(np.sign(P[:, 1]) == np.sign(lft)) & (np.abs(P[:, 0]) < 0.14)]
                if len(zone) and np.abs(zone[:, 1]).min() < 0.16:
                    why = '合わせる途中に横の物が近い'
                    break
            send(vx, -1.0 * ay, vy)
        stop()
        e = home_err()
        if e is not None:
            log('戻る', f'■ 出発点からのずれ: 前 {e[0] * 100:+.1f} cm・左 {e[1] * 100:+.1f} cm、向き {math.degrees(e[2]):+.1f}°'
                + (f'（{why}）' if why else '') + f'。戻るのに {time.monotonic() - t_home:.1f} 秒')
    nav.destroy_node()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
