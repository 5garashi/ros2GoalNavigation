#!/usr/bin/env python3
# ファイル名 / File: navigators/nav2/touch_known.py
# 概要 / Description: Nav2 の段階 1: ゴールの位置を教えて、G1 → G2 → G3 の順にそばまで行けるかを確かめる (見分けはしない)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-30
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (ロボットのコンテナの中。bringup.launch.py を先に起動しておく):
#   python3 touch_known.py --g1 -0.25 0.70 --g2 0.15 -0.43 --g3 -0.80 0.00 --time-limit 300
# 位置は出発点から [m]: x が前、y が左 (出発のときのロボットの向きで)。
# それぞれのゴールで、中心から --reach の円の上の 16 か所への道を Nav2 に計画させ、いちばん短い所へ行く。
# そばに来たら、LiDAR で見えた棒に正面を向け、車体の前の端が棒から --gap になるまでまっすぐ寄る (所有者の依頼 2026-12-30:
# 10 cm 以内に近づき、写真に写るよう正面を向いてからタッチ)。写真を撮り、ゴールの番号の回数だけブザーを鳴らす。
# 行けなければ、ほかの向きの所を試す。
"""Stage 1 of Nav2 on the real robot: go next to each goal at a known position, in order, and beep."""
import argparse
import math
import time

import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

try:
    import cv2
except ImportError:
    cv2 = None
try:
    from ros_robot_controller_msgs.msg import BuzzerState
except ImportError:                                   # ロボットのソフトが読み込まれていない: ブザーなし
    BuzzerState = None

T0 = time.monotonic()
LIDAR_TO_FRONT = 0.118    # LiDAR (中心から後ろへ 0.012 m) から車体の前の端 (中心から前へ 0.106 m) まで [m] (robots/mentorpi_m1.yaml)
WALL_MIN = 0.16                 # LiDAR (車体の中心) から壁まで、これより近づかない [m] (所有者の指示 2026-12-30)
CAMERA = '/ascamera/camera_publisher/rgb0/image'


def log(tag, text):
    print(f'{time.monotonic() - T0:6.1f} s  [{tag}] {text}', flush=True)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose(nav, x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def path_len(path):
    ps = path.poses
    return sum(math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
               for a, b in zip(ps, ps[1:]))


def main():
    ap = argparse.ArgumentParser()
    for k in (1, 2, 3):
        ap.add_argument(f'--g{k}', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    ap.add_argument('--reach', type=float, default=0.27, help='ゴールの中心から、着く所までの距離 [m]')
    ap.add_argument('--time-limit', type=float, default=300.0)
    ap.add_argument('--near', type=float, default=0.31, help='ゴールの中心からこの距離に入ったら、着いたとする [m]')
    ap.add_argument('--try-time', type=float, default=40.0, help='1 つの所へこの秒数で着けなければ、ほかの所へ [s]')
    ap.add_argument('--gap', type=float, default=0.08, help='最後に寄って、車体の前の端から棒までをこの距離にする [m]')
    ap.add_argument('--pole-near', type=float, default=0.15, help='教えた位置からこの距離以内に見えた物だけを、寄る棒とする [m]')
    ap.add_argument('--approach-max', type=float, default=0.45, help='最後にまっすぐ寄る距離の上限 [m] (見えない低い物を押さないため)')
    ap.add_argument('--log-name', default=time.strftime('stage1-%Y%m%d-%H%M%S'))
    a = ap.parse_args()

    rclpy.init()
    nav = BasicNavigator()
    buf = Buffer()
    tf_node = rclpy.create_node('touch_known_tf')            # 位置は別の node で受け取る (BasicNavigator は自分の node を回すため)
    TransformListener(buf, tf_node, spin_thread=True)
    beep_pub = nav.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 10) if BuzzerState else None
    cmd_pub = nav.create_publisher(Twist, '/controller/cmd_vel', 10)
    latest = {}
    tf_node.create_subscription(LaserScan, '/scan_raw', lambda m: latest.__setitem__('scan', m), qos_profile_sensor_data)
    tf_node.create_subscription(Image, CAMERA, lambda m: latest.__setitem__('img', m), qos_profile_sensor_data)
    logdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
    os.makedirs(logdir, exist_ok=True)

    def send(v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        cmd_pub.publish(t)

    def nearest(center, half, lo, hi):
        """(range, angle) of the nearest laser point within half of angle center (robot front = 0) and lo..hi m."""
        sc = latest.get('scan')
        if sc is None:
            return None
        r = np.asarray(sc.ranges, float)
        ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        d = np.arctan2(np.sin(ang - center), np.cos(ang - center))
        ok = np.isfinite(r) & (r > sc.range_min) & (np.abs(d) <= half) & (r >= lo) & (r <= hi)
        if not ok.any():
            return None
        i = int(np.argmin(np.where(ok, r, np.inf)))
        return float(r[i]), float(math.atan2(math.sin(ang[i]), math.cos(ang[i])))

    def turn_to(err, tmax=8.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < tmax:
            e = err()
            if e is None or abs(e) < 0.04:
                break
            w = max(0.18, min(0.5, 1.2 * abs(e)))
            send(0.0, math.copysign(w, e))
            time.sleep(0.1)
        send(0.0, 0.0)
        time.sleep(0.3)

    def photo(k):
        m = latest.get('img')
        if m is None or cv2 is None or m.encoding not in ('bgr8', 'rgb8'):
            return None
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step // 3 if m.step else m.width, 3)[:, :m.width]
        if m.encoding == 'rgb8':
            img = img[:, :, ::-1]
        img = np.ascontiguousarray(img).copy()          # 受け取った画像は書き換えられないため、写しに書く
        cv2.putText(img, f'G{k} touch {time.monotonic() - start:.1f} s', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        path = os.path.join(logdir, f'{a.log_name}_G{k}.jpg')
        cv2.imwrite(path, img)
        return path

    def points_map():
        """Laser points as (range, angle from the robot front, map x, map y) arrays, or None."""
        sc = latest.get('scan')
        if sc is None:
            return None
        x, y, th = robot()
        r = np.asarray(sc.ranges, float)
        ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        ok = np.isfinite(r) & (r > sc.range_min) & (r < 2.0)
        r, ang = r[ok], np.arctan2(np.sin(ang[ok]), np.cos(ang[ok]))
        lx, ly = x - 0.012 * math.cos(th), y - 0.012 * math.sin(th)       # LiDAR は中心から後ろへ 0.012 m
        return r, ang, lx + r * np.cos(ang + th), ly + r * np.sin(ang + th)

    def pole_near(px, py, within):
        """The laser point nearest to (px, py) in the map, if within: (range, angle, mx, my), else None."""
        pm = points_map()
        if pm is None:
            return None
        r, ang, mx, my = pm
        d = np.hypot(mx - px, my - py)
        if not len(d) or d.min() > within:
            return None
        i = int(np.argmin(d))
        return float(r[i]), float(ang[i]), float(mx[i]), float(my[i])

    def final_approach(gx, gy):
        """Face the pole the laser sees at the taught goal position (within a.pole_near), and drive straight until the
        robot front is a.gap from it. ('ok', gap), ('none', None) when no pole is seen there, or ('blocked', gap) when
        something else comes between (2026-12-30 stage 1, fourth run: the nearest object was the end of the paper
        wall, 0.21 m from G1, and the robot touched it from the wrong side of the wall)."""
        def err_map():
            x, y, th = robot()
            e = math.atan2(gy - y, gx - x) - th
            return math.atan2(math.sin(e), math.cos(e))
        turn_to(err_map)
        q = pole_near(gx, gy, a.pole_near)
        if q is None:
            log('寄せ', f'教えた位置の {a.pole_near * 100:.0f} cm 以内に棒が見えません')
            return 'none', None
        tx, ty = q[2], q[3]                                  # 寄る棒 (地図の座標)。見えるたびに少しずつ直す

        def err_pole():
            nonlocal tx, ty
            p = pole_near(tx, ty, 0.08)
            if p is None:
                return None
            tx, ty = 0.7 * tx + 0.3 * p[2], 0.7 * ty + 0.3 * p[3]
            return p[1]
        turn_to(err_pole)
        t0 = time.monotonic()
        x0_, y0_, _ = robot()
        gap = None
        while time.monotonic() - t0 < 15.0:
            p = pole_near(tx, ty, 0.08)
            if p is None:
                break
            gap = p[0] - LIDAR_TO_FRONT
            pm = points_map()                                   # 棒より手前に、ゴールの外の物がある (同じゴールのほかの棒は除く)
            if pm is not None:
                r, ang, mx, my = pm
                other = np.hypot(mx - gx, my - gy) > a.pole_near + 0.05
                bad = (np.abs(ang) <= math.radians(20)) & (r < p[0] - 0.04) & other
                if (other & (r < WALL_MIN)).any():              # どの向きでも、壁が LiDAR から WALL_MIN より近い: これ以上寄らない
                    send(0.0, 0.0)
                    log('寄せ', f'ゴールの外の物が LiDAR から {float(r[other].min()):.2f} m にあるため、この向きからは寄りません')
                    return 'blocked', gap
                if bad.any():
                    send(0.0, 0.0)
                    log('寄せ', f'棒の手前 {float(r[bad].min()) - LIDAR_TO_FRONT:.2f} m にほかの物があるため、この向きからは寄りません')
                    return 'blocked', gap
            x, y, _ = robot()
            if gap <= a.gap or math.hypot(x - x0_, y - y0_) >= a.approach_max:
                break
            send(0.04 if gap < a.gap + 0.08 else 0.06, max(-0.3, min(0.3, 1.0 * p[1])))
            time.sleep(0.1)
        send(0.0, 0.0)
        time.sleep(0.3)
        p = pole_near(tx, ty, 0.08)
        return 'ok', (p[0] - LIDAR_TO_FRONT if p else gap)

    def back_off():
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:                  # 0.1 m 下がる (次の道を、棒に近すぎる所から計画しないため)
            send(-0.05, 0.0)
            time.sleep(0.1)
        send(0.0, 0.0)

    def beep(times, on=0.1, freq=2000):
        if beep_pub is None:
            return
        m = BuzzerState()
        m.freq, m.on_time, m.off_time, m.repeat = freq, float(on), 0.15, int(times)
        beep_pub.publish(m)

    def robot():
        t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=1.0))
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    log('準備', 'Nav2 の起動を待ちます / waiting for Nav2')
    nav._waitForNodeToActivate('bt_navigator')              # 位置は slam_toolbox (lifecycle でない) なので、navigator だけ待つ
    while True:
        try:
            x0, y0, th0 = robot()
            break
        except Exception:                                       # noqa: BLE001  地図がまだない
            time.sleep(0.2)
    log('準備', f'出発点 (地図の座標) ({x0:.2f}, {y0:.2f}) 向き {math.degrees(th0):.0f}°')
    start = time.monotonic()

    def to_map(p):
        return (x0 + p[0] * math.cos(th0) - p[1] * math.sin(th0), y0 + p[0] * math.sin(th0) + p[1] * math.cos(th0))

    results = {}
    for k, g in ((1, a.g1), (2, a.g2), (3, a.g3)):
        gx, gy = to_map(g)
        log('ゴール', f'G{k} へ向かいます: 出発点から ({g[0]:.2f}, {g[1]:.2f})')
        done = False
        tried = set()
        while not done and time.monotonic() - start < a.time_limit:
            x, y, _ = robot()
            here = pose(nav, x, y)
            plans = []
            for i in range(16):
                if i in tried:
                    continue
                ang = 2 * math.pi * i / 16
                px, py = gx + a.reach * math.cos(ang), gy + a.reach * math.sin(ang)
                path = nav.getPath(here, pose(nav, px, py, ang + math.pi), use_start=True)
                if path is not None and path.poses:
                    end = path.poses[-1].pose.position
                    if math.hypot(end.x - px, end.y - py) <= 0.10:
                        plans.append((path_len(path), i, px, py, ang))
            if not plans and not getattr(nav, '_cleared', False):
                nav._cleared = True                         # 地図の費用を一度だけ消して、計画し直す (すぐそばの物を太く書いていることがある)
                log('計画', 'どこへも道がないため、費用の地図を消して計画し直します')
                nav.clearAllCostmaps()
                time.sleep(1.5)
                continue
            if not plans:
                log('到達不能', f'G{k} のまわりの、どの所へも道がありません（試した所 {len(tried)}/16）')
                break
            nav._cleared = False
            plans.sort()
            length, i, px, py, ang = plans[0]
            tried.add(i)
            log('計画', f'G{k} のそば ({px - x0:.2f}, {py - y0:.2f}) へ（道のり {length:.2f} m、候補 {len(plans)} 所）')
            nav.goToPose(pose(nav, px, py, ang + math.pi))
            t_try = time.monotonic()
            near = False
            while not nav.isTaskComplete():
                rclpy.spin_once(nav, timeout_sec=0.1)
                try:
                    rx, ry, _ = robot()
                except Exception:                           # noqa: BLE001
                    continue
                if math.hypot(gx - rx, gy - ry) <= a.near:  # 行き先の点でなくても、ゴールのそばに来たら着いたとする (段階 1 の 1 回目: G1 の 0.29 m まで来てから 1 分近く回復の動きをした)
                    nav.cancelTask()
                    near = True
                    break
                if time.monotonic() - start > a.time_limit or time.monotonic() - t_try > a.try_time:
                    nav.cancelTask()
                    break
            if near or nav.getResult() == TaskResult.SUCCEEDED:
                res, gap = final_approach(gx, gy)
                if res != 'ok':
                    back_off()
                    log('失敗', f'G{k} のそば ({px - x0:.2f}, {py - y0:.2f}) からは、棒に寄れませんでした。ほかの向きの所を試します')
                    for j in range(16):
                        if min((j - i) % 16, (i - j) % 16) <= 1:
                            tried.add(j)
                    continue
                x, y, _ = robot()
                d = math.hypot(gx - x, gy - y)
                try:
                    pic = photo(k)
                except Exception as e:                      # noqa: BLE001  写真が撮れなくても、タッチは続ける
                    pic = None
                    log('写真', f'写真を保存できませんでした: {e}')
                beep(k)
                results[k] = time.monotonic() - start
                gtxt = f'車体の前から棒まで {gap * 100:.0f} cm' if gap is not None else '棒は見えず'
                log('タッチ', f'■■■ G{k} にタッチしました ■■■（{gtxt}、教えた中心まで {d:.2f} m、{results[k]:.1f} 秒）'
                    + (f' 写真 {os.path.basename(pic)}' if pic else ''))
                time.sleep(0.4 * k + 0.5)
                if k < 3:
                    back_off()
                done = True
            else:
                why = f'{a.try_time:.0f} 秒で着けない' if time.monotonic() - t_try > a.try_time else str(nav.getResult())
                log('失敗', f'G{k} のそば ({px - x0:.2f}, {py - y0:.2f}) へ行けませんでした（{why}）。ほかの所を試します')
                for j in range(16):                         # 同じ向きの所は飛ばす (隣の 2 つも)
                    if min((j - i) % 16, (i - j) % 16) <= 1:
                        tried.add(j)
        if time.monotonic() - start >= a.time_limit:
            log('時間切れ', f'{a.time_limit:.0f} 秒をこえました')
            break
    beep(1, on=1.0, freq=800)
    total = time.monotonic() - start
    log('まとめ', f'{total:.1f} 秒。' + '、'.join(f'G{k}: ' + (f'{results[k]:.1f} 秒' if k in results else '着けず')
                                               for k in (1, 2, 3)))
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
