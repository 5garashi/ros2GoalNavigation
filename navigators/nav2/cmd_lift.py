# ファイル名 / File: navigators/nav2/cmd_lift.py
# 概要 / Description: Nav2 の遅い速さの指令を、車輪が回り出す速さまで、向き (前進と回転の比) を保って引き上げ、ロボットに渡す
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2027-01-02
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage: bringup.launch.py が起動する (cmd_vel_lift → /controller/cmd_vel)。
# 所有者 2027-01-02: G1 のそばで Nav2 が前進 0.2〜0.5 cm/s・回転 0.016 rad/s を出し続け、車輪が回らず 12 秒ずつ止まった。
# 同じ日に測った、車輪が動き出す速さ: 前進 2 cm/s で指令の約 6 割、回転 0.10 rad/s で約 2 割、0.08 rad/s 以下は回らない。
"""Lift Nav2's slow velocity commands to speeds the wheels follow, keeping the ratio of forward speed to turn rate.

Below the full speeds (V1, W1) the output grows in proportion to the command from the start speeds (VS, WS):
m = F + (1 - F) * n, where n is the larger of |vx| / V1 and |wz| / W1 and F the start level of that axis. Zero stays zero;
commands at or above the full speeds pass unchanged."""
import math

V1, VS = 0.06, 0.03     # 前進: この速さ以上はそのまま / 0 に近い指令はこの速さから [m/s]
W1, WS = 0.20, 0.12     # 回転: 同じく [rad/s]
N_MIN = 0.02            # これより小さい指令 (n) は 0 とみなす (止まっているときのゆらぎで動かない)


def lift(vx, wz):
    """(vx, wz) to send to the robot for Nav2's (vx, wz)."""
    nv, nw = abs(vx) / V1, abs(wz) / W1
    n = max(nv, nw)
    if n < N_MIN:
        return 0.0, 0.0
    if n >= 1.0:
        return vx, wz
    f = VS / V1 if nv >= nw else WS / W1
    s = (f + (1.0 - f) * n) / n
    return vx * s, wz * s


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init()
    node = rclpy.create_node('cmd_lift')
    pub = node.create_publisher(Twist, '/controller/cmd_vel', 10)

    def on_cmd(m):
        o = Twist()
        o.linear.x, o.angular.z = lift(m.linear.x, m.angular.z)
        o.linear.y = m.linear.y
        pub.publish(o)

    node.create_subscription(Twist, 'cmd_vel_lift', on_cmd, 10)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            pub.publish(Twist())                            # 止めるときは 0 を送る (止められた後は送れない)
        except Exception:                                   # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
