#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class DinamikYolBulucu(Node):
    def __init__(self):
        super().__init__("dinamik_yol_bulucu")
        self.declare_parameter("goal_x", 10.5)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("max_speed", 0.78)
        self.declare_parameter("max_turn_rate", 2.85)
        self.declare_parameter("danger_dist", 4.25)
        self.declare_parameter("stop_dist", 1.45)
        self.declare_parameter("min_wall_dist", 0.46)

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.goal_tol = 0.35
        self.detect_range = 9.0
        self.danger_dist = float(self.get_parameter("danger_dist").value)
        self.stop_dist = float(self.get_parameter("stop_dist").value)
        self.avoid_dist = 3.45
        self.close_dist = 0.78
        self.reverse_dist = 0.28
        self.min_wall_dist = float(self.get_parameter("min_wall_dist").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.reverse_speed = -0.10
        self.max_turn_rate = float(self.get_parameter("max_turn_rate").value)

        self.prev_lin = 0.0
        self.prev_ang = 0.0
        self.reverse_ticks = 0
        self.commit_turn = 0.0
        self.commit_ticks = 0
        self.reached = False

        self.rx, self.ry, self.ryaw = -11.3, 0.0, 0.0
        self.scan = None

        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.goal_pub = self.create_publisher(Bool, "/hedef_ulasildi", 10)
        self.timer = self.create_timer(0.05, self.loop)

    def odom_cb(self, msg: Odometry):
        self.rx = msg.pose.pose.position.x
        self.ry = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.ryaw = math.atan2(siny, cosy)

    def scan_cb(self, msg: LaserScan):
        self.scan = msg

    @staticmethod
    def sar(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def sektor_acikligi(self, scan: LaserScan, min_deg: float, max_deg: float) -> float:
        mn, mx = math.radians(min_deg), math.radians(max_deg)
        vals = []
        a = scan.angle_min
        r_min = max(0.02, float(scan.range_min))
        r_max = float(scan.range_max) if math.isfinite(scan.range_max) and scan.range_max > 0.0 else self.detect_range
        for r in scan.ranges:
            if mn <= a <= mx:
                if math.isfinite(r):
                    if r < r_min:
                        vals.append(r_min)
                    elif r <= r_max:
                        vals.append(min(r, self.detect_range))
            a += scan.angle_increment
        return min(vals) if vals else self.detect_range

    def en_iyi_yon(self, scan: LaserScan, hedef_yon: float, front_left: float, front_right: float):
        n_sec = 57
        span = math.radians(260.0)
        start = -span / 2.0
        step = span / n_sec
        best_s, best_a = -1e9, hedef_yon

        r_min = max(0.02, float(scan.range_min))
        r_max = float(scan.range_max) if math.isfinite(scan.range_max) and scan.range_max > 0.0 else self.detect_range

        for i in range(n_sec):
            s0 = start + i * step
            s1 = s0 + step
            c = 0.5 * (s0 + s1)
            vals = []
            a = scan.angle_min
            for r in scan.ranges:
                if s0 <= a <= s1:
                    if math.isfinite(r):
                        if r < r_min:
                            vals.append(r_min)
                        elif r <= r_max:
                            vals.append(min(r, self.detect_range))
                a += scan.angle_increment
            cd = min(vals) if vals else self.detect_range
            g_err = abs(self.sar(c - hedef_yon))

            score = (5.8 * cd) - (1.25 * g_err) - (0.12 * abs(c))
            if cd < self.close_dist:
                score -= 90.0 * (self.close_dist - cd)
            elif cd < self.avoid_dist:
                score -= 36.0 * (self.avoid_dist - cd)
            if cd < self.stop_dist:
                score -= 62.0

            if c > 0.05 and front_left < self.avoid_dist:
                score -= 30.0 * (self.avoid_dist - front_left)
            elif c < -0.05 and front_right < self.avoid_dist:
                score -= 30.0 * (self.avoid_dist - front_right)

            if score > best_s:
                best_s, best_a = score, c
        return best_a

    def _yay_komutu(self, target_lin: float, target_ang: float) -> Twist:
        max_dlin = 0.12
        max_dang = 0.38
        lin = max(self.prev_lin - max_dlin, min(self.prev_lin + max_dlin, target_lin))
        ang = max(self.prev_ang - max_dang, min(self.prev_ang + max_dang, target_ang))
        self.prev_lin = lin
        self.prev_ang = ang

        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        return t

    def loop(self):
        dx, dy = self.goal_x - self.rx, self.goal_y - self.ry
        dist = math.hypot(dx, dy)

        if self.reached or dist <= self.goal_tol or self.rx >= self.goal_x - 0.12:
            self.reached = True
            self.prev_lin = 0.0
            self.prev_ang = 0.0
            self.pub.publish(Twist())
            self.goal_pub.publish(Bool(data=True))
            return

        self.goal_pub.publish(Bool(data=False))

        if self.scan is None:
            self.pub.publish(self._yay_komutu(0.0, 0.0))
            return

        scan = self.scan
        rel_goal = self.sar(math.atan2(dy, dx) - self.ryaw)
        front = self.sektor_acikligi(scan, -65.0, 65.0)
        front_left = self.sektor_acikligi(scan, 10.0, 100.0)
        front_right = self.sektor_acikligi(scan, -100.0, -10.0)
        left = self.sektor_acikligi(scan, 35.0, 135.0)
        right = self.sektor_acikligi(scan, -135.0, -35.0)

        min_any = min(front, front_left, front_right, left, right)

        if min_any < self.close_dist:
            self.commit_ticks = 0
            escape_dir = 0.90 if left >= right else -0.90
            if front <= self.reverse_dist and min(left, right) < 0.35:
                self.reverse_ticks = 1
                self.commit_turn = escape_dir * 0.78
                self.commit_ticks = 12
                self.pub.publish(self._yay_komutu(self.reverse_speed, self.commit_turn))
                return

            chosen = escape_dir
            self.commit_turn = chosen
            self.commit_ticks = 12
            ang = max(-self.max_turn_rate, min(self.max_turn_rate, 3.3 * chosen))
            self.pub.publish(self._yay_komutu(0.32, ang))
            return

        if self.reverse_ticks > 0:
            self.reverse_ticks -= 1
            self.pub.publish(self._yay_komutu(self.reverse_speed, self.commit_turn))
            return

        near_threat = min(front, front_left, front_right) < self.avoid_dist
        best = self.en_iyi_yon(scan, rel_goal, front_left, front_right)

        if self.commit_ticks > 0:
            self.commit_ticks -= 1
            blend = 0.65 if self.commit_ticks > 3 else 0.25
            chosen = self.sar(blend * self.commit_turn + (1.0 - blend) * rel_goal)
        else:
            chosen = best
            if near_threat or front < self.danger_dist:
                if front_left < front_right:
                    maneuver_a = -max(0.65, abs(best))
                elif front_right < front_left:
                    maneuver_a = max(0.65, abs(best))
                else:
                    maneuver_a = best if abs(best) > 0.30 else (0.72 if left >= right else -0.72)
                chosen = self.sar(0.75 * maneuver_a + 0.25 * rel_goal)
                self.commit_turn = chosen
                self.commit_ticks = 11

        if left < self.min_wall_dist and right > left:
            chosen -= 0.45
        elif right < self.min_wall_dist and left > right:
            chosen += 0.45

        ang = max(-self.max_turn_rate, min(self.max_turn_rate, 3.15 * chosen))
        if near_threat or front < self.danger_dist:
            min_clearance = min(front, front_left, front_right)
            ratio = max(0.55, (min_clearance - self.reverse_dist) / max(0.05, (self.danger_dist - self.reverse_dist)))
            lin = max(0.36, self.max_speed * ratio * max(0.55, 1.0 - 0.18 * abs(chosen)))
        else:
            lin = self.max_speed * max(0.70, 1.0 - 0.14 * abs(chosen)) * min(1.0, dist / 1.2)

        self.pub.publish(self._yay_komutu(lin, ang))


def main(args=None):
    rclpy.init(args=args)
    node = DinamikYolBulucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.pub.publish(Twist())
                node.goal_pub.publish(Bool(data=True))
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
