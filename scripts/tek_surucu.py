#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class TekSurucu(Node):
    def __init__(self):
        super().__init__("tek_surucu")

        self.goal_x = 10.5
        self.goal_y = 0.0
        self.goal_tol = 0.45

        self.stop_dist = 0.90
        self.avoid_dist = 1.65
        self.min_gap_dist = 1.30
        self.min_gap_span_deg = 38.0

        self.insan_configs = [
            (1,  8.5, 2.0, 0.35, 0.0),
            (2,  8.5, 2.0, 0.35, 4.0),
            (3,  8.5, 2.0, 0.35, 8.0),
            (4,  8.5, 2.0, 0.35, 12.0),
            (5,  8.5, 2.0, 0.35, 2.0),
            (6,  8.5, 2.0, 0.35, 6.0),
            (7,  7.5, 2.0, 0.35, 0.0),
            (8,  7.5, 2.0, 0.35, 3.0),
            (9,  7.0, 2.0, 0.34, 1.5),
            (10, 7.0, 2.0, 0.34, 4.5),
            (11, 6.5, 2.0, 0.35, 2.5),
            (12, 6.5, 2.0, 0.35, 5.5),
        ]

        self.insan_pubs = {
            idx: self.create_publisher(Twist, f"/insan_{idx}/cmd_vel", 10)
            for idx, _, _, _, _ in self.insan_configs
        }
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

        self.robot_x = -10.5
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.has_odom = False
        self.ranges = []
        self.angle_min = -math.pi
        self.angle_inc = 0.01

        self.start_time = None
        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info("tek_surucu basladi: 12 insan + otonom robot kacinma aktif.")

    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.has_odom = True

    def scan_cb(self, msg: LaserScan):
        self.ranges = list(msg.ranges)
        self.angle_min = msg.angle_min
        self.angle_inc = msg.angle_increment

    def sector_min_dist(self, deg_start: float, deg_end: float) -> float:
        if not self.ranges or self.angle_inc == 0.0:
            return 10.0
        min_d = 10.0
        for i, r in enumerate(self.ranges):
            if math.isnan(r) or math.isinf(r) or r <= 0.05:
                continue
            ang_deg = math.degrees(self.angle_min + i * self.angle_inc)
            while ang_deg > 180.0:
                ang_deg -= 360.0
            while ang_deg < -180.0:
                ang_deg += 360.0
            if deg_start <= ang_deg <= deg_end and r < min_d:
                min_d = r
        return min_d

    def best_open_direction(self, desired_yaw: float) -> float:
        if not self.ranges or self.angle_inc == 0.0:
            return 0.0

        samples = []
        for i, r in enumerate(self.ranges):
            ang_deg = math.degrees(self.angle_min + i * self.angle_inc)
            while ang_deg > 180.0:
                ang_deg -= 360.0
            while ang_deg < -180.0:
                ang_deg += 360.0
            if -95.0 <= ang_deg <= 95.0:
                if math.isinf(r) or r > 10.0:
                    is_open = True
                elif math.isnan(r) or r <= 0.05:
                    is_open = False
                else:
                    is_open = (r >= self.min_gap_dist)
                samples.append((ang_deg, is_open))

        samples.sort(key=lambda x: x[0])
        candidates = []
        cur_start = None
        prev_ang = None

        for ang_deg, is_open in samples:
            if is_open:
                if cur_start is None:
                    cur_start = ang_deg
                prev_ang = ang_deg
            else:
                if cur_start is not None and prev_ang is not None:
                    span = prev_ang - cur_start
                    if span >= self.min_gap_span_deg:
                        candidates.append(0.5 * (cur_start + prev_ang))
                cur_start = None
                prev_ang = None

        if cur_start is not None and prev_ang is not None:
            span = prev_ang - cur_start
            if span >= self.min_gap_span_deg:
                candidates.append(0.5 * (cur_start + prev_ang))

        if not candidates:
            return 0.0

        goal_rel_deg = math.degrees(desired_yaw - self.robot_yaw)
        while goal_rel_deg > 180.0:
            goal_rel_deg -= 360.0
        while goal_rel_deg < -180.0:
            goal_rel_deg += 360.0

        best_deg = min(candidates, key=lambda c: abs(c - goal_rel_deg))
        return math.radians(best_deg)

    def update_insanlar(self, elapsed: float):
        for idx, leg_sec, turn_sec, speed, offset in self.insan_configs:
            msg = Twist()
            if elapsed < offset:
                self.insan_pubs[idx].publish(msg)
                continue

            t = (elapsed - offset) % (2.0 * (leg_sec + turn_sec))
            if t < leg_sec:
                msg.linear.x = speed
                msg.angular.z = 0.0
            elif t < leg_sec + turn_sec:
                msg.linear.x = 0.0
                msg.angular.z = 1.57
            elif t < 2.0 * leg_sec + turn_sec:
                msg.linear.x = speed
                msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0
                msg.angular.z = 1.57
            self.insan_pubs[idx].publish(msg)

    def update_robot(self):
        cmd = Twist()

        if self.has_odom:
            dx = self.goal_x - self.robot_x
            dy = self.goal_y - self.robot_y
            if math.hypot(dx, dy) < self.goal_tol:
                self.cmd_pub.publish(cmd)
                self.get_logger().info("Hedef kapiya ulasildi!", throttle_duration_sec=2.0)
                return
            desired_yaw = math.atan2(dy, dx)
        else:
            desired_yaw = 0.0

        front_d = self.sector_min_dist(-35.0, 35.0)
        left_d = self.sector_min_dist(35.0, 90.0)
        right_d = self.sector_min_dist(-90.0, -35.0)

        yaw_err = desired_yaw - self.robot_yaw
        while yaw_err > math.pi:
            yaw_err -= 2.0 * math.pi
        while yaw_err < -math.pi:
            yaw_err += 2.0 * math.pi

        if front_d < self.stop_dist:
            cmd.linear.x = 0.0
            best_delta = self.best_open_direction(desired_yaw)
            if abs(best_delta) > 0.05:
                cmd.angular.z = 0.90 if best_delta > 0.0 else -0.90
            else:
                cmd.angular.z = 0.85 if left_d >= right_d else -0.85
            self.get_logger().info(
                f"DUR + DON (on={front_d:.2f}m, sol={left_d:.2f}m, sag={right_d:.2f}m)",
                throttle_duration_sec=0.6,
            )
        elif front_d < self.avoid_dist:
            best_delta = self.best_open_direction(desired_yaw)
            cmd.linear.x = 0.05
            cmd.angular.z = max(-0.95, min(0.95, 1.65 * best_delta))
            self.get_logger().info(
                f"KACINMA (on={front_d:.2f}m, sol={left_d:.2f}m, sag={right_d:.2f}m)",
                throttle_duration_sec=0.6,
            )
        else:
            cmd.linear.x = 0.16
            cmd.angular.z = max(-0.75, min(0.75, 1.40 * yaw_err))

        self.cmd_pub.publish(cmd)

    def loop(self):
        if not rclpy.ok():
            return
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if now_sec <= 0.0:
            return
        if self.start_time is None:
            self.start_time = now_sec
        elapsed = now_sec - self.start_time

        self.update_insanlar(elapsed)
        self.update_robot()

    def stop_all(self):
        if not rclpy.ok():
            return
        zero = Twist()
        for pub in self.insan_pubs.values():
            try:
                pub.publish(zero)
            except Exception:
                pass
        try:
            self.cmd_pub.publish(zero)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = TekSurucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
