#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class DinamikYolBulucu(Node):
    def __init__(self):
        super().__init__("dinamik_yol_bulucu")
        self.declare_parameter("goal_x", 10.5)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("max_speed", 0.36)
        self.declare_parameter("max_turn_rate", 1.85)
        self.declare_parameter("danger_dist", 1.05)
        self.declare_parameter("stop_dist", 0.45)
        self.declare_parameter("min_wall_dist", 0.42)

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.max_turn_rate = float(self.get_parameter("max_turn_rate").value)
        self.danger_dist = float(self.get_parameter("danger_dist").value)
        self.stop_dist = float(self.get_parameter("stop_dist").value)
        self.min_wall_dist = float(self.get_parameter("min_wall_dist").value)

        self.scan = None
        self.pose = None
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.timer = self.create_timer(0.06, self.step)

    def scan_cb(self, msg: LaserScan):
        self.scan = msg

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))

    def sector_min(self, center_rad: float, half_width_rad: float) -> float:
        msg = self.scan
        if msg is None or not msg.ranges:
            return 3.0
        ang = msg.angle_min
        inc = msg.angle_increment
        if inc == 0.0:
            return 3.0
        best = 10.0
        for r in msg.ranges:
            if abs(normalize_angle(ang - center_rad)) <= half_width_rad:
                if math.isfinite(r) and r > 0.05:
                    if r < best:
                        best = r
            ang += inc
        return best

    def desired_goal_heading(self) -> float:
        if self.pose is None:
            return 0.0
        x, y, yaw = self.pose
        return normalize_angle(math.atan2(self.goal_y - y, self.goal_x - x) - yaw)

    def choose_best_direction(self, goal_err: float):
        best_ang = 0.0
        best_score = -1e9
        best_clearance = 0.0

        for i in range(-14, 15):
            cand = i * 0.085
            clear = min(self.sector_min(cand, 0.14), 4.0)
            if clear < self.min_wall_dist:
                continue
            goal_align_cost = 1.25 * abs(normalize_angle(cand - goal_err))
            turn_cost = 0.20 * abs(cand)
            score = clear - goal_align_cost - turn_cost
            if score > best_score:
                best_score = score
                best_ang = cand
                best_clearance = clear

        if best_score < -1e8:
            left_d = self.sector_min(1.1, 0.35)
            right_d = self.sector_min(-1.1, 0.35)
            return (self.max_turn_rate * 0.85 if left_d >= right_d else -self.max_turn_rate * 0.85), min(left_d, right_d)

        return best_ang, best_clearance

    def step(self):
        cmd = Twist()
        if self.scan is None:
            self.cmd_pub.publish(cmd)
            return

        if self.pose is not None:
            dist_to_goal = math.hypot(self.goal_x - self.pose[0], self.goal_y - self.pose[1])
            if dist_to_goal < 0.40:
                self.cmd_pub.publish(cmd)
                return

        front = self.sector_min(0.0, 0.22)
        front_l = self.sector_min(0.42, 0.20)
        front_r = self.sector_min(-0.42, 0.20)
        left_side = self.sector_min(1.35, 0.25)
        right_side = self.sector_min(-1.35, 0.25)

        min_ahead = min(front, front_l, front_r)
        goal_err = self.desired_goal_heading()
        best_ang, best_clear = self.choose_best_direction(goal_err)

        wall_bias = 0.0
        if left_side < self.min_wall_dist:
            wall_bias -= 0.65
        if right_side < self.min_wall_dist:
            wall_bias += 0.65

        if min_ahead < self.stop_dist:
            cmd.linear.x = 0.0
            cmd.angular.z = self.max_turn_rate if best_ang >= 0.0 else -self.max_turn_rate
        elif min_ahead < self.danger_dist or best_clear < 1.15:
            ratio = max(0.45, min_ahead / self.danger_dist)
            cmd.linear.x = self.max_speed * 0.78 * ratio
            cmd.angular.z = max(-self.max_turn_rate, min(self.max_turn_rate, best_ang * 2.15 + wall_bias))
        else:
            target_ang = 0.75 * goal_err + 0.25 * best_ang
            cmd.linear.x = self.max_speed if abs(target_ang) < 0.50 else self.max_speed * 0.62
            cmd.angular.z = max(-self.max_turn_rate, min(self.max_turn_rate, target_ang * 1.95 + wall_bias))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DinamikYolBulucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
