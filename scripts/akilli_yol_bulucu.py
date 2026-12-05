#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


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


class AkilliYolBulucu(Node):
    def __init__(self):
        super().__init__("akilli_yol_bulucu")
        self.declare_parameter("goal_x", 10.5)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("max_speed", 0.20)
        self.declare_parameter("avoid_dist", 0.95)
        self.declare_parameter("stop_dist", 0.42)

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.avoid_dist = float(self.get_parameter("avoid_dist").value)
        self.stop_dist = float(self.get_parameter("stop_dist").value)

        self.scan_msg = None
        self.odom_pose = None
        self.plan_poses = []
        self.goal_sent = False

        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Path, "/plan", self.plan_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.timer = self.create_timer(0.1, self.control_loop)

    def scan_cb(self, msg: LaserScan):
        self.scan_msg = msg

    def odom_cb(self, msg: Odometry):
        pos = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.odom_pose = (pos.x, pos.y, yaw)

    def plan_cb(self, msg: Path):
        self.plan_poses = msg.poses

    def send_nav2_goal(self):
        if self.goal_sent or not self.nav_client.wait_for_server(timeout_sec=0.2):
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.goal_x
        goal.pose.pose.position.y = self.goal_y
        goal.pose.pose.orientation.w = 1.0
        self.nav_client.send_goal_async(goal)
        self.goal_sent = True

    def range_at_angle(self, target_rad: float, half_window_rad: float = 0.14) -> float:
        msg = self.scan_msg
        if msg is None or not msg.ranges:
            return 2.0
        angle = msg.angle_min
        inc = msg.angle_increment
        if inc == 0.0:
            return 2.0
        best = 10.0
        for r in msg.ranges:
            if abs(normalize_angle(angle - target_rad)) <= half_window_rad:
                if math.isfinite(r) and r > 0.05:
                    if r < best:
                        best = r
            angle += inc
        return best

    def best_open_angle(self) -> float:
        # -80 derece ile +80 derece arasında önü en açık yönü seçer
        candidates = [i * 0.14 for i in range(-10, 11)]
        best_angle = 0.0
        best_score = -1e9
        for ang in candidates:
            d = min(self.range_at_angle(ang, 0.12), 4.0)
            # İleri (0 rad) yönüne hafif öncelik, engelden uzaklığa yüksek puan ver
            score = d - 0.25 * abs(ang)
            if score > best_score:
                best_score = score
                best_angle = ang
        return best_angle

    def target_heading_error(self) -> float:
        if self.odom_pose is None:
            return 0.0
        rx, ry, ryaw = self.odom_pose

        # Nav2 global plan varsa ilerideki noktayı hedef al, yoksa doğu kapısını hedef al
        tx, ty = self.goal_x, self.goal_y
        if self.plan_poses:
            idx = min(len(self.plan_poses) - 1, 15)
            p = self.plan_poses[idx].pose.position
            if math.hypot(p.x - rx, p.y - ry) > 0.25:
                tx, ty = p.x, p.y

        desired_yaw = math.atan2(ty - ry, tx - rx)
        return normalize_angle(desired_yaw - ryaw)

    def control_loop(self):
        self.send_nav2_goal()
        twist = Twist()

        if self.odom_pose is not None:
            dist_goal = math.hypot(self.goal_x - self.odom_pose[0], self.goal_y - self.odom_pose[1])
            if dist_goal < 0.40:
                self.cmd_pub.publish(twist)
                return

        front_dist = self.range_at_angle(0.0, 0.25)
        front_left = self.range_at_angle(0.45, 0.22)
        front_right = self.range_at_angle(-0.45, 0.22)
        min_front = min(front_dist, front_left, front_right)

        if min_front < self.stop_dist:
            # Çok yakında insan/engel varsa durup en açık yöne sert dön
            open_ang = self.best_open_angle()
            twist.linear.x = 0.0
            twist.angular.z = 0.95 if open_ang >= 0.0 else -0.95
        elif min_front < self.avoid_dist:
            # İnsan/engel yaklaşırken en açık alana doğru yumuşakça yön değiştir
            open_ang = self.best_open_angle()
            twist.linear.x = max(0.06, self.max_speed * (min_front / self.avoid_dist) * 0.65)
            twist.angular.z = max(-1.1, min(1.1, open_ang * 1.4))
        else:
            # Ön açıksa rota/hedef açısına yönelerek ilerle
            err = self.target_heading_error()
            twist.linear.x = self.max_speed if abs(err) < 0.5 else 0.10
            twist.angular.z = max(-0.9, min(0.9, err * 1.3))

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = AkilliYolBulucu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
