import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class KapiHedefKacinma(Node):
    def __init__(self):
        super().__init__('kapi_hedef_kacinma')

        # Hedef kapi (kapi_dogu_cikis)
        self.goal_x = 10.5
        self.goal_y = 0.0
        self.goal_tol = 0.45

        # Insan gorunce durma, kacinma ve acik pencere esikleri
        self.stop_dist = 0.85
        self.avoid_dist = 1.55
        self.min_gap_dist = 1.25
        self.min_gap_span_deg = 36.0

        self.robot_x = -10.5
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.has_odom = False
        self.ranges = []
        self.angle_min = -math.pi
        self.angle_inc = 0.01

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.timer = self.create_timer(0.05, self.control_loop)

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

    def control_loop(self):
        if not rclpy.ok():
            return
        cmd = Twist()

        if self.has_odom:
            dx = self.goal_x - self.robot_x
            dy = self.goal_y - self.robot_y
            if math.hypot(dx, dy) < self.goal_tol:
                self.cmd_pub.publish(cmd)
                self.get_logger().info('Hedef kapiya ulasildi!', throttle_duration_sec=2.0)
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
                cmd.angular.z = 0.85 if best_delta > 0.0 else -0.85
            else:
                cmd.angular.z = 0.80 if left_d >= right_d else -0.80
        elif front_d < self.avoid_dist:
            best_delta = self.best_open_direction(desired_yaw)
            cmd.linear.x = 0.05
            cmd.angular.z = max(-0.95, min(0.95, 1.6 * best_delta))
        else:
            cmd.linear.x = 0.16
            cmd.angular.z = max(-0.75, min(0.75, 1.4 * yaw_err))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = KapiHedefKacinma()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
