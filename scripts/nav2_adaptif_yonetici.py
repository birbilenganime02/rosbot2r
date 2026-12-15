#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray
from nav2_msgs.action import NavigateToPose


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class Nav2AdaptifYonetici(Node):
    def __init__(self):
        super().__init__("nav2_adaptif_yonetici")
        self.declare_parameter("goal_x", 10.5)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("base_max_vel_x", 0.22)
        self.declare_parameter("base_max_vel_theta", 1.2)
        self.declare_parameter("base_inflation_radius", 0.65)
        self.declare_parameter("stop_dist", 0.65)
        self.declare_parameter("slow_dist", 1.35)
        self.declare_parameter("narrow_corridor_m", 1.50)
        self.declare_parameter("send_goal", True)

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.base_max_vel_x = float(self.get_parameter("base_max_vel_x").value)
        self.base_max_vel_theta = float(self.get_parameter("base_max_vel_theta").value)
        self.base_inflation = float(self.get_parameter("base_inflation_radius").value)
        self.stop_dist = float(self.get_parameter("stop_dist").value)
        self.slow_dist = float(self.get_parameter("slow_dist").value)
        self.narrow_corridor_m = float(self.get_parameter("narrow_corridor_m").value)
        self.send_goal_enabled = bool(self.get_parameter("send_goal").value)

        self.scan_msg = None
        self.odom_pose = None
        self.marker_count = 0
        self.goal_sent = False
        self._last_applied = None
        self._prev_d_min = None

        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(MarkerArray, "/yaya_yogunluk_marker", self.marker_cb, 10)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.ctrl_param_cli = self.create_client(SetParameters, "/controller_server/set_parameters")
        self.local_param_cli = self.create_client(
            SetParameters, "/local_costmap/local_costmap/set_parameters"
        )
        self.global_param_cli = self.create_client(
            SetParameters, "/global_costmap/global_costmap/set_parameters"
        )

        self.timer = self.create_timer(0.25, self.adapt_loop)
        self.get_logger().info("Nav2AdaptifYonetici baslatildi (yon + koridor genisligi aktif).")

    def scan_cb(self, msg: LaserScan):
        self.scan_msg = msg

    def odom_cb(self, msg: Odometry):
        pos = msg.pose.pose.position
        self.odom_pose = (pos.x, pos.y)

    def marker_cb(self, msg: MarkerArray):
        self.marker_count = len(msg.markers)

    def sector_min_range(self, center_rad: float, half_window_rad: float, max_cap: float = 10.0) -> float:
        msg = self.scan_msg
        if msg is None or not msg.ranges:
            return max_cap
        inc = msg.angle_increment
        if inc == 0.0:
            return max_cap
        angle = msg.angle_min
        best = max_cap
        for r in msg.ranges:
            if abs(normalize_angle(angle - center_rad)) <= half_window_rad:
                if math.isfinite(r) and r > 0.05 and r < best:
                    best = r
            angle += inc
        return best

    def perceive_context(self):
        d_front = self.sector_min_range(0.0, 0.55, max_cap=10.0)
        d_left = self.sector_min_range(math.pi / 2.0, 0.35, max_cap=5.0)
        d_right = self.sector_min_range(-math.pi / 2.0, 0.35, max_cap=5.0)
        corridor_width = min(6.0, d_left + d_right)

        approaching = False
        if self._prev_d_min is not None and d_front < (self._prev_d_min - 0.05) and d_front < 2.5:
            approaching = True
        self._prev_d_min = d_front
        return d_front, corridor_width, approaching

    def maybe_send_goal(self):
        if not self.send_goal_enabled or self.goal_sent:
            return
        if self.odom_pose is not None:
            if math.hypot(self.goal_x - self.odom_pose[0], self.goal_y - self.odom_pose[1]) < 0.40:
                self.goal_sent = True
                return
        if not self.nav_client.wait_for_server(timeout_sec=0.1):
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
        self.get_logger().info(f"Nav2 hedefi gonderildi: ({self.goal_x}, {self.goal_y})")

    def _call_set_params(self, client, params):
        if not client.service_is_ready():
            return
        req = SetParameters.Request()
        req.parameters = [p.to_parameter_msg() for p in params]
        client.call_async(req)

    def adapt_loop(self):
        self.maybe_send_goal()
        d_min, corridor_w, approaching = self.perceive_context()
        crowded = self.marker_count >= 6
        narrow = corridor_w < self.narrow_corridor_m

        if d_min < self.stop_dist:
            state = "C4_ACIL_BEKLEME"
            vel_x = 0.02
            vel_th = 0.50
            infl = min(1.05, self.base_inflation + 0.25)
        elif narrow or crowded or (approaching and d_min < self.slow_dist):
            state = "C3_C2_DAR_YAKLASAN"
            vel_x = max(0.06, self.base_max_vel_x * 0.45)
            vel_th = max(0.60, self.base_max_vel_theta * 0.75)
            infl = min(0.85 if narrow else 0.90, self.base_inflation + 0.12)
        else:
            state = "C1_SERBEST"
            vel_x = self.base_max_vel_x
            vel_th = self.base_max_vel_theta
            infl = self.base_inflation

        rounded = (state, round(vel_x, 3), round(vel_th, 2), round(infl, 2))
        if rounded == self._last_applied:
            return
        self._last_applied = rounded

        self._call_set_params(
            self.ctrl_param_cli,
            [
                Parameter("FollowPath.max_vel_x", Parameter.Type.DOUBLE, float(vel_x)),
                Parameter("FollowPath.max_vel_theta", Parameter.Type.DOUBLE, float(vel_th)),
            ],
        )
        infl_params = [
            Parameter("inflation_layer.inflation_radius", Parameter.Type.DOUBLE, float(infl))
        ]
        self._call_set_params(self.local_param_cli, infl_params)
        self._call_set_params(self.global_param_cli, infl_params)
        self.get_logger().info(
            f"Durum={state} (d_min={d_min:.2f}m, w={corridor_w:.2f}m, appr={approaching}, "
            f"markers={self.marker_count}) -> max_vel_x={vel_x:.2f}, inflation={infl:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = Nav2AdaptifYonetici()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
