#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def norm_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class KoridorDevriye(Node):
    def __init__(self):
        super().__init__("otonom_devriye")

        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)

        self.x = None
        self.y = None
        self.yaw = None
        self.lidar_min = 10.0

        self.x0 = None
        self.y0 = None
        # 24m koridorda -11.3 spawn'dan son duvara ~22.5m var; duvara girmeden 20.5m'de doner
        self.mesafe_hedef = 20.5
        self.durum = "GIT"   # GIT -> DON -> GEL -> BITTI

        self.timer = self.create_timer(0.05, self.loop)

    def odom_cb(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        if not (math.isfinite(px) and math.isfinite(py)):
            return
        self.x = float(px)
        self.y = float(py)
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if self.x0 is None:
            self.x0 = self.x
            self.y0 = self.y
            self.get_logger().info(f"Baslangic odom: ({self.x0:.2f}, {self.y0:.2f}), hedef mesafe: {self.mesafe_hedef:.1f}m")

    def scan_cb(self, msg: LaserScan):
        if not msg.ranges:
            return
        on = [
            d for i, d in enumerate(msg.ranges)
            if math.isfinite(d)
            and msg.range_min <= d <= msg.range_max
            and -0.15 <= norm_angle(msg.angle_min + i * msg.angle_increment) <= 0.15
        ]
        self.lidar_min = min(on) if on else 10.0

    def dur(self):
        try:
            if rclpy.ok():
                self.pub.publish(Twist())
        except Exception:
            pass

    def duz_git(self, hedef_yaw, ileri_yon):
        y_hata = (self.y - self.y0) if ileri_yon else (self.y0 - self.y)
        istenen_yaw = norm_angle(hedef_yaw - 0.12 * max(-1.0, min(1.0, y_hata)))
        aci_hata = norm_angle(istenen_yaw - self.yaw)

        cmd = Twist()
        cmd.linear.x = 0.20
        cmd.angular.z = max(-0.14, min(0.14, 0.50 * aci_hata))
        return cmd

    def loop(self):
        if self.x is None or self.yaw is None or self.x0 is None:
            return
        if self.durum == "BITTI":
            self.dur()
            return

        gidilen = self.x - self.x0

        if self.durum == "GIT":
            if gidilen >= self.mesafe_hedef or (gidilen > 14.0 and self.lidar_min < 1.80):
                self.dur()
                self.durum = "DON"
                self.get_logger().info(f"Son uca varildi (gidilen={gidilen:.2f}m, lidar={self.lidar_min:.2f}m). 180 derece donuluyor...")
                return
            self.pub.publish(self.duz_git(0.0, ileri_yon=True))
            return

        if self.durum == "DON":
            aci_hata = norm_angle(math.pi - self.yaw)
            if abs(aci_hata) <= 0.06:
                self.dur()
                self.durum = "GEL"
                self.get_logger().info("180 derece donus tamamlandi. Baslangica geri donuluyor...")
                return
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = max(-0.40, min(0.40, 0.90 * aci_hata))
            if abs(cmd.angular.z) < 0.16:
                cmd.angular.z = 0.16 if aci_hata > 0 else -0.16
            self.pub.publish(cmd)
            return

        if self.durum == "GEL":
            if gidilen <= 0.30:
                self.dur()
                self.durum = "BITTI"
                self.get_logger().info(f"Baslangic noktasina geri donuldu (gidilen={gidilen:.2f}m). Harita hazir!")
                return
            self.pub.publish(self.duz_git(math.pi, ileri_yon=False))
            return


def main():
    rclpy.init()
    node = KoridorDevriye()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.dur()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
