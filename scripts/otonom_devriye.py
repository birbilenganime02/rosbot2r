#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

class OtonomSlalomDevriye(Node):
    def __init__(self):
        super().__init__("otonom_devriye")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.hedef_x = 9.0

        self.on_mesafe = 10.0
        self.sol_mesafe = 10.0
        self.sag_mesafe = 10.0
        self.donuyor = False

        # 4 tek yonlu gecis (2 gidis + 2 gelis) sonrasi otomatik durma
        self.tur_sayaci = 0
        self.maksimum_tur = 4
        self.gorev_bitti = False

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def scan_cb(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return

        on_vals, sol_vals, sag_vals = [], [], []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            aci = msg.angle_min + i * msg.angle_increment
            aci = (aci + math.pi) % (2.0 * math.pi) - math.pi

            if -0.50 <= aci <= 0.50:
                on_vals.append(r)
            elif 0.50 < aci <= 1.40:
                sol_vals.append(r)
            elif -1.40 <= aci < -0.50:
                sag_vals.append(r)

        self.on_mesafe = min(on_vals) if on_vals else 10.0
        self.sol_mesafe = sum(sol_vals) / len(sol_vals) if sol_vals else 10.0
        self.sag_mesafe = sum(sag_vals) / len(sag_vals) if sag_vals else 10.0

    def control_loop(self):
        t = Twist()

        # Gorev tamamlandiysa araci tamamen durdur
        if self.gorev_bitti:
            self.pub.publish(t)
            return

        # Koridor sonuna ulasinca tur sayacini artir ve yon degistir
        if abs(self.hedef_x - self.x) < 0.7:
            self.tur_sayaci += 1
            self.get_logger().info(f"Tur tamamlandi: {self.tur_sayaci}/{self.maksimum_tur}")
            if self.tur_sayaci >= self.maksimum_tur:
                self.gorev_bitti = True
                self.pub.publish(Twist())
                self.get_logger().info("Haritalama devriyesi tamamlandi, arac durduruldu.")
                return
            self.hedef_x = -9.0 if self.hedef_x > 0 else 9.0
            self.donuyor = True

        hedef_yaw = 0.0 if self.hedef_x > self.x else math.pi
        yaw_err = (hedef_yaw - self.yaw + math.pi) % (2.0 * math.pi) - math.pi

        # 1. U-donusu (Gidis/Gelis donusu)
        if self.donuyor:
            if abs(yaw_err) > 0.20:
                t.linear.x = 0.0
                t.angular.z = 0.80 if yaw_err > 0 else -0.80
                self.pub.publish(t)
                return
            else:
                self.donuyor = False

        # 2. Acil carpisma onleme (0.60m altinda kesin dur ve acik tarafa don)
        if self.on_mesafe < 0.60:
            t.linear.x = 0.0
            t.angular.z = 0.95 if self.sol_mesafe >= self.sag_mesafe else -0.95
        # 3. Slalom manevrasi (1.35m icinde insan algilanirsa acik tarafa yumusak gecis)
        elif self.on_mesafe < 1.35:
            t.linear.x = 0.25
            yon = 1.0 if self.sol_mesafe >= self.sag_mesafe else -1.0
            t.angular.z = yon * 0.90
        # 4. Normal koridor seyri (duz ilerle ve koridor eksenine hizalan)
        else:
            t.linear.x = 0.40
            merkez_duzeltme = -0.35 * self.y if self.hedef_x > 0 else 0.35 * self.y
            t.angular.z = max(-0.75, min(0.75, 1.2 * yaw_err + merkez_duzeltme))

        self.pub.publish(t)

def main():
    rclpy.init()
    node = OtonomSlalomDevriye()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
