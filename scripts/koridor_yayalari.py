#!/usr/bin/env python3
import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class KoridorYayalari(Node):
    def __init__(self):
        super().__init__("koridor_yayalari")
        self.declare_parameter("seed", 1)
        self.declare_parameter("yaya_sayisi", 12)
        self.seed = int(self.get_parameter("seed").value)
        self.yaya_sayisi = max(0, int(self.get_parameter("yaya_sayisi").value))
        self.rng = random.Random(self.seed)
        self.get_logger().info(f"KoridorYayalari baslatildi: seed={self.seed}, yaya_sayisi={self.yaya_sayisi}")
        self.names = [f"insan_{i}" for i in range(1, self.yaya_sayisi + 1)]
        self.x_min, self.x_max = -8.8, 8.8
        self.edge_y = 0.36
        self.y_bound = 0.42
        self.min_sep = 3.10
        self.robot_detect_dist = 2.85
        self.evade_trigger_dist = 1.65
        self.panic_dist = 1.75
        self.base_speed = 0.46
        self.goal_x = 10.5
        self.goal_y = 0.0
        self.goal_tol = 0.35
        self.dt = 0.05

        self.poses = {}
        self.vels = {}
        self.prev_poses = {}
        self.odom_ok = {n: False for n in self.names}
        self.lane_x = {}
        self.dir_y = {}
        self.goals = {}
        self.speeds = {}
        self.stuck = {}
        self.evade_ticks = {}
        self.evade_yaw = {}
        self.attracted_to_robot = {}
        self.all_stopped = False

        self.robot_x = -11.3
        self.robot_y = 0.0

        half = len(self.names) // 2
        step_x = (self.x_max - self.x_min) / half

        for i, n in enumerate(self.names):
            grp_idx = i % half
            is_right_side = i < half

            if is_right_side:
                sx = min(self.x_max - 0.6, max(self.x_min + 1.2, (self.x_max - 0.8) - grp_idx * step_x))
                sy = self.edge_y
                x_dir = -1.0
            else:
                sx = max(self.x_min + 0.6, min(self.x_max - 1.2, (self.x_min + 0.8) + grp_idx * step_x))
                sy = -self.edge_y
                x_dir = 1.0

            go_up = sy < 0.0
            yaw = math.atan2(1.0 if go_up else -1.0, x_dir * 0.45)

            self.poses[n] = [sx, sy, yaw]
            self.vels[n] = [0.0, 0.0]
            self.prev_poses[n] = (sx, sy)
            self.lane_x[n] = sx
            self.dir_y[n] = 1.0 if go_up else -1.0
            self.attracted_to_robot[n] = (i % 2 == 0)
            target_x = self.sonraki_x(i, n, sx, x_dir)
            self.goals[n] = (target_x, self.edge_y if go_up else -self.edge_y)
            self.speeds[n] = self.base_speed
            self.stuck[n] = 0
            self.evade_ticks[n] = 0
            self.evade_yaw[n] = yaw

        self.pubs = {}
        for n in self.names:
            self.pubs[n] = self.create_publisher(Twist, f"/{n}/cmd_vel", 10)
            self.create_subscription(
                Odometry,
                f"/{n}/odom",
                lambda msg, k=n: self.odom_cb(msg, k),
                10,
            )

        self.create_subscription(Odometry, "/odom", self.robot_odom_cb, 10)
        self.create_subscription(Bool, "/hedef_ulasildi", self.goal_reached_cb, 10)
        self.timer = self.create_timer(self.dt, self.dongu)

    def goal_reached_cb(self, msg: Bool):
        if msg.data:
            self.tum_yayalari_durdur()

    def tum_yayalari_durdur(self):
        self.all_stopped = True
        zero = Twist()
        for n in self.names:
            self.pubs[n].publish(zero)

    def robot_odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        if math.hypot(self.goal_x - self.robot_x, self.goal_y - self.robot_y) <= self.goal_tol or self.robot_x >= self.goal_x - 0.12:
            self.tum_yayalari_durdur()

    def sonraki_x(self, idx: int, self_name: str, current_x: float, x_dir: float) -> float:
        ahead_x = max(self.x_min + 0.6, min(self.x_max - 0.6, self.robot_x + self.rng.uniform(0.6, 3.6)))
        want_robot_area = self.attracted_to_robot.get(self_name, False) or (
            abs(current_x - self.robot_x) < 5.5 and idx % 3 != 0
        )

        adaylar = []
        for step_mul in (-2.4, -1.6, -1.0, 0.0, 1.0, 1.6, 2.4):
            cand = current_x + (x_dir * 1.15) + step_mul
            if cand < self.x_min + 0.5:
                cand = self.x_max - 0.8 + (step_mul * 0.35)
            elif cand > self.x_max - 0.5:
                cand = self.x_min + 0.8 + (step_mul * 0.35)
            cand = max(self.x_min + 0.4, min(self.x_max - 0.4, cand))
            adaylar.append(cand)

        if want_robot_area:
            adaylar.extend([
                max(self.x_min + 0.4, min(self.x_max - 0.4, ahead_x - 0.6)),
                max(self.x_min + 0.4, min(self.x_max - 0.4, ahead_x)),
                max(self.x_min + 0.4, min(self.x_max - 0.4, ahead_x + 0.6)),
            ])

        en_iyi = adaylar[0]
        en_iyi_puan = -1e9
        for cand in adaylar:
            min_dx = 999.0
            for m in self.names:
                if m == self_name or m not in self.poses:
                    continue
                ox = self.poses[m][0]
                d_x = abs(cand - ox)
                if d_x < min_dx:
                    min_dx = d_x

            puan = min(min_dx, 4.0) * 2.2 - 0.10 * abs(cand - current_x)
            if want_robot_area:
                d_robot_x = abs(cand - ahead_x)
                puan += max(0.0, 4.5 - d_robot_x) * 2.4
            if puan > en_iyi_puan:
                en_iyi_puan = puan
                en_iyi = cand
        return en_iyi

    def odom_cb(self, msg: Odometry, name: str):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)

        old_x, old_y, _ = self.poses[name]
        self.vels[name] = [(p.x - old_x) / self.dt, (p.y - old_y) / self.dt]
        self.poses[name] = [p.x, p.y, yaw]
        self.odom_ok[name] = True

    @staticmethod
    def sar(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def dongu(self):
        if self.all_stopped:
            self.tum_yayalari_durdur()
            return

        half = len(self.names) // 2
        for i, n in enumerate(self.names):
            x, y, yaw = self.poses[n]
            vx_cur, vy_cur = self.vels[n]
            px, py = self.prev_poses[n]
            moved = math.hypot(x - px, y - py)
            self.prev_poses[n] = (x, y)

            if moved < 0.002:
                self.stuck[n] += 1
            else:
                self.stuck[n] = max(0, self.stuck[n] - 1)

            gx, gy = self.goals[n]
            x_dir = -1.0 if i < half else 1.0

            if (self.dir_y[n] > 0.0 and y >= self.edge_y - 0.04) or (
                self.dir_y[n] < 0.0 and y <= -self.edge_y + 0.04
            ) or self.stuck[n] >= 35:
                self.dir_y[n] *= -1.0
                self.attracted_to_robot[n] = ((i + int(max(0.0, self.robot_x + 12.0))) % 3 != 0)
                target_y = self.edge_y if self.dir_y[n] > 0.0 else -self.edge_y
                target_x = self.sonraki_x(i, n, x, x_dir)
                self.lane_x[n] = target_x
                self.goals[n] = (target_x, target_y)
                gx, gy = self.goals[n]
                self.stuck[n] = 0

            ax, ay = 0.0, 0.0
            closest_d = 999.0
            max_urgency = 0.0
            early_avoid = False
            evade_vx, evade_vy = 0.0, 0.0

            rdx, rdy = x - self.robot_x, y - self.robot_y
            rd = math.hypot(rdx, rdy)
            if rd < closest_d:
                closest_d = rd
            if 1e-3 < rd < self.robot_detect_dist:
                rux, ruy = rdx / rd, rdy / rd
                rtx, rty = -ruy, rux
                side_sign = -1.0 if y > 0.12 else (1.0 if y < -0.12 else (1.0 if rty >= 0.0 else -1.0))
                rw = ((self.robot_detect_dist - rd) / self.robot_detect_dist) ** 1.35
                boost = 1.8 if rd <= self.evade_trigger_dist else 1.0
                evade_vx += (rux * 4.5 + rtx * side_sign * 3.0) * rw * boost
                evade_vy += (ruy * 3.6 + rty * side_sign * 3.0) * rw * boost
                max_urgency = max(max_urgency, rw * boost)
                if rd <= self.evade_trigger_dist:
                    early_avoid = True

            for m in self.names:
                if m == n:
                    continue
                ox, oy, _ = self.poses[m]
                ovx, ovy = self.vels[m]
                dx, dy = x - ox, y - oy
                d = math.hypot(dx, dy)
                if d < closest_d:
                    closest_d = d

                if 1e-3 < d < self.min_sep:
                    ux, uy = dx / d, dy / d
                    rel_vx = ovx - vx_cur
                    rel_vy = ovy - vy_cur
                    closing = max(0.0, rel_vx * ux + rel_vy * uy)
                    closing_boost = 1.0 + min(1.5, closing * 1.3)

                    tx, ty = -uy, ux
                    side_sign = -1.0 if y > 0.12 else (1.0 if y < -0.12 else (1.0 if ty >= 0.0 else -1.0))
                    w = ((self.min_sep - d) / self.min_sep) ** 1.5
                    e_boost = 1.7 if d <= self.evade_trigger_dist else 1.0
                    urgency = w * closing_boost * e_boost
                    if urgency > max_urgency:
                        max_urgency = urgency

                    ax += (ux * 3.0 + tx * side_sign * 1.8) * urgency
                    ay += (uy * 2.4 + ty * side_sign * 1.8) * urgency
                    evade_vx += (ux * 3.4 + tx * side_sign * 2.4) * urgency
                    evade_vy += (uy * 2.6 + ty * side_sign * 2.4) * urgency
                    if d <= self.evade_trigger_dist or (d < 2.15 and closing > 0.20):
                        early_avoid = True

            if early_avoid and (abs(evade_vx) > 1e-3 or abs(evade_vy) > 1e-3):
                self.evade_ticks[n] = 10
                self.evade_yaw[n] = math.atan2(evade_vy, evade_vx)

            if self.evade_ticks[n] > 0:
                self.evade_ticks[n] -= 1
                vx = evade_vx if (abs(evade_vx) > 0.1 or abs(evade_vy) > 0.1) else math.cos(self.evade_yaw[n])
                vy = evade_vy if (abs(evade_vx) > 0.1 or abs(evade_vy) > 0.1) else math.sin(self.evade_yaw[n])
                hedef_yaw = math.atan2(vy, vx)
                max_ang = 1.55
                escape_v = 0.50
            else:
                robot_pull_x = 0.0
                if self.robot_detect_dist <= rd < 5.2 and abs(x - (self.robot_x + 1.8)) > 0.4:
                    robot_pull_x = 0.45 if (self.robot_x + 1.8) > x else -0.45

                gdx = (gx - x) * 0.90 + x_dir * 0.35 + robot_pull_x
                gdy = gy - y
                gn = math.hypot(gdx, gdy) + 1e-6
                vx = (gdx / gn) + ax + evade_vx * 0.55
                vy = (gdy / gn) + ay + evade_vy * 0.55

                if y > self.y_bound - 0.02 and vy > 0.0:
                    vy = 0.0
                elif y < -self.y_bound + 0.02 and vy < 0.0:
                    vy = 0.0

                hedef_yaw = math.atan2(vy, vx)
                max_ang = 1.15
                if closest_d < self.panic_dist:
                    escape_v = min(0.52, self.base_speed * (0.95 + 0.10 * min(1.0, max_urgency)))
                elif closest_d < self.min_sep:
                    escape_v = self.base_speed * (0.90 + 0.10 * (closest_d / self.min_sep))
                else:
                    escape_v = self.base_speed

            err = self.sar(hedef_yaw - yaw)
            cmd = Twist()
            cmd.angular.z = max(-max_ang, min(max_ang, 2.0 * err))
            cmd.linear.x = escape_v * (1.0 - 0.08 * min(1.0, abs(err) / math.pi))
            self.pubs[n].publish(cmd)

            if not self.odom_ok[n]:
                nyaw = self.sar(yaw + cmd.angular.z * self.dt)
                nx = max(self.x_min, min(self.x_max, x + cmd.linear.x * math.cos(nyaw) * self.dt))
                ny = max(-self.y_bound, min(self.y_bound, y + cmd.linear.x * math.sin(nyaw) * self.dt))
                self.vels[n] = [(nx - x) / self.dt, (ny - y) / self.dt]
                self.poses[n] = [nx, ny, nyaw]


def main(args=None):
    rclpy.init(args=args)
    node = KoridorYayalari()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.tum_yayalari_durdur()
            except Exception:
                pass
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
