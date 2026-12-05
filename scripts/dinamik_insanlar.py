import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DinamikInsanlar(Node):
    def __init__(self):
        super().__init__('dinamik_insanlar')

        # (id, tek_yon_gidiş_sn, dönüş_sn, hız_mps, başlangıç_gecikmesi_sn)
        self.configs = [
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

        self.pubs = {
            idx: self.create_publisher(Twist, f'/insan_{idx}/cmd_vel', 10)
            for idx, _, _, _, _ in self.configs
        }
        self.start_time = self.get_clock().now().nanoseconds * 1e-9
        self.timer = self.create_timer(0.05, self.step)

    def step(self):
        if not rclpy.ok():
            return
        now = self.get_clock().now().nanoseconds * 1e-9 - self.start_time

        for idx, leg_sec, turn_sec, speed, offset in self.configs:
            msg = Twist()
            if now < offset:
                self.pubs[idx].publish(msg)
                continue

            t = (now - offset) % (2.0 * (leg_sec + turn_sec))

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

            self.pubs[idx].publish(msg)

    def stop_all(self):
        if not rclpy.ok():
            return
        zero = Twist()
        for pub in self.pubs.values():
            try:
                pub.publish(zero)
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = DinamikInsanlar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
