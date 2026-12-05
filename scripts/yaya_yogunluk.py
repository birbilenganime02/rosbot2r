#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class YayaYogunlukNode(Node):
    def __init__(self):
        super().__init__("yaya_yogunluk")
        self.declare_parameter("marker_frame", "odom")
        self.marker_frame = self.get_parameter("marker_frame").value
        self.pub = self.create_publisher(MarkerArray, "/yaya_yogunluk_marker", 10)
        self.grid_size = 0.50
        self.counts = {}

        for i in range(1, 13):
            self.create_subscription(Odometry, f"/insan_{i}/odom", self.make_odom_cb(i), 10)

        self.create_subscription(ModelStates, "/gazebo/model_states", self.model_states_cb, 10)
        self.timer = self.create_timer(0.20, self.publish_markers)

    def record_xy(self, x: float, y: float):
        gx = round(x / self.grid_size) * self.grid_size
        gy = round(y / self.grid_size) * self.grid_size
        key = (round(gx, 2), round(gy, 2))
        self.counts[key] = min(self.counts.get(key, 0) + 1, 150)

    def make_odom_cb(self, idx: int):
        def cb(msg: Odometry):
            self.record_xy(msg.pose.pose.position.x, msg.pose.pose.position.y)
        return cb

    def model_states_cb(self, msg: ModelStates):
        for name, pose in zip(msg.name, msg.pose):
            if name.startswith("insan_") or name.startswith("yaya_"):
                self.record_xy(pose.position.x, pose.position.y)

    def publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        marker_id = 1

        for (gx, gy), cnt in self.counts.items():
            ratio = min(cnt / 40.0, 1.0)
            m = Marker()
            m.header.frame_id = self.marker_frame
            m.header.stamp = stamp
            m.ns = "yaya_yogunlugu"
            m.id = marker_id
            marker_id += 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(gx)
            m.pose.position.y = float(gy)
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0

            diameter = 0.35 + 0.55 * ratio
            m.scale.x = diameter
            m.scale.y = diameter
            m.scale.z = 0.12 + 0.30 * ratio

            c = ColorRGBA()
            c.r = float(min(1.0, 0.25 + 0.75 * ratio))
            c.g = float(max(0.15, 0.85 * (1.0 - 0.65 * ratio)))
            c.b = 0.20
            c.a = 0.85
            m.color = c
            arr.markers.append(m)

        self.pub.publish(arr)


def main():
    rclpy.init()
    node = YayaYogunlukNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
