#!/usr/bin/env python3
import argparse
import csv
import datetime
import math
import os
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class KosuMetrikToplayici(Node):
    def __init__(self, stop_speed_thresh: float = 0.02):
        super().__init__("kosu_metrik_toplayici")
        self.stop_speed_thresh = stop_speed_thresh
        self.prev_xy = None
        self.path_length = 0.0
        self.min_front = float("inf")
        self.stop_count = 0
        self.stop_time = 0.0
        self.is_stopped = False
        self.last_cmd_t = None

        self.create_subscription(Odometry, "/odom", self.odom_cb, 20)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, 20)

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.prev_xy is not None:
            self.path_length += math.hypot(x - self.prev_xy[0], y - self.prev_xy[1])
        self.prev_xy = (x, y)

    def cmd_cb(self, msg: Twist):
        now = time.monotonic()
        if self.last_cmd_t is not None:
            dt = min(1.0, max(0.0, now - self.last_cmd_t))
        else:
            dt = 0.0
        self.last_cmd_t = now

        speed = math.hypot(msg.linear.x, msg.linear.y)
        stopped_now = speed < self.stop_speed_thresh and abs(msg.angular.z) < 0.05
        if stopped_now:
            self.stop_time += dt
            if not self.is_stopped:
                self.stop_count += 1
        self.is_stopped = stopped_now

    def scan_cb(self, msg: LaserScan):
        if not msg.ranges:
            return
        n = len(msg.ranges)
        win = max(1, n // 8)
        front_samples = []
        for i in list(range(0, win)) + list(range(max(0, n - win), n)):
            r = msg.ranges[i]
            if math.isfinite(r) and r > 0.05:
                front_samples.append(r)
        if front_samples:
            self.min_front = min(self.min_front, min(front_samples))


def main():
    parser = argparse.ArgumentParser(description="Simulasyon kosusu bag ve CSV kaydedici")
    parser.add_argument("--scenario", default="S1")
    parser.add_argument("--method", default="B0")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--out-dir", default="/root/rosbot_ws/src/rosbot2r")
    args = parser.parse_args()

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    run_id = f"ROS_{args.scenario}_{args.method}_s{args.seed}_{stamp}"
    bag_dir = os.path.join(args.out_dir, "bags", run_id)
    csv_path = os.path.join(args.out_dir, "results", "navigation_runs.csv")
    os.makedirs(os.path.dirname(bag_dir), exist_ok=True)
    os.makedirs(os.path.dirname(csv_path), exist_ok=True)

    topics = [
        "/scan",
        "/odom",
        "/cmd_vel",
        "/plan",
        "/yaya_yogunluk_marker",
        "/tf",
        "/tf_static",
    ]
    bag_proc = subprocess.Popen(
        ["ros2", "bag", "record", "-o", bag_dir] + topics,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    rclpy.init()
    node = KosuMetrikToplayici()
    t0 = time.monotonic()
    try:
        while (time.monotonic() - t0) < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        elapsed = time.monotonic() - t0
        if bag_proc.poll() is None:
            bag_proc.send_signal(signal.SIGINT)
            try:
                bag_proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                bag_proc.kill()
        node.destroy_node()
        rclpy.shutdown()

    min_front_val = round(node.min_front, 3) if math.isfinite(node.min_front) else -1.0
    row = {
        "run_id": run_id,
        "scenario": args.scenario,
        "method": args.method,
        "seed": args.seed,
        "duration_s": round(elapsed, 2),
        "path_length_m": round(node.path_length, 3),
        "min_front_m": min_front_val,
        "stop_count": node.stop_count,
        "stop_time_s": round(node.stop_time, 2),
        "bag_dir": bag_dir,
    }

    write_header = not os.path.exists(csv_path) or os.path.getsize(csv_path) == 0
    with open(csv_path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if write_header:
            writer.writeheader()
        writer.writerow(row)

    print(f"Kaydedildi: {csv_path} -> {row}")


if __name__ == "__main__":
    main()
