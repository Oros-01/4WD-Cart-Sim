"""Один прямой проход по bumps.world из начального положения."""
import csv
import time
from pathlib import Path

import rclpy
from demo_bumps import BumpsDemo
from geometry_msgs.msg import Twist


class Measurement(BumpsDemo):
    def __init__(self):
        super().__init__()
        self.start = None
        self.rows = []
        self.finished = False

    def on_joint(self, msg):
        super().on_joint(msg)
        stamp = msg.header.stamp
        self.record(stamp.sec + stamp.nanosec * 1e-9)

    def control(self):
        if self.start is None:
            return
        elapsed = self.get_clock().now().nanoseconds / 1e9 - self.start
        cmd = Twist()
        cmd.linear.x = min(0.7, max(0.0, (elapsed - 2) * 0.6))
        if self.pose[0] >= 5.7:
            cmd.linear.x = 0.0
            self.finished = True
        self.publisher.publish(cmd)

    def record(self, now):
        if self.pose is None or len(self.travel) != 4:
            return
        if self.start is None:
            if abs(self.pose[0]) > 0.05:
                raise RuntimeError("Начните с x = 0")
            self.start = now
        t = now - self.start
        if not self.rows or t > self.rows[-1][0]:
            self.rows.append([t, *self.pose, *[self.travel["susp_"+w] for w in ("FL","FR","RL","RR")]])


def main():
    rclpy.init()
    node = Measurement()
    deadline = time.monotonic() + 90
    try:
        while not node.finished and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.finished:
            raise RuntimeError("Заезд не завершён")
        Path("results").mkdir(exist_ok=True)
        with open("results/bumps.csv", "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["t","x","y","yaw","FL","FR","RL","RR"])
            writer.writerows(node.rows)
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
