"""Демонстрация работы четырёх подвесок на прямом участке с неровностями."""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.parameter import Parameter


class BumpsDemo(Node):
    def __init__(self):
        super().__init__("bumps_demo", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)
        ])
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint, 10)
        self.create_timer(0.1, self.control)
        self.create_timer(1.0, self.status)
        self.pose = None
        self.direction = 1
        self.speed = 0.0
        self.travel = {}

    def on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (pose.position.x, pose.position.y, yaw)

    def on_joint(self, msg):
        self.travel = {name: position for name, position in zip(msg.name, msg.position)
                       if name.startswith("susp_")}

    def control(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        if x > 5.45:
            self.direction = -1
        elif x < -0.15:
            self.direction = 1
        desired_speed = self.direction * 0.70
        self.speed += max(-0.06, min(0.06, desired_speed-self.speed))
        desired_yaw = -self.direction * math.atan(0.6*y)
        cmd = Twist()
        cmd.linear.x = self.speed
        cmd.angular.z = max(-0.2, min(0.2, 1.2*(desired_yaw-yaw)))
        self.publisher.publish(cmd)

    def status(self):
        if self.pose is not None:
            joints = " ".join(f"{name}={1000*value:+.1f}mm"
                              for name, value in sorted(self.travel.items()))
            self.get_logger().info(f"x={self.pose[0]:.2f}m y={self.pose[1]:.2f}m {joints}")


def main():
    rclpy.init()
    node = BumpsDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
