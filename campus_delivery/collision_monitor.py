"""collision_monitor: safety layer between the navigator and the motors.

  subscribes  /scan          sensor_msgs/LaserScan  (sensor-data QoS)
              /cmd_vel_raw   geometry_msgs/Twist    (from the navigator)
  publishes   /turtle1/cmd_vel  geometry_msgs/Twist (the command the robot obeys)
              /safety/state  std_msgs/String        (CLEAR, SLOW or STOP)

Looks at the beams within +/-30 degrees of the front:
  closer than 0.7 m -> STOP, closer than 1.4 m -> SLOW (half speed).
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

STOP_DIST, SLOW_DIST = 0.7, 1.4


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__("collision_monitor")
        self.front = float("inf")
        self.state = "CLEAR"
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_raw", self.on_cmd, 10)
        self.cmd_pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/safety/state", 10)

    def on_scan(self, scan):
        front = [r for k, r in enumerate(scan.ranges)
                 if abs(scan.angle_min + k * scan.angle_increment) <= math.radians(30)]
        self.front = min(front) if front else float("inf")

    def on_cmd(self, cmd):
        state = "CLEAR"
        if cmd.linear.x > 0 and self.front < STOP_DIST:
            cmd.linear.x, state = 0.0, "STOP"
        elif cmd.linear.x > 0 and self.front < SLOW_DIST:
            cmd.linear.x, state = 0.5 * cmd.linear.x, "SLOW"
        if state != self.state:
            self.get_logger().info(f"Safety state {state} (obstacle {self.front:.2f} m ahead)")
            self.state = state
        self.state_pub.publish(String(data=state))
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(CollisionMonitor())


if __name__ == "__main__":
    main()
