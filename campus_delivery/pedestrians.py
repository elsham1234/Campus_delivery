"""pedestrians: moves the pedestrian turtles back and forth (moving obstacles).

Each pedestrian is driven by its own velocity topic /<name>/cmd_vel,
using its /<name>/pose to turn round at the end of its route.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from turtlesim.msg import Pose

from campus_delivery.campus_config import PEDESTRIANS


class Pedestrians(Node):
    def __init__(self):
        super().__init__("pedestrians")
        self.pose, self.pub, self.target = {}, {}, {}
        for name, (x1, y1, x2, y2, _speed) in PEDESTRIANS.items():
            self.pub[name] = self.create_publisher(Twist, f"/{name}/cmd_vel", 10)
            self.create_subscription(Pose, f"/{name}/pose",
                                     lambda m, n=name: self.pose.__setitem__(n, m), 10)
            self.target[name] = (x2, y2)
        self.create_timer(0.05, self.step)            # 20 Hz

    def step(self):
        for name, (x1, y1, x2, y2, speed) in PEDESTRIANS.items():
            p = self.pose.get(name)
            if p is None:
                continue
            tx, ty = self.target[name]
            if math.hypot(tx - p.x, ty - p.y) < 0.2:   # reached the end: turn round
                self.target[name] = (x1, y1) if (tx, ty) == (x2, y2) else (x2, y2)
                tx, ty = self.target[name]
            heading = math.atan2(ty - p.y, tx - p.x)
            err = math.atan2(math.sin(heading - p.theta), math.cos(heading - p.theta))
            cmd = Twist()
            cmd.angular.z = 6.0 * err
            cmd.linear.x = speed if abs(err) < 0.3 else 0.0
            self.pub[name].publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(Pedestrians())


if __name__ == "__main__":
    main()
