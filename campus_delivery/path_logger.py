"""path_logger: records the run to delivery_log.csv for analysis.

Logs time, robot pose, pedestrian poses and the safety state at 10 Hz.
(ros2 bag record can be used instead; this keeps the demo dependency-free.)
"""

import csv

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from turtlesim.msg import Pose

from campus_delivery.campus_config import PEDESTRIANS


class PathLogger(Node):
    def __init__(self):
        super().__init__("path_logger")
        self.poses, self.safety, self.status = {}, "CLEAR", ""
        for name in ["turtle1", *PEDESTRIANS]:
            self.create_subscription(Pose, f"/{name}/pose",
                                     lambda m, n=name: self.poses.__setitem__(n, m), 10)
        self.create_subscription(String, "/safety/state", lambda m: setattr(self, "safety", m.data), 10)
        self.create_subscription(String, "/delivery/status", lambda m: setattr(self, "status", m.data), 10)
        self.file = open(self.declare_parameter("file", "delivery_log.csv").value, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["t", "x", "y"] + [f"{n}_{a}" for n in PEDESTRIANS for a in "xy"] + ["safety", "status"])
        self.t0 = self.get_clock().now()
        self.create_timer(0.1, self.log)

    def log(self):
        r = self.poses.get("turtle1")
        if r is None:
            return
        t = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        row = [f"{t:.2f}", f"{r.x:.3f}", f"{r.y:.3f}"]
        for name in PEDESTRIANS:
            p = self.poses.get(name)
            row += [f"{p.x:.3f}", f"{p.y:.3f}"] if p else ["", ""]
        self.writer.writerow(row + [self.safety, self.status])
        self.file.flush()


def main():
    rclpy.init()
    rclpy.spin(PathLogger())


if __name__ == "__main__":
    main()
