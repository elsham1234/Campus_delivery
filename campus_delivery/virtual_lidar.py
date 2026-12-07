"""virtual_lidar: the robot's sensor driver.

turtlesim has no sensors, so this node builds a 2D LiDAR scan from the poses
of the robot and the pedestrians plus the walls of the world, and publishes it
as a real sensor_msgs/LaserScan on /scan with the sensor-data QoS profile
(best effort, small queue), exactly as a real LiDAR driver would.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from turtlesim.msg import Pose

from campus_delivery.campus_config import (LIDAR_BEAMS, LIDAR_RANGE, PED_RADIUS,
                                           PEDESTRIANS, WORLD_SIZE)


def ray_circle(px, py, dx, dy, cx, cy, r):
    """Distance along a ray (px,py)+t(dx,dy) to a circle, or None."""
    fx, fy = px - cx, py - cy
    b = 2 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - r * r
    disc = b * b - 4 * c
    if disc < 0:
        return None
    t = (-b - math.sqrt(disc)) / 2
    return t if t > 0 else None


def ray_walls(px, py, dx, dy):
    ts = []
    for lim, p, d in ((0.0, px, dx), (WORLD_SIZE, px, dx), (0.0, py, dy), (WORLD_SIZE, py, dy)):
        if abs(d) > 1e-9:
            t = (lim - p) / d
            if t > 0:
                ts.append(t)
    return min(ts) if ts else None


class VirtualLidar(Node):
    def __init__(self):
        super().__init__("virtual_lidar")
        self.robot, self.peds = None, {}
        self.create_subscription(Pose, "/turtle1/pose", lambda m: setattr(self, "robot", m), 10)
        for name in PEDESTRIANS:
            self.create_subscription(Pose, f"/{name}/pose",
                                     lambda m, n=name: self.peds.__setitem__(n, m), 10)
        self.pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_scan)       # 10 Hz, like a real LiDAR

    def publish_scan(self):
        if self.robot is None:
            return
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_scan"
        scan.angle_min = -math.pi
        scan.angle_increment = 2 * math.pi / LIDAR_BEAMS
        scan.angle_max = scan.angle_min + scan.angle_increment * (LIDAR_BEAMS - 1)
        scan.range_min, scan.range_max = 0.05, LIDAR_RANGE
        r = self.robot
        ranges = []
        for k in range(LIDAR_BEAMS):
            a = r.theta + scan.angle_min + k * scan.angle_increment
            dx, dy = math.cos(a), math.sin(a)
            hits = [ray_walls(r.x, r.y, dx, dy)]
            hits += [ray_circle(r.x, r.y, dx, dy, p.x, p.y, PED_RADIUS) for p in self.peds.values()]
            hits = [h for h in hits if h is not None]
            d = min(hits) if hits else float("inf")
            ranges.append(d if d <= LIDAR_RANGE else float("inf"))
        scan.ranges = ranges
        self.pub.publish(scan)


def main():
    rclpy.init()
    rclpy.spin(VirtualLidar())


if __name__ == "__main__":
    main()
