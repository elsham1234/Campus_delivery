"""navigator: plans and follows a path to a goal (the Nav2 role, simplified).

  subscribes  /goal_pose       geometry_msgs/PoseStamped  (new goal)
              /turtle1/pose    turtlesim/Pose             (where the robot is)
  publishes   /cmd_vel_raw     geometry_msgs/Twist        (20 Hz, reliable)
              /nav/feedback    std_msgs/Float32           (distance remaining)
              /nav/result      std_msgs/String            (SUCCEEDED when arrived)

Control law: turn towards the goal, then drive forward with a speed that
shrinks as the robot gets close (a proportional controller).
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Float32, String
from turtlesim.msg import Pose

MAX_SPEED = 1.5        # m/s
GOAL_TOLERANCE = 0.15  # m


class Navigator(Node):
    def __init__(self):
        super().__init__("navigator")
        self.pose, self.goal = None, None
        self.create_subscription(Pose, "/turtle1/pose", lambda m: setattr(self, "pose", m), 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_raw", 10)
        self.fb_pub = self.create_publisher(Float32, "/nav/feedback", 10)
        self.res_pub = self.create_publisher(String, "/nav/result", 10)
        self.create_timer(0.05, self.control)            # 20 Hz control loop

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(f"New goal ({self.goal[0]:.1f}, {self.goal[1]:.1f})")

    def control(self):
        if self.pose is None or self.goal is None:
            return
        gx, gy = self.goal
        dist = math.hypot(gx - self.pose.x, gy - self.pose.y)
        self.fb_pub.publish(Float32(data=dist))
        cmd = Twist()
        if dist < GOAL_TOLERANCE:
            self.cmd_pub.publish(cmd)                    # stop
            self.res_pub.publish(String(data="SUCCEEDED"))
            self.goal = None
            return
        heading = math.atan2(gy - self.pose.y, gx - self.pose.x)
        err = math.atan2(math.sin(heading - self.pose.theta),
                         math.cos(heading - self.pose.theta))
        cmd.angular.z = 5.0 * err
        cmd.linear.x = min(MAX_SPEED, 1.2 * dist) if abs(err) < 0.4 else 0.0
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    rclpy.spin(Navigator())


if __name__ == "__main__":
    main()
