"""delivery_mission: runs deliveries (the application layer).

  subscribes  /delivery/order  std_msgs/String  e.g. "canteen,library"
              /nav/feedback    std_msgs/Float32 (distance remaining)
              /nav/result      std_msgs/String
  publishes   /goal_pose       geometry_msgs/PoseStamped (pickup, drop-off, dock)
              /delivery/status std_msgs/String
  service client  /turtle1/set_pen  turtlesim/srv/SetPen
              red pen = carrying a parcel, green = delivered, grey = returning

Order a delivery from another terminal:
  ros2 topic pub --once /delivery/order std_msgs/String "data: 'canteen,library'"
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float32, String
from turtlesim.srv import SetPen

from campus_delivery.campus_config import STOPS

PENS = {"carrying": (220, 0, 0), "delivered": (0, 160, 0), "empty": (120, 120, 120)}


class DeliveryMission(Node):
    def __init__(self):
        super().__init__("delivery_mission")
        self.create_subscription(String, "/delivery/order", self.on_order, 10)
        self.create_subscription(Float32, "/nav/feedback", self.on_feedback, 10)
        self.create_subscription(String, "/nav/result", self.on_result, 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.status_pub = self.create_publisher(String, "/delivery/status", 10)
        self.pen = self.create_client(SetPen, "/turtle1/set_pen")
        self.orders, self.legs, self.active = [], [], None
        self.last_fb = 0.0
        self.say("Waiting for orders on /delivery/order")

    def say(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    def set_pen(self, state):
        r, g, b = PENS[state]
        self.pen.wait_for_service()
        self.pen.call_async(SetPen.Request(r=r, g=g, b=b, width=3, off=0))

    def on_order(self, msg):
        try:
            pickup, dropoff = [s.strip() for s in msg.data.split(",")]
            assert pickup in STOPS and dropoff in STOPS
        except (ValueError, AssertionError):
            self.say(f"Rejected order '{msg.data}': stops are {list(STOPS)}")
            return
        self.orders.append((pickup, dropoff))
        self.say(f"Order received: {pickup} -> {dropoff}")
        if self.active is None and not self.legs:
            self.next_order()

    def next_order(self):
        if not self.orders:
            self.say("All orders complete, robot at dock")
            return
        pickup, dropoff = self.orders.pop(0)
        self.legs = [(pickup, "carrying"), (dropoff, "delivered"), ("dock", "empty")]
        self.next_leg()

    def next_leg(self):
        stop, self.pen_after = self.legs.pop(0)
        self.active = stop
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = STOPS[stop]
        self.goal_pub.publish(goal)
        self.say(f"Goal sent: drive to {stop}")

    def on_feedback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.active and now - self.last_fb > 2.0:
            self.last_fb = now
            self.get_logger().info(f"  feedback: {msg.data:.2f} m to {self.active}")

    def on_result(self, msg):
        if self.active is None or msg.data != "SUCCEEDED":
            return
        self.say(f"Arrived at {self.active}")
        self.set_pen(self.pen_after)
        self.active = None
        if self.legs:
            self.next_leg()
        else:
            self.next_order()


def main():
    rclpy.init()
    rclpy.spin(DeliveryMission())


if __name__ == "__main__":
    main()
