"""world: sets up the campus in turtlesim using services.

  * /spawn         creates the pedestrian turtles
  * /<name>/set_pen turns their pens off so they leave no trail
  * marks each delivery stop with a small square drawn by a helper turtle
"""

import math

import rclpy
from rclpy.node import Node
from turtlesim.srv import Kill, SetPen, Spawn, TeleportAbsolute

from campus_delivery.campus_config import PEDESTRIANS, STOPS


class World(Node):
    def __init__(self):
        super().__init__("world")

    def call(self, srv_type, srv_name, **fields):
        client = self.create_client(srv_type, srv_name)
        client.wait_for_service()
        future = client.call_async(srv_type.Request(**fields))
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def build(self):
        # Pedestrians, pen off
        for name, (x1, y1, *_rest) in PEDESTRIANS.items():
            self.call(Spawn, "/spawn", x=x1, y=y1, theta=0.0, name=name)
            self.call(SetPen, f"/{name}/set_pen", r=0, g=0, b=0, width=1, off=1)

        # A helper turtle draws a square around each stop, then is removed
        self.call(Spawn, "/spawn", x=1.0, y=1.0, theta=0.0, name="marker")
        for (sx, sy) in STOPS.values():
            self.call(SetPen, "/marker/set_pen", r=0, g=0, b=0, width=1, off=1)
            corners = [(sx - .3, sy - .3), (sx + .3, sy - .3), (sx + .3, sy + .3),
                       (sx - .3, sy + .3), (sx - .3, sy - .3)]
            self.call(TeleportAbsolute, "/marker/teleport_absolute",
                      x=corners[0][0], y=corners[0][1], theta=0.0)
            self.call(SetPen, "/marker/set_pen", r=0, g=0, b=0, width=3, off=0)
            for cx, cy in corners[1:]:
                self.call(TeleportAbsolute, "/marker/teleport_absolute",
                          x=cx, y=cy, theta=0.0)
        self.call(Kill, "/kill", name="marker")

        # The robot starts at the dock with a grey pen (empty)
        dx, dy = STOPS["dock"]
        self.call(SetPen, "/turtle1/set_pen", r=0, g=0, b=0, width=1, off=1)
        self.call(TeleportAbsolute, "/turtle1/teleport_absolute",
                  x=dx, y=dy, theta=math.pi / 4)
        self.call(SetPen, "/turtle1/set_pen", r=120, g=120, b=120, width=2, off=0)
        self.get_logger().info("Campus ready: pedestrians spawned, stops marked")


def main():
    rclpy.init()
    node = World()
    node.build()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
