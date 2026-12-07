"""Shared settings for the turtlesim campus delivery demo.

The turtlesim window is an 11 x 11 m "campus". turtle1 is the delivery robot.
"""

# Delivery stops (x, y) in metres
STOPS = {
    "dock": (1.0, 1.0),
    "library": (2.0, 9.5),
    "canteen": (9.5, 9.5),
    "dorm": (9.5, 2.0),
}

# Pedestrians walk back and forth between two points (x1, y1, x2, y2, speed m/s)
PEDESTRIANS = {
    "ped1": (5.5, 1.0, 5.5, 10.0, 0.6),   # crosses the campus north-south
    "ped2": (1.0, 5.5, 10.0, 5.5, 0.5),   # crosses the campus east-west
    "ped3": (3.5, 3.0, 8.0, 7.5, 0.5),    # walks along the main diagonal path
}

WORLD_SIZE = 11.088      # turtlesim world is about 11.09 m wide
PED_RADIUS = 0.35        # size of a pedestrian for the virtual LiDAR (m)
LIDAR_RANGE = 3.0        # maximum range of the virtual LiDAR (m)
LIDAR_BEAMS = 36         # one beam every 10 degrees
