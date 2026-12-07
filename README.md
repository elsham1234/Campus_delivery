# campus_delivery: a turtlesim demo of the ROS 2 campus delivery robot (Question 3c)

turtle1 is the delivery robot. Three pedestrian turtles walk across the campus.
The nodes follow the same layers as the 3c design: sensor driver -> navigation
-> safety -> motors, with a mission node on top.

| Node | Role in the design | Talks through |
|---|---|---|
| world | sets up the campus | services /spawn, /set_pen, /teleport_absolute, /kill |
| pedestrians | moving obstacles | topics /pedN/cmd_vel, /pedN/pose |
| virtual_lidar | LiDAR driver (36 beams, 3 m, 10 Hz) | publishes /scan (sensor_msgs/LaserScan, best effort) |
| navigator | Nav2 role: goal -> velocity (20 Hz) | /goal_pose in, /cmd_vel_raw, /nav/feedback, /nav/result out |
| collision_monitor | safety layer: SLOW < 1.4 m, STOP < 0.7 m | /scan + /cmd_vel_raw in, /turtle1/cmd_vel out |
| delivery_mission | runs orders: pickup -> drop-off -> dock | /delivery/order in, /goal_pose out, service /turtle1/set_pen |
| path_logger | records the run to delivery_log.csv | subscribes to poses and /safety/state |

## Requirements
Ubuntu 24.04 with ROS 2 Jazzy (the module's setup) and turtlesim:

    sudo apt install ros-jazzy-turtlesim

## Build

    mkdir -p ~/ros2_ws/src && cp -r campus_delivery ~/ros2_ws/src/
    cd ~/ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build
    source install/setup.bash

## Run

    ros2 launch campus_delivery delivery.launch.py

In a second terminal (source ROS 2 and the workspace first), order deliveries:

    ros2 topic pub --once /delivery/order std_msgs/String "data: 'canteen,library'"
    ros2 topic pub --once /delivery/order std_msgs/String "data: 'dorm,canteen'"

Stops: dock, library, canteen, dorm. The pen turns red while carrying a parcel,
green after delivery and grey when returning to the dock.

## Inspect it (as in the lecture)

    ros2 node list
    ros2 topic list
    ros2 topic echo /safety/state
    ros2 topic info /scan --verbose     # shows BEST_EFFORT QoS
    rqt_graph                           # live node graph

Note: this cannot run in Google Colab, because ROS 2 is not available there.
