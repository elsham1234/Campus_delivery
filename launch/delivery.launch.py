"""Starts the whole campus delivery demo.

    ros2 launch campus_delivery delivery.launch.py
Then order a delivery in another terminal:
    ros2 topic pub --once /delivery/order std_msgs/String "data: 'canteen,library'"
"""
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    world = Node(package="campus_delivery", executable="world", output="screen")
    after_world = [
        Node(package="campus_delivery", executable=n, output="screen")
        for n in ["pedestrians", "virtual_lidar", "navigator",
                  "collision_monitor", "delivery_mission", "path_logger"]
    ]
    return LaunchDescription([
        Node(package="turtlesim", executable="turtlesim_node", output="screen"),
        TimerAction(period=2.0, actions=[world]),          # wait for turtlesim
        RegisterEventHandler(OnProcessExit(target_action=world, on_exit=after_world)),
    ])
