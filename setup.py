from setuptools import setup

package_name = "campus_delivery"
nodes = ["world", "pedestrians", "virtual_lidar", "navigator",
         "collision_monitor", "delivery_mission", "path_logger"]

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/delivery.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Turtlesim demo of a ROS 2 campus delivery robot",
    license="MIT",
    entry_points={"console_scripts": [f"{n} = {package_name}.{n}:main" for n in nodes]},
)
