from glob import glob

from setuptools import find_packages, setup

package_name = "linak_steering"

setup(
    name=package_name,
    version="0.3.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MVS team",
    maintainer_email="mvs-team@example.com",
    description="ROS 2 driver for the Nexus V3 wheel system (Sevcon wheel drives + LINAK steering and lift)",
    license="TODO",
    entry_points={
        "console_scripts": [
            "wheel_driver = linak_steering.driver_node:main",
            "vehicle_control = linak_steering.vehicle_control_node:main",
        ],
    },
)
