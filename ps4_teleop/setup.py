from glob import glob

from setuptools import find_packages, setup

package_name = "ps4_teleop"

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
    description="Drive the Nexus V3 robot with a PS4 controller",
    license="TODO",
    entry_points={
        "console_scripts": [
            "ps4_teleop = ps4_teleop.teleop_node:main",
        ],
    },
)
