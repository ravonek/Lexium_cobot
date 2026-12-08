from glob import glob
from setuptools import setup

package_name = "jaka_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yerassyl",
    maintainer_email="maytan.erasyl@gmail.com",
    description="ROS 2 bridge for JAKA cobot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "jaka_node = jaka_ros.jaka_node:main",
            "mock_robot = jaka_ros.mock_robot:main",
        ],
    },
)
