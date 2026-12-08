from glob import glob
from setuptools import setup

package_name = "tomato_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Tomato detection with RealSense + YOLO-seg",
    license="MIT",
    entry_points={"console_scripts": ["vision_node = tomato_vision.vision_node:main"]},
)
