from glob import glob
from setuptools import setup

package_name = 'wheeltec_gripper'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='ROS2 driver for the WHEELTEC MS42DC soft gripper',
    license='MIT',
    entry_points={'console_scripts': [
        'gripper_node = wheeltec_gripper.gripper_node:main',
    ]},
)
