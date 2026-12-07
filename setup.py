from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'gazebo_object_perception'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project team',
    maintainer_email='student@example.com',
    description='Gazebo RGB-D point clouds and YOLO instance segmentation',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'rgbd_yolo = gazebo_object_perception.rgbd_yolo_node:main',
    ]},
)
