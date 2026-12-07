"""Start the delivered car-drone simulation and the YOLO perception node together."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
import os


def generate_launch_description():
    sim_launch = os.path.join(get_package_share_directory('car_drone_sim'),
                              'launch', 'sim.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='apartment'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=PathJoinSubstitution([
            FindPackageShare('gazebo_object_perception'), 'models', 'yolo26n-seg.pt'])),
        DeclareLaunchArgument('confidence', default_value='0.25'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
                'bridge': 'true',
                'cameras': 'true',
            }.items()),
        Node(package='gazebo_object_perception', executable='rgbd_yolo',
             parameters=[{
                 'model_path': LaunchConfiguration('model_path'),
                 'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
                 'use_sim_time': True,
             }], output='screen'),
    ])
