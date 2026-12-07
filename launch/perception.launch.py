from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    args = [
        DeclareLaunchArgument('model_path',
            default_value=PathJoinSubstitution([
                FindPackageShare('gazebo_object_perception'), 'models', 'yolo26n-seg.pt']),
            description='Path to a YOLO segmentation .pt file'),
        DeclareLaunchArgument('rgb_topic', default_value='/car_drone/d435i/image'),
        DeclareLaunchArgument('depth_topic', default_value='/car_drone/d435i/depth_image'),
        DeclareLaunchArgument('camera_info_topic', default_value='/car_drone/d435i/camera_info'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('confidence', default_value='0.25'),
        DeclareLaunchArgument('point_stride', default_value='3'),
    ]
    return LaunchDescription(args + [Node(
        package='gazebo_object_perception', executable='rgbd_yolo',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'rgb_topic': LaunchConfiguration('rgb_topic'),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
            'point_stride': ParameterValue(LaunchConfiguration('point_stride'), value_type=int),
        }], output='screen')])
