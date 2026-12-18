# RViz only: shows the robot file, nothing is simulated
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hendbot_ep02')
    model = LaunchConfiguration('model')
    urdf = PathJoinSubstitution([pkg, 'urdf', model])
    robot = ParameterValue(Command(['xacro ', urdf, ' track_w:=', LaunchConfiguration('track_w')]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='step01_box.urdf.xacro'),
        DeclareLaunchArgument('track_w', default_value='0.10'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'view.rviz')]),
    ])
