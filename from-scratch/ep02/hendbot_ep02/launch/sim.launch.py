# Gazebo: simulates the robot (needs collision + inertia)
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hendbot_ep02')
    world = os.path.join(pkg, 'worlds', 'ep02_empty.sdf')
    wrapper = os.path.join(pkg, 'urdf', 'sim_wrapper.urdf.xacro')
    robot = ParameterValue(Command(['xacro ', wrapper, ' model:=', LaunchConfiguration('model')]), value_type=str)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='step06_inertia.urdf.xacro'),
        DeclareLaunchArgument('z', default_value='0.3'),
        gz,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'hendbot', '-z', LaunchConfiguration('z')]),
    ])
