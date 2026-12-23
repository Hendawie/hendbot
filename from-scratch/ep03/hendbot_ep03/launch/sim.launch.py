# Gazebo + our robot + the ROS -> Gazebo translator (bridge)
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hendbot_ep03')
    model = os.path.join(pkg, 'urdf', 'sim.urdf.xacro')
    robot = ParameterValue(Command(['xacro ', model, ' drive:=', LaunchConfiguration('drive')]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('drive', default_value='drive3_turning.xacro'),
        DeclareLaunchArgument('world', default_value='empty.sdf'),
        DeclareLaunchArgument('gz_extra', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_extra'), ' ',
                                          pkg, '/worlds/', LaunchConfiguration('world')]}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'hendbot', '-z', '0.05']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}]),
    ])
