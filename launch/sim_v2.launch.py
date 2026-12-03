"""hendbot v2 in Gazebo Harmonic: world + robot + ROS<->Gazebo bridge + RViz.

Worlds (in worlds/):  world:=hendbot_empty.sdf (default)  or  world:=hendbot_stairs.sdf

PS4 controller: joy_node + hendbot_teleop start with the sim (joystick:=false to skip them,
e.g. on camera when each node is started by hand in its own terminal).
Keyboard instead:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hendbot')
    xacro_file = os.path.join(pkg, 'description', 'hendbot_v2.urdf.xacro')
    bridge_file = os.path.join(pkg, 'config', 'gz_bridge_v2.yaml')
    rviz_file = os.path.join(pkg, 'config', 'sim_v2.rviz')
    ekf_file = os.path.join(pkg, 'config', 'ekf.yaml')

    use_rviz = LaunchConfiguration('rviz')
    use_joy = LaunchConfiguration('joystick')
    world_file = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('joystick', default_value='true', description='start joy_node + hendbot_teleop'),
        DeclareLaunchArgument('world', default_value='hendbot_empty.sdf', description='world file in worlds/'),
        DeclareLaunchArgument('verbose', default_value='3', description='Gazebo log level 0-4'),

        # let Gazebo find package://hendbot/meshes/...
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg)),

        # 1) robot_state_publisher: URDF -> /robot_description + TF of the robot parts
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # 2) Gazebo with our world (-r = start running)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -v ', LaunchConfiguration('verbose'), ' ', world_file],
                              'on_exit_shutdown': 'true'}.items()),

        # 3) spawn the robot from /robot_description
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'hendbot', '-z', '0.05']),

        # 4) bridge topics between ROS 2 and Gazebo
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_file}]),

        # 5) spin sprockets / road wheels / pulleys from belt speed (visual only)
        Node(package='hendbot', executable='track_wheels.py', output='screen',
             parameters=[{'use_sim_time': True}]),

        # 6) EKF: IMU + track odometry -> /odom and TF odom -> base_footprint
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[ekf_file, {'use_sim_time': True}],
             remappings=[('odometry/filtered', '/odom')]),

        # 7) PS4 controller: joy_node reads the pad -> /joy, hendbot_teleop turns it into /cmd_vel + flipper angles
        Node(package='joy', executable='joy_node', output='screen', condition=IfCondition(use_joy)),
        Node(package='hendbot', executable='hendbot_teleop.py', output='screen', condition=IfCondition(use_joy)),

        # 8) RViz
        Node(package='rviz2', executable='rviz2', condition=IfCondition(use_rviz),
             arguments=['-d', rviz_file, '-f', 'odom'],
             parameters=[{'use_sim_time': True}]),
    ])
