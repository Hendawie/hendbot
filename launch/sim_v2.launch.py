"""hendbot v2 in Gazebo Harmonic: world + robot + ROS<->Gazebo bridge + RViz.

Worlds (in worlds/):  world:=hendbot_empty.sdf (default), hendbot_stairs.sdf, hendbot_arena.sdf,
                      hendbot_stairwell.sdf (stairs inside walls, for 3D SLAM)

SLAM (2D map with the lidar):  slam:=true   e.g.
  ros2 launch hendbot sim_v2.launch.py world:=hendbot_arena.sdf slam:=true

3D SLAM with the depth camera (RTAB-Map, also corrects height on stairs):  rtabmap:=true   e.g.
  ros2 launch hendbot sim_v2.launch.py world:=hendbot_stairwell.sdf rtabmap:=true
  (use slam:=true OR rtabmap:=true, not both: both would publish map -> odom)
  tip_guard.py pauses the 3D map while the robot is tipped over (fell off the platform)

Navigation (Nav2) on a saved map:  nav:=true   e.g.
  ros2 launch hendbot sim_v2.launch.py world:=hendbot_arena.sdf nav:=true
  map:=<file.yaml> (default maps/arena.yaml). In RViz: "2D Goal Pose" = where to drive,
  "2D Pose Estimate" = tell AMCL where the robot is (it starts at 0,0 facing +x).
  Save your own map while slam:=true runs:
    ros2 run nav2_map_server map_saver_cli -f ~/my_map
  (nav:=true uses AMCL localization -> don't combine it with slam:=true or rtabmap:=true)

Slip detector: on by default; slip_detector:=false (or live: ros2 param set /slip_detector enabled false)
shows the old behaviour - spinning tracks against a wall drag the map along.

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
from launch.substitutions import (AndSubstitution, Command, LaunchConfiguration, NotSubstitution,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hendbot')
    xacro_file = os.path.join(pkg, 'description', 'hendbot_v2.urdf.xacro')
    bridge_file = os.path.join(pkg, 'config', 'gz_bridge_v2.yaml')
    rviz_file = os.path.join(pkg, 'config', 'sim_v2.rviz')
    ekf_file = os.path.join(pkg, 'config', 'ekf.yaml')
    slam_file = os.path.join(pkg, 'config', 'slam.yaml')
    rviz_slam_file = os.path.join(pkg, 'config', 'sim_v2_slam.rviz')
    rtabmap_file = os.path.join(pkg, 'config', 'rtabmap.yaml')
    rviz_rtabmap_file = os.path.join(pkg, 'config', 'sim_v2_rtabmap.rviz')
    nav2_file = os.path.join(pkg, 'config', 'nav2.yaml')
    rviz_nav_file = os.path.join(pkg, 'config', 'sim_v2_nav.rviz')
    default_map = os.path.join(pkg, 'maps', 'arena.yaml')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')

    use_rviz = LaunchConfiguration('rviz')
    use_joy = LaunchConfiguration('joystick')
    use_slam = LaunchConfiguration('slam')
    use_slip = LaunchConfiguration('slip_detector')
    use_rtabmap = LaunchConfiguration('rtabmap')
    use_nav = LaunchConfiguration('nav')
    world_file = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('joystick', default_value='true', description='start joy_node + hendbot_teleop'),
        DeclareLaunchArgument('slam', default_value='false', description='2D SLAM with slam_toolbox'),
        DeclareLaunchArgument('nav', default_value='false', description='Nav2 (AMCL + planner) on a saved map'),
        DeclareLaunchArgument('map', default_value=default_map, description='map yaml for nav:=true'),
        DeclareLaunchArgument('rtabmap', default_value='false', description='3D SLAM with RTAB-Map (depth camera)'),
        DeclareLaunchArgument('slip_detector', default_value='true',
                              description='false = EKF gets the raw track speed (to compare)'),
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

        # 6) slip detector: /track/odom -> /track/odom_checked (speed 0 while the lidar sees no motion)
        Node(package='hendbot', executable='slip_detector.py', output='screen',
             parameters=[{'use_sim_time': True, 'enabled': ParameterValue(use_slip, value_type=bool)}]),

        # 7) EKF: IMU + checked track odometry -> /odom and TF odom -> base_footprint
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[ekf_file, {'use_sim_time': True}],
             remappings=[('odometry/filtered', '/odom')]),

        # 8) PS4 controller: joy_node reads the pad -> /joy, hendbot_teleop turns it into /cmd_vel + flipper angles
        Node(package='joy', executable='joy_node', output='screen', condition=IfCondition(use_joy)),
        Node(package='hendbot', executable='hendbot_teleop.py', output='screen', condition=IfCondition(use_joy)),

        # 9) SLAM (optional): only level scans (scan_filter: /scan -> /scan_level) -> slam_toolbox
        #    -> /map + TF map -> odom (fixes the EKF drift in x, y, yaw)
        Node(package='hendbot', executable='scan_filter.py', output='screen',
             parameters=[{'use_sim_time': True}], condition=IfCondition(use_slam)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': slam_file, 'use_sim_time': 'true'}.items(),
            condition=IfCondition(use_slam)),

        # 10) 3D SLAM (optional): RTAB-Map with the depth camera
        #     rgbd_sync: color + depth + camera info -> one /rgbd_image message
        #     point_cloud_xyz: depth image -> /camera/cloud_xyz (3D points, 5 cm grid) for ICP
        #     rtabmap: builds the 3D map, publishes TF map -> odom (6 DoF, z too)
        Node(package='rtabmap_sync', executable='rgbd_sync', output='screen',
             parameters=[{'use_sim_time': True, 'approx_sync': True, 'approx_sync_max_interval': 0.02}],
             remappings=[('rgb/image', '/camera/image'), ('depth/image', '/camera/depth_image'),
                         ('rgb/camera_info', '/camera/camera_info'), ('rgbd_image', '/rgbd_image')],
             condition=IfCondition(use_rtabmap)),
        Node(package='rtabmap_util', executable='point_cloud_xyz', output='screen',
             parameters=[{'use_sim_time': True, 'decimation': 4, 'voxel_size': 0.05, 'max_depth': 8.0,
                          'approx_sync': False}],
             remappings=[('depth/image', '/camera/depth_image'), ('depth/camera_info', '/camera/camera_info'),
                         ('cloud', '/camera/cloud_xyz')],
             condition=IfCondition(use_rtabmap)),
        Node(package='rtabmap_slam', executable='rtabmap', output='screen',
             parameters=[rtabmap_file, {'use_sim_time': True}],
             remappings=[('odom', '/odom'), ('rgbd_image', '/rgbd_image'), ('scan_cloud', '/camera/cloud_xyz')],
             arguments=['-d'],     # -d = delete the old map database on start (fresh map every run)
             condition=IfCondition(use_rtabmap)),
        # tip guard: pause the 3D map while the robot is tipped over (> 45 deg), resume when upright
        Node(package='hendbot', executable='tip_guard.py', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(use_rtabmap)),

        # 11) Navigation (optional): Nav2 bringup = map_server + AMCL (where am I on the saved map?)
        #     + planner (path around the walls) + controller (follow it) + behaviors (recover)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            # all of bringup's own arguments are set here: our launch file also has a 'slam'
            # argument ('false'), and bringup would read it and fail on Python 'not false'
            launch_arguments={'map': LaunchConfiguration('map'), 'params_file': nav2_file,
                              'use_sim_time': 'True', 'autostart': 'True', 'slam': 'False',
                              'use_localization': 'True', 'use_namespace': 'False', 'namespace': '',
                              'use_composition': 'True', 'use_respawn': 'False'}.items(),
            condition=IfCondition(use_nav)),

        # 12) RViz: fixed frame odom, or map when a SLAM / Nav2 is on
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file, '-f', 'odom'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(AndSubstitution(use_rviz, AndSubstitution(
                 NotSubstitution(use_slam), AndSubstitution(NotSubstitution(use_rtabmap),
                                                            NotSubstitution(use_nav)))))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_slam_file, '-f', 'map'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(AndSubstitution(use_rviz, use_slam))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_rtabmap_file, '-f', 'map'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(AndSubstitution(use_rviz, use_rtabmap))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_nav_file, '-f', 'map'],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(AndSubstitution(use_rviz, use_nav))),
    ])
