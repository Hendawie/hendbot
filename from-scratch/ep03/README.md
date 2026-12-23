# Episode 3: Drive it (motors, keyboard, PS4 controller)

Video: **I Drove My ROS 2 Robot With a PS4 Controller. It Didn't Stop** (Robotsplained, ROS 2 series ep. 3).

The robot from episode 2 gets motors, a driver, a ROS 2 to Gazebo bridge, and a small Python program that turns a controller into motion.

| File | What it adds | What you see |
|---|---|---|
| `urdf/robot.urdf.xacro` | nothing new: the finished body from episode 2 | a statue |
| `urdf/drive1_motors.xacro` | one motor per track (TrackController) + the driver (TrackedVehicle) | still nothing, and no error: Gazebo merged the tracks into the body |
| `urdf/drive2_tracks.xacro` | two `preserveFixedJoint` lines keep the tracks separate | it drives, but turns about 27 % too far |
| `urdf/drive3_turning.xacro` | `steering_efficiency` 0.63 instead of the default 0.5 | turning is within 1 % |
| `config/bridge.yaml` | the ROS 2 to Gazebo translator for `/cmd_vel` | |
| `scripts/ps4_drive_v1.py` | controller to `/cmd_vel`, about 20 lines | drives, but keeps going if the joy program dies |
| `scripts/ps4_drive.py` | the same + a watchdog | stops after half a second of silence |
| `worlds/course.sdf` | four cones, a gate and a green parking spot | |

## Install

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-joy ros-jazzy-teleop-twist-keyboard
```

Put the package in a workspace (`~/ros2_ws/src/hendbot_ep03`), then:

```bash
cd ~/ros2_ws && colcon build --packages-select hendbot_ep03 && source install/setup.bash
```

Source `install/setup.bash` again in every new terminal.

## Step 1: motors, and the silent bug

```bash
# terminal 1
ros2 launch hendbot_ep03 sim.launch.py drive:=drive1_motors.xacro
# terminal 2: tell it to go forward (nothing happens)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
# terminal 3: which parts does Gazebo see? Only base_footprint
gz model -m hendbot --link | grep Name
```

Stop everything with Ctrl+C and start it again with the fix. The same commands now list three parts, and the robot drives:

```bash
ros2 launch hendbot_ep03 sim.launch.py drive:=drive2_tracks.xacro
```

## Step 2: drive with the keyboard

```bash
ros2 launch hendbot_ep03 sim.launch.py            # uses drive3_turning.xacro
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # second terminal: i forward, j left, l right, k stop
```

## Step 3: drive with a controller

```bash
ros2 launch hendbot_ep03 sim.launch.py world:=course.sdf   # terminal 1
ros2 run joy joy_node                                      # terminal 2: reads the controller
ros2 run hendbot_ep03 ps4_drive.py                         # terminal 3: our program
```

Left stick up/down drives, left/right turns. Check the numbers with `ros2 topic echo /joy`.
Another controller may use other axis numbers: change `joy.axes[1]` and `joy.axes[0]` in the script.

## Step 4: the robot that won't stop

Run `ps4_drive_v1.py` instead of `ps4_drive.py`, hold the stick up, and kill the program that reads the controller:

```bash
pkill -9 joy_node
```

The last order was "go forward", so the robot keeps going. Do the same with `ps4_drive.py`: the watchdog stops it after half a second.
(Just unplugging the controller is fine: `joy_node` notices and sends one last zero.)

## Turbo

In `scripts/ps4_drive.py` set `MAX_SPEED = 1.5` and `MAX_TURN = 4.0`, build again, and try the course.

## Measured on our PC

| Test | Result |
|---|---|
| ask 0.5 m/s | 0.500 m/s |
| ask 1.0 rad/s, `steering_efficiency` 0.5 | 1.268 rad/s |
| ask 1.0 rad/s, `steering_efficiency` 0.63 | 1.006 rad/s |
| joy program killed, no watchdog | keeps going, 2.0 m in 4 s |
| joy program killed, watchdog | stops |

Tested on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8.15).
