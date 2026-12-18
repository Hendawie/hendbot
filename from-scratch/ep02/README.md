# Episode 2 — Write it yourself (URDF from an empty file)

Video: **1 Missing Block Made My Robot Disappear** — Robotsplained, ROS 2 series ep. 2.

A ROS 2 Jazzy package that builds the hendbot body step by step. Every step is a full file, so you can open any one and run it.

| File | What it adds | What you see |
|---|---|---|
| `urdf/step01_box.urdf.xacro` | 3 xacro properties + one link (a box) | a red box in RViz (no color yet) |
| `urdf/step02_tracks.urdf.xacro` | colors + a `track` macro used twice | white body, two dark tracks |
| `urdf/step03_sensors.urdf.xacro` | lidar (high, at the back) + camera (front) + optical frame | TF frames in RViz |
| (same step 3, in Gazebo) | nothing new | **no robot**: `base_link has no <inertial>` → `A model must have at least one link` |
| `urdf/step05_physics_guess.urdf.xacro` | collision + mass + a *guessed* inertia | robot lands, but the inertia box is wrong; KDL root-inertia warning |
| `urdf/step06_inertia.urdf.xacro` | massless `base_footprint` root + `box_inertia` macro | inertia box matches the robot |
| `urdf/step07_skin.urdf.xacro` | same skeleton, visuals swapped for the real 3D parts (`meshes/`, copy from `meshes/v2`) | the real hendbot |

## Run it

Put the package in a workspace (`~/ros2_ws/src/hendbot_ep02`), then:

```bash
# build the package and tell this terminal where it is (every new terminal: source again)
cd ~/ros2_ws && colcon build --packages-select hendbot_ep02 && source install/setup.bash

# RViz only (draws the file): pick any step
ros2 launch hendbot_ep02 view.launch.py model:=step02_tracks.urdf.xacro
ros2 launch hendbot_ep02 view.launch.py model:=step02_tracks.urdf.xacro track_w:=0.20   # one number, both tracks change

# Gazebo (simulates it)
ros2 launch hendbot_ep02 sim.launch.py model:=step03_sensors.urdf.xacro       # robot missing
ros2 launch hendbot_ep02 sim.launch.py model:=step06_inertia.urdf.xacro       # robot OK
```

See the inertia boxes in Gazebo: right-click the robot → View → Inertia (or Transparent first), or:

```bash
gz service -s /gui/view/inertia --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "hendbot"'
```

## Inertia of a solid box

`ixx = m/12·(y²+z²)`, `iyy = m/12·(x²+z²)`, `izz = m/12·(x²+y²)` — x, y, z are the box sizes. It is the `box_inertia` macro in step 6.

Tested on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8).
