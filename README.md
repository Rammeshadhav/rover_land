# Rover Land

**A ready-made test ground for Rover Robotics robots in Gazebo.** Drive a Rover Pro up stairs and ramps, take a Rover
Max through an apple orchard, dock a Mini at a loading bay or fly a drone onto a marked landing pad, all on your own
computer, with no robot needed.

Rover Land runs on **ROS 2 Jazzy** and **Gazebo Harmonic**, on **Ubuntu 24.04**.

| | |
|---|---|
| **Worlds** | Rover Land (mobility course, warehouse, loading docks, apartment, farm, drone pad) and a city block (footpaths, crossings, shops, houses, traffic) |
| **Robots** | Rover Pro (tracked, with flippers), Pro 2WD/4WD, Zero, Mini, Miti, Max, Mega, and a quadcopter |
| **Sensors** | 2D lidar, IMU, optional forward camera, drone cameras; ArUco and AprilTag markers around the worlds |
| **Licence** | Apache-2.0 (the Rover Robotics logo is a trademark, see [Licence](#licence)) |

---

## Contents

1. [What you need](#1-what-you-need)
2. [Install (about 20 minutes, once)](#2-install-about-20-minutes-once)
3. [Your first launch](#3-your-first-launch)
4. [Drive the robot](#4-drive-the-robot)
5. [Choose a robot, a world and a starting point](#5-choose-a-robot-a-world-and-a-starting-point)
6. [Two or more robots in one world](#6-two-or-more-robots-in-one-world)
7. [The drone](#7-the-drone)
8. [Sensors and topics](#8-sensors-and-topics)
9. [All launch options](#9-all-launch-options)
10. [Troubleshooting](#10-troubleshooting)
11. [Gazebo in five minutes (for first-timers)](#11-gazebo-in-five-minutes-for-first-timers)
12. [For developers](#12-for-developers)
13. [Licence](#licence)

---

## 1. What you need

| | Minimum | Recommended |
|---|---|---|
| Operating system | Ubuntu 24.04 (native, not a virtual machine) | same |
| CPU | 4 cores | 8 cores or more |
| Memory | 8 GB | 16 GB (each running Rover Land uses about 4.5 GB) |
| Graphics | Any GPU with OpenGL 3.3 | A separate NVIDIA (with the NVIDIA driver) or AMD Radeon card |
| Disk | 5 GB free | 10 GB |

Windows users: use Ubuntu 24.04 on a separate partition. WSL2 can work but 3D graphics are slow and are not supported here.

## 2. Install (about 20 minutes, once)

Copy each block into a terminal (**Ctrl+Alt+T** opens one). Lines starting with `#` are comments.

### 2.1 Install ROS 2 Jazzy

If `ls /opt/ros/jazzy` already shows files, skip to 2.2.

```bash
# Allow packages from the ROS servers
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# ROS 2 Jazzy desktop (includes RViz)
sudo apt update && sudo apt install -y ros-jazzy-desktop
```

The official guide, if anything here fails: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

### 2.2 Install Gazebo and the build tools

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard \
                    python3-colcon-common-extensions python3-rosdep python3-vcstool git

# rosdep finds and installs dependencies for you (first time only)
sudo rosdep init 2>/dev/null; rosdep update
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic together with the ROS 2 connection, so you do not install Gazebo separately.

The city world's traffic and crossing signals (`scripts/city_traffic.py`) also need Gazebo's Python libraries. ROS does
not ship them, so add the Gazebo package server once and install them from there:

```bash
# Allow packages from the Gazebo servers
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

# Gazebo's Python libraries (gz.transport13 and gz.msgs10)
sudo apt update && sudo apt install -y python3-gz-transport13 python3-gz-msgs10
```

Without them everything else works; only the city traffic stays parked (see [Troubleshooting](#10-troubleshooting)).

### 2.3 Download Rover Land and build it

```bash
mkdir -p ~/rover_ws/src && cd ~/rover_ws/src
git clone -b jazzy https://github.com/RoverRobotics/rover_land.git
vcs import < rover_land/rover.repos          # also downloads roverrobotics_ros2 (the robot models)

cd ~/rover_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-up-to roverrobotics_gazebo
```

> **Why two repositories?** The robot models (URDFs) live in
> [roverrobotics_ros2](https://github.com/RoverRobotics/roverrobotics_ros2), the same files the real robots use, so the
> simulated robots always match the real ones. `vcs import` fetches it for you; `--packages-up-to` builds only what the
> simulation needs.

### 2.4 Load the workspace in every new terminal

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/rover_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2.5 Make sure Gazebo uses your graphics card

Check which graphics card will draw the simulation:

```bash
sudo apt install mesa-utils
glxinfo -B | grep "OpenGL renderer"
```

| It shows | What to do |
|---|---|
| Your graphics card (NVIDIA, AMD Radeon, or Intel on a machine with only Intel graphics) | Nothing, you are set. |
| The built-in graphics of a laptop that also has a separate card (Intel or AMD Ryzen built-in plus NVIDIA or Radeon) | Gazebo would run at about half speed. Add the matching line below once, open a new terminal and check again. |
| `llvmpipe` | No graphics acceleration at all (usually a virtual machine or a missing driver). Gazebo will be very slow: install the driver for your card, or use a real machine. |

Laptops with two graphics cards, add one of these once:

```bash
# separate NVIDIA card (with Intel or AMD Ryzen built-in graphics)
echo "export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia" >> ~/.bashrc

# separate AMD Radeon card
echo "export DRI_PRIME=1" >> ~/.bashrc
```

Desktops and machines with a single graphics card need neither line. AMD and Intel graphics work with the drivers
Ubuntu installs; NVIDIA cards need the NVIDIA driver (Ubuntu: Software & Updates > Additional Drivers).

### 2.6 Updating later

Rover Land and the robot models (`roverrobotics_ros2`) are updated separately on GitHub. To get the latest of
both, run:

```bash
cd ~/rover_ws
vcs pull src                  # updates every repository in src/: rover_land and roverrobotics_ros2
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-up-to roverrobotics_gazebo
```

Then open a new terminal. Running `vcs import` again does **not** update the files (it only downloads the new
changes); use `vcs pull`. If you changed files yourself, `vcs pull` leaves that repository alone and tells you.

## 3. Your first launch

```bash
ros2 launch roverrobotics_gazebo world.launch.py
```

Gazebo opens with the Rover Pro at the start of Rover Land. The first start takes 30 to 60 seconds while the world
loads. **Stop it with Ctrl+C** in the same terminal.

To check it is running: the clock in the bottom-right corner of Gazebo advances, and the **RTF** (real-time factor)
next to it shows about 0.7 to 1.0.

## 4. Drive the robot

### With the keyboard

Open a **second terminal** while the simulation runs:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep that terminal selected and use **i** (forward), **,** (back), **j** / **l** (turn), **k** (stop), **q** / **z**
(faster / slower). Start slow: press **z** a few times first.

### With a command

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"      # forward at 0.5 m/s, Ctrl+C to stop
ros2 topic pub -w 1 -1 /cmd_vel geometry_msgs/msg/Twist "{}"                           # stop
```

Wheeled robots keep the last command, so always send a stop.

### Rover Pro flippers

The Pro's front flippers move with `angular.y`:

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {y: 40.0}}"     # move the flippers, Ctrl+C to stop
```

### With a PS5 or PS4 controller

Plug the controller in by USB (or pair it over Bluetooth) **before** you start, then in a second terminal:

```bash
ros2 launch roverrobotics_gazebo sim_teleop.launch.py                    # PS5
ros2 launch roverrobotics_gazebo sim_teleop.launch.py controller:=ps4    # PS4
```

| Control | Does |
|---|---|
| Left stick up/down | drive forward/back |
| Right stick left/right | turn |
| Right stick up/down | Rover Pro: move the front flippers |
| D-pad up/down, left/right | raise/lower the speed and turn-rate limits |

These are the same pad nodes the real robots use (`roverrobotics_input_manager`).

## 5. Choose a robot, a world and a starting point

Everything is chosen with `name:=value` after the launch command:

```bash
ros2 launch roverrobotics_gazebo world.launch.py robot:=max spawn_zone:=orchard
ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk robot:=mini spawn_zone:=crosswalk_a_north
ros2 launch roverrobotics_gazebo world.launch.py robot:=pro spawn_zone:=stairs_indoor
```

### Robots (`robot:=`)

| Value | Robot |
|---|---|
| `pro` (default) | Rover Pro, tracked, with front flippers |
| `pro_4wd`, `pro_2wd` | Rover Pro on wheels (4WD skid steer, or 2WD with castors) |
| `zero` | Rover Zero (uses the 2WD model) |
| `mini`, `mini_2wd` | Rover Mini |
| `miti`, `miti_65`, `miti_neo` | Rover Miti variants |
| `max` (= `max_150`), `max_130`, `max_150_neo`, `max_130_neo`, `max_2wd` | Rover Max with 15 in or 13 in wheels |
| `mega` | Rover Mega |
| `none` | no ground robot (for example, only the drone) |

### Worlds (`world:=`)

| Value | World |
|---|---|
| `proving_ground` (default) or `rover_land` | **Rover Land**: ramps 5° to 30°, stairs, steps, curbs, gaps, rubble, gravel, side slopes, ice, wet floor, rubber mat, door thresholds, warehouse with racks and loading docks, apartment, farm (lettuce, corn, apple orchard, strawberries, vines, pickable fruit), drone landing pad |
| `sidewalk` | City block: footpaths, curbs and curb ramps, two signalised crossings with moving traffic, shops with pickup points, houses with porches, a bus stop, pedestrians |
| a file path | Any Gazebo `.sdf` world, with `spawn_zone:=custom x:=… y:=… yaw:=…` |

### Starting points (`spawn_zone:=`)

Print every starting point of a world:

```bash
ros2 launch roverrobotics_gazebo world.launch.py list_zones:=true
ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk list_zones:=true
```

**Rover Land (52):** `start`, `ramp_05` … `ramp_30`, `stairs_indoor`, `stairs_steep`, `step_05` … `step_20`, `curb`,
`gaps`, `rubble`, `gravel`, `side_slope_10`, `side_slope_20`, `corridor`, `ice`, `wet`, `high_friction`, `thresholds`,
`warehouse_entrance`, `warehouse_aisle`, `warehouse_workbench`, `loading_dock_ramp`, `loading_dock_edge`,
`apartment_entrance`, `apartment_hall`, `apartment_kitchen`, `apartment_living`, `apartment_office`, `dock_1` … `dock_3`,
`drone_pad`, `drone_pad_view`, `farm_entrance`, `crop_rows`, `corn_rows`, `orchard`, `strawberry_beds`, `vineyard`,
`harvest_crates`, `fruit_drop`, and `humanoid_*` areas.

**City (19):** `footpath_north`, `footpath_south`, `crosswalk_a_north`, `crosswalk_b_south`, `bus_stop`, `plaza_ramp`,
`driveway`, `berm`, `road`, `shop_1` … `shop_4`, `porch_1` … `porch_3`, `doorstep_1`, `doorstep_2`, `porch_3_parcel`.

Or any position: `spawn_zone:=custom x:=5.0 y:=-8.0 yaw:=1.57` (metres and radians).

## 6. Two or more robots in one world

Each robot gets a **name**. Its topics and frames then start with that name, so the robots never mix up commands.

**Terminal 1** — start the world with the first robot:

```bash
ros2 launch roverrobotics_gazebo world.launch.py robot:=pro name:=pro1 spawn_zone:=start
```

**Terminal 2** — add a second robot to the running world (each robot needs its own `name` and starting point):

```bash
ros2 launch roverrobotics_gazebo spawn_robot.launch.py robot:=max name:=max1 spawn_zone:=ramp_10
```

Add more the same way. `spawn_robot.launch.py` takes `robot`, `name`, `spawn_zone` (or `custom` with `x`, `y`, `yaw`), `camera` and `rviz`. Stopping it (Ctrl+C) stops that robot's ROS nodes; the robot stays in the world until the world is closed.

**Drive each one** by pointing the keyboard (or the pad: `sim_teleop.launch.py name:=max1`) at its name:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/pro1/cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/max1/cmd_vel
```

| Robot `max1` | Topic or frame |
|---|---|
| Commands | `/max1/cmd_vel` |
| Odometry | `/max1/odometry/wheels` |
| Lidar, IMU | `/max1/scan`, `/max1/imu/data` |
| Joint states | `/max1/joint_states` |
| TF frames | `max1/odom` → `max1/base_link` → … (on the shared `/tf`) |

Without `name:=`, a robot uses the plain topics (`/cmd_vel`, …) as in the single-robot examples.

Each robot costs speed. Measured on a 20-thread laptop CPU: one Pro in Rover Land runs at about 0.7x real time, a Pro, a Mini and a Max together at about 0.5x. The tracked Pro is the heaviest robot to simulate; wheeled robots are much lighter.

In RViz (`rviz:=true` on a named robot) the fixed frame is set to `<name>/odom`; for the robot model display, set its *Description Topic* to `/<name>/robot_description`.

**Two separate simulations** (not two robots in one) are also possible: give each its own `ROS_DOMAIN_ID` and
`GZ_PARTITION`, for example `ROS_DOMAIN_ID=11 GZ_PARTITION=sim11 ros2 launch …` in one terminal and
`ROS_DOMAIN_ID=12 GZ_PARTITION=sim12 ros2 launch …` in another. They do not see each other. Each uses about 4.5 GB of memory.

## 7. The drone

```bash
ros2 launch roverrobotics_gazebo world.launch.py robot:=none drone:=true           # drone only, on the landing pad
ros2 launch roverrobotics_gazebo world.launch.py robot:=mini drone:=true           # drone and a ground robot
```

```bash
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.5}}"    # climb
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{}"                     # hover
ros2 topic pub -r 10 /quad/cmd_vel geometry_msgs/msg/Twist "{linear: {z: -0.3}}"   # descend
ros2 topic pub -w 1 -1 /quad/enable std_msgs/msg/Bool "{data: false}"                     # motors off after landing
```

Topics: `/quad/cmd_vel` (body-frame velocity), `/quad/odom`, `/quad/camera/down/image`, `/quad/camera/front/image`.
The drone holds a velocity, not a position, so it drifts slowly when hovering.

## 8. Sensors and topics

| Topic | Type | What |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | drive command (Pro: `angular.y` moves the flippers) |
| `/odometry/wheels` | `nav_msgs/Odometry` | wheel odometry |
| `/joint_states` | `sensor_msgs/JointState` | wheel and flipper joints |
| `/tf` | `tf2_msgs/TFMessage` | `odom` → `base_link` → sensors |
| `/scan` | `sensor_msgs/LaserScan` | 2D lidar (RPLidar S2) |
| `/imu/data` | `sensor_msgs/Imu` | IMU |
| `/front_camera/image`, `/front_camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | with `camera:=true`, 1280x720 |
| `/clock` | `rosgraph_msgs/Clock` | simulation time (use `use_sim_time:=true` in your own nodes) |

See the data: add `rviz:=true` to the launch, or run `ros2 topic list` and `ros2 topic echo /odometry/wheels`.
The `mini_2wd`, `max_130_neo` and `max_150_neo` models have no lidar or IMU.

The markers in the worlds (46 ArUco 4x4_50, 4 AprilTag 36h11, a drone landing board) are listed with their
positions in `roverrobotics_gazebo/worlds/markers.yaml`, for testing detection.

## 9. All launch options

| Option | Default | Meaning |
|---|---|---|
| `world` | `proving_ground` | `proving_ground` / `rover_land`, `sidewalk`, or a path to an `.sdf` |
| `robot` | `pro` | see [Robots](#robots-robot) |
| `spawn_zone` | first zone | a starting point, or `custom` with `x`, `y`, `z`, `yaw` |
| `list_zones` | `false` | print the starting points and exit |
| `camera` | `false` | add a forward camera to the robot |
| `drone` | `false` | add the quadcopter (`drone_zone`, default `drone_pad`) |
| `rviz` | `false` | open RViz |
| `headless` | `false` | no Gazebo window (faster; for servers and tests) |
| `traffic` | `true` | city world: moving traffic and signals |
| `name` | (none) | robot name, for several robots in one world (topics `/<name>/…`, frames `<name>/…`) |

## 10. Troubleshooting

| Problem | Fix |
|---|---|
| `package 'roverrobotics_description' not found` | You skipped `vcs import` in step 2.3. Run it, then `rosdep install …` and `colcon build …` again. |
| `ros2: command not found` or `package 'roverrobotics_gazebo' not found` | The workspace is not loaded in this terminal: `source ~/rover_ws/install/setup.bash` (or do step 2.4). |
| "A Gazebo simulation is already running" | An old simulation is still running. Close it (Ctrl+C in its terminal), or run `pkill -f "gz sim"` and try again. |
| Gazebo window is black or very slow, RTF below 0.5 | Check that Gazebo uses your graphics card (step 2.5); close other heavy programs; try `headless:=true`. |
| The robot does not move | Check the command reaches it: `ros2 topic echo /cmd_vel`. With several robots, use `/<name>/cmd_vel`. |
| `Couldn't open joystick /dev/input/js0` | The pad is not connected (or was connected after the launch started): plug it in and start `sim_teleop.launch.py` again. |
| `Duplicate package names not supported: roverrobotics_gazebo` | An old copy of `roverrobotics_ros2` still contains the simulation package. Update it: `cd ~/rover_ws/src/roverrobotics_ros2 && git pull`, then build again. |
| `No Gazebo world is running` (from `spawn_robot.launch.py`) | Start the world first with `world.launch.py`, in a terminal with the same `ROS_DOMAIN_ID` and `GZ_PARTITION`. |
| Different `ROS_DOMAIN_ID` in two terminals | Topics are invisible across domains: use the same value (or none) in every terminal. |
| Warnings like `gz_frame_id … not defined in SDF` or `Ogre2Camera::SetVisibilityMask` | Expected; harmless. |
| `ModuleNotFoundError: No module named 'gz'` from `city_traffic.py` (city world) | Gazebo's Python libraries are missing: do the second block of step 2.2. Or start the city without traffic: `world:=sidewalk traffic:=false`. |
| `depot` world takes long to start | It downloads its model from Gazebo Fuel the first time; needs internet. |

Still stuck? Open an issue: https://github.com/RoverRobotics/rover_land/issues (include the full terminal output).

## 11. Gazebo in five minutes (for first-timers)

- **Gazebo** is the 3D physics simulator; **ROS 2** is how programs talk to the robot. The launch file starts both and
  connects them.
- **Moving the view** in Gazebo: left-drag rotates, right-drag (or scroll) zooms, middle-drag pans. Right-click a model →
  *Move to* to jump the view to it.
- **Pause / play** with the button bottom-left. **Reset** is in the top-left menu.
- **RTF** (bottom-right) is how fast the simulation runs compared with real time: 1.0 is real time.
- **Topics** are named data streams (`/cmd_vel`, `/scan`). `ros2 topic list` shows them; `ros2 topic echo <name>` prints one.
- Physics are real: robots slip on ice, tip on steep side slopes and can fall off the loading dock.

## 12. For developers

- **Repository layout:** `roverrobotics_gazebo/launch` (launch files), `worlds` (worlds and zones), `models`,
  `scripts` (traffic and Pro nodes), `src` (Pro track visuals plugin).
- **Worlds are generated.** Rover Land, the city, the warehouse and the climb lanes are written by Python in
  `roverrobotics_gazebo/worlds/generator/`. Do not edit those `.sdf` files by hand: change the generator, then

  ```bash
  cd roverrobotics_gazebo/worlds/generator
  pip install -r requirements.txt           # numpy, opencv, Pillow (once)
  python3 gen_assets.py && python3 gen_worlds.py
  python3 check.py                          # must report 0 problems before you commit
  ```
- **Add a robot:** add one line to the robot table at the top of `roverrobotics_gazebo/launch/rr_robots.py` (URDF and camera mount).
- **Package guide:** `roverrobotics_gazebo/README.md` has the details: every argument, the worlds' features, how multi-robot naming works, the tracked Pro model, the drone and measured speeds.
- **Contributing:** open a pull request against `jazzy`. CI builds the package and runs `check.py`.

## Licence

Apache-2.0, see [LICENSE](LICENSE). Exceptions:

- The **Rover Robotics logo** (`models/rover_robotics_logo/materials/textures/`) is a trademark of Rover Robotics,
  included with permission for these worlds only and not licensed under Apache-2.0.
- The pedestrian models `FemaleVisitor` and `MaleVisitorPhone` (CC BY 4.0) and `MaleVisitor` (CC0 1.0) are by Open
  Robotics, from Gazebo Fuel.

Details: `roverrobotics_gazebo/NOTICE` and `roverrobotics_gazebo/worlds/ATTRIBUTION.md`.

Made by [Rover Robotics](https://roverrobotics.com).
