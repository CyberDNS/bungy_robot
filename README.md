# Bungy Robot
The bungy_robot repository hosts a ROS2-based differential drive robot project designed for modularity and ease of use. Utilizing 3D-printed parts and powered by an array of sensors including an Adafruit BNO055 IMU, this robot can be remotely controlled through an Xbox controller.
The 3D printed part offer a lot of modularity with different platforms and a standardized grid to mount your electronics.
I used Dynamixel AX-12A servos as motors, the caster wheel is from a Roomba robot.

As the project is in a very early stage of development, not all the elements are already published. The 3D-printed parts will be published on [printables.com](https://www.printables.com) in the futur. Feel free to contact me if you have questions or you want to try bungy out in this early stage of development.

<img src="assets/imgs/bungy_robot.jpg" alt="picture of bungy" width="500">

## Architecture Overview

The project uses a standardized multi-workspace architecture where all workspaces follow the same structure:

```
workspace_name/
├── src/                    # Source packages  
│   └── package_name/       # Individual ROS 2 packages
├── setup.bash             # Workspace setup script
├── build/                  # Build artifacts (generated)
├── install/                # Install artifacts (generated)
└── log/                    # Build logs (generated)
```

**Workspaces:**
- **`core_ws/src/bungy_description/`**: Shared robot description (URDF, meshes)
- **`robot_ws/src/bungy_bringup/`**: Robot hardware workspace (runs on Raspberry Pi 4)
- **`monitoring_ws/src/bungy_monitoring/`**: Visualization workspace (runs on the NUC dev machine)
- **`sim_ws/`**: Simulation workspace (future - will run on NUC)

## Machines

The project runs on two machines that share one ROS 2 network (`ROS_DOMAIN_ID=42`):

| Machine | Role | Workspaces | Build |
|---|---|---|---|
| **Raspberry Pi 4** (robot) | Runs the real hardware: Dynamixel drive, RPLIDAR, BNO055 IMU, joystick, EKF | `core_ws`, `robot_ws` | `./build.sh pi` |
| **NUC** (Ubuntu 26.04, ROS 2 Lyrical) | Development machine: RViz monitoring, remote teleop, future Gazebo simulation | `core_ws`, `monitoring_ws`, (`sim_ws`) | `./build.sh dev` |

`core_ws` (`bungy_description`) is the shared robot model and is built on both.
Hardware-only dependencies (`rplidar_ros`, `bno055`, the Dynamixel ros2_control driver)
are needed on the Pi only; RViz, rqt and teleop tools are needed on the NUC only.

All machines run **ROS 2 Lyrical Luth** on Ubuntu 26.04 (DDS between different ROS distributions is not
supported, so the Pi and the NUC must be on the same one). Lyrical has no binary package for `rplidar_ros`
yet, and the Dynamixel driver ([ros2_control_dynamixel_ax12a](https://github.com/CyberDNS/ros2_control_dynamixel_ax12a))
is always built from source, both in the workspace that `DYNAMIXEL_WS` points to (default `~/ros_deps_ws`).
On the Pi, `tools/setup_ros_deps.sh` imports them from `ros_deps.repos` (rplidar_ros pinned to a commit),
applies `patches/rplidar_ros-lyrical.patch` (CMake fix for Lyrical; upstream is unmaintained) and builds them.

Machine-specific settings (`ROBOT_IP`, `DYNAMIXEL_WS`) are not stored in the repo.
On each machine run `cp bungy.env.example bungy.env.local` and edit it; the file is
git-ignored and sourced by the setup scripts.

## Power

* The robot needs a **12 V supply or battery that can deliver at least 3-4 A**. A 12.6 V / 1 A supply is
  not enough: the Raspberry Pi, RPLIDAR and servos together exceed 12 W, and the Pi reset (power-on reset,
  kernel "Undervoltage detected" messages) when the stack started. A 3S pack at 12.6 V / 4 A is fine.
* The 5 V converter feeding the Pi should be rated for at least 3 A.
* Dynamixel AX-12A servos are specified for 9-12 V (11.1 V recommended); a fully charged 3S pack is
  slightly above that.
* A servo keeps its last speed command if the Pi stops (reset, crash, power loss), so the wheels can keep
  running. The driver monitors the servo supply voltage (warns below 10.5 V, stops below 9.6 V) and stops the
  wheels on errors, but it cannot help when the Pi itself is gone. Keep the robot on its stand while testing,
  and add a hardware cut-off before driving unattended.

## Quick Start

### 1. Build All Workspaces

```bash
# Clone the repository
git clone https://github.com/CyberDNS/bungy_robot.git
cd bungy_robot

# Build all workspaces (automatically handles dependencies)
./build.sh

# Or build specific workspaces
./build.sh pi        # On the Raspberry Pi: core + robot
./build.sh dev       # On the NUC: core + monitoring
./build.sh core      # Build only core workspace
./build.sh robot     # Build only robot workspace  
./build.sh monitoring # Build only monitoring workspace
```

### 2. Running the Robot (Raspberry Pi 4)

```bash
cd robot_ws
source setup.bash

# Start robot with Xbox controller
ros2 launch bungy_bringup robot.launch.py

# OR start robot only (without joystick)
ros2 launch bungy_bringup robot.launch.py joystick:=false

# Other serial devices: dynamixel_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1
```

Or in the background with a log in `~/robot_logs/` (survives logout, `latest.log` is the newest):

```bash
tools/start_robot.sh            # same launch args as above, e.g. joystick:=false
tools/stop_robot.sh             # e-stop, then shut the launch down
```

### 3. Monitoring from the NUC (Ubuntu dev machine)

```bash
cd monitoring_ws
source setup.bash

# Basic robot monitoring with RVIZ
ros2 launch bungy_monitoring monitor_robot.launch.py

# OR remote control + monitoring
ros2 launch bungy_monitoring remote_monitor.launch.py robot_ip:=$ROBOT_IP
```

## Network Configuration

### Multi-Machine Setup (Robot + NUC)

1. **Set the same ROS Domain ID** on both machines:
   ```bash
   export ROS_DOMAIN_ID=42
   ```

2. **Configure network communication**:
   ```bash
   export ROS_LOCALHOST_ONLY=0
   export CYCLONE_DDS_ENABLE_LOCALHOST_ONLY=false
   ```

3. **Verify connectivity**:
   - Both devices on same network
   - Test: `ping <robot_ip>`
   - Check topics: `ros2 topic list`

## Hardware Components

- **Raspberry Pi 4**: Main robot computer
- **Dynamixel AX-12A**: Differential drive servos with custom ros2_control interface
- **Slamtec RPLIDAR A1**: 2D 360° laser scanner
- **BNO055**: 9-DOF IMU sensor
- **INA219**: Current/power monitoring
- **WS2812**: RGB LED strips
- **Xbox One Controller**: Wireless teleoperation
- **Raspberry Pi AI Camera** (Sony IMX500): image + object detection on the sensor itself

## Control Flow

```
Xbox Controller → joy_node → teleop_twist_joy → /cmd_vel_joy ─┐
Nav2 (planned)                              → /cmd_vel_nav_safe ─┼→ twist_mux → /cmd_vel (Twist)
test scripts (drive_straight_test, ...)     → /cmd_vel_test ┘        ↓
                                                  (locks: /pause_navigation, /e_stop) ↓
twist_to_stamped_relay → /bungy/diff_cont/cmd_vel (TwistStamped)
                                                     ↓
                           ros2_control → Dynamixel Hardware
```

Priorities (higher wins): joystick 100, test scripts 50, navigation 10. An input that is silent for
0.5 s counts as zero. Two locks stop inputs of lower priority:

- **Pause** (`/pause_navigation`, priority 75): button **B** pauses autonomous driving, **Menu**
  resumes it. While paused, navigation and test scripts are blocked but the joystick still works, so
  the robot can be driven by hand to a safe place; Menu hands control back to navigation.
- **E-stop** (`/e_stop`, priority 255): blocks every input, including the joystick. No button; for
  software safety nodes or `ros2 topic pub --once /e_stop std_msgs/Bool "{data: true}"`
  (`data: false` releases it).

The relay sends zero velocity as soon as its input goes quiet. Publish velocity commands to one of the
three input topics, never to `/cmd_vel` directly (the mux owns it).

## AI Camera

The Raspberry Pi AI Camera runs its neural network on the IMX500 sensor, so the Pi only encodes the
image. `camera_node` (started by `robot.launch.py`, `camera:=false` to skip it) owns the camera and
publishes, under `/bungy/camera`:

- `image/compressed`: JPEG, 640x480 at 10 fps (Foxglove Image panel)
- `detections`: `vision_msgs/Detection2DArray`, boxes in image pixels, `class_id` = COCO label
- `annotations`: `foxglove_msgs/ImageAnnotations`; select it in the Image panel to draw the boxes

`camera_model:=<rpk>` picks the network (detection networks with on-sensor post-processing, `*_pp.rpk`;
an empty value gives the image only), `camera_rotation:=90` rotates image and boxes for the mounting.

Setup on the Pi (Ubuntu 26.04): `sudo apt install --no-install-recommends python3-picamera2 python3-opencv
libcamera-ipa rpicam-apps ros-lyrical-vision-msgs ros-lyrical-foxglove-msgs` (picamera2's IMX500 module
imports OpenCV). The sensor firmware and networks are only
packaged by Raspberry Pi: download `imx500-firmware` and `imx500-models` from
`http://archive.raspberrypi.com/debian/pool/main/i/` and install them with `sudo dpkg -i`.
The ROS `camera_ros` package does not work: its bundled libcamera has no IMX500 support.

## Mapping

```bash
# on the Pi: robot + slam_toolbox (drive around with the stick; B/Menu work as usual)
cd ~/repos/bungy_robot/robot_ws && source setup.bash
ros2 launch bungy_bringup mapping.launch.py
# save when done (maps go to ~/maps): NAME.yaml/.pgm for Nav2, NAME.posegraph/.data for slam_toolbox
~/repos/bungy_robot/tools/save_map.sh NAME
# optional, in a second shell: log CPU, temperature and throttling of the Pi
~/repos/bungy_robot/tools/log_load.sh 5
```

The map shows up in rviz on the NUC (`bungy.rviz` has a Map display). Config: `robot_ws/src/bungy_bringup/config/slam_toolbox.yaml`
(frames `bungy/map`, `bungy/odom`, `bungy/base_link`; update rates lowered for the Pi 4).

## Exploration

The robot maps the house by itself: slam_toolbox builds the map, a frontier explorer
(`bungy_bringup/explorer.py`) keeps sending Nav2 to the edge of the known area, and when nothing is
left it drives back to where it started.

```bash
# on the Pi (start the robot in an open spot, no saved map or initial pose needed)
cd ~/repos/bungy_robot/robot_ws && source setup.bash
ros2 launch bungy_bringup exploration.launch.py
# on the NUC: map, costmaps, frontiers (light blue), current goal and drop-offs (magenta)
~/repos/bungy_robot/tools/rviz_nav.sh
# when the log says "exploration finished"
~/repos/bungy_robot/tools/save_map.sh NAME
```

The Xbox controller stays the safety override:

- **Stick**: you drive (twist_mux priority). The explorer cancels its goal and plans again 3 s after
  you let go.
- **B**: pause, the robot stops and only the stick works. **Menu**: resume exploring.
- **/e_stop**: blocks everything, including the stick.

The lidar cannot see stairs, nor objects that are low, thin or closer than 15 cm. The ToF sensors
and the bumpers stop the wheels in the safety filter, which keeps that direction blocked until the
robot has backed off (8 cm after a drop-off, 5 cm after a bump). The explorer then marks the spot on
`/bungy/hazards` (a costmap layer, so Nav2 plans around it), drops the goal and backs off (15 cm after
a drop-off, 10 cm after a bump). Stay close to stairs anyway, and keep B within reach.

The explorer also treats these like a bump (mark, back off, try elsewhere):

- **ToF obstacle** for more than 1 s: something over 17 mm high, e.g. a thick carpet edge or a door
  sill. The safety filter blocks driving towards it, so without this the robot pushes until the goal
  times out.
- **Wheel slip**: the odometry drives 15 cm straight on, but the lidar range in that direction does
  not change (the robot is hung up, e.g. on a carpet edge). Not judged while turning.

Marks stay outside the robot's footprint (robot_radius 0.17 m): a mark inside it makes Nav2 refuse
every motion.

Exploration goals use `config/explore_bt.xml`: Nav2's recovery is clearing the costmaps and backing
up, without the default 90° spin and 5 s wait. A goal that fails twice is given up for another one.
Failures caused by the Pi lagging (stale TF, planner timeout) are retried without counting. When 3
goals fail in a row while the robot stays within 30 cm, it is stuck (typically in front of a gap the
global planner thinks is passable): it backs up 20 cm and avoids those directions for 3 minutes.

Known limit: on the Pi, SLAM and Nav2 together overload the CPU (load 10-20). slam_toolbox then drops
lidar scans and the map drifts or shifts after some minutes of exploring. Running SLAM and Nav2 on the
NUC is the planned fix.

## Build System

The enhanced build script provides flexible workspace management:

```bash
./build.sh              # Build all workspaces
./build.sh core         # Build only core_ws
./build.sh robot        # Build only robot_ws  
./build.sh monitoring   # Build only monitoring_ws
./build.sh clean        # Clean all workspaces
./build.sh core clean   # Clean only core_ws
./build.sh --help       # Show usage
```

### Deploying to the robot (from the NUC)

```bash
./deploy.sh --dry-run   # preview what would be uploaded
./deploy.sh --build     # upload the working tree to the Pi and run ./build.sh pi there
./deploy.sh --prune     # additionally delete files on the Pi that no longer exist here
```

This uploads your working tree over SSH (no commit/push needed), which makes it quick to
test changes. It reads `ROBOT_SSH_HOST` (or `ROBOT_USER`/`ROBOT_IP`) from `bungy.env.local`.

## Monitoring Tools

The monitoring workspace provides comprehensive visualization:

- **RVIZ2**: Robot visualization with live joint states and TF frames
- **RQT Graph**: Node connections and topic visualization
- **RQT Plot**: Real-time data plotting
- **Teleop Keyboard**: Remote robot control via WASD keys

### Individual Tools

```bash
# Robot visualization
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix bungy_monitoring)/share/bungy_monitoring/rviz/bungy.rviz

# Topic monitoring
ros2 topic list
ros2 topic echo /bungy/joint_states
ros2 topic echo /cmd_vel

# Node graph visualization
ros2 run rqt_graph rqt_graph
```

## Troubleshooting

### No Robot Topics Visible
- Check network connectivity: `ping <robot_ip>`
- Verify ROS_DOMAIN_ID matches on both machines
- Ensure robot is running: `ros2 node list`

### RVIZ Shows No Robot Model
- Verify core_ws is built: `./build.sh core`
- Check robot_state_publisher: `ros2 node list | grep robot_state_publisher`
- Verify joint_states: `ros2 topic echo /bungy/joint_states`

### Network Discovery Issues
Add to `~/.bashrc` on both machines:
```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export CYCLONE_DDS_ENABLE_LOCALHOST_ONLY=false
```

## Development

### Workspace Structure
```bash
# View standardized structure
./show_structure.sh

# Clean specific workspace when rebuilding
./build.sh robot clean
./build.sh robot
```

### Adding New Features
- **Sensors**: Add to `robot_ws/src/bungy_bringup/`
- **Visualization**: Add to `monitoring_ws/src/bungy_monitoring/`
- **Robot description**: Update `core_ws/src/bungy_description/`

## Future Roadmap

- **`sim_ws`**: Gazebo simulation using shared `bungy_description`
- **Navigation**: SLAM and path planning integration
- **Additional sensors**: Camera, additional LIDAR integration
- **Web interface**: Browser-based robot monitoring
