# Autonomous Mobile Robot | ROS 2

An autonomous differential-drive mobile robot simulation built on **ROS 2 Jazzy** and **Gazebo Harmonic**, featuring 2D LiDAR SLAM mapping, a front-mounted RGB camera (`480x360` @ `30 Hz` sim-time default, configurable up to `640x480`), and autonomous Navigation2 (Nav2) navigation.

> **Important:** Run all build, launch, and ROS 2 CLI commands below inside your **Ubuntu 24.04 (WSL2)** terminal.

## Environment & Dependencies

- **OS / Runtime:** Ubuntu 24.04 LTS (WSL2)
- **Middleware:** ROS 2 Jazzy Jalisco
- **Simulator:** Gazebo Harmonic (`gz-sim` + `ros_gz_bridge`)

Install the required ROS 2 packages in Ubuntu/WSL:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-ros-gz \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-vision-msgs \
  ros-jazzy-rqt-image-view
```

## Build & Setup

Every time you open a new Ubuntu/WSL terminal, source ROS 2 and the workspace overlay:

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_description robot_bringup robot_perception
source ~/robot_ws/install/setup.bash
```

*(Note: `robot_description` and `robot_bringup` install copies into `install/`, so re-run `colcon build` after editing URDF, YAML, RViz, or launch files.)*

## Architecture & Project Structure

```text
robot_ws/
├── maps/
│   ├── slam_test_map.{yaml,pgm,data,posegraph}
│   └── slam_test_map_v2.{yaml,pgm,data,posegraph}
├── src/
│   ├── robot_description/
│   │   ├── launch/display.launch.py
│   │   └── urdf/mobile_robot.urdf.xacro
│   └── robot_bringup/
│       ├── config/
│       │   ├── nav2_params.yaml
│       │   └── slam_params.yaml
│       ├── launch/
│       │   ├── bringup.launch.py
│       │   ├── bringup_common.py
│       │   ├── navigation.launch.py
│       │   ├── simulation.launch.py
│       │   └── slam.launch.py
│       ├── rviz/
│       │   ├── camera.rviz
│       │   ├── nav2.rviz
│       │   ├── slam.rviz
│       │   └── shaders/indexed_8bit_image.frag
│       └── worlds/
│           ├── empty_world.sdf
│           └── slam_world.sdf
│   └── robot_perception/
│       ├── config/perception_params.yaml
│       ├── launch/perception.launch.py
│       └── robot_perception/
│           ├── detector_node.py
│           ├── perception_engine.py
│           ├── tracker.py
│           └── visualization.py
├── .gitignore
└── README.md
```

### Key Components

- **Robot Model (`robot_description`):** Differential-drive base (`0.34 m × 0.24 m`, wheel separation `0.29 m`, wheel radius `0.065 m`) with symmetrical front and rear sphere casters (`mu1=0.01`, `mu2=0.01`) to prevent braking pitch, a 360° 2D `gpu_lidar` (`lidar_link`, `0.12 m – 8.0 m`), a front-top `+X` RGB camera (`camera_link` at `xyz="0.16 0 0.055"`, `camera_optical_frame` with optical rotation `rpy="-1.5707963 0 -1.5707963"`, `480x360` default / configurable, `30 Hz` sim-time, `horizontal_fov: 1.05 rad`, `R8G8B8`, `camera_visualize:=false`), and Gazebo `DiffDrive` plugin.
- **Simulation & Bridge:** `simulation.launch.py` starts Gazebo Harmonic (supporting `headless:=true/false`) and `robot_state_publisher`, spawning `mobile_robot`. `bringup_common.py` bridges `/cmd_vel`, `/odom`, `/tf`, `/scan`, and `/clock` via `ros_gz_bridge`, and conditionally launches `ros_gz_camera_bridge` (when `use_camera:=true`) to bridge `/camera/image_raw` (`sensor_msgs/msg/Image`) and `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`).
- **Unified Launch (`bringup.launch.py`):** Provides a single entry point with mutually exclusive `mode:=slam` and `mode:=navigation` selection so SLAM Toolbox and AMCL can never run concurrently. Also supports overriding `world`, `map`, `params_file`, `slam_params_file`, `rviz_config`, `use_rviz`, `use_camera`, `camera_width`, `camera_height`, `camera_fps`, `camera_visualize`, `headless`, `use_sim_time`, and `autostart`.
- **RViz Shader Overlay:** Patches OGRE's `indexed_8bit_image.frag` at launch via `AMENT_PREFIX_PATH` so OccupancyGrid and costmap layers render cleanly under WSLg OpenGL 4.5 / GLSL 4.5. Dedicated `rviz/camera.rviz` adds an `Image` display on `/camera/image_raw` without altering `slam.rviz` or `nav2.rviz`.
- **Navigation2 Stack:** Uses `map_server`, `amcl`, `NavfnPlanner`, `MPPIController` (publishing `/optimal_trajectory`), `behavior_server`, `bt_navigator`, and `waypoint_follower`.
- **Perception (`robot_perception`):** Standalone YOLO11n + ByteTrack ROS 2 node using latest-frame (`depth=1`) CUDA FP16 inference via `~/.venvs/yolo_ros`, publishing `vision_msgs/msg/Detection2DArray` on `/tracked_objects` and optional annotated `/yolo/debug_image` (see [robot_perception/README.md](src/robot_perception/README.md)).

## Usage (Ubuntu / WSL Terminal)

### 1. SLAM Mapping Mode

Launch simulation, bridge (including camera when `use_camera:=true`), SLAM Toolbox (`async_slam_toolbox_node`), and RViz (`slam.rviz`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup bringup.launch.py mode:=slam
```

*(Equivalent wrapper: `ros2 launch robot_bringup slam.launch.py`)*

Drive the robot in a second Ubuntu/WSL terminal to explore the environment:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 2. Saving a Map & Pose Graph

While SLAM is still running, save the occupancy grid (`.yaml` + `.pgm`) and SLAM Toolbox serialized pose graph (`.data` + `.posegraph`):

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/robot_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/robot_ws/maps/my_map
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/$USER/robot_ws/maps/my_map'}"
```

### 3. Loading an Existing Map & Running Nav2

Launch simulation, bridge, `map_server`, `amcl`, Nav2 stack, and RViz (`nav2.rviz`). By default, `navigation` mode loads `~/robot_ws/maps/slam_test_map_v2.yaml`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup bringup.launch.py mode:=navigation
```

*(Equivalent wrapper: `ros2 launch robot_bringup navigation.launch.py`)*

For higher FPS / RTF (recommended for YOLO/perception pipelines where Gazebo 3D GUI is not needed), run Gazebo headless with RViz or completely headless:

```bash
ros2 launch robot_bringup bringup.launch.py \
  mode:=navigation \
  headless:=true \
  rviz_config:=/home/$USER/robot_ws/install/robot_bringup/share/robot_bringup/rviz/camera.rviz
```

Override map, world, RViz, camera resolution/FPS, or parameter files with launch arguments:

```bash
ros2 launch robot_bringup bringup.launch.py \
  mode:=navigation \
  world:=slam_world.sdf \
  map:=/home/$USER/robot_ws/maps/slam_test_map_v2.yaml \
  params_file:=/home/$USER/robot_ws/src/robot_bringup/config/nav2_params.yaml \
  rviz_config:=/home/$USER/robot_ws/src/robot_bringup/rviz/nav2.rviz \
  use_camera:=true \
  camera_width:=480 \
  camera_height:=360 \
  camera_fps:=30
```

To inspect all supported arguments:

```bash
ros2 launch robot_bringup bringup.launch.py --show-args
```

### 4. Viewing & Inspecting the RGB Camera

Launch Nav2 with the camera-enabled RViz config (`camera.rviz`):

```bash
ros2 launch robot_bringup bringup.launch.py \
  mode:=navigation \
  rviz_config:=/home/$USER/robot_ws/install/robot_bringup/share/robot_bringup/rviz/camera.rviz
```

Or view `/camera/image_raw` independently while SLAM or Nav2 is running:

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
ros2 topic info /camera/image_raw -v
ros2 topic echo /camera/camera_info --once
```

To disable the camera sensor and image bridge (LiDAR-only mode):

```bash
ros2 launch robot_bringup bringup.launch.py mode:=navigation use_camera:=false
```

### 5. Running YOLO11n + ByteTrack Perception

Start simulation + Nav2 in Terminal 1 (`headless:=true` recommended when running GPU perception concurrently):

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup bringup.launch.py mode:=navigation headless:=true use_rviz:=false
```

Activate the isolated Python virtual environment (`~/.venvs/yolo_ros`) and launch `robot_perception` in Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
source ~/.venvs/yolo_ros/bin/activate
ros2 launch robot_perception perception.launch.py
```

Inspect tracked detections and debug image stream:

```bash
ros2 topic echo /tracked_objects
ros2 run rqt_image_view rqt_image_view /yolo/debug_image
```

## Camera Performance & Known Limitations

- **Selected Defaults:** `480x360` RGB8 (`4:3` aspect ratio), `camera_fps:=30` (sim-time), `camera_visualize:=false`, `cast_shadows:=false` and `max_step_size:=0.002` in `slam_world.sdf`, with optional `headless:=true/false` (`false` default).
- **Measured Performance (WSL2 Ubuntu 24.04, 8 CPU cores, 7.7 GiB RAM):**
  - **Baseline (`640x480 @ 30 Hz`, shadows ON, visualize ON, `0.001 s` step, Gazebo GUI + `camera.rviz`):** `6.03 FPS` wall-clock (`30.00 Hz` sim-time), `RTF = 0.2000`, total CPU `592.1%` (of `800%`), RSS `1936 MB`.
  - **Optimized Default (`480x360 @ 30 Hz`, shadows OFF, visualize OFF, `0.002 s` step, Gazebo GUI + `camera.rviz`):** `12.05 FPS` wall-clock (`30.00 Hz` sim-time), `RTF = 0.4034`, total CPU `519.2%`, RSS `1867 MB` (2.0x speedup while keeping both Gazebo GUI and RViz open).
  - **Optimized Headless + RViz (`headless:=true` + `camera.rviz`):** `16.81 FPS` wall-clock, `RTF = 0.5598`, total CPU `453.3%`, RSS `1354 MB`.
  - **Optimized Headless + No RViz (`headless:=true use_rviz:=false`):** `19.18 FPS` wall-clock, `RTF = 0.6387`, total CPU `402.0%`, RSS `1086 MB`.
- **Known Limitations:**
  - `ros_gz_camera_bridge` adds only ~`9–14%` CPU (`~60 MB` RAM) and drops `0` frames (`GZ_WALL_FPS == ROS_WALL_FPS`, `~21–23 ms` sim-time bridge latency). Wall-clock FPS is bounded by `camera_fps × RTF`, where `gz_server` (Ogre2 sensor rendering + DART physics) and `gz_gui` (`~158–180%` CPU) + `rviz2` (`~62–100%` CPU) share the 8-core WSL2 CPU budget.
  - Because `WALL_FPS = SIM_FPS × RTF`, lowering `camera_fps` from `30` to `15–20 Hz` reduces wall-clock FPS (`4.92–7.94 FPS`) since `RTF` remains sub-1.0. Keeping `camera_fps:=30` maximizes wall-clock throughput.
  - When running heavy downstream perception (YOLO / ByteTrack), use `headless:=true` (and `use_rviz:=false` if GUI is not required) to keep `~17–19 FPS` camera throughput and free CPU/RAM for inference.

## Current Progress

- [x] ROS 2 workspace initialized
- [x] Differential-drive robot model created (with symmetric front/rear casters)
- [x] Robot description package created
- [x] Gazebo Harmonic simulation world configured (`empty_world.sdf`, `slam_world.sdf`)
- [x] Robot spawned in Gazebo with 2D GPU LiDAR and `ros_gz_bridge`
- [x] Reliable odometry and TF integration (`map -> odom -> base_link -> lidar_link`)
- [x] SLAM mapping and map serialization (`slam_test_map_v2` 200x199 @ 0.05 m/px)
- [x] Autonomous navigation with Nav2 (`AMCL`, `NavfnPlanner`, `MPPIController`, `WaypointFollower`)
- [x] Front RGB camera sensor integrated in Gazebo Harmonic, performance-tuned (`480x360 @ 30 Hz`, `headless` option), and bridged to ROS 2 (`/camera/image_raw`, `/camera/camera_info`, `base_link -> camera_link -> camera_optical_frame`)
- [x] Object detection with YOLO (`robot_perception` YOLO11n FP16 on GTX 1650 Ti CUDA)
- [x] Multi-object tracking with ByteTrack (`bytetrack.yaml` + `lap 0.5.14`, `/tracked_objects` `Detection2DArray`)
- [ ] Perception-based navigation *(planned, not yet implemented)*

## Verified Test Results

All tests below were executed in Ubuntu 24.04 (WSL2) against `slam_world.sdf` and `maps/slam_test_map_v2.yaml`:

- **Pre-Camera Navigation Baseline (`use_camera:=false` equivalent):**
  - Goal 1 `(1.00, -1.00)`: `SUCCEEDED` in `26.9 s` sim, AMCL error `0.068 m`, Gazebo error `0.058 m`, min scan `1.055 m`.
  - Goal 2 `(3.30, -2.50)`: `SUCCEEDED` in `77.5 s` sim, AMCL error `0.074 m`, Gazebo error `0.155 m`, min scan `0.635 m`.
  - 3-Waypoint sequence: `SUCCEEDED` (`missed=[]`, `166.2 s` sim, `min_scan=0.479 m`).
- **Post-Camera & Post-Optimization Nav2 Regressions (with `480x360 @ 30 Hz` camera + Gazebo GUI + `camera.rviz` active):**
  - **Goal 1 (`(1.00, -1.00)` via `/navigate_to_pose`):** `SUCCEEDED` in `22.91 s` wall / `8.86 s` sim (`avg_rtf=0.3868`), AMCL error `0.056 m`, Gazebo error `0.052 m`, AMCL–Gazebo diff `0.019 m`, min LiDAR scan `1.054 m` (no collision), live camera `11.66 FPS` (`267` frames).
  - **Goal 2 (`(3.30, -2.50)` obstacle avoidance past `obstacle_box_se`):** `SUCCEEDED` in `62.14 s` wall / `21.62 s` sim (`avg_rtf=0.3479`), AMCL error `0.038 m`, Gazebo error `0.095 m`, AMCL–Gazebo diff `0.077 m`, min LiDAR scan `0.647 m` (no collision), live camera `10.43 FPS` (`648` frames).
  - **3-Waypoint Sequence (`/follow_waypoints` -> `(3.40, 0.80, 1.57)`, `(0.20, 1.40, 3.14)`, `(-1.00, -0.50, -1.57)`):** `SUCCEEDED` (`3/3` completed, `missed=[]`) in `125.43 s` wall / `49.25 s` sim (`avg_rtf=0.3927`), AMCL–Gazebo diff `0.024 m`, min LiDAR scan `0.608 m` (no collision), live camera `11.78 FPS` (`1478` frames), stable RSS (`1834 -> 1845 MB`).
- **Camera-Disabled Regression (`mode:=navigation use_camera:=false`):** Activated all 7 Nav2 lifecycle nodes, verified `map -> odom -> base_link -> lidar_link` TF chain, `0` camera bridge nodes, `0` ROS camera topics, active `/scan` & `/odom`, and zero RViz GLSL shader errors.
- **YOLO11n + ByteTrack Perception (`robot_perception`, `imgsz=480`, `half=True`, `cuda:0`):**
  - **Live Topic Verification:** `/camera/image_raw` QoS matched (`RELIABLE`/`VOLATILE`), `/tracked_objects` (`vision_msgs/msg/Detection2DArray`) and `/yolo/debug_image` (`sensor_msgs/msg/Image`) verified via `ros2 topic info`/`hz`/`echo`.
  - **Live Gazebo ByteTrack Test (`coco_poster` + robot rotation):** `56/56` non-empty `/tracked_objects` frames with persistent IDs (`1:person` `56/56`, `2:bus` `56/56`, `3:person` `56/56`).
  - **62 s Concurrent Gazebo (`headless:=true`) + Nav2 (`Goal 1` + `Goal 2`) + Perception Benchmark:** Camera `19.34 FPS` (`RTF=0.6442`), perception output `8.27 FPS` (`513` frames, latest-frame drop preventing queue buildup), `detector_node` `88.4%` CPU / `1440 MB` RSS, GPU `33%` util / `1266/4096 MiB` VRAM (`PyTorch 74/100 MB`), Nav2 `Goal 1` (`14.93 s`, `min_scan=1.029 m`) and `Goal 2` (`36.30 s`, `min_scan=0.647 m`) passed with zero collisions.
