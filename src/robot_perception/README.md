# robot_perception

Independent ROS 2 Jazzy computer-vision package providing real-time **YOLO11n** object detection and **ByteTrack** multi-object tracking on camera streams without coupling to Nav2 or motion control.

## Package Architecture

```text
robot_perception/
├── package.xml
├── setup.py
├── setup.cfg                 # Sets #!/usr/bin/env python3 so activated venv is used
├── resource/robot_perception
├── config/
│   └── perception_params.yaml
├── launch/
│   └── perception.launch.py
├── robot_perception/
│   ├── __init__.py
│   ├── detector_node.py      # ROS 2 node, QoS depth=1 latest-frame worker, metrics & pub
│   ├── perception_engine.py  # Model resolution, CUDA/CPU FP16 inference (YOLO11n)
│   ├── tracker.py            # ByteTrack config & vision_msgs/Detection2DArray builder
│   └── visualization.py      # Annotated OpenCV debug image overlay
└── README.md
```

### Real-Time Latest-Frame Pipeline

1. `_image_callback` subscribes to `/camera/image_raw` (`RELIABLE`, `VOLATILE`, `KEEP_LAST`, `depth=1`) and overwrites a lock-protected `_pending_msg` slot immediately, counting dropped stale frames instead of queuing them.
2. A background worker thread (`yolo_bytetrack_worker`) picks up the latest frame, converts `rgb8` → `bgr8` via `cv_bridge`, and runs `YOLO11n` + `ByteTrack` (`persist=True`) under `torch.inference_mode()`.
3. Results are published on `/tracked_objects` (`vision_msgs/msg/Detection2DArray`), and optionally `/yolo/debug_image` (`sensor_msgs/msg/Image`).

## Python Virtual Environment Activation

The vision stack (`torch 2.7.1+cu126`, `torchvision 0.22.1+cu126`, `ultralytics 8.4.227`, `lap 0.5.14`) lives in an isolated `--system-site-packages` venv that preserves Ubuntu 24.04's `numpy 1.26.4` (required by `ros-jazzy-cv-bridge`) and `OpenCV 4.6.0`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
source ~/.venvs/yolo_ros/bin/activate
```

## Build

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_perception
source ~/robot_ws/install/setup.bash
```

## Launch

Run simulation/Nav2 in Terminal 1 (headless recommended when running GPU perception alongside Gazebo):

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
ros2 launch robot_bringup bringup.launch.py mode:=navigation headless:=true use_rviz:=false
```

Run perception in Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash
source ~/.venvs/yolo_ros/bin/activate
ros2 launch robot_perception perception.launch.py
```

Override parameters at launch:

```bash
ros2 launch robot_perception perception.launch.py \
  model_path:=yolo11n.pt \
  device:=cuda \
  publish_debug_image:=true \
  use_sim_time:=true
```

## Parameters (`config/perception_params.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `use_sim_time` | `true` | Synchronize node clock with `/clock` |
| `model_path` | `yolo11n.pt` | Bare filename (resolved via package `models/`, `~/.cache/yolo_weights/`, or Ultralytics `weights_dir`) or explicit file path |
| `device` | `cuda` | `cuda` (auto-falls back to `cpu` with warning if unavailable) or `cpu` |
| `imgsz` | `480` | YOLO inference input size |
| `half` | `true` | Enables FP16 (`quantize=16`) on CUDA; automatically disabled on CPU |
| `conf` | `0.35` | Detection confidence threshold |
| `iou` | `0.45` | NMS IoU threshold |
| `max_det` | `50` | Maximum detections per frame |
| `tracker` | `bytetrack.yaml` | Ultralytics tracker YAML name or path |
| `publish_debug_image` | `true` | Enable/disable `/yolo/debug_image` publishing |
| `debug_image_topic` | `/yolo/debug_image` | Annotated image topic |
| `image_topic` | `/camera/image_raw` | Input RGB camera topic |
| `detection_topic` | `/tracked_objects` | Output tracked detections topic |
| `stats_log_interval_sec` | `10.0` | Periodic performance summary interval |
| `frame_timeout_warn_sec` | `5.0` | Warn if no camera frames arrive within interval |

## ROS Topics

| Topic | Type | QoS | Direction |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `RELIABLE`, `VOLATILE`, `KEEP_LAST(1)` | Subscribed |
| `/tracked_objects` | `vision_msgs/msg/Detection2DArray` | `RELIABLE`, `VOLATILE`, `KEEP_LAST(10)` | Published |
| `/yolo/debug_image` | `sensor_msgs/msg/Image` | `RELIABLE`, `VOLATILE`, `KEEP_LAST(1)` | Published (when enabled) |

### `Detection2DArray` Mapping

- `header`: Preserves input `/camera/image_raw` `stamp` and `frame_id` (`camera_optical_frame`). Empty detections still publish a valid `Detection2DArray` with `detections: []`.
- `detections[i].id`: Persistent ByteTrack tracking ID as `string` (e.g. `"1"`, `"2"`).
- `detections[i].bbox`: `BoundingBox2D` with pixel center `(cx, cy)` and size `(width, height)`.
- `detections[i].results[0].hypothesis`: `class_id` (COCO class name string) and `score` (`confidence`).

## ByteTrack Behavior

- Uses Ultralytics `model.track(..., persist=True, tracker="bytetrack.yaml")` backed by `lap==0.5.14` (`lap.lapjv`).
- New objects typically require 2 consecutive detections before ByteTrack activates and emits a confirmed persistent ID (`"1"`, `"2"`, ...), maintaining IDs across frames as the robot moves.
- Restarting `detector_node` resets tracker state cleanly.

## Verified Benchmarks (WSL2 Ubuntu 24.04, GTX 1650 Ti 4 GB, i5-10300H)

- **Standalone YOLO11n CUDA (`half=True`):**
  - `imgsz=480`: `16.22 ms` inference (`61.7 FPS`), `19.21 ms` end-to-end (`52.1 FPS`), `42.93 MB` PyTorch peak VRAM.
- **62 s Concurrent Gazebo (`headless:=true`) + Nav2 (`Goal 1` + `Goal 2`) + `robot_perception` (`imgsz=480`):**
  - Camera input: `19.34 FPS` (`1199` frames), Gazebo `RTF = 0.6442`.
  - Perception output: `8.27 FPS` (`513` processed frames on both `/tracked_objects` and `/yolo/debug_image`), `avg_inf ≈ 95.8–100.9 ms`, `avg_pipe ≈ 118.4–134.3 ms`, `sim_lat ≈ 84–210 ms`.
  - Latest-frame drop verified cleanly (`rx=1099`, `proc=400`, `drop=698` in live stats log — zero unbounded queue lag).
  - System resources: `detector_node` `88.4%` CPU / `1440 MB` RSS; total GPU `33%` util / `1266 / 4096 MiB` VRAM (`PyTorch 74/100 MB`).
  - Nav2 regressions passed concurrently (`Goal 1` `14.93 s`, `Goal 2` `36.30 s`, zero collisions).
- **Live Gazebo COCO Poster ByteTrack Test:** `56/56` frames tracked (`ID:1 person` `56/56`, `ID:2 bus` `56/56`, `ID:3 person` `56/56`) while rotating the robot.

## Known Limitations

- `slam_world.sdf` contains geometric walls/boxes/cylinders that do not match pretrained COCO classes (`yolo11n.pt`), so `yolo11n.pt` publishes empty `detections: []` on default empty corridors unless COCO objects or custom-trained weights are present.
- Under WSL2 concurrent Gazebo Ogre2 + Nav2 + PyTorch CUDA load, `detector_node` runs at `~7.4–9.4 FPS` regardless of `imgsz` (`480`, `416`, `320` all yielded `~7.2–8.6 FPS`) due to WSL2 `/dev/dxg` and CPU scheduling contention rather than GPU compute.
- Requires `source ~/.venvs/yolo_ros/bin/activate` before `ros2 launch` so `#!/usr/bin/env python3` picks up the virtual environment.
