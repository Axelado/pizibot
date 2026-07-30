# Pizibot Hardware

ROS 2 Jazzy launch and configuration package for the real Pizibot robot.

## Description

This package orchestrates all hardware components of the real robot:

- **RPLidar A1** — laser scanner (`rplidar_ros`)
- **ros2_control** — controller manager with `diff_drive_controller` and `joint_state_broadcaster`
- **twist_mux** — velocity command multiplexer (navigation, joystick, keyboard, web UI, visual tracking)
- **camera** — Raspberry Pi camera via `camera_ros` (libcamera) → `/camera/image_raw`
- **pizibot_hw_interface** — hardware interface plugin (serial communication with the ESP32 for motors, IMU and battery)
- **pizibot_remote_ui** — optional web remote interface (rosbridge + web_video_server + HTTP server)

## Status

✅ Fully migrated to **ROS 2 Jazzy**.

## Usage

```bash
ros2 launch pizibot_hardware launch_real_robot.launch.py
```

The web remote interface is launched by default; the camera is disabled by default. Toggle them with the launch arguments:

```bash
# Start with the camera and without the web UI
ros2 launch pizibot_hardware launch_real_robot.launch.py enable_camera:=true enable_remote_ui:=false
```

The camera can also be launched on its own:

```bash
ros2 launch pizibot_hardware camera.launch.py
```

### Launch arguments

| Argument           | Default | Description                                                      |
|--------------------|---------|------------------------------------------------------------------|
| `enable_remote_ui` | `true`  | Launch rosbridge + web_video_server + HTTP server for the web UI |
| `enable_camera`    | `false` | Launch the camera node (`camera_ros`)                            |

### Verify hardware is up

```bash
ros2 control list_hardware_interfaces
ros2 control list_controllers
```

### Send a velocity command

```bash
ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.1}, angular: {z: 0.0}}}" --once
```

## Package Structure

```text
pizibot_hardware/
├── launch/
│   ├── launch_real_robot.launch.py   # Main real robot launch
│   ├── camera.launch.py              # Raspberry Pi camera (camera_ros)
│   └── rplidar.launch.py             # RPLidar A1 launch
├── param/
│   ├── robot_controllers.yaml        # diff_drive_controller + joint_state_broadcaster
│   ├── twist_mux.yaml                # Velocity multiplexer sources and priorities
│   └── camera.yaml                   # camera_ros node parameters
├── scripts/
│   └── esp32cam_stream_getter.py     # Legacy ESP32-CAM HTTP stream → ROS Image
└── rviz/
    └── viz_real_bot.rviz             # RViz preset for real robot
```

## Configuration

### Controller parameters (`param/robot_controllers.yaml`)

| Parameter | Value |
| --------- | ----- |
| `wheel_separation` | 0.26 m (`${wheel_separation}` from `pizibot_description`) |
| `wheel_radius` | 0.04 m (`${wheel_diameter/2}` from `pizibot_description`) |
| `update_rate` | 50 Hz |
| `cmd_vel_timeout` | 0.5 s |
| `enable_odom_tf` | false (odom → base_link TF is published by the EKF node in `pizibot_navigation`) |

### Camera parameters (`param/camera.yaml`)

`camera_ros` node parameters (libcamera). Defaults:

| Parameter | Value |
| --------- | ----- |
| `camera` | 0 (camera index) |
| `format` | `MJPEG` |
| `role` | `viewfinder` |
| `width` × `height` | 320 × 240 |
| `frame_id` | `camera_link_optical` |
| `jpeg_quality` | 50 |

### Twist mux priorities (`param/twist_mux.yaml`)

All sources publish `TwistStamped` (`use_stamped: true`).

| Source | Topic | Priority |
| ------ | ----- | -------- |
| Keyboard | `cmd_vel_key` | 22 |
| Joystick | `cmd_vel_joy` | 21 |
| Web UI | `cmd_vel_web` | 20 |
| Navigation | `cmd_vel` | 19 |
| Visual tracking | `cmd_vel_tracker` | 18 |

Output remapped to `diff_drive_controller/cmd_vel`.

### Serial port

The ESP32 serial port is configured in `pizibot_description/urdf/control.xacro`:

```xml
<param name="serial_port">/dev/ttyESP32</param>
```

Create a udev rule to get a stable device name (one per device, e.g. ESP32 and Lidar):

```udev
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", \
SYMLINK+="ttyESP32", MODE="0666"
```

The RPLidar uses `/dev/ttyLidar` (see `launch/rplidar.launch.py`). Adapt `idVendor`/`idProduct` using `lsusb`, then reload rules:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## ROS Topics

| Topic | Type | Description |
| ----- | ---- | ----------- |
| `/diff_drive_controller/cmd_vel` | `TwistStamped` | Velocity command input (twist_mux output) |
| `/diff_drive_controller/odom` | `Odometry` | Wheel odometry |
| `/joint_states` | `JointState` | Wheel joint states |
| `/scan` | `LaserScan` | RPLidar scan |
| `/camera/image_raw` | `Image` | Camera stream (`camera_ros`) |
| `/camera/camera_info` | `CameraInfo` | Camera calibration / info |
| `/imu` | `Imu` | IMU data (from ESP32 via hw_interface) |
| `/battery_state` | `BatteryState` | Battery (from ESP32 via hw_interface) |
| `/cmd_vel_web` | `TwistStamped` | Web UI joystick commands (priority 20) |

## Dependencies

- `pizibot_description` — robot URDF
- `pizibot_hw_interface` — hardware interface plugin
- `pizibot_navigation` — EKF and navigation stack
- `pizibot_remote_ui` — web remote interface (optional)
- `controller_manager`, `diff_drive_controller`, `joint_state_broadcaster` — ros2_control
- `rplidar_ros` — RPLidar driver
- `twist_mux` — velocity multiplexer
- `camera_ros` — libcamera-based camera driver

## Author

Axel NIATO <axelniato@gmail.com>

## License

Apache-2.0
</content>
</invoke>
