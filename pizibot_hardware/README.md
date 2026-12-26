# Pizibot Hardware

ROS 2 Jazzy launch and configuration package for the real Pizibot robot.

## Description

This package orchestrates all hardware components of the real robot:

- **RPLidar A1** — laser scanner on the Pi UART (`rplidar_ros`), motor driven from GPIO18
- **ros2_control** — controller manager with `diff_drive_controller` and `joint_state_broadcaster`
- **twist_mux** — velocity command multiplexer (navigation, joystick, keyboard, web UI, visual tracking)
- **camera** — Raspberry Pi camera via `camera_ros` (libcamera) → `/camera/image_raw`
- **pizibot_hw_interface** — hardware interface plugin (serial communication with the ESP32 for motors, IMU and battery)
- **pizibot_remote_ui** — optional web remote interface (rosbridge + web_video_server + HTTP server)
- **16x2 I2C LCD** — status display (battery, speed, navigation state, IP address)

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

The LCD status display is also launched by default. To disable it:

```bash
ros2 launch pizibot_hardware launch_real_robot.launch.py enable_lcd:=false
```


### Launch arguments

| Argument           | Default | Description                                                      |
|--------------------|---------|------------------------------------------------------------------|
| `enable_remote_ui` | `true`  | Launch rosbridge + web_video_server + HTTP server for the web UI |
| `enable_camera`    | `false` | Launch the camera node (`camera_ros`)                            |
| `enable_lcd`       | `true`  | Launch the I2C LCD display + status aggregator nodes             |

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

## LCD Status Display

A 16x2 character LCD wired through a PCF8574 I2C expander ("LCD I2C backpack")
shows live robot status, split across two nodes:

- **`lcd_display_node`** — low-level driver. Talks to `/dev/i2c-N` directly via
  `ioctl` (no smbus dependency) and drives the HD44780 controller in 4-bit
  mode. Knows nothing about ROS topics beyond what it's told to print.
- **`robot_status_node`** — aggregates robot state from several topics and
  republishes a formatted 2-line summary on `lcd/text` at a fixed rate. Kept
  separate from the driver so the same status text can later be reused by
  other consumers (e.g. a "virtual LCD" widget in the remote web UI via
  rosbridge) without touching the I2C code.

### Wiring convention (PCF8574 → HD44780)

| PCF8574 pin | HD44780 pin |
| ----------- | ----------- |
| P0 | RS |
| P1 | RW (unused, always write) |
| P2 | EN |
| P3 | Backlight |
| P4-P7 | D4-D7 |

Find the I2C address with:

```bash
i2cdetect -y 1   # typically 0x27 or 0x3f
```

### `lcd_display_node`

Drives the screen. Sets the backlight from the `backlight` parameter (**on** by
default) at startup and sends `clear()`
+ backlight **off** when the node stops (Ctrl+C or `ros2 lifecycle`/process
kill), so the screen doesn't stay lit with stale text after a shutdown.

Topic `lcd/text` (`std_msgs/String`) accepts two formats:

| Format | Effect |
| ------ | ------ |
| `"N:text"` (`N` = `0` or `1`) | Writes only that row, leaves the other row untouched, e.g. `"1:Battery low"` |
| `"line1\nline2"` | Rewrites both rows at once, e.g. `"Hello\nWorld"` |

Each line is padded/truncated to 16 characters so it always overwrites the
full row (no leftover characters from a previous, longer message).

Services:

| Service | Type | Effect |
| ------- | ---- | ------ |
| `lcd/clear` | `std_srvs/Empty` | Clears the screen |
| `lcd/backlight` | `std_srvs/SetBool` | Turns the backlight on/off |

Parameters (`param/lcd.yaml`):

| Parameter | Default | Description |
| --------- | ------- | ----------- |
| `i2c_bus` | `/dev/i2c-1` | I2C bus device exposing the PCF8574 |
| `i2c_address` | `0x27` | PCF8574 slave address |
| `backlight` | `true` | Backlight state at node startup |

#### Backlight off at boot

The PCF8574 powers up with its outputs high, so the backlight is lit as soon as
the Pi is powered. `scripts/lcd-backlight-off.service` turns it off during boot
(it assumes bus 1 and address `0x27`; needs `i2c-tools`). From the
`pizibot_hardware` directory:

```bash
sudo cp scripts/lcd-backlight-off.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now lcd-backlight-off.service
```

### `robot_status_node`

Subscribes to battery, odometry and Nav2 status, and republishes a 2-line
summary on `lcd/text` (format `"line1\nline2"`) on a timer:

- **Line 0** shows the current speed (`"V <linear> W <angular>"`) while the
  robot is moving (`|linear| > linear_velocity_threshold` or
  `|angular| > angular_velocity_threshold`), and falls back to the battery
  status (`"Batt <pct>% <voltage>V"`) while stationary.
- **Line 1** shows the IP address while no goal has been received, the Nav2
  status (`Accepted` / `Moving` / `Canceling`) while a goal is active, then
  alternates every 3 updates between the result (`Reached` / `Canceled` /
  `Failed`) and the IP. `IP --` means no network.

Navigation status is read from the action server's own status topic
(`<action>/_action/status`, `action_msgs/msg/GoalStatusArray`) instead of
through an `rclcpp_action` client: an action client only observes goals it
sent itself, so this lets the node see goals sent by *any* node (e.g.
`pizibot_voice`), not just ones it would send.

Parameters (`param/robot_status.yaml`):

| Parameter | Default | Description |
| --------- | ------- | ----------- |
| `battery_topic` | `/battery_state` | `sensor_msgs/BatteryState` source |
| `odom_topic` | `/diff_drive_controller/odom` | `nav_msgs/Odometry` source |
| `nav_status_topic` | `/navigate_to_pose/_action/status` | Nav2 action status source |
| `update_rate` | `1.0` (Hz) | How often to republish on `lcd/text` |
| `network_interface` | `""` | Interface whose IP is shown (empty = first active, Wi-Fi/Ethernet preferred) |
| `linear_velocity_threshold` | `0.002` (m/s) | Above this, line 0 shows speed instead of battery |
| `angular_velocity_threshold` | `0.005` (rad/s) | Above this, line 0 shows speed instead of battery |

### Manual testing

```bash
ros2 launch pizibot_hardware lcd.launch.py
ros2 topic pub --once /lcd/text std_msgs/msg/String "data: '1:Battery low'"
ros2 topic pub --once /lcd/text std_msgs/msg/String "data: 'Hello\nWorld'"
ros2 service call /lcd/clear std_srvs/srv/Empty
ros2 service call /lcd/backlight std_srvs/srv/SetBool "{data: false}"
```

## Package Structure

```text
pizibot_hardware/
├── include/pizibot_hardware/
│   └── lcd_i2c.hpp                   # PCF8574/HD44780 low-level driver (header)
├── src/
│   ├── lcd_i2c.cpp                   # PCF8574/HD44780 low-level driver (impl)
│   ├── lcd_display_node.cpp          # LCD driver node (lcd/text, lcd/clear, lcd/backlight)
│   └── robot_status_node.cpp         # Battery/speed/nav/IP aggregator → lcd/text
├── launch/
│   ├── launch_real_robot.launch.py   # Main real robot launch
│   ├── lcd.launch.py                 # lcd_display_node + robot_status_node
│   ├── camera.launch.py              # Raspberry Pi camera (camera_ros)
│   └── rplidar.launch.py             # RPLidar A1: motor node + driver
├── param/
│   ├── robot_controllers.yaml        # diff_drive_controller + joint_state_broadcaster
│   ├── twist_mux.yaml                # Velocity multiplexer sources and priorities
│   ├── lcd.yaml                      # LCD I2C bus/address
│   ├── robot_status.yaml             # Status aggregator topics/thresholds
│   └── camera.yaml                   # camera_ros node parameters
├── scripts/
│   ├── lidar_motor_node.py           # RPLidar motor control (MOTOCTL on GPIO18)
│   ├── esp32cam_stream_getter.py     # Legacy ESP32-CAM HTTP stream → ROS Image
│   └── lcd-backlight-off.service     # systemd unit: LCD backlight off at boot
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

`camera_ros` node parameters (libcamera). The top-level key of the file must match
the node name (`camera`). Defaults:

| Parameter | Value |
| --------- | ----- |
| `camera` | 0 (camera index) |
| `format` | `BGR888` |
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

### Serial ports

The ESP32 serial port is configured in `pizibot_description/urdf/control.xacro`:

```xml
<param name="serial_port">/dev/ttyESP32</param>
```

Create a udev rule to get a stable device name for the ESP32:

```udev
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", \
SYMLINK+="ttyESP32", MODE="0666"
```

Adapt `idVendor`/`idProduct` using `lsusb`, then reload rules:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### RPLidar A1 (UART wiring)

The lidar is wired straight to the Pi 5 header, without its USB adapter:

| Lidar wire | Pi header |
| ---------- | --------- |
| TX (yellow) | pin 10 (GPIO15, RXD) |
| RX (green) | pin 8 (GPIO14, TXD) |
| V5.0 (orange) | pin 2 |
| GND (white) | pin 9 |
| MOTOCTL (blue) | pin 12 (GPIO18) |
| VMOTO (red) / motor GND (black) | separate 6 V regulator, ground shared on pin 14 |

One-time setup on Ubuntu 24.04, to free UART0 (`/dev/ttyAMA0`) from the serial console:

1. Add `dtparam=uart0=on` to `/boot/firmware/config.txt`.
2. Remove `console=serial0,115200` from `/boot/firmware/cmdline.txt`.
3. Run the commands below, then reboot.

```bash
sudo systemctl mask --now serial-getty@ttyAMA0.service
sudo usermod -aG dialout,gpio $USER
sudo apt install python3-lgpio
```

`rplidar.launch.py` starts `lidar_motor_node.py`, then the driver 3 s later.
The port can be changed with the `lidar_port` argument. The motor runs while
the node is alive:

```bash
ros2 service call /lidar_motor/set_motor std_srvs/srv/SetBool "{data: false}"
ros2 param set /lidar_motor duty 70.0   # 0-100 %, software PWM at 1 kHz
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
| `/lcd/text` | `String` | LCD display content (see [LCD Status Display](#lcd-status-display)) |

## Dependencies

- `pizibot_description` — robot URDF
- `pizibot_hw_interface` — hardware interface plugin
- `pizibot_navigation` — EKF and navigation stack
- `pizibot_remote_ui` — web remote interface (optional)
- `controller_manager`, `diff_drive_controller`, `joint_state_broadcaster` — ros2_control
- `rplidar_ros` — RPLidar driver
- `python3-lgpio` — GPIO access for the lidar motor
- `twist_mux` — velocity multiplexer
- `camera_ros` — libcamera-based camera driver

## Author

Axel NIATO <axelniato@gmail.com>

## License

Apache-2.0
</content>
</invoke>
