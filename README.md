# Target Camera

Golden working checkpoint of a compact ESP32-S3 pan/tilt smart-camera project.

This repository preserves the tested source state from **2026-08-28**: ESP32 firmware, the Windows USB bridge, ROS 2 vision and servo packages, diagnostic tools, and the PySide6 desktop application.

> This is a development checkpoint, not a finished portable release. Some paths and device names intentionally match the original Windows/WSL installation.

## Mechanical design — 2026-09-11

The [PAN–TILT mechanical package](mechanical/pan_tilt/2026-09-11/README_RU.md) contains seven individual STL files (eight printed parts), editable STEP models, the assembly, CAD sources, and geometry-check results.

**Status: trial printing and fit checks.** Measured screw and PCB stack dimensions are incorporated. The board's small components and microSD are not fully modelled, the reference servo rear housing is invalid, and physical fit, strength and slicing remain unverified. Plastic Ø2.5 mm pilot holes require M3×0.5 tapping. See the package notes before printing.

## Architecture

~~~mermaid
flowchart TD
    A["ESP32-S3 + OV3660<br/>JPEG over native USB"] --> B["Windows USB bridge<br/>COM10"]
    B -->|"TCP 5000"| C["ROS 2 camera publisher<br/>WSL"]
    C --> D["YOLO detector<br/>Target selector"]
    D --> E["HUD renderer"]
    E -->|"TCP 5001"| F["PySide6 Windows app"]
~~~

The HUD renderer sends the final rendered frame directly to the Windows application. The desktop app does not display a separate raw-camera stream.

## Repository layout

| Path | Contents |
|---|---|
| **firmware/camera_test** | PlatformIO project, ESP32 firmware and Windows USB bridge |
| **desktop/robot_desktop** | PySide6 desktop application and automatic startup manager |
| **ros2_ws/src/robot_vision** | ROS 2 camera, YOLO, target-selection and HUD nodes |
| **ros2_ws/src/servo_bridge** | ROS 2 serial bridge and pan/tilt control nodes |
| **ros2_ws/tools** | Camera receivers, viewers, benchmark and launch helpers |
| **mechanical/pan_tilt/2026-09-11** | Trial-print STL/STEP parts, assembly, sources and geometry checks |

Backup, broken and experimental copies are intentionally excluded. Build directories, logs, virtual environments and model weights are also excluded.

## Hardware represented by this checkpoint

- Freenove ESP32-S3 WROOM board
- OV3660 camera sensor
- STS3215 pan servo: ID 1
- STS3215 tilt servo: ID 2
- Servo UART: RX GPIO 41, TX GPIO 42, 1,000,000 baud
- Servo electronic centre: raw 2048
- CH343 debug/upload interface: COM8
- Native USB JPEG interface: COM10

## Firmware environments

The PlatformIO project contains two separate environments.

### usb_video

Stable native-USB video checkpoint:

| Setting | Value |
|---|---|
| Resolution | VGA, 640×480 |
| Format | JPEG |
| JPEG quality | 10 |
| External XCLK | 17.5 MHz |
| OV3660 PLL multiplier | 31 |
| Frame buffers | 3, in PSRAM |
| Capture mode | CAMERA_GRAB_LATEST |
| Integrity check | CRC32, TABLE-256 |
| Debug output | CH343 / COM8 |
| Video output | Native USB / COM10 |

### main

Camera and pan/tilt control firmware. It includes sequential centring—PAN ID 1 first, then TILT ID 2—and measured servo-position reporting.

Native USB video is **not yet integrated into main**. Build the environment required for the current test instead of assuming that both firmware paths run simultaneously.

## Original working paths

The desktop startup manager currently expects:

~~~text
C:\Users\Arsenii\Documents\PlatformIO\Projects\camera_test
C:\Users\Arsenii\robot_desktop
/home/arsenii/robot_ws
~~~

For a different installation, update the hard-coded Windows paths in:

- **desktop/robot_desktop/startup_manager.py**
- **desktop/robot_desktop/terminal_widgets.py**

## Requirements

### Windows

- Windows 11
- Python 3.13
- PySide6
- OpenCV for Python
- NumPy
- PlatformIO
- WSL 2

### WSL

- Ubuntu 24.04
- ROS 2 Jazzy
- colcon
- ROS packages used by robot_vision: rclpy, sensor_msgs, std_msgs, vision_msgs, geometry_msgs, cv_bridge
- Python environment with PyTorch, Ultralytics and OpenCV
- Cyclone DDS RMW implementation used by the working setup

The YOLO weights are not stored in Git. Place the model at:

~~~text
~/robot_ws/models/yolo26s.pt
~~~

## Build the ROS 2 packages

~~~bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/.venv/bin/activate

colcon build --symlink-install --packages-select robot_vision servo_bridge

source ~/robot_ws/install/setup.bash
export ROS_DOMAIN_ID=17
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
~~~

## Build the ESP32 firmware

From Windows PowerShell:

~~~powershell
cd C:\Users\Arsenii\Documents\PlatformIO\Projects\camera_test
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -e usb_video
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run -e usb_video -t upload
~~~

Use **-e main** instead when testing the camera plus pan/tilt firmware.

## Run the desktop system

Attach the required USB interfaces, then run:

~~~powershell
cd C:\Users\Arsenii\robot_desktop
py -u .\robot_app.py
~~~

The startup manager brings up the current vision pipeline in this order:

1. ROS 2 TCP camera publisher on port 5000
2. Windows COM10-to-TCP USB bridge
3. YOLO detector
4. Target selector
5. HUD renderer with direct TCP output on port 5001
6. Windows video client connection

## Servo bridge

The serial bridge can be started manually in WSL:

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/robot_ws/install/setup.bash

export ROS_DOMAIN_ID=17
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 run servo_bridge serial_servo_bridge --ros-args -p port:=/dev/ttyACM0
~~~

Keyboard control is provided by **keyboard_servo_control**.

## Current scope

Included:

- stable OV3660 native-USB video path
- frame CRC32 validation
- newest-frame ROS 2 pipeline
- CUDA-capable YOLO node
- target selection and target-error topics
- rendered HUD stream for Windows
- automatic desktop startup
- servo commands and measured position feedback

Still planned:

- unified camera plus pan/tilt firmware path
- automatic YOLO-to-servo tracking
- Gazebo Harmonic digital twin
- live 3D pan/tilt/camera view in the desktop application
- higher-level ChatGPT agent control

## License

The ROS 2 packages retain their included Apache-2.0 licences. No repository-wide licence has been selected yet.
