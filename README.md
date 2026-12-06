# ROS 2 Jazzy 4-DOF Robotic Arm Simulation & ESP8266 Hardware Bridge

## Team Members

| Name | Student ID |
| :--- | :--- |
| Yassin Kareem | 9749 |
| Kerollos Ashraf | 10463 |
| Michael Nabil | 10435 |

A 4-DOF articulated robotic arm built in **ROS 2 Jazzy** on **Ubuntu 24.04**, featuring URDF modeling, synchronized **Gazebo Harmonic** and **RViz2** simulation, an interactive Tkinter trajectory GUI, and a real-time **ESP8266MOD** `pyserial` bridge driving physical SG90 micro servos.

---

## System Architecture & Data Flow

A single `trajectory_msgs/msg/JointTrajectory` command published to `/arm_controller/joint_trajectory` drives both the physics simulation and the physical servos simultaneously:

```text
/arm_controller/joint_trajectory (JointTrajectory)
       │
       ├──────────────────────────────────────────────────────────┐
       ▼                                                          ▼
trajectory_bridge.py (50 Hz interpolator)                serial_bridge.py (pyserial)
       │                                                          │
       ▼                                                          ▼
/model/robotic_arm/joint/<name>/cmd_pos                 /dev/ttyUSB0 @ 115200 baud
       │                                                  ("<deg1>,<deg2>\n")
  [ros_gz_bridge]                                                 │
       │                                                          ▼
       ▼                                                 ESP8266MOD (millis() smooth)
Gazebo Harmonic PID Joint Controllers                             │
       │                                                          ▼
  [ros_gz_bridge]                                        Physical Servos (D1, D2)
       │
       ▼
/joint_states ──► robot_state_publisher ──► RViz2
```

---

## Repository Structure

```text
ros2_arm_ws/
├── firmware/
│   └── esp8266_servo_bridge/
│       └── esp8266_servo_bridge.ino   # Non-blocking millis() smooth servo controller
└── src/
    ├── arm_description/
    │   ├── urdf/robotic_arm.urdf      # 4-DOF kinematic model + Gazebo Harmonic plugins
    │   ├── rviz/arm.rviz              # Saved RViz2 camera, RobotModel, and TF configuration
    │   └── launch/display.launch.py   # Standalone URDF + joint_state_publisher_gui launch
    ├── arm_gazebo/
    │   ├── worlds/arm_world.sdf       # Gazebo Harmonic world with ground plane & lighting
    │   ├── config/bridge.yaml         # ros_gz_bridge topic mappings (/clock, /joint_states, cmd_pos)
    │   ├── scripts/trajectory_bridge.py # 50 Hz waypoint interpolator for Gazebo controllers
    │   └── launch/sim.launch.py       # Synchronized Gazebo + RViz2 launch file
    └── arm_control/
        ├── arm_control/
        │   ├── trajectory_publisher.py # Automated cyclic multi-pose waypoint publisher
        │   ├── slider_gui.py          # Interactive 4-joint Tkinter trajectory GUI
        │   └── serial_bridge.py       # ROS 2 to ESP8266MOD USB serial bridge
        └── launch/
            └── full_pipeline.launch.py # Master launch (Gazebo + RViz2 + Serial Bridge + GUI)
```

---

## Robot Kinematic & URDF Specifications

| Joint / Link | Joint Type | Geometry & Dimensions (m) | Rotation Axis | Hardware Mapping |
| :--- | :--- | :--- | :--- | :--- |
| `base_link` | Fixed (`world`) | Box: `0.10 × 0.10 × 0.08` | — | Anchored at `z = 0` |
| `joint1` → `L1` | Revolute | Cylinder: `r = 0.025, h = 0.12` | Z-axis (Base Yaw) | Servo 1 (`D1` / GPIO 5) |
| `joint2` → `L2` | Revolute | Box: `0.15 × 0.035 × 0.035` | Y-axis (Shoulder Pitch) | Servo 2 (`D2` / GPIO 4) |
| `joint3` → `L3` | Revolute | Box: `0.09 × 0.03 × 0.03` | Y-axis (Elbow Pitch) | Simulated only |
| `joint4` → `end_effector` | Revolute | Box: `0.06 × 0.015 × 0.015` | Y-axis (Wrist Pitch) | Simulated only |

---

## Hardware Setup & Breadboard Wiring

* **Microcontroller:** NodeMCU ESP8266MOD connected to Ubuntu via a data-capable Micro-USB cable (`/dev/ttyUSB0`).

| Board Pin | Connects To | Function |
| :--- | :--- | :--- |
| **`D1` (GPIO 5)** | Servo 1 signal wire (orange/yellow) | Base yaw (`joint1`) 50 Hz PWM signal |
| **`D2` (GPIO 4)** | Servo 2 signal wire (orange/yellow) | Shoulder pitch (`joint2`) 50 Hz PWM signal |
| **`Vin`** | Breadboard positive (`+`) rail → Servo `+V` (red) | Regulated ~4.8V–5V USB VBUS supply for unloaded SG90 servos |
| **`GND`** | Breadboard negative (`-`) rail → Servo `GND` (brown/black) | Shared common ground reference |

* **Circuit Notes:**
  * Powering the servos from `Vin` is intended for **unloaded SG90 bench testing** within the ~500 mA USB current limit—avoid stalling the servo horns by hand while energized.
  * Ensure both servos' `+` and `-` jumpers are inserted on the same continuous half of the breadboard power rails as the `Vin` and `GND` wires (above the center rail split).

---

## Serial Protocol & Firmware Behavior

* **Port & Baud Rate:** `/dev/ttyUSB0` at `115200` baud (`8N1`). `serial_bridge.py` explicitly sets `dtr = False` and `rts = False` prior to opening the port so Linux does not hold the NodeMCU auto-reset circuit active.
* **Packet Format:** Newline-terminated ASCII string `<deg1>,<deg2>\n` (for example, `90,120\n`).
* **Angle Mapping:** Neutral `0.0 rad` maps to `90°` center (`deg = round(degrees(rad) + 90)`), clamped to `[0, 180]`.
* **Non-Blocking Motion:** `esp8266_servo_bridge.ino` steps each servo by `1°` every `15 ms` using `millis()`, keeping serial parsing non-blocking while smoothing mechanical acceleration and limiting current spikes.

---

## Prerequisites & Installation

1. **Install ROS 2 Jazzy and Python dependencies:**

   ```bash
   sudo apt update && sudo apt install -y \
     python3-serial python3-tk \
     ros-jazzy-ros-gz ros-jazzy-xacro \
     ros-jazzy-joint-state-publisher-gui \
     ros-jazzy-rqt-joint-trajectory-controller
   ```

2. **Grant USB serial port access:**

   ```bash
   sudo usermod -aG dialout $USER
   ```

   *(Log out and back into Ubuntu once—or run `newgrp dialout` in your active terminal—for group membership to take effect.)*

3. **Flash the ESP8266MOD firmware:**
   Open `firmware/esp8266_servo_bridge/esp8266_servo_bridge.ino` in the Arduino IDE, select **NodeMCU 1.0 (ESP-12E Module)** at `115200` baud, and upload.

---

## Build Instructions

```bash
cd ~/ros2_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Usage & Launch Modes

### 1. Full Pipeline (Gazebo + RViz2 + Slider GUI + Physical Servos)

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_arm_ws/install/setup.bash
ros2 launch arm_control full_pipeline.launch.py
```

*(To use a different serial device path, append `port:=/dev/ttyUSB1`.)*

### 2. Simulation Only (Gazebo + RViz2)

```bash
ros2 launch arm_gazebo sim.launch.py
```

### 3. URDF Model Check Only (RViz2 + Joint Sliders)

```bash
ros2 launch arm_description display.launch.py
```

### 4. Automated Cyclic Trajectory Demo (Second Terminal)

While `full_pipeline.launch.py` or `sim.launch.py` is running, open a second terminal to cycle through predefined waypoints every 4 seconds:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_arm_ws/install/setup.bash
ros2 run arm_control trajectory_publisher
```

### 5. Single-Command CLI Trajectory Test

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint1', 'joint2', 'joint3', 'joint4'],
  points: [
    {positions: [1.0, 0.5, -0.6, 0.4], time_from_start: {sec: 2, nanosec: 0}}
  ]
}"
```

---

## Troubleshooting

* **`[Errno 13] Permission denied: '/dev/ttyUSB0'`:** Run `newgrp dialout` in your terminal or log out and back into Ubuntu after adding your user to the `dialout` group.
* **ESP8266 does not respond after connecting:** Verify `dtr = False` and `rts = False` are set before `ser.open()` in `serial_bridge.py`, or press the physical **RST** button on the board once.
* **Board resets when both servos move simultaneously:** Ensure servo horns are unloaded when powered from `Vin`, or place a `100 µF–470 µF` electrolytic capacitor across the breadboard `+` and `-` rails to absorb startup current spikes.