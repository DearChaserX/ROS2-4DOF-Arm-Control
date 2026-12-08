# ROS 2 Jazzy 4-DOF Robotic Arm: Autonomous Pick-and-Place, Kinematics & ESP8266 Hardware Bridge

## Team Members

| Name | Student ID |
| :--- | :--- |
| Yassin Kareem | 9749 |
| Kerollos Ashraf | 10463 |
| Michael Nabil | 10435 |

A 4-DOF articulated robotic arm with an actuated parallel-jaw gripper built in **ROS 2 Jazzy** on **Ubuntu 24.04**, featuring URDF modeling, synchronized **Gazebo Harmonic** and **RViz2** simulation, analytical Forward & Inverse Kinematics (FK/IK), an autonomous **ROS 2 Action Server** (`/pick_and_place`), and a real-time **ESP8266MOD** `pyserial` bridge driving physical SG90 micro servos.

---

## System Architecture & Data Flow

Both the autonomous `/pick_and_place` action server (Lab 3) and the interactive Tkinter GUI / cyclic trajectory publisher (Lab 2) publish `trajectory_msgs/msg/JointTrajectory` commands to `/arm_controller/joint_trajectory`, driving Gazebo Harmonic, RViz2, and the physical servos simultaneously:

```text
           ros2 action send_goal /pick_and_place (PickAndPlace)
                                   │
                                   ▼
                 pick_and_place_server.py (State Machine 0→1→2→3)
                   ▲                                   │
                   │ /joint_states (FK feedback)       ▼
                   │               /arm_controller/joint_trajectory
                   │                      │                    │
                   │      ┌───────────────┘                    └───────────────┐
                   │      ▼                                                    ▼
                   │ trajectory_bridge.py (50 Hz)                serial_bridge.py (pyserial)
                   │      │                                                    │
                   │      ▼                                                    ▼
                   │ /model/robotic_arm/joint/<name>/cmd_pos       /dev/ttyUSB0 @ 115200 baud
                   │      │                                            ("<deg1>,<deg2>\n")
                   │  [ros_gz_bridge]                                          │
                   │      │                                                    ▼
                   │      ▼                                         ESP8266MOD (millis() smooth)
                   │ Gazebo Harmonic PID Controllers                           │
                   │      │                                                    ▼
                   │  [ros_gz_bridge]                                Physical Servos (D1, D2)
                   │      │
                   └──────┴──► /joint_states ──► robot_state_publisher ──► RViz2
```

---

## Repository Structure

```text
ros2_arm_ws/
├── firmware/
│   └── esp8266_servo_bridge/
│       └── esp8266_servo_bridge.ino     # Non-blocking millis() smooth servo controller
└── src/
    ├── arm_interfaces/
    │   ├── action/PickAndPlace.action   # Custom action definition (Goal, Result, Feedback)
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── arm_description/
    │   ├── urdf/robotic_arm.urdf        # 4-DOF arm + parallel-jaw gripper + Gazebo PID plugins
    │   ├── rviz/arm.rviz                # Saved RViz2 camera, RobotModel, and TF configuration
    │   └── launch/display.launch.py     # Standalone URDF + joint_state_publisher_gui launch
    ├── arm_gazebo/
    │   ├── worlds/arm_world.sdf         # Gazebo Harmonic world with ground plane & lighting
    │   ├── config/bridge.yaml           # ros_gz_bridge mappings (/clock, /joint_states, /0/cmd_pos)
    │   ├── scripts/trajectory_bridge.py # 50 Hz waypoint interpolator for arm & gripper joints
    │   └── launch/sim.launch.py         # Synchronized Gazebo Harmonic + RViz2 launch file
    └── arm_control/
        ├── arm_control/
        │   ├── kinematics.py            # DH homogeneous matrix FK & analytical 2-link IK solver
        │   ├── pick_and_place_server.py # Autonomous /pick_and_place action server (4-phase FSM)
        │   ├── trajectory_publisher.py  # Automated cyclic multi-pose waypoint publisher
        │   ├── slider_gui.py            # Interactive 4-joint Tkinter trajectory GUI
        │   └── serial_bridge.py         # ROS 2 to ESP8266MOD USB serial bridge
        └── launch/
            ├── lab3_pipeline.launch.py  # Master Lab 3 launch (Gazebo + RViz2 + Serial + Action Server)
            └── full_pipeline.launch.py  # Master Lab 2 launch (Gazebo + RViz2 + Serial + Slider GUI)
```

---

## Robot Kinematic & URDF Specifications (Lab 3 Dimensions)

| Joint / Link | Joint Type | Geometry & Dimensions (m) | Rotation / Motion Axis | Hardware Mapping |
| :--- | :--- | :--- | :--- | :--- |
| `base_link` | Fixed (`world`) | Box: `0.10 × 0.10 × 0.071` (`7.1 cm`) | — | Anchored at `z = 0` |
| `joint1` → `L1` | Revolute | Cylinder: `r = 0.025, h = 0.10` (`10 cm`) | Z-axis (Base Yaw) | Servo 1 (`D1` / GPIO 5) |
| `joint2` → `L2` | Revolute | Box: `0.128 × 0.035 × 0.035` (`12.8 cm`) | Y-axis (Shoulder Pitch) | Servo 2 (`D2` / GPIO 4) |
| `joint3` → `L3` | Revolute | Box: `0.07 × 0.03 × 0.03` (`7 cm`) | Y-axis (Elbow Pitch) | Simulated |
| `joint4` → `end_effector` | Revolute | Box: `0.05 × 0.034 × 0.022` (`5 cm` palm) | Y-axis (Wrist Pitch) | Simulated |
| `gripper_left_joint` | Prismatic | Box: `0.06 × 0.006 × 0.016` (`6 cm` finger) | +Y-axis (`0.0` closed, `0.02` open) | Simulated parallel jaw |
| `gripper_right_joint` | Prismatic | Box: `0.06 × 0.006 × 0.016` (`6 cm` finger) | -Y-axis (`0.0` closed, `0.02` open) | Simulated parallel jaw |

*(Total end-effector length from `joint4` to finger tips is $0.05 + 0.06 = 0.11\text{ m} = 11\text{ cm}$.)*

---

## Bonus: Denavit-Hartenberg (DH) Parameters & Analytical IK Derivation

### 1. Forward Kinematics (DH Parameters & Transformation Chain)

Let the link lengths be $d_0 = 0.071\text{ m}$ (base height), $L_1 = 0.100\text{ m}$, $L_2 = 0.128\text{ m}$, $L_3 = 0.070\text{ m}$, and $L_4 = 0.110\text{ m}$ (palm + fingers). Setting the frame origin at the shoulder pivot ($z_{\text{shoulder}} = d_0 + L_1 = 0.171\text{ m}$), the standard DH table from base yaw ($\theta_1$) to the end-effector tip ($E$) is:

| Frame $i$ | Joint Variable $\theta_i$ | Link Offset $d_i$ (m) | Link Length $a_i$ (m) | Link Twist $\alpha_i$ (rad) | Physical Meaning |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | $\theta_1$ | $d_0 + L_1 = 0.171$ | $0$ | $+\pi / 2$ | Base rotation about vertical $Z_0$ to shoulder pivot |
| **2** | $-\theta_2$ | $0$ | $L_2 = 0.128$ | $0$ | Shoulder pitch in the vertical $(r, z)$ plane |
| **3** | $-\theta_3$ | $0$ | $L_3 = 0.070$ | $0$ | Elbow pitch in the vertical $(r, z)$ plane |
| **4** | $-\theta_4$ | $0$ | $L_4 = 0.110$ | $0$ | Wrist pitch to gripper tip in the vertical $(r, z)$ plane |

Each standard DH link transform is given by:

$$T_{i-1,i} = \begin{bmatrix} \cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

Multiplying the chain from world base to the gripper tip yields the full homogeneous transformation matrix:

$$T_{\text{total}} = T_{01}(\theta_1)\,T_{12}(\theta_2)\,T_{23}(\theta_3)\,T_{34}(\theta_4)\,T_{4E}$$

Extracting the translation column $(p_x, p_y, p_z)^T$ of $T_{\text{total}}$ gives the closed-form end-effector coordinates (noting that positive right-hand rotation about URDF $+Y$ pitches downward, so elevation angle $p_k = -\theta_k$):

$$r = L_2\cos(-\theta_2) + L_3\cos(-\theta_2 - \theta_3) + L_4\cos(-\theta_2 - \theta_3 - \theta_4)$$

$$x = r\cos\theta_1, \qquad y = r\sin\theta_1$$

$$z = (d_0 + L_1) + L_2\sin(-\theta_2) + L_3\sin(-\theta_2 - \theta_3) + L_4\sin(-\theta_2 - \theta_3 - \theta_4)$$

At home configuration $\theta = [0, 0, 0, 0]$, this evaluates to $(x, y, z) = (0.308, 0.000, 0.171)\text{ m}$.

### 2. Analytical Inverse Kinematics (Geometric Decomposition)

Given a desired Cartesian target $(x, y, z)$, `kinematics.py` solves for $[\theta_1, \theta_2, \theta_3, \theta_4]$ in closed form:

1. **Base Yaw ($\theta_1$):** Project $(x, y)$ onto the horizontal plane:
   $$r = \sqrt{x^2 + y^2}, \qquad \theta_1 = \operatorname{atan2}(y, x)$$
2. **Workspace Reach Check:** Compute vertical offset $\Delta z = z - (d_0 + L_1)$. If $\sqrt{r^2 + \Delta z^2} > L_2 + L_3 + L_4$ ($0.308\text{ m}$), the target lies outside the reachable sphere and the goal aborts immediately with `success = False`.
3. **Wrist Decoupling:** For a desired end-effector approach pitch $\phi_{\text{ee}}$ relative to the horizontal plane, subtract the final link vector $L_4$ to locate the wrist joint $(r_w, \Delta z_w)$:
   $$r_w = r - L_4\cos\phi_{\text{ee}}, \qquad \Delta z_w = \Delta z - L_4\sin\phi_{\text{ee}}$$
4. **2-Link Planar Law of Cosines ($L_2, L_3$):**
   $$\cos p_3 = \frac{r_w^2 + \Delta z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
   For $|\cos p_3| \le 1$, choosing the elbow-up branch $p_3 = -\arccos(\cos p_3)$ yields:
   $$p_2 = \operatorname{atan2}(\Delta z_w, r_w) - \operatorname{atan2}\!\big(L_3\sin p_3,\; L_2 + L_3\cos p_3\big), \qquad p_4 = \phi_{\text{ee}} - (p_2 + p_3)$$
   Finally, converting back to URDF $+Y$ joint angles gives $(\theta_2, \theta_3, \theta_4) = (-p_2, -p_3, -p_4)$, validated against URDF joint limits and minimum ground clearance.

---

## Custom Action Interface & State Machine (`arm_interfaces`)

Defined in `src/arm_interfaces/action/PickAndPlace.action`:

```text
# GOAL
geometry_msgs/Pose pick_pose
geometry_msgs/Pose drop_pose
---
# RESULT
bool success
---
# FEEDBACK
int32 distance
int8 status
```

`pick_and_place_server.py` advertises `/pick_and_place` and executes four sequential phases while streaming live Euclidean distance (in millimeters, computed from `/joint_states` via FK) at `10 Hz`:

1. **`status = 0` (Moving to object):** Solves IK for `pick_pose`, commands arm + open gripper (`0.02 m`), and waits until FK distance $\le 15\text{ mm}$.
2. **`status = 1` (Gripping object):** Closes `gripper_left_joint` and `gripper_right_joint` to `0.0 m` (`distance = 0`).
3. **`status = 2` (Moving object):** Solves IK for `drop_pose`, moves while holding the gripper closed, and waits until FK distance $\le 15\text{ mm}$.
4. **`status = 3` (Dropping object):** Opens the gripper jaws to `0.02 m` (`distance = 0`), returns the arm to neutral home, and returns `Result(success=True)`.

---

## Hardware Setup & Breadboard Wiring

* **Microcontroller:** NodeMCU ESP8266MOD connected to Ubuntu via a data-capable Micro-USB cable (`/dev/ttyUSB0`).

| Board Pin | Connects To | Function |
| :--- | :--- | :--- |
| **`D1` (GPIO 5)** | Servo 1 signal wire (orange/yellow) | Base yaw (`joint1`) 50 Hz PWM signal |
| **`D2` (GPIO 4)** | Servo 2 signal wire (orange/yellow) | Shoulder pitch (`joint2`) 50 Hz PWM signal |
| **`Vin`** | Breadboard positive (`+`) rail → Servo `+V` (red) | Regulated ~4.8V–5V USB VBUS supply for unloaded SG90 servos |
| **`GND`** | Breadboard negative (`-`) rail → Servo `GND` (brown/black) | Shared common ground reference |

* **Serial Protocol:** `115200` baud (`8N1`) with `dtr = False` and `rts = False`, sending `<deg1>,<deg2>\n` where `0.0 rad` maps to `90°` (`clamp(round(degrees(rad) + 90), 0, 180)`). `esp8266_servo_bridge.ino` steps each servo $1^\circ$ every `15 ms` using non-blocking `millis()`.

---

## Prerequisites & Build Instructions

1. **Install ROS 2 Jazzy and Python dependencies:**
   ```bash
   sudo apt update && sudo apt install -y \
     python3-serial python3-tk python3-numpy \
     ros-jazzy-ros-gz ros-jazzy-xacro \
     ros-jazzy-joint-state-publisher-gui
   ```

2. **Grant USB serial port access & flash firmware:**
   ```bash
   sudo usermod -aG dialout $USER
   ```
   Open `firmware/esp8266_servo_bridge/esp8266_servo_bridge.ino` in the Arduino IDE, select **NodeMCU 1.0 (ESP-12E Module)** at `115200` baud, and upload.

3. **Build the workspace:**
   ```bash
   cd ~/ros2_arm_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

---

## Usage & Launch Modes

### 1. Lab 3 Autonomous Pick-and-Place Pipeline (Gazebo + RViz2 + Serial + Action Server)

**Terminal 1 — Launch the simulation, hardware bridge, and `/pick_and_place` server:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_arm_ws/install/setup.bash
ros2 launch arm_control lab3_pipeline.launch.py
```
*(Append `use_serial:=false` when testing without the ESP8266 connected, or `port:=/dev/ttyUSB1` for a different serial device.)*

**Terminal 2 — Send an autonomous pick-and-place action goal with live feedback:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_arm_ws/install/setup.bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
    drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" \
  --feedback
```

### 2. Lab 2 Interactive Slider GUI Pipeline
```bash
ros2 launch arm_control full_pipeline.launch.py
```

### 3. Simulation Only / Standalone URDF Check
```bash
ros2 launch arm_gazebo sim.launch.py
ros2 launch arm_description display.launch.py
```

---

## Troubleshooting

* **`[Errno 13] Permission denied: '/dev/ttyUSB0'`:** Run `newgrp dialout` in your terminal or log out and back into Ubuntu after adding your user to `dialout`.
* **Goal aborts immediately with `success: False`:** The target `(x, y, z)` exceeds the reachable workspace ($\sqrt{x^2 + y^2 + (z - 0.171)^2} > 0.308\text{ m}$) or violates a joint limit.
* **Board resets when servos move:** Keep servo horns unloaded when powering from USB `Vin`, or place a `100 µF–470 µF` electrolytic capacitor across the breadboard `+` and `-` rails.