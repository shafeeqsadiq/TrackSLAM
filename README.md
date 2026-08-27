# 🤖 TrackSLAM: Target Recognition, Autonomous Control & Kinematic SLAM (ROS 2 & Gazebo)

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg?logo=ros)](https://docs.ros.org/)
[![Gazebo](https://img.shields.io/badge/Simulator-Gazebo%20Classic-FF6600.svg)](https://gazebosim.org/)
[![OpenCV](https://img.shields.io/badge/Vision-OpenCV%204-5C3EE8.svg?logo=opencv)](https://opencv.org/)
[![SLAM](https://img.shields.io/badge/SLAM-slam__toolbox-brightgreen.svg)](https://github.com/SteveMacenski/slam_toolbox)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)

An autonomous differential-drive mobile robot simulated in Gazebo that maps an unknown environment using **2D LiDAR Graph SLAM** (`slam_toolbox`) while visually tracking and pursuing a moving target via **OpenCV color segmentation** and a **C++ dual-loop PID controller** with **reactive obstacle avoidance**.

---

## 🏛️ System Architecture

```
+------------------------------------------------------------------------------------+
|                                 GAZEBO SIMULATOR                                   |
| - Differential Drive Robot (URDF/Xacro)                                            |
| - Sensors: 2D LiDAR (/scan) | RGB Camera (/camera/image_raw) | Encoders (/odom)    |
| - Floating Target Ball (/target/cmd_vel, /target/odom) with planar movement plugin |
+-----------------------------------------+------------------------------------------+
                                          | ROS 2 Topics
                                          v
+------------------------------------------------------------------------------------+
|                         PERCEPTION LAYER (Python / OpenCV)                         |
| - cv_bridge: Converts ROS image messages to OpenCV BGR arrays                      |
| - Pipeline: Gaussian Blur -> Dual HSV InRange Masking -> Morphological Cleanup     |
| - Extraction: Contour Moments -> Centroid (cx, cy) -> Bounding Box Area            |
| - Telemetry: Normalized pixel error (x_error, y_error), distance & bearing angle   |
| - Output Topics: /target/tracking_error, /camera/debug_image                       |
+-----------------------------------------+------------------------------------------+
                                          |
                                          v
+------------------------------------------------------------------------------------+
|                             SLAM & LOCALIZATION LAYER                              |
| - slam_toolbox (Async Online Mode): Builds real-time /map from /scan and /odom     |
| - TF Tree: map -> odom -> base_footprint -> base_link -> laser_frame, camera_link  |
+-----------------------------------------+------------------------------------------+
                                          |
                                          v
+------------------------------------------------------------------------------------+
|                        CONTROL & TRACKING LAYER (C++ Node)                         |
| - Angular PID Loop: Steers robot to keep target centered (x_error -> 0)            |
| - Linear PID Loop: Regulates forward speed to maintain ~1.15 m standoff distance   |
| - LiDAR Safety Reflex & Repulsion:                                                 |
|   * Warning Zone (<0.55 m): Smooth speed scale-down + repulsive steering           |
|   * Emergency Zone (<0.28 m): Stop & evasive turn toward open sector               |
|   * Escape Reflex (<0.22 m): Reverses (-0.12 m/s) to prevent corner trapping       |
| - Output Topic: /cmd_vel -> Differential Drive Robot Controller                    |
+------------------------------------------------------------------------------------+
```

---

## 📦 Package Summary

| Package | Language | Key Responsibility |
| :--- | :--- | :--- |
| [`target_follower_msgs`](src/target_follower_msgs) | ROS 2 IDL | Custom telemetry message (`TargetTrackingError.msg`) |
| [`target_follower_description`](src/target_follower_description) | URDF / Xacro | Robot kinematics, LiDAR, camera plugins, and floating target ball |
| [`target_follower_gazebo`](src/target_follower_gazebo) | C++ / Python / SDF | Enclosed arena world and bounded closed-loop target trajectory generator |
| [`target_follower_slam`](src/target_follower_slam) | YAML / RViz | Online 2D graph SLAM configuration (`slam_toolbox`) and dashboard |
| [`target_follower_perception`](src/target_follower_perception) | Python / OpenCV | HSV color thresholding, contour centroid tracking, and debug HUD |
| [`target_follower_control`](src/target_follower_control) | C++17 | High-frequency (50 Hz) dual-loop PID follower & LiDAR safety reflex |
| [`target_follower_bringup`](src/target_follower_bringup) | Python Launch | Master bringup launch file orchestrating all nodes in one step |

---

## 🚀 Quickstart Guide

### Prerequisites
- **Ubuntu 22.04 LTS** (Native or via **WSL2** on Windows) or **Docker**
- **ROS 2 Humble Desktop**

```bash
sudo apt update && sudo apt install -y \
    ros-humble-desktop \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-plugins \
    ros-humble-slam-toolbox \
    ros-humble-cv-bridge \
    ros-humble-xacro \
    python3-opencv \
    python3-colcon-common-extensions
```

---

### 1. Build the Workspace

```bash
cd target_follower_ws
chmod +x scripts/*.sh
./scripts/build.sh
```

---

### 2. Launch the Complete System

```bash
./scripts/run_system.sh
```

This single command starts:
1. Gazebo simulation with arena boundaries and obstacle pillars.
2. Spawning of `tracker_bot` and floating dynamic red target.
3. SLAM Toolbox mapping the environment live on `/map`.
4. OpenCV visual target tracker publishing to `/target/tracking_error`.
5. C++ dual-loop PID controller with LiDAR safety reflex on `/cmd_vel`.
6. RViz2 dashboard with pre-mapped sensor and camera debug overlays.

---

### 3. Verification & Diagnostics

In a separate terminal:
```bash
cd target_follower_ws
source install/setup.bash
./scripts/verify_topics.sh
```

*Runs an automated 10-second diagnostic check verifying active rates across all 5 operational phases.*

---

### 4. Manual Target Teleoperation (Optional)

To drive the red target ball manually using your keyboard:
```bash
cd target_follower_ws
./scripts/teleop_target.sh
```
*Controls: `i` (forward), `j` (turn left), `l` (turn right), `k` (stop).*

---

## ⚙️ Key Technical Features & Tuning

### 1. Perception Pipeline (`visual_target_tracker.py`)
- **HSV Filtering**: Dual-range segmentation for red hue wrap-around (`[0-10]` and `[170-180]`).
- **Distance Estimation**: Calibrated pinhole geometry model $d = \frac{f \cdot D_{\text{real}}}{\text{diameter}_{\text{px}}}$.
- **Normalized Errors**: Horizontal and vertical offsets normalized to $[-1.0, 1.0]$.

### 2. Dual-Loop PID Controller (`follower_controller.cpp`)
- **Angular Loop**: Minimizes horizontal pixel error ($e_{\theta} = -x_{\text{error}}$) to keep the target centered:
  $$\omega_z = K_{p,\theta} e_{\theta} + K_{i,\theta} \int e_{\theta} dt + K_{d,\theta} \frac{de_{\theta}}{dt}$$
  *(Gains: $K_p = 1.80$, $K_i = 0.02$, $K_d = 0.15$)*
- **Linear Loop**: Regulates forward speed based on target standoff distance error ($e_d = d_{\text{meas}} - d_{\text{desired}}$):
  $$v_x = K_{p,v} e_d + K_{i,v} \int e_d dt + K_{d,v} \frac{de_d}{dt}$$
  *(Gains: $K_p = 0.65$, $K_i = 0.01$, $K_d = 0.08$, Target Distance: $1.0\text{ m} - 1.25\text{ m}$)*

### 3. LiDAR Obstacle Avoidance & Reflexes
- **Chassis Self-Filter**: Ignores scan returns $<0.15\text{ m}$ to prevent false triggers from robot geometry.
- **Warning Slowdown ($<0.55\text{ m}$)**: Progressively scales down linear velocity and injects repulsive steering away from obstacles.
- **Emergency Braking ($<0.28\text{ m}$)**: Stops forward drive and commands evasive rotation toward the sector with highest clearance.
- **Reverse Escape Reflex ($<0.22\text{ m}$)**: Applies brief reverse drive ($-0.12\text{ m/s}$) to prevent corner trapping.
- **Directional Search**: In target-lost state, rotates toward the open sector rather than a fixed direction.

### 4. Virtual Fence & Target Confinement (`target_mover.py`)
- Closed-loop odometry feedback confines the moving target within a $3.0\text{ m}$ radius ($x, y \in [-3, 3]$), preventing open-loop drift outside the arena walls.

---

## 📡 ROS 2 Topic Interface

| Topic Name | Message Type | Description |
| :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/Image` | Raw camera stream from Gazebo |
| `/camera/debug_image` | `sensor_msgs/Image` | Annotated vision HUD with bounding box & telemetry |
| `/target/tracking_error` | `target_follower_msgs/TargetTrackingError` | Normalized pixel error, distance, and angle telemetry |
| `/scan` | `sensor_msgs/LaserScan` | 360° 2D LiDAR range measurements |
| `/map` | `nav_msgs/OccupancyGrid` | 2D occupancy grid map from `slam_toolbox` |
| `/odom` | `nav_msgs/Odometry` | Robot wheel odometry |
| `/cmd_vel` | `geometry_msgs/Twist` | Commanded velocity for the follower robot |
| `/target/cmd_vel` | `geometry_msgs/Twist` | Commanded velocity for the target ball |

---

## 📝 License
This project is licensed under the Apache 2.0 License.
