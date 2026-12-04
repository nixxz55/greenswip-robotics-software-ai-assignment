# Greenswip Robotics – ROS 2 Autonomy Sprint Assignment

Complete implementation, verification, and documentation for **Modules A, B, and C** of the Greenswip Robotics Software & AI Intern assignment on **Ubuntu 24.04.4 LTS** and **ROS 2 Jazzy**.

### Project Overview & Assignment Objectives
This repository implements and validates a three-module ROS 2 autonomy pipeline for an **Ackermann-steered** mobile robot (`0.8 m × 0.6 m`, `1.2 m` minimum turning radius):
- **Module A – Robot Localization:** Resolve TF frame hierarchy errors, invalid odometry quaternions, covariance mismatches, and EKF timeout/rate issues so `robot_localization` publishes smooth `/odometry/filtered`.
- **Module B – Perception-to-Control:** Track the moving green cube in `sample_path.mp4` with velocity clamping, center deadband, PD + EMA damping, sharp-turn speed scaling, `/manual_override`, and a `0.45 s` safety watchdog.
- **Module C – Waypoint Navigation:** Configure Nav2 (`RegulatedPurePursuitController`, `SmacPlannerHybrid`, exact rectangular footprint), execute a 3-waypoint `BasicNavigator` mission with `/pause_nav` interrupt cancellation, and verify visually via a lightweight mock Nav2 server and RViz2.

---

## Table of Contents
1. [Environment & Dependencies](#1-environment--dependencies)
2. [Repository Structure](#2-repository-structure)
3. [Module Summaries & Key Fixes](#3-module-summaries--key-fixes)
4. [Exact Commands to Run & Verify](#4-exact-commands-to-run--verify)
5. [Safety Features Implemented](#5-safety-features-implemented)
6. [2–3 Minute Screen Recording Sequence & Narration Guide](#6-23-minute-screen-recording-sequence--narration-guide)
7. [Known Limitations & Engineering Assumptions](#7-known-limitations--engineering-assumptions)

---

## 1. Environment & Dependencies

- **OS:** Ubuntu 24.04.4 LTS
- **ROS 2 Distribution:** ROS 2 Jazzy (`/opt/ros/jazzy`)
- **Python:** Python 3.12.3
- **Required ROS 2 Packages (`apt`):**
  - `ros-jazzy-robot-localization` (3.8.4)
  - `ros-jazzy-navigation2` / `ros-jazzy-nav2-bringup` (1.3.14)
  - `ros-jazzy-nav2-simple-commander`
  - `ros-jazzy-nav2-regulated-pure-pursuit-controller`
  - `ros-jazzy-nav2-smac-planner`
  - `ros-jazzy-tf2-ros`, `ros-jazzy-tf2-tools`
  - `ros-jazzy-rviz2`
- **Python Libraries:**
  - `opencv-python` / system `cv2` (4.6.0)
  - `numpy` (1.26.4)
  - `pyyaml`

Install missing ROS 2 dependencies if needed:
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-robot-localization \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-tools \
  ros-jazzy-rviz2
```

---

## 2. Repository Structure

Original unmodified starter files are preserved locally under `resources/` (excluded from Git via `.gitignore`). Tracked submission files live under the root docs and `solution/`:

```text
greenswip_ws/
├── README.md
├── DEBUG_LOG.md
├── Greenswip_Robotics_ROS2_Report.pdf
├── .gitignore
└── solution/
    ├── module_a/
    │   ├── ekf_fixed.yaml
    │   ├── frames_module_a.gv
    │   ├── frames_module_a.pdf
    │   ├── launch_module_a.py
    │   ├── mock_sensors_fixed.py
    │   └── MODULE_A_REPORT.md
    ├── module_b/
    │   ├── MODULE_B_REPORT.md
    │   ├── sample_path.mp4
    │   └── vision_control_starter.py
    └── module_c/
        ├── mock_nav2_server.py
        ├── MODULE_C_REPORT.md
        ├── module_c.rviz
        ├── nav2_commander_task.py
        └── nav2_params_snippet.yaml
```

---

## 3. Module Summaries & Key Fixes

### Module A – Localization, TF Tree & Sensor Fusion (`solution/module_a/`)
- **Problems diagnosed in baseline (`mock_sensors.py` + `ekf_buggy.yaml`):**
  1. Missing TF transform for `imu_link` (published in `/imu/data`, absent from TF tree).
  2. Invalid zero quaternion `(0, 0, 0, 0)` on `/wheel/odom` pose while moving in a 2.0 m circle, causing sawtooth yaw reversals (`0.0286 → 0.0213 rad`) and y-position jumps in `/odometry/filtered`.
  3. Unset `/wheel/odom` twist covariances (`0.0`) and invalid fusion of `odom0` `vy` (Ackermann non-holonomic constraint) and `imu0` `linear_acceleration.x` (`0.02 m/s²` with zero covariance).
  4. `sensor_timeout: 0.01 s` smaller than the `0.05 s` (`20 Hz`) sensor interval.
- **Fixes implemented:**
  - `mock_sensors_fixed.py`: Added static TF `base_link -> imu_link` (`0, 0, 0` zero-offset assumption) alongside `base_footprint -> base_link` (`z = 0.15 m`) in one `sendTransform([t_base, t_imu])` call; computed consistent circular yaw quaternion (`yaw = 0.2 * t`); added valid twist covariances (`[0] = 0.02`, `[35] = 0.01`).
  - `ekf_fixed.yaml`: Increased `sensor_timeout` to `0.1 s`, enabled `predict_to_current_time: true` (preserving `30.00 Hz` `/odometry/filtered` output between `20 Hz` sensor updates), set `transform_timeout: 0.1`, disabled `odom0` `vy` and `imu0` `ax`, and fused `odom0` (`x, y, yaw, vx, vyaw`) + `imu0` (`vyaw`).
  - Detailed results: [MODULE_A_REPORT.md](solution/module_a/MODULE_A_REPORT.md).

### Module B – Perception-to-Control (`solution/module_b/`)
- **Video inspection (`sample_path.mp4`):** Verified across all `450` frames (`640×480`, `30 FPS`, `15.0 s`). Scene contains a stationary blue sphere, stationary orange cylinder, and a **moving green cube** (tracked cleanly by HSV `[35, 60, 60]`–`[85, 255, 255]`).
- **Controller, safety & GUI fix in `vision_control_starter.py`:**
  - Strict velocity bounds: `linear.x ∈ [0.0, 0.5] m/s`, `angular.z ∈ [-0.8, +0.8] rad/s`.
  - Smooth center deadband (`deadband_px = 20.0 px`) preventing center steering jitter.
  - PD-style steering (`kp_angular = 1.0`, `kd_angular = 0.05`) with EMA low-pass damping (`smoothing_alpha = 0.35`).
  - Sharp-turn forward slowdown (`turn_speed_reduction = 0.75`), scaling speed from `0.500 m/s` straight down to `0.125 m/s` at max turn rate.
  - `/manual_override` (`std_msgs/Bool`): immediate `0.0` stop on `True` (`≤ 1 ms` observed), suppresses autonomous commands while `True`, resumes smoothly on `False`.
  - `0.5 s` safety watchdog (`watchdog_timeout = 0.45 s` checked at `50 Hz`): halts robot within `0.5 s` on video completion or stalled frames and keeps velocities at `0.0`.
  - Responsive GUI (`show_debug_window:=true`): uses `QT_QPA_PLATFORM=xcb` on Wayland desktops and decouples `pump_debug_window()` into a `spin_once` loop with clean `SIGINT` shutdown (`_safe_publish`).
  - Detailed results: [MODULE_B_REPORT.md](solution/module_b/MODULE_B_REPORT.md).

### Module C – Nav2 Configuration & Simple Commander (`solution/module_c/`)
- **Vehicle specs:** `0.8 m` length × `0.6 m` width, `1.2 m` minimum turning radius, Ackermann steering.
- **Files implemented:**
  - `nav2_params_snippet.yaml`: Configured `RegulatedPurePursuitController` (`use_rotate_to_heading: false`, `allow_reversing: false`, `regulated_linear_scaling_min_radius: 1.2`), `SmacPlannerHybrid` (`motion_model_for_search: "DUBIN"`, `minimum_turning_radius: 1.2`, `allow_unknown: false`), and exact rectangular `footprint: "[ [0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3] ]"` on both `local_costmap` (`5×5 m`) and `global_costmap` (`track_unknown_space: true`). Validated directly against ROS 2 Jazzy `planner_server` and `controller_server` `configure` lifecycle transitions.
  - `mock_nav2_server.py`: Integrates the coordinator's `params_file` YAML loading (`Active Planner`, `Active Controller`, `Active Footprint` parsing via `ast.literal_eval`), `/nav2_visual_markers`, `/simulated_nav_pose`, and `FollowWaypoints` with `NavigateThroughPoses`, `NavigateToPose`, lifecycle/AMCL stubs, `MultiThreadedExecutor`, Ackermann kinematics (`|ω| ≤ v / 1.2`), TF, rotated `0.8 m × 0.6 m` footprint polygon, `/plan`, `/odom`, `/cmd_vel`, and `/waypoint_markers`.
  - `nav2_commander_task.py`: Uses `BasicNavigator` to run a 3-waypoint mission in `map` frame (`(2.5, 0.5)`, `(5.0, 2.2)`, `(6.5, 5.0)`), monitors `/pause_nav` (`std_msgs/Bool`) directly on `BasicNavigator`, immediately calls `cancelTask()` with a warning when `True`, holds zero commands while paused, and safely resumes only remaining waypoints when `False` (never silently reporting success after cancellation).
  - Detailed results: [MODULE_C_REPORT.md](solution/module_c/MODULE_C_REPORT.md).

---

## 4. Exact Commands to Run & Verify

> **Important:** Stop older module processes (`Ctrl+C`) before starting a new test, or use separate isolated `ROS_DOMAIN_ID` values (`42` for Module A, `43` for Module B, `44` for Module C) so nodes never collide.

### Module A – Localization & EKF (`ROS_DOMAIN_ID=42`)
**Terminal 1 (Launch fixed sensor publisher + EKF):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch ~/greenswip_ws/solution/module_a/launch_module_a.py
```
**Terminal 2 (Verify topics, rates, and TF tree):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 node list
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_echo odom imu_link
```
**Terminal 3 (RViz2):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
rviz2
```
In RViz2: set **Fixed Frame** to `odom`, add **TF**, add **Odometry** and set its **Topic** to `/odometry/filtered` (Reliability `Reliable`, Durability `Volatile`).

---

### Module B – Perception-to-Control (`ROS_DOMAIN_ID=43`)
**Terminal 1 (Run vision controller with live video window):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
python3 ~/greenswip_ws/solution/module_b/vision_control_starter.py --ros-args -p show_debug_window:=true
```
**Terminal 2 (Monitor `/cmd_vel`):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
ros2 topic echo /cmd_vel
```
**Terminal 3 (Test `/manual_override` True and False while video is playing):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```
Let the 15 s video play through to the end to observe the `0.45 s` safety watchdog trigger automatically.

---

### Module C – Nav2 Configuration & Simple Commander (`ROS_DOMAIN_ID=44`)
**Terminal 1 (Start mock Nav2 server):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=44
python3 ~/greenswip_ws/solution/module_c/mock_nav2_server.py
```
**Terminal 2 (Open RViz2 with Module C layout):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=44
rviz2 -d ~/greenswip_ws/solution/module_c/module_c.rviz
```
**Terminal 3 (Run 3-waypoint commander):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=44
python3 ~/greenswip_ws/solution/module_c/nav2_commander_task.py
```
**Terminal 4 (Trigger `/pause_nav` cancellation mid-run & optional safe resume):**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=44
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
# Optional safe resume of remaining waypoints:
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: false}"
```

---

## 5. Safety Features

| Module | Safety Mechanism | Verified Behavior |
|---|---|---|
| **A** | Valid covariances & `sensor_timeout` | Excludes uncalibrated IMU `ax` and orientation; `0.1 s` timeout + `predict_to_current_time` holds `30 Hz` smoothly |
| **B** | Velocity clamping | Strictly enforces `linear.x ∈ [0.0, 0.5] m/s`, `angular.z ∈ [-0.8, 0.8] rad/s` |
| **B** | Center deadband + damping | `±20 px` deadband eliminates center jitter; PD + EMA smoothing + up to 75% turn slowdown |
| **B** | `/manual_override` | Publishes `(0.0, 0.0)` immediately (`0.6–1.0 ms` latency) on `True`; resumes on `False` |
| **B** | `0.5 s` Watchdog | Stops robot in `0.458–0.460 s` (video end) and `0.469 s` (frame stall) and stays at `0.0` |
| **C** | Kinematic & costmap bounds | Exact `0.8 m × 0.6 m` rectangular footprint, `R_min = 1.2 m`, `allow_unknown: false` |
| **C** | `/pause_nav` interrupt | Immediately calls `cancelTask()` with warning log, sends zero goals while `True`, never silently claims success |

---

## 6. 2–3 Minute Screen Recording Sequence & Narration Guide

Keep your microphone active, record continuously without edits, and close old module windows between steps (or use domains `42`/`43`/`44`):

1. **Module A (~45 s):**
   - Launch `launch_module_a.py` in Terminal 1; point out zero terminal warnings and `ros2 topic hz /odometry/filtered` (`~30 Hz`).
   - Show RViz2 (`Fixed Frame: odom`) with smooth `/odometry/filtered` arrows and TF frames (`odom -> base_footprint -> base_link -> imu_link`).
   - *Narration point:* *"In Module A, I fixed the missing `imu_link` TF transform, corrected the unset wheel odometry quaternion, excluded uncalibrated IMU acceleration, and paired `sensor_timeout: 0.1` with `predict_to_current_time: true` so `/odometry/filtered` runs smoothly at 30 Hz without yaw jumps."*
2. **Module B (~50 s):**
   - Run `vision_control_starter.py --ros-args -p show_debug_window:=true` alongside `ros2 topic echo /cmd_vel`.
   - Point out the green cube tracking, zero steering inside the center deadband (`±20 px`), and speed slowdown during sharp turns.
   - Publish `/manual_override True` → show immediate `0.0` stop, then `/manual_override False` → show tracking resuming, then let the 15 s video finish to show the `0.45 s` watchdog stop.
   - *Narration point:* *"In Module B, I inspect HSV green contours for the moving cube, apply a 20-pixel deadband and PD+EMA damping with sharp-turn speed scaling, enforce immediate zero-Twist on `/manual_override`, and run an independent 50 Hz watchdog timer that stops the robot within 0.45 s when frames stop."*
3. **Module C (~50 s):**
   - Start `mock_nav2_server.py` (show `Active Planner`, `Active Controller`, and `Active Footprint` logged from `nav2_params_snippet.yaml`) and open `rviz2 -d .../module_c.rviz`.
   - Start `nav2_commander_task.py` and show the 0.8 m × 0.6 m rectangular footprint moving along `WP1 → WP2 → WP3`.
   - Publish `/pause_nav True` live in terminal → show immediate cancellation warning and the robot stopping in RViz2.
   - *Narration point:* *"In Module C, I configured Regulated Pure Pursuit and Smac Hybrid-A* with `1.2 m` minimum turning radius, `allow_unknown: false`, and an exact `0.8 × 0.6 m` rectangular footprint. My `BasicNavigator` script executes three map waypoints and immediately cancels via `/pause_nav` without falsely reporting success."*

---

## 7. Known Limitations & Engineering Assumptions

1. **Module A (`imu_link` zero-offset assumption):** Physical IMU mounting offsets are not given in the brief, so `imu_link` is placed at `(0, 0, 0)` relative to `base_link`. Mock IMU orientation and linear acceleration retain zero covariances and are excluded from fusion.
2. **Module B (Open-loop video tracking):** `sample_path.mp4` is pre-recorded; `/cmd_vel` responds to target motion in the video rather than moving a simulated camera.
3. **Module C (Mock Nav2 server vs. full Nav2 stack):** `mock_nav2_server.py` simulates `BasicNavigator` actions, Ackermann kinematics (`R_min = 1.2 m`), TF, and RViz2 displays without running a static map server or obstacle collision grid. `nav2_params_snippet.yaml` was separately validated against real ROS 2 Jazzy `planner_server` and `controller_server` `configure` transitions.
