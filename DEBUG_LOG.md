# AI Usage & Technical Debugging Log (`DEBUG_LOG.md`)

This log truthfully documents the AI tools used, actual defects found in the supplied starter files, technical issues and AI mistakes isolated during development, verification commands/tests run on **Ubuntu 24.04.4 + ROS 2 Jazzy**, and remaining limitations.

---

## 1. AI Tools Used & Workflow Summary

1. **ChatGPT**
   - Used for conceptual review of ROS 2 REP-105 frames, EKF covariance handling, Ackermann kinematic constraints, and organizing test checklists.
2. **Antigravity (AI Engineering Assistant)**
   - Used inside `~/greenswip_ws` for inspecting starter files and `sample_path.mp4`, verifying ROS 2 Jazzy plugin parameters against installed `/opt/ros/jazzy` headers/binaries, implementing Modules A, B, and C inside `solution/`, running isolated ROS domain tests (`ROS_DOMAIN_ID=42/44/45/46`), integrating the coordinator's updated `mock_nav2_server.py`, and generating reports.

---

## 2. Initial Defects Found in Supplied Starter Files

Every original file in `resources/Greenswip_autonomy_sprint/` was inspected prior to editing:

| File | Actual Defect / Gap Observed |
|---|---|
| `mock_sensors.py` | Broadcast `base_footprint -> base_link` (`z = 0.15 m`), but omitted any TF transform for `imu_link` despite publishing `/imu/data` with `frame_id = 'imu_link'`. Left `odom.pose.pose.orientation` unset (`0, 0, 0, 0` invalid zero quaternion) and `odom.twist.covariance` all `0.0` while moving in a 2.0 m circle. Left `imu.orientation_covariance` and `imu.linear_acceleration_covariance` at `0.0`. |
| `ekf_buggy.yaml` | Set `sensor_timeout: 0.01` s (5× smaller than the `0.05` s / 20 Hz sensor interval); fused `odom0` `vy` (Ackermann robot has no lateral motion and `vy` covariance was unset); fused `imu0` `linear_acceleration.x` (`0.02 m/s²` with zero covariance, conflicting with constant `0.4 m/s` motion). |
| `Vision_control_starter.py` | Capitalized filename mismatch (`Vision_control_starter.py` vs. `vision_control_starter.py` in assignment PDF); discarded horizontal offset (`_ = cx - (w // 2)`); always published empty `Twist()`; lacked deadband, damping, sharp-turn speed modulation, `/manual_override` subscriber, and 0.5 s watchdog (returned silently on `not ret`). |
| `nav2_params_snippet.yaml` | Empty `plugin:` strings for `controller_server.FollowPath` and `planner_server.GridBased`; used `robot_radius: 0.22` in `local_costmap` instead of `0.8 m × 0.6 m` rectangular footprint. |
| `nav2_commander_task.py` | Empty `main()` placeholder after imports. |
| `mock_nav2_server.py` | Completely empty (`0` bytes) in initial zip; later supplied by coordinator (`Resources_up.zip`) as a single-threaded `FollowWaypoints` YAML-loader stub lacking `NavigateThroughPoses`, lifecycle/AMCL stubs, rotated footprint, and yaw kinematics. |

---

## 3. Specific Technical Issues, Mistakes & Corrections Isolated During Testing

### Issue 1 (Module A): `sensor_timeout: 0.1` Dropped `/odometry/filtered` From 30 Hz to 20 Hz
- **What happened:** Raising `sensor_timeout` from `0.01` to `0.1` s (for 20 Hz sensors with `0.05` s period) dropped `ros2 topic hz /odometry/filtered` from `30.000 Hz` down to **`20.008 Hz`** (`min: 0.032s, max: 0.068s`).
- **How isolated:** Inspected `/opt/ros/jazzy/share/robot_localization/params/ekf.yaml` and `ros2 param list /ekf_filter_node`. In `robot_localization`, `ekf_node` only runs prediction-only publication without new sensor arrivals when `sensor_timeout` expires *unless* `predict_to_current_time: true` is set.
- **Verification:** Added `predict_to_current_time: true` to `ekf_fixed.yaml` and verified `/odometry/filtered` returned to steady **`30.003 Hz`** (`min: 0.033s, max: 0.034s`).

### Issue 2 (Module A): Sawtooth Yaw Oscillations Hidden Behind Clean Terminal Logs
- **What happened:** Baseline `ekf_node` printed no stdout/stderr warnings by default (`print_diagnostics` was unset), masking severe yaw estimation errors.
- **How isolated:** Sampled `/odometry/filtered` in `ROS_DOMAIN_ID=42` during the unmodified baseline run, observing sawtooth yaw reversals (`0.0038 → 0.0151 → 0.0113 → 0.0217 → 0.0163 → 0.0286 → 0.0213 rad`) caused by `odom.pose.pose.orientation = (0,0,0,0)` fighting `vyaw = 0.2 rad/s`.
- **Verification:** Set circular yaw quaternion (`yaw = 0.2 * t`) and twist covariances in `mock_sensors_fixed.py`; 5-second post-fix probe recorded `150` messages, `has_nan: False`, `dyaw ∈ [0.0066, 0.0068] rad/step`.

### Issue 3 (Module A): `StaticTransformBroadcaster` Latching & RViz2 Odometry Display Error
- **What happened:** Sent `[t_base, t_imu]` together in one `sendTransform([t_base, t_imu])` call with a documented zero-offset assumption (`0, 0, 0` from `base_link` to `imu_link`) so `/tf_static` retains both transforms. Later, when testing in RViz2, the Odometry display initially showed `Status: Error`.
- **How isolated:** Inspected live `ROS_DOMAIN_ID=42` via `ros2 topic info /odometry/filtered -v` (`Subscription count: 0`), `ros2 node info /rviz` (no subscription to `/odometry/filtered`), and `librviz_default_plugins.so` (`Error subscribing: Empty topic name`). Setting the Odometry display Topic to `/odometry/filtered` (Reliability `Reliable`, Durability `Volatile`) resolved it immediately.

### Issue 4 (Module B): OpenCV Qt5 Wayland Window `"Not Responding"` & `RCLError` on `SIGINT`
- **What happened:** Running `vision_control_starter.py --ros-args -p show_debug_window:=true` on Ubuntu 24.04 Wayland caused the OpenCV window to show **"Not Responding"** during playback and after completion. Furthermore, the first `spin_once` fix triggered `rclpy._rclpy_pybind11.RCLError: Failed to publish: publisher's context is invalid` on `SIGINT` shutdown.
- **How isolated:**
  1. Inspected OpenCV build (`GUI: QT5`, `Wayland`) and stdout: `QSocketNotifier: Can only be used with threads started with QThread`, caused by Qt5's `wayland` QPA plugin failing to pump Wayland compositor `ping` events inside blocking `rclpy.spin()`.
  2. Found four early `return` paths in `process_frame()` (`freeze_feed`, video end, `manual_override`, target lost) that skipped `cv2.waitKey(1)` altogether.
  3. Tested `cv2.getWindowProperty(..., WND_PROP_VISIBLE)` after window close and caught `cv2.error: NULL guiReceiver`.
- **Correction & verification:** Forced `QT_QPA_PLATFORM=xcb` before importing `cv2`, decoupled `_render_debug_overlay` from `pump_debug_window` inside a `spin_once(..., 0.01)` loop when GUI mode is active, wrapped `WND_PROP_VISIBLE` in `try/except cv2.error`, and added `_safe_publish()` checking `rclpy.ok()`. Re-verified in both headless and GUI modes (`ROS_DOMAIN_ID=46`): `0.6–1.0 ms` `/manual_override` stop, clean `False` resumption, `0.458–0.460 s` end-of-video watchdog, zero `QSocketNotifier` errors, and clean `SIGINT` exit.

### Issue 5 (Module C): Jazzy Nav2 Parameter Constraints Caught via Installed Binaries
- **How isolated:** Inspected `/opt/ros/jazzy/include/nav2_regulated_pure_pursuit_controller/parameter_handler.hpp` and `libnav2_regulated_pure_pursuit_controller.so` strings, uncovering Jazzy's runtime constraint `"Both use_rotate_to_heading and allow_reversing parameter cannot be set to true"`.
- **Verification:** Set `use_rotate_to_heading: false`, `allow_reversing: false`, `regulated_linear_scaling_min_radius: 1.2`, `SmacPlannerHybrid` (`DUBIN`, `minimum_turning_radius: 1.2`, `allow_unknown: false`), and validated `nav2_params_snippet.yaml` directly against real Jazzy `planner_server` and `controller_server` (`configure` transitions succeeded).

### Issue 6 (Module C): Coordinator `mock_nav2_server.py` Integration, One-Shot Marker Loss & Shutdown `RCLError`
- **What happened:** When Satish Kachhatiya provided the updated `mock_nav2_server.py` (`Resources_up.zip`), comparing it against our server showed it loaded `nav2_params_snippet.yaml` dynamically and published `/nav2_visual_markers` and `/simulated_nav_pose`, whereas it lacked `NavigateThroughPoses`, `BasicNavigator` lifecycle/AMCL stubs, multi-threaded cancellation, and yaw rotation. After integrating both, automated testing caught two more defects:
  1. `_publish_nav2_visual_markers` initially published only once at goal acceptance (`IndexError` in late-subscribing listeners).
  2. Multi-threaded `vis_timer` threw `The following exception was never retrieved: Failed to publish: publisher's context is invalid` on `SIGINT` shutdown.
- **Correction & verification:** Moved `/nav2_visual_markers` publishing (with `Marker.DELETE` cleanup) into the 20 Hz `_publish_state_and_visuals` timer and routed all publishers through `_safe_pub()`. Re-verified all 4 Module C tests in `ROS_DOMAIN_ID=44` (`params_file` logging, `[0.6, 0.8, 0.6, 0.8]` footprint, `/nav2_visual_markers`, `/simulated_nav_pose`, 3-waypoint execution, `/pause_nav` cancel/resume, and `FollowWaypoints`) with zero tracebacks.

---

## 4. What I Personally Checked & Learned

- Inspected baseline `mock_sensors.py` and `ekf_buggy.yaml`, launched the unmodified baseline, checked `/mock_sensor_publisher` in `ros2 node list`, measured baseline topic/TF frequencies, and observed `tf2_echo` startup behavior.
- Tested RViz2 visualization on Module A (`odom` Fixed Frame, TF, Odometry display) and tested the Module B OpenCV GUI playback fix interactively on the desktop (verifying window responsiveness, green cube tracking, video completion, and watchdog behavior).
- Learned how ROS 2 Jazzy QoS, Qt5 Wayland/XWayland event loops, `BasicNavigator` future spinning, and `MultiThreadedExecutor` cancellation interact in practice.

---

## 5. Remaining Limitations

- Module A assumes zero IMU mounting offset (`0, 0, 0`) from `base_link` and excludes zero-covariance mock IMU channels.
- Module B runs open-loop on pre-recorded `sample_path.mp4` rather than a closed-loop simulator camera.
- Module C uses `mock_nav2_server.py` for kinematic waypoint execution and RViz2 visualization rather than a live map server or occupancy-grid collision checker (`nav2_params_snippet.yaml` was independently validated against real Jazzy `planner_server` and `controller_server`).
- Live `/manual_override` True/False toggling during desktop video playback (already verified in isolated domain `ROS_DOMAIN_ID=46`) and interactive Module C RViz2 screen recording remain for the final 2–3 minute video capture.
