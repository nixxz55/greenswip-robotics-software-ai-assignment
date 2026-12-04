# Module B Report – Perception-to-Control with Damping & Hardware Safety

## 1. Video Inspection (`sample_path.mp4`)

Inspected across all **450 frames** using OpenCV (`640 × 480`, `30.0 FPS`, `15.00 s` duration):

- **Scene contents:** Gazebo-style simulation scene containing three distinct objects on a grey gridded ground plane:
  1. Stationary **blue sphere** on the left.
  2. Stationary **orange cylinder** on the right.
  3. **Moving bright green cube** (**actual target object**).
- **HSV verification:** Across all 450 frames, pixels inside the starter HSV range `[35, 60, 60]` to `[85, 255, 255]` cleanly isolate only the green cube (`H ∈ [35, 85]`, `S ≥ 60`, `V ≥ 91`, contour area `1,899–9,050 px²`), with zero false detections from the blue sphere, orange cylinder, grey floor, or sky.
- **Target movement trajectory (`cx` vs. image center `320.0 px`):**
  - `t = 0.0 – 4.0 s`: Cube starts on the left (`cx ≈ 140.4 px`, `err = -179.6 px`) and pans smoothly toward center.
  - `t = 4.0 – 7.5 s`: Cube remains centered (`cx ∈ [318.4, 321.8] px`, `|err| ≤ 2 px`).
  - `t = 7.5 – 10.5 s`: Cube swings sharply right (`cx` reaches `602.8 px`, `err = +282.8 px`).
  - `t = 10.5 – 12.5 s`: Cube swings sharply across center to the left (`cx` reaches `122.2 px`, `err = -197.8 px`).
  - `t = 12.5 – 15.0 s`: Cube returns smoothly to center (`cx = 320.0 px`, `err = 0.0 px`) before stream termination.

---

## 2. Detection Method, Control Architecture & GUI Responsiveness Fix

Solution files in `~/greenswip_ws/solution/module_b/` (originals preserved untouched):
- `vision_control_starter.py`
- `sample_path.mp4` (copied unchanged from resources)

### Target Detection (`detect_target_centroid`)
1. Convert BGR frame to HSV (`cv2.COLOR_BGR2HSV`).
2. Threshold green target (`[35, 60, 60]` to `[85, 255, 255]`) and apply a `3×3` morphological opening to reject single-pixel noise.
3. Extract external contours (`cv2.findContours`), select the largest contour, and require `area >= min_contour_area` (`500.0 px²`).
4. Compute centroid `(cx, cy)` from contour moments (`m10/m00`, `m01/m00`). If no target is found, reset controller state and publish zero `Twist`.

### Smooth Steering, Deadband, Damping & Speed Modulation (`compute_control`)
- **Velocity limits:** Strictly clamped via `np.clip` to `linear.x ∈ [0.0, 0.5] m/s` and `angular.z ∈ [-0.8, +0.8] rad/s`.
- **Center deadband (`deadband_px = 20.0 px`):**
  - Inside `|cx - w/2| <= 20 px`, normalized error `norm_error = 0.0` so small pixel jitter near center produces zero steering oscillation.
  - Outside the deadband, error scales smoothly from `0.0` at the deadband edge to `±1.0` at image edges (`usable_span = half_w - deadband_px`), avoiding step discontinuities.
- **PD-style steering + EMA damping:**
  - `raw_angular = -(kp_angular * norm_error + kd_angular * d_error)` with `kp_angular = 1.0`, `kd_angular = 0.05` (negative sign maps target-right `cx > w/2` to right turn `angular.z < 0` per ROS REP-103).
  - Exponential moving average (`smoothing_alpha = 0.35`) damps rapid steering transitions, snapping cleanly to `0.0` inside the deadband once decayed below `1e-3`.
- **Sharp-turn forward speed reduction:**
  - `turn_ratio = |smoothed_angular| / max_angular_vel`
  - `speed_scale = max(1.0 - turn_speed_reduction * turn_ratio, 0.15)` with `turn_speed_reduction = 0.75`.
  - Straight driving runs at `0.500 m/s`; maximum-rate turns (`|angular.z| = 0.8 rad/s`) automatically reduce forward speed down to `0.125 m/s` (also EMA-smoothed).

### Responsive OpenCV GUI (`show_debug_window:=true`) & Safe Shutdown
- Sets `QT_QPA_PLATFORM=xcb` before importing `cv2` when `DISPLAY` is set, preventing Qt5 Wayland `QSocketNotifier` stalls on Ubuntu 24.04 desktops.
- Decouples overlay rendering (`_render_debug_overlay`) from window pumping (`pump_debug_window`) using a `rclpy.spin_once(node, timeout_sec=0.01)` loop in `main()` when GUI mode is active, ensuring `cv2.waitKey(1)` keeps running even during `/manual_override`, target loss, frozen feed, and after video completion.
- Guards publisher calls via `_safe_publish()` against `RCLError` during `Ctrl+C` (`SIGINT`) shutdown.

---

## 3. Hardware Safety Logic

### Manual Control Override (`/manual_override`, `std_msgs/Bool`)
- `manual_override_callback` immediately publishes `Twist()` (`0.0` linear, `0.0` angular) and resets smoothing/derivative state when `True` is received.
- While `manual_override == True`, `process_frame` suppresses all autonomous velocity calculation and publishes zero `Twist`.
- When `False` is received, autonomous tracking resumes cleanly from zero velocity without stale state jumps.

### 0.5-Second Safety Watchdog (`watchdog_callback`)
- `last_frame_time` is refreshed only when `cap.read()` returns a valid frame (and `freeze_feed` is `False`).
- An independent `50 Hz` (`0.02 s`) timer `watchdog_callback` monitors `time.monotonic() - last_frame_time`.
- When elapsed time reaches `watchdog_timeout = 0.45 s` (strictly `< 0.50 s` even with timer jitter), the watchdog logs a warning, sets `watchdog_triggered = True`, resets controller state, and continuously publishes zero `Twist` (`0.0, 0.0`) so the robot stops within 0.5 seconds and remains stopped after video completion or frame stall.

---

## 4. Exact Commands to Run and Test

**Terminal 1 – Run Module B node:**
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/greenswip_ws/solution/module_b/vision_control_starter.py --ros-args -p show_debug_window:=true
```
*(Omit `-p show_debug_window:=true` for headless mode.)*

**Terminal 2 – Monitor `/cmd_vel`:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /cmd_vel
```

**Terminal 3 – Trigger and release `/manual_override` while video is playing:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

**Optional mid-stream frame stall watchdog test:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 param set /vision_control_node freeze_feed true
```

---

## 5. Actual Verification Results (Conflict-Free Isolated Domain `ROS_DOMAIN_ID=46` & `45`)

### Headless Mode Audit (`ROS_DOMAIN_ID=46`, 17.5 s live run with mid-video override)
- Total `/cmd_vel` messages: **540**; bounds `v ∈ [0.0000, 0.5000] m/s`, `|w|_max = 0.8000 rad/s`.
- Pre-override (`0.5–2.0 s`): active tracking `v = 0.350 m/s, w = +0.306 rad/s`.
- `/manual_override = True` at `t = 2.0 s`: immediate stop in **0.6 ms**; all **58** messages while `True` were `0.0` (`nonzero = 0`).
- `/manual_override = False` at `t = 4.0 s`: autonomous tracking resumed cleanly (`24` msgs, `max_v = 0.500 m/s`).
- Center deadband (`5.5–7.0 s`, 45 msgs): `v = [0.500, 0.500] m/s`, `w = [+0.000, +0.000] rad/s`.
- Sharp right turn (`9.0–10.2 s`): `v ∈ [0.125, 0.147] m/s`, `w ∈ [-0.800, -0.784] rad/s`.
- End-of-video watchdog: stopped in **0.458 s** (node logged **0.459 s**); **0** non-zero commands after stop.

### GUI Mode Audit (`show_debug_window:=true`, `ROS_DOMAIN_ID=46` & `45`)
- Window mapped cleanly (`xwininfo exit: 0`, `Map State: IsViewable`) with **zero `QSocketNotifier` warnings** and **zero `RCLError` shutdown tracebacks**.
- Total `/cmd_vel` messages (`ROS_DOMAIN_ID=46`, 17.5 s): **531**; bounds `v ∈ [0.0000, 0.5000] m/s`, `|w|_max = 0.8000 rad/s`.
- `/manual_override = True` at `t = 2.0 s`: immediate stop in **1.0 ms**; all **59** messages while `True` were `0.0` (`nonzero = 0`).
- `/manual_override = False` at `t = 4.0 s`: autonomous tracking resumed cleanly (`max_v = 0.500 m/s`).
- Center deadband (`5.5–7.0 s`, 45 msgs): `v = [0.500, 0.500] m/s`, `w = [+0.000, +0.000] rad/s`.
- Sharp right turn (`9.0–10.2 s`): `v ∈ [0.125, 0.208] m/s`, `w ∈ [-0.800, -0.683] rad/s`.
- End-of-video watchdog: stopped in **0.459 s** (node logged **0.460 s**); **0** non-zero commands after stop.
- Mid-stream frame stall (`freeze_feed=true` in `ROS_DOMAIN_ID=45`): watchdog halted robot at **0.469 s** without frames; all **67** subsequent messages were `0.0`.

---

## 6. Limitations & Assumptions
1. **Color-based segmentation:** Target detection uses HSV green bounds `[35, 60, 60]`–`[85, 255, 255]` verified across all 450 frames of `sample_path.mp4`; environments with green distractors or different target colors would require updated thresholds or a learned detector.
2. **Open-loop video playback:** Because `sample_path.mp4` is a pre-recorded video rather than a closed-loop simulator camera, `/cmd_vel` responds to the recorded object trajectory rather than feeding back to move the virtual camera.
