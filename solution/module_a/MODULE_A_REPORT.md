# Module A Report – Localization, TF Tree & Sensor Fusion

## 1. Baseline Measurements (Unmodified Original Files)

Original files tested:
- `~/greenswip_ws/resources/Greenswip_autonomy_sprint/mock_sensors.py`
- `~/greenswip_ws/resources/Greenswip_autonomy_sprint/ekf_buggy.yaml`

Observed baseline behavior:
- `/wheel/odom` publishing rate: **~20 Hz** (0.05 s timer interval)
- `/imu/data` publishing rate: **~20 Hz** (0.05 s timer interval)
- `/odometry/filtered` publishing rate: **~30.000 Hz** (`min: 0.033s, max: 0.034s, std dev: 0.00013s`)
- TF `odom` → `base_footprint` rate: **~30.13 Hz**
- TF `base_footprint` → `base_link`: static transform (`z = 0.15 m`)
- TF `imu_link`: **missing from the TF tree** (`frame_id: imu_link` published on `/imu/data`, no TF broadcaster)
- Baseline `tf2_echo` startup message:
  `[INFO] ... [tf2_echo]: Waiting for transform odom ->  base_footprint: Invalid frame ID "odom" passed to canTransform argument target_frame - frame does not exist` (transient during initial TF buffer fill, then resolved for `odom -> base_footprint`, while `imu_link` could not resolve)
- Baseline `ekf_node` terminal output:
  - No `WARN`/`ERROR` printed to stdout/stderr by default (note `print_diagnostics` was disabled in `ekf_buggy.yaml`), **however** `/odometry/filtered` state estimation was severely degraded:
  - Sampled trajectory `(x, y, yaw_rad)`:
    - `(0.366, 0.032, 0.0038)` → `(0.410, 0.036, 0.0151)` → `(0.416, 0.038, 0.0113)` → `(0.451, 0.041, 0.0217)` → `(0.456, 0.044, 0.0163)` → `(0.608, 0.071, 0.0286)` → `(0.613, 0.076, 0.0213)`
    - Even at `(x = 1.639 m, y = 0.728 m)` along the circular path, estimated `orientation.z` was only `0.0157` (`yaw ≈ 0.031 rad` instead of `~0.96 rad`), exhibiting **sawtooth yaw reversals** and **y-position stalls/jumps** every 50 ms.

---

## 2. Root Causes Identified

1. **Missing `imu_link` in TF Tree (`mock_sensors.py`)**
   - `/imu/data` sets `header.frame_id = 'imu_link'`, but `mock_sensors.py` only broadcast `base_footprint -> base_link`. Without `imu_link` in TF, `robot_localization` cannot transform IMU measurements into `base_footprint`, and any TF lookup involving `imu_link` fails.
2. **Invalid Wheel Odometry Quaternion (`mock_sensors.py`)**
   - `odom.pose.pose.orientation` was left at its default `(0.0, 0.0, 0.0, 0.0)` (zero-norm invalid quaternion, interpreted as `yaw = 0.0`).
   - Meanwhile, `(x, y)` traced a 2.0 m radius circle (`x = 2 sin(0.2t)`, `y = 2(1 - cos(0.2t))`) with `twist.linear.x = 0.4 m/s` and `twist.angular.z = 0.2 rad/s`.
   - Because `ekf_buggy.yaml` fused both absolute `yaw` and `vyaw`, every 50 ms `/wheel/odom` pose update pulled yaw back toward `0`, while prediction steps integrated `vyaw = 0.2`, producing sawtooth yaw jumps and forward-prediction `(x, y)` errors.
3. **Unset Twist Covariances & Invalid IMU Measurements (`mock_sensors.py` + `ekf_buggy.yaml`)**
   - `odom.twist.covariance` was all zeros (`0.0`), causing the EKF to fall back to near-zero variance defaults on fused velocities.
   - `odom0_config` fused `vy` (index 7 = `true`) even though an Ackermann vehicle is non-holonomic (`vy = 0`) and no `vy` covariance was provided.
   - `imu0_config` fused `linear_acceleration.x` (index 12 = `true`) even though `imu.linear_acceleration_covariance` was all zeros (unknown/invalid) and constant `0.02 m/s²` contradicts constant-speed `0.4 m/s` circular motion.
   - `imu.orientation_covariance` was all zeros and `imu.orientation` stayed fixed at `(0, 0, 0, 1)` (correctly excluded from fusion).
4. **Premature `sensor_timeout` (`ekf_buggy.yaml`)**
   - `sensor_timeout: 0.01` s was 5× shorter than the 20 Hz sensor period (`0.05` s), causing the filter to treat sensors as timed out between every message and execute unguided predict-only cycles.
5. **Rate Interaction Between `sensor_timeout` and `predict_to_current_time` (`ekf_fixed.yaml`)**
   - When `sensor_timeout` was raised to `0.1` s (without `predict_to_current_time: true`), `ekf_node` waited for incoming 20 Hz sensor messages instead of timing out, dropping `/odometry/filtered` from `30 Hz` to `20.008 Hz` (`min: 0.032s, max: 0.068s`).
   - Enabling `predict_to_current_time: true` preserves a steady `30.000 Hz` output via EKF prediction between 20 Hz updates without fake sensor timeouts.

---

## 3. Solution Files Created (`~/greenswip_ws/solution/module_a/`)

Original files in `~/greenswip_ws/resources/Greenswip_autonomy_sprint/` were preserved untouched.

1. **`mock_sensors_fixed.py`**
   - Added static TF `base_link -> imu_link` with a documented **zero-offset mounting assumption** (`x=0.0, y=0.0, z=0.0`, identity rotation `w=1.0`), broadcast alongside `base_footprint -> base_link` (`z=0.15 m`) in a single `sendTransform([t_base, t_imu])` call so `/tf_static` retains both transforms.
   - Computed physically consistent normalized quaternion for `odom.pose.pose.orientation` from `yaw = 0.2 * t` (`z = sin(0.5 * yaw)`, `w = cos(0.5 * yaw)`).
   - Populated `odom.twist.covariance[0] = 0.02` (`vx`) and `odom.twist.covariance[35] = 0.01` (`vyaw`).
   - Added clean shutdown handling (`KeyboardInterrupt`, `ExternalShutdownException`).
2. **`ekf_fixed.yaml`**
   - `frequency: 30.0` (preserved).
   - `sensor_timeout: 0.1` (2× the 0.05 s sensor period, tolerating normal OS/timer jitter).
   - `predict_to_current_time: true` (maintains smooth 30 Hz `/odometry/filtered` output between 20 Hz sensor updates).
   - `transform_timeout: 0.1` (prevents transient startup TF lookup warnings).
   - `odom0_config`: enabled `[x, y, yaw, vx, vyaw]`; disabled `vy` (index 7 = `false`).
   - `imu0_config`: enabled only `vyaw` (index 11 = `true`, valid covariance `0.01`); disabled `ax` (index 12 = `false`, zero covariance / inconsistent constant `0.02 m/s²`); added `imu0_remove_gravitational_acceleration: true`.
3. **`launch_module_a.py`**
   - Launches `mock_sensors_fixed.py` and `robot_localization` `ekf_node` (`name='ekf_filter_node'`) with `ekf_fixed.yaml`.
4. **`frames_module_a.pdf` & `frames_module_a.gv`**
   - Generated via `ros2 run tf2_tools view_frames -o frames_module_a`.

---

## 4. Exact Commands to Launch and Verify

*(Make sure any earlier baseline terminals are stopped with `Ctrl+C` first, or use a separate `ROS_DOMAIN_ID`.)*

**Terminal 1 – Launch Module A solution:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/greenswip_ws/solution/module_a/launch_module_a.py
```

**Terminal 2 – Verification commands:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic list
ros2 topic hz /wheel/odom
ros2 topic hz /imu/data
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_echo odom imu_link
ros2 run tf2_tools view_frames
```

**RViz2 visualization:**
```bash
source /opt/ros/jazzy/setup.bash && rviz2
```
In RViz2: set **Fixed Frame** to `odom`, add **TF** display, and add **Odometry** display on `/odometry/filtered`.

---

## 5. After-Fix Verification Results (Observed in `ROS_DOMAIN_ID=42`)

| Check | Baseline (Before Fix) | Fixed Solution (After Fix) |
|---|---|---|
| Active Nodes | `/mock_sensor_publisher`, `/ekf_filter_node` | `/mock_sensor_publisher`, `/ekf_filter_node` |
| `/wheel/odom` rate | ~20 Hz | **19.999 Hz** (`min: 0.050s, max: 0.050s, std dev: 0.00012s`) |
| `/imu/data` rate | ~20 Hz | **20.008 Hz** (`min: 0.049s, max: 0.050s, std dev: 0.00016s`) |
| `/odometry/filtered` rate | ~30.000 Hz | **30.000 Hz** (`min: 0.033s, max: 0.034s, std dev: 0.00007s`) |
| TF `odom -> base_footprint` | ~30.13 Hz | **30.200 Hz** (`view_frames`) |
| TF `base_footprint -> base_link` | Static (`z = 0.15 m`) | Static (`z = 0.150 m`) |
| TF `base_link -> imu_link` | **Missing** | **Static (`0.000, 0.000, 0.000`, identity rotation)** |
| TF `odom -> imu_link` | **Failed (missing frame)** | **Resolves cleanly (`z = 0.150 m`)** |
| EKF Yaw & Position Stability | Sawtooth yaw jumps (`0.0286 → 0.0213 rad`), position stalls | **150 msgs / 5s**, `has_nan: False`, `max_dx: 0.0134 m`, `max_dy: 0.0114 m`, `dyaw ∈ [0.0066, 0.0068] rad/step` (smooth `0.2 rad/s` progression, `vx = 0.4`, `vy = 0.0011`, `wz = 0.2`) |
| EKF Terminal Warnings | None printed (`print_diagnostics` off), corrupted state | **Zero warnings or errors**, clean shutdown |

---

## 6. Remaining Limitations & Assumptions

1. **Zero-offset `imu_link` assumption:** Since physical IMU mounting coordinates on the chassis are not specified in the assignment brief, `imu_link` is assumed colocated with `base_link` (`0, 0, 0`, identity orientation). If moved off-center on a real robot, static translation/rotation values in `mock_sensors_fixed.py` must be updated.
2. **Mock IMU orientation & acceleration:** `mock_sensors_fixed.py` preserves the original mock IMU signal structure (`orientation.w = 1.0` static, `linear_acceleration.x = 0.02`, zero covariances for both). Consequently, `ekf_fixed.yaml` intentionally excludes IMU orientation and linear acceleration from fusion rather than inventing synthetic values for unused channels.
3. **RViz2 live visual check:** All TF and `/odometry/filtered` checks were verified via CLI tools and Python probes; live RViz2 visual inspection is ready to be run interactively by the user for the screen recording.
