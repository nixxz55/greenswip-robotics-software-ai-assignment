# Module C Report – Nav2 Configuration, Simple Commander & Mock Nav2 Server

## 1. Files Created (`~/greenswip_ws/solution/module_c/`)

Original files in `~/greenswip_ws/resources/Greenswip_autonomy_sprint/` remain untouched.

| File | Purpose |
|---|---|
| `nav2_params_snippet.yaml` | Complete Ackermann Nav2 parameter configuration (`RegulatedPurePursuitController`, `SmacPlannerHybrid`, exact `0.8 m × 0.6 m` rectangular `footprint` on local and global costmaps) validated directly against ROS 2 Jazzy `planner_server` and `controller_server`. |
| `mock_nav2_server.py` | Lightweight mock Nav2 server integrating the coordinator's updated `mock_nav2_server.py` (loads `nav2_params_snippet.yaml`, publishes `/nav2_visual_markers`, `/simulated_nav_pose`, and `FollowWaypoints`) with `NavigateThroughPoses`, `NavigateToPose`, lifecycle/AMCL stubs, Ackermann kinematics (`R_min = 1.2 m`), TF, and rotated rectangular footprint visualization. |
| `nav2_commander_task.py` | `BasicNavigator` 3-waypoint mission in the `map` frame with `/pause_nav` (`std_msgs/Bool`) interrupt cancellation, warning logging, pause hold, and safe remaining-waypoint resumption. |
| `module_c.rviz` | Pre-configured RViz2 layout (`Fixed Frame: map`, Grid, TF, `/local_costmap/published_footprint` Polygon, `/plan` Path, `/waypoint_markers` MarkerArray, `/odom` Odometry). |
| `MODULE_C_REPORT.md` | This engineering report. |

---

## 2. Comparison & Integration of Coordinator's Updated `mock_nav2_server.py`

Upon receiving the coordinator's updated `mock_nav2_server.py` (`~/Downloads/Resources_up.zip`), a technical comparison was performed against our existing implementation:

- **Adopted from coordinator's file:**
  - Dynamic `params_file` loading (`nav2_params_snippet.yaml` via `yaml.safe_load` and `ast.literal_eval` footprint parsing) with startup logging of `Active Planner`, `Active Controller`, and `Active Footprint`.
  - Publishing `/nav2_visual_markers` (`MarkerArray` green spheres) and `/simulated_nav_pose` (`PoseStamped`), plus `FollowWaypoints` waypoint acceptance logging and `'GOAL CANCELED — RECOVERY TRIGGERED!'` warning message.
- **Retained from our implementation:**
  - `MultiThreadedExecutor` + `ReentrantCallbackGroup` so `/pause_nav` cancel requests execute immediately without single-threaded `time.sleep` blocking.
  - All three Nav2 action servers (`navigate_through_poses`, `follow_waypoints`, `navigate_to_pose`) and `bt_navigator/get_state`, `amcl/get_state`, `/initialpose` → `/amcl_pose` stubs required by `BasicNavigator.waitUntilNav2Active()`.
  - Rigid-body rotated `0.8 m × 0.6 m` footprint polygon at 20 Hz, Ackermann curvature-constrained kinematics (`|ω| ≤ v / R_min`), TF (`map -> odom -> base_footprint -> base_link`), `/plan`, `/odom`, `/cmd_vel`, `/waypoint_markers` with `Marker.DELETE` cleanup, and `_safe_pub()` shutdown protection.

---

## 3. Nav2 Configuration Choices (`nav2_params_snippet.yaml`)

Vehicle specifications: **0.8 m length × 0.6 m width**, **1.2 m minimum turning radius**, **Ackermann steering**.

1. **Exact Rectangular Footprint (`local_costmap` & `global_costmap`)**
   - Configured `footprint: "[ [0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3] ]"` (`footprint_padding: 0.02`) and removed `robot_radius: 0.22`.
   - `x ∈ [-0.4, +0.4]` gives `0.8 m` length; `y ∈ [-0.3, +0.3]` gives `0.6 m` width centered on the robot frame.
   - `inflation_radius: 0.70 m` exceeds the circumscribed radius $\sqrt{0.4^2 + 0.3^2} = 0.50\text{ m}$ to maintain proper obstacle clearance.
   - `local_costmap` window set to `5 m × 5 m` (`width: 5`, `height: 5`) so lookahead collision checks up to `max_lookahead_dist: 1.5 m` stay inside the costmap.
2. **Local Controller – Regulated Pure Pursuit (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`)**
   - `use_rotate_to_heading: false` and `allow_reversing: false` (Ackermann vehicles cannot spin in place; Jazzy RPP forbids setting both `use_rotate_to_heading` and `allow_reversing` to `true`).
   - `regulated_linear_scaling_min_radius: 1.2` aligns curvature-based velocity regulation directly with the `1.2 m` minimum turning radius (`regulated_linear_scaling_min_speed: 0.20`).
3. **Global Planner – Smac Hybrid-A* (`nav2_smac_planner::SmacPlannerHybrid`)**
   - `minimum_turning_radius: 1.2` enforces kinematic turning feasibility in meters.
   - `motion_model_for_search: "DUBIN"` matches forward-only Ackermann kinematics (`allow_reversing: false` in RPP).
   - `allow_unknown: false` paired with `global_costmap.track_unknown_space: true` prevents planning through unknown space.

---

## 4. Three-Waypoint Mission & `/pause_nav` Design (`nav2_commander_task.py`)

- Calls `setInitialPose((0, 0, 0))` and `waitUntilNav2Active(localizer='amcl')`, then executes 3 Ackermann-feasible `PoseStamped` waypoints in `map` via `navigator.goThroughPoses(...)`:
  1. `WP1`: `(2.5, 0.5, yaw = 0.35 rad)`
  2. `WP2`: `(5.0, 2.2, yaw = 0.80 rad)`
  3. `WP3`: `(6.5, 5.0, yaw = 1.40 rad)`
- Attaches `/pause_nav` (`std_msgs/Bool`) subscription directly to `BasicNavigator` so `isTaskComplete()` processes pause messages without nested-spin deadlocks.
- When `/pause_nav=True`: immediately calls `navigator.cancelTask()`, logs warnings, holds stopped with zero goals sent while paused, and if `wait_for_resume=False` exits with `Final mission state: CANCELED (incomplete)`. When `wait_for_resume=True` and `/pause_nav=False` arrives, safely resumes only the remaining unvisited waypoints while explicitly logging that an earlier segment was canceled.

---

## 5. Exact Commands to Run & Verify in RViz2

**Terminal 1 – Start Mock Nav2 Server:**
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/greenswip_ws/solution/module_c/mock_nav2_server.py
```

**Terminal 2 – Open RViz2 with Module C layout (`Fixed Frame: map`):**
```bash
source /opt/ros/jazzy/setup.bash
rviz2 -d ~/greenswip_ws/solution/module_c/module_c.rviz
```

**Terminal 3 – Launch 3-Waypoint Commander:**
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/greenswip_ws/solution/module_c/nav2_commander_task.py
```
*(Add `--ros-args -p wait_for_resume:=false` to exit immediately on cancel without waiting for resume.)*

**Terminal 4 – Trigger `/pause_nav` interrupt & optional resume:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: false}"
```

---

## 6. Actual Verification Results (`ROS_DOMAIN_ID=44`)

1. **Real Jazzy Nav2 Parameter Validation (`planner_server` + `controller_server` configure):**
   - `planner_server` configure: **Transitioning successful** (`SmacPlannerHybrid`, `motion model: Dubin`, `not allowing unknown traversal`, `minimum_turning_radius: 1.2`).
   - `controller_server` configure: **Transitioning successful** (`20.0000Hz`, `RegulatedPurePursuitController`).
   - `/local_costmap/local_costmap` and `/global_costmap/global_costmap` `footprint`: `[ [0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3] ]`.
2. **Test 1 – Integrated Server, YAML Loading & Full 3-Waypoint Mission (`goThroughPoses`):**
   - Server logged `Loaded params_file: .../nav2_params_snippet.yaml`, `Active Planner: nav2_smac_planner::SmacPlannerHybrid`, `Active Controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`, `Active Footprint: [(0.4, 0.3), (0.4, -0.3), (-0.4, -0.3), (-0.4, 0.3)]`.
   - `/local_costmap/published_footprint`: `frame=map`, edges `[0.6, 0.8, 0.6, 0.8] m`.
   - `/nav2_visual_markers`: `3` sphere markers; `/waypoint_markers`: `8` markers; `/simulated_nav_pose`: active (`(1.33, 0.23)` mid-run).
   - Sequential execution verified: `WP1 (2.50, 0.50)` → `WP2 (5.00, 2.20)` → `WP3 (6.50, 5.00)` → `Mission SUCCEEDED: all 3 waypoints reached without cancellation.`
3. **Test 2 – `/pause_nav=True` Cancellation (`wait_for_resume=false`):**
   - Immediately canceled mid-path to WP1: logged `Received /pause_nav=True!`, `GOAL CANCELED — RECOVERY TRIGGERED!`, `Mission CANCELED at waypoint 1/3.`, and `Final mission state: CANCELED (incomplete).`
4. **Test 3 – `/pause_nav=True` Hold & `/pause_nav=False` Safe Resumption:**
   - Reached WP1, canceled mid-segment toward WP2, held stopped for 2 s with zero goals sent, then resumed only the remaining 2 waypoints upon `/pause_nav=False`, ending with: `Resumed mission SUCCEEDED: remaining waypoints reached (note: an earlier task segment was CANCELED due to /pause_nav).`
5. **Test 4 – `FollowWaypoints` Compatibility:**
   - Verified `BasicNavigator.followWaypoints([p1])` returned `TaskResult.SUCCEEDED` with `current_waypoint` feedback `[0]`.

---

## 7. Remaining Limitations
1. **Mock simulator scope:** `mock_nav2_server.py` simulates kinematic waypoint execution (`|ω| ≤ v / 1.2`) and RViz2 topics without running a real static map server, laser obstacle avoidance, or C++ Smac/RPP execution. Real Nav2 server compatibility was separately verified at `planner_server`/`controller_server` `configure` lifecycle stage.
2. **Interactive RViz2 GUI run:** Live desktop rendering (`rviz2 -d .../module_c.rviz`) should be verified visually during your screen recording.
