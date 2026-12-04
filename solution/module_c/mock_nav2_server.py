#!/usr/bin/env python3
"""Lightweight mock Nav2 action server & Ackermann kinematics visualizer for Module C.

Integrates the updated coordinator mock_nav2_server.py behavior (loading
nav2_params_snippet.yaml for active planner/controller/footprint, publishing
/nav2_visual_markers and /simulated_nav_pose, and supporting FollowWaypoints)
with full BasicNavigator compatibility for Module C:
  - Action servers (MultiThreadedExecutor + ReentrantCallbackGroup):
      /navigate_through_poses (nav2_msgs/action/NavigateThroughPoses)
      /follow_waypoints       (nav2_msgs/action/FollowWaypoints)
      /navigate_to_pose       (nav2_msgs/action/NavigateToPose)
  - Lifecycle/AMCL stubs expected by BasicNavigator.waitUntilNav2Active():
      /bt_navigator/get_state, /amcl/get_state (lifecycle_msgs/srv/GetState)
      /initialpose -> /amcl_pose (TRANSIENT_LOCAL)
  - TF & RViz2 visualization topics:
      TF: map -> odom (static), odom -> base_footprint (20 Hz), base_footprint -> base_link (static)
      /local_costmap/published_footprint (geometry_msgs/PolygonStamped, parsed from YAML)
      /plan (nav_msgs/Path)
      /waypoint_markers (visualization_msgs/MarkerArray: chassis, heading, WP arrows & labels)
      /nav2_visual_markers (visualization_msgs/MarkerArray: waypoint spheres)
      /simulated_nav_pose (geometry_msgs/PoseStamped)
      /odom (nav_msgs/Odometry), /cmd_vel (geometry_msgs/Twist)

Note: This is a lightweight mock simulator for testing BasicNavigator and RViz2
visualization without Gazebo or full Nav2 bringup; it does not run costmap
obstacle avoidance or C++ Smac Hybrid-A* / RPP execution.
"""

import ast
import math
import os
import threading
import time

import rclpy
import yaml
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import (
    Point32,
    PolygonStamped,
    PoseStamped,
    PoseWithCovarianceStamped,
    TransformStamped,
    Twist,
)
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    """Extract yaw from geometry_msgs/Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MockNav2Server(Node):
    """Simulates Nav2 action servers using parameters loaded from nav2_params_snippet.yaml."""

    DEFAULT_FOOTPRINT = [[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]
    DEFAULT_MIN_TURNING_RADIUS = 1.2
    DEFAULT_CRUISE_SPEED = 0.55
    GOAL_TOLERANCE = 0.20

    def __init__(self):
        super().__init__('mock_nav2_server')
        self.cb_group = ReentrantCallbackGroup()

        default_params = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'nav2_params_snippet.yaml'
        )
        self.declare_parameter('params_file', default_params)
        params_path = str(self.get_parameter('params_file').value)
        self._load_nav2_config(params_path)

        self.state_lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.active_waypoints = []
        self.active_goal_active = False
        self.max_wp_markers = 0

        # TF broadcasters
        self.static_tf = StaticTransformBroadcaster(self)
        self.dynamic_tf = TransformBroadcaster(self)
        self._publish_static_tfs()

        # Publishers for RViz2 and BasicNavigator compatibility
        amcl_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.amcl_pub = self.create_publisher(
            PoseWithCovarianceStamped, 'amcl_pose', amcl_qos
        )
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.footprint_pub = self.create_publisher(
            PolygonStamped, '/local_costmap/published_footprint', 10
        )
        self.plan_pub = self.create_publisher(Path, 'plan', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, 'waypoint_markers', 10
        )
        # Compatibility topics from coordinator's updated mock_nav2_server.py
        self.nav2_marker_pub = self.create_publisher(
            MarkerArray, '/nav2_visual_markers', 10
        )
        self.pose_pub = self.create_publisher(
            PoseStamped, '/simulated_nav_pose', 10
        )

        # Subscriptions & lifecycle services expected by BasicNavigator
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            'initialpose',
            self._initial_pose_cb,
            10,
            callback_group=self.cb_group,
        )
        self.bt_state_srv = self.create_service(
            GetState,
            'bt_navigator/get_state',
            self._get_state_cb,
            callback_group=self.cb_group,
        )
        self.amcl_state_srv = self.create_service(
            GetState,
            'amcl/get_state',
            self._get_state_cb,
            callback_group=self.cb_group,
        )

        # Action servers
        self.nav_through_poses_srv = ActionServer(
            self,
            NavigateThroughPoses,
            'navigate_through_poses',
            execute_callback=self._execute_nav_through_poses,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )
        self.follow_waypoints_srv = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self._execute_follow_waypoints,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )
        self.nav_to_pose_srv = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_nav_to_pose,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )

        self._publish_amcl_pose()
        self.vis_timer = self.create_timer(
            0.05, self._publish_state_and_visuals, callback_group=self.cb_group
        )
        self.get_logger().info(
            f'MockNav2Server ready ({self.vehicle_length:.2f}m x {self.vehicle_width:.2f}m '
            f'Ackermann footprint, R_min={self.min_turning_radius:.2f}m).'
        )

    def _load_nav2_config(self, params_path: str):
        """Load planner, controller, turning radius, and footprint from Nav2 YAML."""
        self.planner_plugin = 'UNKNOWN'
        self.controller_plugin = 'UNKNOWN'
        self.footprint_points = [tuple(pt) for pt in self.DEFAULT_FOOTPRINT]
        self.min_turning_radius = self.DEFAULT_MIN_TURNING_RADIUS
        self.cruise_speed = self.DEFAULT_CRUISE_SPEED

        try:
            with open(params_path, 'r', encoding='utf-8') as f:
                cfg = yaml.safe_load(f) or {}

            grid_cfg = cfg.get('planner_server', {}).get('ros__parameters', {}).get('GridBased', {})
            follow_cfg = cfg.get('controller_server', {}).get('ros__parameters', {}).get('FollowPath', {})
            local_cfg = cfg.get('local_costmap', {}).get('local_costmap', {}).get('ros__parameters', {})

            self.planner_plugin = str(grid_cfg.get('plugin', 'UNKNOWN'))
            self.controller_plugin = str(follow_cfg.get('plugin', 'UNKNOWN'))
            if 'minimum_turning_radius' in grid_cfg:
                self.min_turning_radius = float(grid_cfg['minimum_turning_radius'])
            if 'desired_linear_vel' in follow_cfg:
                self.cruise_speed = max(0.25, float(follow_cfg['desired_linear_vel']))

            footprint_raw = local_cfg.get('footprint')
            if footprint_raw:
                parsed = ast.literal_eval(str(footprint_raw))
                if isinstance(parsed, (list, tuple)) and len(parsed) >= 3:
                    self.footprint_points = [(float(p[0]), float(p[1])) for p in parsed]

            self.get_logger().info(f'Loaded params_file: {params_path}')
            self.get_logger().info(f'Active Planner: {self.planner_plugin}')
            self.get_logger().info(f'Active Controller: {self.controller_plugin}')
            self.get_logger().info(f'Active Footprint: {self.footprint_points}')
        except Exception as exc:
            self.get_logger().warn(
                f'Could not load {params_path} ({exc}); falling back to default 0.8m x 0.6m footprint.'
            )

        xs = [p[0] for p in self.footprint_points]
        ys = [p[1] for p in self.footprint_points]
        self.vehicle_length = max(xs) - min(xs)
        self.vehicle_width = max(ys) - min(ys)

    def _publish_static_tfs(self):
        now = self.get_clock().now().to_msg()
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = now
        t_map_odom.header.frame_id = 'map'
        t_map_odom.child_frame_id = 'odom'
        t_map_odom.transform.rotation.w = 1.0

        t_base = TransformStamped()
        t_base.header.stamp = now
        t_base.header.frame_id = 'base_footprint'
        t_base.child_frame_id = 'base_link'
        t_base.transform.translation.z = 0.15
        t_base.transform.rotation.w = 1.0

        self.static_tf.sendTransform([t_map_odom, t_base])

    def _get_state_cb(self, _request, response):
        response.current_state = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
        return response

    def _initial_pose_cb(self, msg: PoseWithCovarianceStamped):
        with self.state_lock:
            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y
            self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
            self.linear_vel = 0.0
            self.angular_vel = 0.0
        self._publish_amcl_pose()
        self.get_logger().info(
            f'Initial pose set to x={self.x:.2f}, y={self.y:.2f}, yaw={self.yaw:.2f}'
        )

    def _safe_pub(self, pub, msg):
        """Publish safely without throwing RCLError during Ctrl+C shutdown."""
        if not rclpy.ok():
            return
        try:
            pub.publish(msg)
        except RCLError:
            pass

    def _publish_amcl_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        with self.state_lock:
            msg.pose.pose.position.x = self.x
            msg.pose.pose.position.y = self.y
            msg.pose.pose.orientation.z = math.sin(0.5 * self.yaw)
            msg.pose.pose.orientation.w = math.cos(0.5 * self.yaw)
        self._safe_pub(self.amcl_pub, msg)

    def _goal_cb(self, goal_request):
        if hasattr(goal_request, 'poses'):
            self.get_logger().info(f'Accepted {len(goal_request.poses)} waypoints.')
        else:
            self.get_logger().info('Accepted navigation goal.')
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        self.get_logger().warn('GOAL CANCELED — RECOVERY TRIGGERED!')
        return CancelResponse.ACCEPT

    def _make_pose_stamped(self, x: float, y: float, yaw: float, now) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(0.5 * yaw)
        pose.pose.orientation.w = math.cos(0.5 * yaw)
        return pose

    def _publish_plan(self, waypoints):
        now = self.get_clock().now().to_msg()
        path = Path()
        path.header.stamp = now
        path.header.frame_id = 'map'
        with self.state_lock:
            pts = [(self.x, self.y, self.yaw)] + [
                (
                    wp.pose.position.x,
                    wp.pose.position.y,
                    yaw_from_quaternion(wp.pose.orientation),
                )
                for wp in waypoints
            ]
        for idx in range(len(pts) - 1):
            x0, y0, yaw0 = pts[idx]
            x1, y1, yaw1 = pts[idx + 1]
            steps = 15
            for s in range(steps):
                t = s / float(steps)
                px = x0 + t * (x1 - x0)
                py = y0 + t * (y1 - y0)
                pyaw = normalize_angle(yaw0 + t * normalize_angle(yaw1 - yaw0))
                path.poses.append(self._make_pose_stamped(px, py, pyaw, now))
        if pts:
            path.poses.append(self._make_pose_stamped(*pts[-1], now))
        self.plan_pub.publish(path)

    def _publish_nav2_visual_markers(self, poses, now=None):
        """Publish green sphere markers on /nav2_visual_markers for RViz compatibility."""
        if now is None:
            now = self.get_clock().now().to_msg()
        markers = MarkerArray()
        for i, ps in enumerate(poses):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'nav2_waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color.a = 1.0
            m.color.g = 1.0
            m.pose = ps.pose
            markers.markers.append(m)
        for stale_idx in range(len(poses), self.max_wp_markers):
            del_m = Marker()
            del_m.header.frame_id = 'map'
            del_m.header.stamp = now
            del_m.ns = 'nav2_waypoints'
            del_m.id = stale_idx
            del_m.action = Marker.DELETE
            markers.markers.append(del_m)
        if markers.markers:
            self._safe_pub(self.nav2_marker_pub, markers)

    def _publish_state_and_visuals(self):
        if not rclpy.ok():
            return
        now = self.get_clock().now().to_msg()
        with self.state_lock:
            x, y, yaw = self.x, self.y, self.yaw
            vx, wz = self.linear_vel, self.angular_vel
            waypoints = list(self.active_waypoints)

        # 1. Dynamic TF: odom -> base_footprint
        tf_msg = TransformStamped()
        tf_msg.header.stamp = now
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_footprint'
        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.rotation.z = math.sin(0.5 * yaw)
        tf_msg.transform.rotation.w = math.cos(0.5 * yaw)
        self.dynamic_tf.sendTransform(tf_msg)

        # 2. Odometry, simulated PoseStamped, & cmd_vel
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(0.5 * yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * yaw)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self._safe_pub(self.odom_pub, odom)

        self._safe_pub(self.pose_pub, self._make_pose_stamped(x, y, yaw, now))

        cmd = Twist()
        cmd.linear.x = vx
        cmd.angular.z = wz
        self._safe_pub(self.cmd_pub, cmd)

        # 3. Rectangular footprint polygon parsed from nav2_params_snippet.yaml
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        poly = PolygonStamped()
        poly.header.stamp = now
        poly.header.frame_id = 'map'
        for lx, ly in self.footprint_points:
            wx = x + lx * cos_y - ly * sin_y
            wy = y + lx * sin_y + ly * cos_y
            poly.polygon.points.append(Point32(x=float(wx), y=float(wy), z=0.0))
        self._safe_pub(self.footprint_pub, poly)

        # 4. Robot chassis marker + waypoint markers in RViz2
        markers = MarkerArray()

        body = Marker()
        body.header.stamp = now
        body.header.frame_id = 'map'
        body.ns = 'robot_body'
        body.id = 0
        body.type = Marker.CUBE
        body.action = Marker.ADD
        body.pose.position.x = x
        body.pose.position.y = y
        body.pose.position.z = 0.12
        body.pose.orientation.z = math.sin(0.5 * yaw)
        body.pose.orientation.w = math.cos(0.5 * yaw)
        body.scale.x = self.vehicle_length
        body.scale.y = self.vehicle_width
        body.scale.z = 0.18
        body.color.r = 0.15
        body.color.g = 0.70
        body.color.b = 0.95
        body.color.a = 0.75
        markers.markers.append(body)

        heading = Marker()
        heading.header.stamp = now
        heading.header.frame_id = 'map'
        heading.ns = 'robot_heading'
        heading.id = 1
        heading.type = Marker.ARROW
        heading.action = Marker.ADD
        heading.pose.position.x = x
        heading.pose.position.y = y
        heading.pose.position.z = 0.24
        heading.pose.orientation.z = math.sin(0.5 * yaw)
        heading.pose.orientation.w = math.cos(0.5 * yaw)
        heading.scale.x = 0.65
        heading.scale.y = 0.08
        heading.scale.z = 0.08
        heading.color.r = 1.0
        heading.color.g = 0.85
        heading.color.b = 0.1
        heading.color.a = 0.95
        markers.markers.append(heading)

        for idx, wp in enumerate(waypoints):
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = 'map'
            m.ns = 'waypoints'
            m.id = 10 + idx
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose = wp.pose
            m.pose.position.z = 0.10
            m.scale.x = 0.45
            m.scale.y = 0.10
            m.scale.z = 0.10
            m.color.r = 0.1
            m.color.g = 0.9
            m.color.b = 0.25
            m.color.a = 0.9
            markers.markers.append(m)

            lbl = Marker()
            lbl.header.stamp = now
            lbl.header.frame_id = 'map'
            lbl.ns = 'waypoint_labels'
            lbl.id = 100 + idx
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = wp.pose.position.x
            lbl.pose.position.y = wp.pose.position.y
            lbl.pose.position.z = 0.45
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.28
            lbl.color.r = 1.0
            lbl.color.g = 1.0
            lbl.color.b = 1.0
            lbl.color.a = 1.0
            lbl.text = f'WP{idx + 1}'
            markers.markers.append(lbl)

        # Clean up stale markers if waypoint count decreased on resume
        for stale_idx in range(len(waypoints), self.max_wp_markers):
            for ns, base_id in (('waypoints', 10), ('waypoint_labels', 100)):
                del_m = Marker()
                del_m.header.stamp = now
                del_m.header.frame_id = 'map'
                del_m.ns = ns
                del_m.id = base_id + stale_idx
                del_m.action = Marker.DELETE
                markers.markers.append(del_m)
        self.max_wp_markers = max(self.max_wp_markers, len(waypoints))

        self._safe_pub(self.marker_pub, markers)
        self._publish_nav2_visual_markers(waypoints, now=now)

    def _run_waypoint_sequence(self, goal_handle, poses, feedback_cb):
        """Drive simulated Ackermann vehicle sequentially through target poses."""
        with self.state_lock:
            self.active_waypoints = list(poses)
            self.active_goal_active = True

        self._publish_plan(poses)
        self._publish_nav2_visual_markers(poses)
        dt = 0.05
        start_time = time.monotonic()

        for wp_idx, target_pose in enumerate(poses):
            tx = target_pose.pose.position.x
            ty = target_pose.pose.position.y
            self.get_logger().info(
                f'Executing waypoint {wp_idx + 1}/{len(poses)}: ({tx:.2f}, {ty:.2f})'
            )

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    with self.state_lock:
                        self.linear_vel = 0.0
                        self.angular_vel = 0.0
                        self.active_goal_active = False
                    self._publish_amcl_pose()
                    goal_handle.canceled()
                    self.get_logger().warn(
                        f'Mission CANCELED at waypoint {wp_idx + 1}/{len(poses)}.'
                    )
                    return False

                with self.state_lock:
                    dx = tx - self.x
                    dy = ty - self.y
                    dist = math.hypot(dx, dy)
                    if dist <= self.GOAL_TOLERANCE:
                        self.linear_vel = 0.0
                        self.angular_vel = 0.0
                        break

                    desired_yaw = math.atan2(dy, dx)
                    heading_err = normalize_angle(desired_yaw - self.yaw)

                    # Ackermann curvature constraint: |omega| <= v / R_min
                    v = min(self.cruise_speed, max(0.22, dist))
                    max_omega = v / max(self.min_turning_radius, 0.1)
                    omega = max(-max_omega, min(max_omega, 1.8 * heading_err))

                    self.yaw = normalize_angle(self.yaw + omega * dt)
                    self.x += v * math.cos(self.yaw) * dt
                    self.y += v * math.sin(self.yaw) * dt
                    self.linear_vel = v
                    self.angular_vel = omega
                    cur_x, cur_y, cur_yaw = self.x, self.y, self.yaw

                # Total remaining distance across remaining waypoints
                rem_dist = dist
                for j in range(wp_idx, len(poses) - 1):
                    p_a = poses[j].pose.position
                    p_b = poses[j + 1].pose.position
                    rem_dist += math.hypot(p_b.x - p_a.x, p_b.y - p_a.y)

                remaining_count = len(poses) - wp_idx
                elapsed = time.monotonic() - start_time
                eta = rem_dist / max(self.cruise_speed, 1e-3)
                feedback_cb(
                    wp_idx,
                    cur_x,
                    cur_y,
                    cur_yaw,
                    elapsed,
                    eta,
                    rem_dist,
                    remaining_count,
                )
                time.sleep(dt)

            self.get_logger().info(
                f'Reached waypoint {wp_idx + 1}/{len(poses)} ({tx:.2f}, {ty:.2f}).'
            )

        with self.state_lock:
            self.linear_vel = 0.0
            self.angular_vel = 0.0
            self.active_goal_active = False
        self._publish_amcl_pose()
        goal_handle.succeed()
        self.get_logger().info('All waypoints completed successfully.')
        return True

    def _execute_nav_through_poses(self, goal_handle):
        poses = goal_handle.request.poses
        if not poses:
            goal_handle.abort()
            return NavigateThroughPoses.Result(
                error_code=1, error_msg='Empty pose list'
            )

        def publish_fb(wp_idx, cx, cy, cyaw, elapsed, eta, rem_dist, rem_count):
            now = self.get_clock().now().to_msg()
            fb = NavigateThroughPoses.Feedback()
            fb.current_pose = self._make_pose_stamped(cx, cy, cyaw, now)
            fb.navigation_time = Duration(
                sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9)
            )
            fb.estimated_time_remaining = Duration(
                sec=int(eta), nanosec=int((eta % 1.0) * 1e9)
            )
            fb.distance_remaining = float(rem_dist)
            fb.number_of_poses_remaining = int(rem_count)
            goal_handle.publish_feedback(fb)

        completed = self._run_waypoint_sequence(goal_handle, poses, publish_fb)
        if not completed:
            return NavigateThroughPoses.Result(
                error_code=0, error_msg='Canceled via goal cancel request'
            )
        return NavigateThroughPoses.Result(error_code=0, error_msg='')

    def _execute_follow_waypoints(self, goal_handle):
        poses = goal_handle.request.poses
        if not poses:
            goal_handle.abort()
            return FollowWaypoints.Result(error_code=601, error_msg='Empty waypoints')

        def publish_fb(wp_idx, *_args):
            fb = FollowWaypoints.Feedback()
            fb.current_waypoint = int(wp_idx)
            goal_handle.publish_feedback(fb)

        completed = self._run_waypoint_sequence(goal_handle, poses, publish_fb)
        if not completed:
            return FollowWaypoints.Result(
                error_code=0, error_msg='Canceled via goal cancel request'
            )
        return FollowWaypoints.Result(error_code=0, error_msg='')

    def _execute_nav_to_pose(self, goal_handle):
        poses = [goal_handle.request.pose]

        def publish_fb(wp_idx, cx, cy, cyaw, elapsed, eta, rem_dist, _rem_count):
            now = self.get_clock().now().to_msg()
            fb = NavigateToPose.Feedback()
            fb.current_pose = self._make_pose_stamped(cx, cy, cyaw, now)
            fb.navigation_time = Duration(
                sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9)
            )
            fb.estimated_time_remaining = Duration(
                sec=int(eta), nanosec=int((eta % 1.0) * 1e9)
            )
            fb.distance_remaining = float(rem_dist)
            goal_handle.publish_feedback(fb)

        completed = self._run_waypoint_sequence(goal_handle, poses, publish_fb)
        if not completed:
            return NavigateToPose.Result(
                error_code=0, error_msg='Canceled via goal cancel request'
            )
        return NavigateToPose.Result(error_code=0, error_msg='')


def main():
    rclpy.init()
    node = MockNav2Server()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
