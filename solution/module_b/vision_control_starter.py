#!/usr/bin/env python3
"""Module B: Vision-based target tracking controller with damping and hardware safety.

Tracks the moving green cube in sample_path.mp4, publishes geometry_msgs/Twist
commands on /cmd_vel within declared velocity limits, prevents center jitter
with a smooth deadband + PD + EMA damping controller, reduces forward speed
during sharp turns, enforces /manual_override (std_msgs/Bool), and guarantees a
0.5-second safety watchdog stop when camera frames stall or the video ends.
"""

import os
import time

# Use XWayland (xcb) for OpenCV Qt5 HighGUI on Wayland desktops so GUI event
# processing via cv2.waitKey does not stall on Wayland QSocketNotifier errors.
if os.environ.get('DISPLAY') and 'QT_QPA_PLATFORM' not in os.environ:
    os.environ['QT_QPA_PLATFORM'] = 'xcb'

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool


class VisionControlNode(Node):
    """Perception-to-control ROS 2 node with manual override and 0.5s watchdog."""

    def __init__(self):
        super().__init__('vision_control_node')

        default_video = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), 'sample_path.mp4'
        )
        self.declare_parameter('video_path', default_video)
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('deadband_px', 20.0)
        self.declare_parameter('kp_angular', 1.0)
        self.declare_parameter('kd_angular', 0.05)
        self.declare_parameter('smoothing_alpha', 0.35)
        self.declare_parameter('turn_speed_reduction', 0.75)
        self.declare_parameter('min_contour_area', 500.0)
        self.declare_parameter('watchdog_timeout', 0.45)
        self.declare_parameter('freeze_feed', False)
        self.declare_parameter('show_debug_window', False)

        self.video_path = str(self.get_parameter('video_path').value)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.deadband_px = float(self.get_parameter('deadband_px').value)
        self.kp_angular = float(self.get_parameter('kp_angular').value)
        self.kd_angular = float(self.get_parameter('kd_angular').value)
        self.smoothing_alpha = float(self.get_parameter('smoothing_alpha').value)
        self.turn_speed_reduction = float(
            self.get_parameter('turn_speed_reduction').value
        )
        self.min_contour_area = float(self.get_parameter('min_contour_area').value)
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        self.show_debug_window = bool(self.get_parameter('show_debug_window').value)

        # HSV bounds verified against sample_path.mp4 (green cube vs blue sphere & orange cylinder)
        self.hsv_lower = np.array([35, 60, 60], dtype=np.uint8)
        self.hsv_upper = np.array([85, 255, 255], dtype=np.uint8)
        self.morph_kernel = np.ones((3, 3), dtype=np.uint8)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.override_sub = self.create_subscription(
            Bool, '/manual_override', self.manual_override_callback, 10
        )

        # Safety & controller state
        self.manual_override = False
        self.watchdog_triggered = False
        self.video_ended = False
        self.prev_error = 0.0
        self.smoothed_linear = 0.0
        self.smoothed_angular = 0.0
        self.frame_dt = 1.0 / 30.0
        self.last_frame_time = time.monotonic()
        self.window_name = 'Vision Control Debug'
        self.latest_vis_frame = None
        self.window_opened = False

        self.cap = cv2.VideoCapture(self.video_path)
        if not self.cap.isOpened():
            self.get_logger().error(
                f'Failed to open video file: {self.video_path}. Robot will remain stopped.'
            )
            self.watchdog_triggered = True
            self.publish_stop()
        else:
            fps = self.cap.get(cv2.CAP_PROP_FPS)
            if fps and fps > 1.0:
                self.frame_dt = 1.0 / fps
            self.get_logger().info(
                f'VisionControlNode started on {self.video_path} '
                f'(fps={1.0/self.frame_dt:.1f}, max_lin={self.max_linear_vel}, '
                f'max_ang={self.max_angular_vel}, watchdog={self.watchdog_timeout}s).'
            )

        self.frame_timer = self.create_timer(self.frame_dt, self.process_frame)
        self.watchdog_timer = self.create_timer(0.02, self.watchdog_callback)

    def publish_stop(self):
        """Immediately publish zero linear and angular velocity."""
        self._safe_publish(Twist())

    def _safe_publish(self, cmd: Twist):
        """Publish Twist safely if ROS 2 context is still active."""
        if not rclpy.ok():
            return
        try:
            self.cmd_pub.publish(cmd)
        except RCLError:
            pass

    def reset_controller_state(self):
        """Reset smoothing and derivative memory to prevent jump on resume."""
        self.prev_error = 0.0
        self.smoothed_linear = 0.0
        self.smoothed_angular = 0.0

    def manual_override_callback(self, msg: Bool):
        """Halt immediately when /manual_override is True; resume when False."""
        new_state = bool(msg.data)
        if new_state == self.manual_override:
            if new_state:
                self.publish_stop()
            return

        self.manual_override = new_state
        if self.manual_override:
            self.reset_controller_state()
            self.publish_stop()
            self.get_logger().warn(
                'Manual override ACTIVE (True): publishing immediate 0.0 stop.'
            )
        else:
            self.get_logger().info(
                'Manual override RELEASED (False): resuming autonomous control.'
            )

    def watchdog_callback(self):
        """Stop the robot within 0.5s if frames stop arriving or the video ends."""
        elapsed = time.monotonic() - self.last_frame_time
        if elapsed >= self.watchdog_timeout:
            if not self.watchdog_triggered:
                self.watchdog_triggered = True
                self.reset_controller_state()
                self.get_logger().warn(
                    f'Safety watchdog triggered ({elapsed:.3f}s without new frames): '
                    'halting robot.'
                )
            # Keep publishing zero Twist so the robot stays stopped safely
            self.publish_stop()

    def detect_target_centroid(self, frame):
        """Segment the green target cube and return (found, cx, cy, area)."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.morph_kernel)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        if not contours:
            return False, 0.0, 0.0, 0.0

        largest = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(largest))
        if area < self.min_contour_area:
            return False, 0.0, 0.0, area

        moments = cv2.moments(largest)
        if moments['m00'] <= 0.0:
            return False, 0.0, 0.0, area

        cx = moments['m10'] / moments['m00']
        cy = moments['m01'] / moments['m00']
        return True, cx, cy, area

    def compute_control(self, cx: float, width: int) -> Twist:
        """Compute damped, deadbanded Twist command with sharp-turn slowdown."""
        half_w = width / 2.0
        pixel_error = cx - half_w

        # Smooth center deadband: zero output inside deadband, continuous outside
        if abs(pixel_error) <= self.deadband_px:
            norm_error = 0.0
        else:
            sign = 1.0 if pixel_error > 0.0 else -1.0
            usable_span = max(half_w - self.deadband_px, 1.0)
            norm_error = sign * (abs(pixel_error) - self.deadband_px) / usable_span

        # PD-style steering (target right of center -> negative angular.z to turn right)
        d_error = (norm_error - self.prev_error) / max(self.frame_dt, 1e-3)
        self.prev_error = norm_error

        raw_angular = -(self.kp_angular * norm_error + self.kd_angular * d_error)
        raw_angular = float(
            np.clip(raw_angular, -self.max_angular_vel, self.max_angular_vel)
        )

        # Low-pass EMA smoothing for angular velocity
        alpha = float(np.clip(self.smoothing_alpha, 0.05, 1.0))
        self.smoothed_angular = (
            alpha * raw_angular + (1.0 - alpha) * self.smoothed_angular
        )
        if norm_error == 0.0 and abs(self.smoothed_angular) < 1e-3:
            self.smoothed_angular = 0.0
        self.smoothed_angular = float(
            np.clip(self.smoothed_angular, -self.max_angular_vel, self.max_angular_vel)
        )

        # Reduce forward speed proportionally as steering effort increases
        turn_ratio = abs(self.smoothed_angular) / max(self.max_angular_vel, 1e-6)
        speed_scale = max(1.0 - self.turn_speed_reduction * turn_ratio, 0.15)
        target_linear = self.max_linear_vel * speed_scale
        self.smoothed_linear = (
            alpha * target_linear + (1.0 - alpha) * self.smoothed_linear
        )
        self.smoothed_linear = float(
            np.clip(self.smoothed_linear, 0.0, self.max_linear_vel)
        )

        cmd = Twist()
        cmd.linear.x = self.smoothed_linear
        cmd.angular.z = self.smoothed_angular
        return cmd

    def process_frame(self):
        """Read next frame, update watchdog timestamp, and publish /cmd_vel."""
        if bool(self.get_parameter('freeze_feed').value):
            # Simulated frame stall for watchdog testing: do not read or refresh timestamp
            return

        if not self.cap.isOpened():
            self.publish_stop()
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            if not self.video_ended:
                self.video_ended = True
                self.get_logger().info(
                    'Video stream ended; waiting for 0.5s watchdog stop.'
                )
            return

        # Valid frame arrived: refresh watchdog timestamp
        self.last_frame_time = time.monotonic()
        if self.watchdog_triggered:
            self.watchdog_triggered = False

        # Manual override suppresses all autonomous movement commands
        if self.manual_override:
            self.publish_stop()
            self._render_debug_overlay(frame, Twist(), status_note='MANUAL OVERRIDE')
            return

        _, w, _ = frame.shape
        found, cx, cy, _ = self.detect_target_centroid(frame)
        if not found:
            self.reset_controller_state()
            self.publish_stop()
            self._render_debug_overlay(frame, Twist(), status_note='TARGET LOST')
            return

        cmd = self.compute_control(cx, w)
        self._safe_publish(cmd)
        self._render_debug_overlay(frame, cmd, found=True, cx=cx, cy=cy)

    def _render_debug_overlay(
        self, frame, cmd: Twist, found: bool = False, cx: float = 0.0, cy: float = 0.0, status_note: str = ''
    ):
        """Prepare annotated debug frame without blocking timer callbacks."""
        if not (self.show_debug_window and os.environ.get('DISPLAY')):
            return

        vis = frame.copy()
        h_img, w_img, _ = vis.shape
        cv2.line(vis, (w_img // 2, 0), (w_img // 2, h_img), (255, 255, 0), 1)
        cv2.rectangle(
            vis,
            (int(w_img // 2 - self.deadband_px), 0),
            (int(w_img // 2 + self.deadband_px), h_img),
            (200, 200, 0),
            1,
        )
        if found:
            cv2.circle(vis, (int(round(cx)), int(round(cy))), 7, (0, 0, 255), -1)

        label = f'v={cmd.linear.x:.2f} m/s  w={cmd.angular.z:+.2f} rad/s'
        if status_note:
            label = f'{label}  [{status_note}]'
        cv2.putText(
            vis,
            label,
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 0) if not status_note else (0, 165, 255),
            2,
        )
        self.latest_vis_frame = vis

    def pump_debug_window(self):
        """Display latest frame and process Qt5 GUI events continuously."""
        if not (self.show_debug_window and os.environ.get('DISPLAY')):
            return
        if self.window_opened:
            try:
                if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
                    self.get_logger().info('Debug window closed by user.')
                    self.show_debug_window = False
                    return
            except cv2.error:
                self.get_logger().info('Debug window closed by user.')
                self.show_debug_window = False
                return
        if self.latest_vis_frame is not None:
            frame_to_show = self.latest_vis_frame
            if self.watchdog_triggered:
                frame_to_show = frame_to_show.copy()
                cv2.putText(
                    frame_to_show,
                    'WATCHDOG STOP (0.00 m/s)',
                    (15, 62),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 0, 255),
                    2,
                )
            cv2.imshow(self.window_name, frame_to_show)
            self.window_opened = True
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord('q')):
            self.get_logger().info('Debug window closed via key press.')
            if rclpy.ok():
                rclpy.shutdown()

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        if self.show_debug_window:
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        if node.show_debug_window and os.environ.get('DISPLAY'):
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.01)
                node.pump_debug_window()
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
