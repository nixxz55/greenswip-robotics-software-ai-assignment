#!/usr/bin/env python3
"""Module C: Nav2 Simple Commander 3-waypoint mission with /pause_nav interrupt.

Executes a 3-waypoint mission in the 'map' frame using BasicNavigator.
Monitors /pause_nav (std_msgs/Bool):
  - When True is received, immediately cancels any active navigation task and
    logs a clear warning without sending further goals while paused.
  - When False is later received (if wait_for_resume is True), safely resumes
    only the remaining unvisited waypoints while clearly reporting the prior
    cancellation event (never silently reporting success after cancellation).
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool


def make_waypoint(navigator: BasicNavigator, x: float, y: float, yaw_rad: float) -> PoseStamped:
    """Create a PoseStamped waypoint in the map frame."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(0.5 * yaw_rad)
    pose.pose.orientation.w = math.cos(0.5 * yaw_rad)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.declare_parameter('wait_for_resume', True)
    wait_for_resume = bool(navigator.get_parameter('wait_for_resume').value)

    pause_state = {'paused': False, 'cancel_requested': False}

    def pause_callback(msg: Bool):
        new_paused = bool(msg.data)
        if new_paused and not pause_state['paused']:
            pause_state['paused'] = True
            pause_state['cancel_requested'] = True
            navigator.get_logger().warn(
                'Received /pause_nav=True! Triggering immediate task cancellation.'
            )
        elif not new_paused and pause_state['paused']:
            pause_state['paused'] = False
            navigator.get_logger().info(
                'Received /pause_nav=False: pause cleared.'
            )

    # Attach subscription directly to BasicNavigator so isTaskComplete() spin_until_future_complete
    # processes /pause_nav callbacks promptly without nested executor deadlock.
    navigator.create_subscription(Bool, '/pause_nav', pause_callback, 10)

    try:
        initial_pose = make_waypoint(navigator, 0.0, 0.0, 0.0)
        navigator.setInitialPose(initial_pose)
        navigator.waitUntilNav2Active(localizer='amcl')

        # Three Ackermann-feasible waypoints in the map frame (R_curve >> 1.2 m)
        all_waypoints = [
            make_waypoint(navigator, 2.5, 0.5, 0.35),
            make_waypoint(navigator, 5.0, 2.2, 0.80),
            make_waypoint(navigator, 6.5, 5.0, 1.40),
        ]
        remaining_waypoints = list(all_waypoints)
        was_canceled = False
        final_result = TaskResult.UNKNOWN
        last_log_t = 0.0

        while remaining_waypoints and rclpy.ok():
            # Do not send navigation commands while paused
            if pause_state['paused']:
                navigator.get_logger().warn(
                    f'Navigation paused ({len(remaining_waypoints)} waypoint(s) remaining). '
                    'Waiting for /pause_nav=False without sending goals.'
                )
                while pause_state['paused'] and rclpy.ok():
                    rclpy.spin_once(navigator, timeout_sec=0.1)
                if not rclpy.ok():
                    break

            for pose in remaining_waypoints:
                pose.header.stamp = navigator.get_clock().now().to_msg()

            pause_state['cancel_requested'] = False
            navigator.get_logger().info(
                f'Starting navigation through {len(remaining_waypoints)} waypoint(s) in map frame.'
            )
            accepted = navigator.goThroughPoses(remaining_waypoints)
            if not accepted:
                navigator.get_logger().error('Navigation goal was rejected by server!')
                final_result = TaskResult.FAILED
                break

            poses_left = len(remaining_waypoints)
            while not navigator.isTaskComplete() and rclpy.ok():
                feedback = navigator.getFeedback()
                if feedback is not None:
                    poses_left = max(1, min(len(remaining_waypoints), int(feedback.number_of_poses_remaining)))
                    now_t = time.monotonic()
                    if now_t - last_log_t >= 1.0:
                        last_log_t = now_t
                        cur = feedback.current_pose.pose.position
                        navigator.get_logger().info(
                            f'Pose=({cur.x:.2f}, {cur.y:.2f}), '
                            f'dist_remaining={feedback.distance_remaining:.2f} m, '
                            f'waypoints_remaining={poses_left}'
                        )

                if pause_state['cancel_requested']:
                    navigator.get_logger().warn(
                        'Canceling active navigation task immediately due to /pause_nav=True.'
                    )
                    navigator.cancelTask()
                    while not navigator.isTaskComplete() and rclpy.ok():
                        pass
                    pause_state['cancel_requested'] = False
                    was_canceled = True
                    break

            result = navigator.getResult()
            final_result = result

            if result == TaskResult.SUCCEEDED and not was_canceled:
                navigator.get_logger().info(
                    'Mission SUCCEEDED: all 3 waypoints reached without cancellation.'
                )
                remaining_waypoints = []
                break
            elif result == TaskResult.SUCCEEDED and was_canceled:
                navigator.get_logger().info(
                    'Resumed mission SUCCEEDED: remaining waypoints reached '
                    '(note: an earlier task segment was CANCELED due to /pause_nav).'
                )
                remaining_waypoints = []
                break
            elif result == TaskResult.CANCELED:
                remaining_waypoints = remaining_waypoints[-poses_left:]
                navigator.get_logger().warn(
                    f'Navigation task CANCELED! {len(remaining_waypoints)} waypoint(s) remain unvisited.'
                )
                if not wait_for_resume:
                    navigator.get_logger().warn(
                        'wait_for_resume is False -> exiting with CANCELED status.'
                    )
                    break
                navigator.get_logger().info(
                    'Holding position safely while paused. Publish /pause_nav=False to resume remaining waypoints.'
                )
                while pause_state['paused'] and rclpy.ok():
                    rclpy.spin_once(navigator, timeout_sec=0.1)
                if not rclpy.ok():
                    break
                navigator.get_logger().info(
                    f'Safe resumption triggered (/pause_nav=False): resuming {len(remaining_waypoints)} remaining waypoint(s).'
                )
            elif result == TaskResult.FAILED:
                navigator.get_logger().error('Navigation task FAILED!')
                break
            else:
                navigator.get_logger().warn(
                    f'Navigation task ended with unexpected status: {result}'
                )
                break

        if final_result == TaskResult.CANCELED:
            navigator.get_logger().warn('Final mission state: CANCELED (incomplete).')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        navigator.destroyNode()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
