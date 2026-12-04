#!/usr/bin/env python3
"""Fixed mock sensor publisher for Module A (Localization & Sensor Fusion).

Publishes:
  - /wheel/odom (nav_msgs/Odometry) at 20 Hz with consistent circular pose,
    valid normalized quaternion orientation, and non-zero twist covariances.
  - /imu/data (sensor_msgs/Imu) at 20 Hz.
  - Static TF transforms:
      base_footprint -> base_link (z = 0.15 m)
      base_link -> imu_link (zero-offset mounting assumption: x=0, y=0, z=0)
"""

import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class MockSensorPublisher(Node):
    """Publishes simulated wheel odometry, IMU measurements, and static TFs."""

    def __init__(self):
        super().__init__('mock_sensor_publisher')
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        now = self.get_clock().now().to_msg()

        # Static transform 1: base_footprint -> base_link (chassis height 0.15 m)
        t_base = TransformStamped()
        t_base.header.stamp = now
        t_base.header.frame_id = 'base_footprint'
        t_base.child_frame_id = 'base_link'
        t_base.transform.translation.z = 0.15
        t_base.transform.rotation.w = 1.0

        # Static transform 2: base_link -> imu_link
        # Assumption: exact IMU mounting offset is not specified in the brief,
        # so imu_link is placed at the base_link origin (0, 0, 0) aligned with
        # the robot body frame (identity rotation).
        t_imu = TransformStamped()
        t_imu.header.stamp = now
        t_imu.header.frame_id = 'base_link'
        t_imu.child_frame_id = 'imu_link'
        t_imu.transform.translation.x = 0.0
        t_imu.transform.translation.y = 0.0
        t_imu.transform.translation.z = 0.0
        t_imu.transform.rotation.w = 1.0

        # Send all static transforms together in one TFMessage so /tf_static
        # retains every transform for late-joining subscribers.
        self.tf_broadcaster.sendTransform([t_base, t_imu])

        self.t = 0.0
        self.dt = 0.05  # 20 Hz sensor update rate
        self.timer = self.create_timer(self.dt, self.publish_data)
        self.get_logger().info(
            'MockSensorPublisher started (20 Hz /wheel/odom & /imu/data, '
            'static TF: base_footprint -> base_link -> imu_link).'
        )

    def publish_data(self):
        """Publish synchronized 20 Hz wheel odometry and IMU data."""
        now = self.get_clock().now().to_msg()
        self.t += self.dt

        # Circular trajectory of radius R = v / omega = 0.4 / 0.2 = 2.0 m
        yaw = 0.2 * self.t

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 2.0 * math.sin(yaw)
        odom.pose.pose.position.y = 2.0 * (1.0 - math.cos(yaw))
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(0.5 * yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * yaw)

        odom.twist.twist.linear.x = 0.4
        odom.twist.twist.angular.z = 0.2

        # Pose covariances (x, y, yaw)
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.02

        # Twist covariances (vx, vyaw) so EKF receives valid velocity uncertainties
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[35] = 0.01
        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.angular_velocity.z = 0.2
        imu.linear_acceleration.x = 0.02
        imu.orientation.w = 1.0
        # Only angular_velocity.z has a valid specified covariance;
        # orientation_covariance and linear_acceleration_covariance remain 0.0
        # (unknown/untrusted) and are excluded in ekf_fixed.yaml.
        imu.angular_velocity_covariance[8] = 0.01
        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    node = MockSensorPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
