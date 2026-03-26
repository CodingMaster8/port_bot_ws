"""
Extended Kalman Filter (EKF) skeleton for Stage 2.

This module provides the mathematical foundation for the manual EKF
implementation required by the specification. In Stage 1, it is not
actively used but is provided as a scaffold for the team to build upon.

State vector: [x, y, theta]
Control input: [v, omega]
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class ExtendedKalmanFilter:
    """Manual EKF implementation (no external filter libraries)."""

    def __init__(self, dt: float = 0.02):
        self.dt = dt
        self.state = np.zeros(3)  # [x, y, theta]
        self.P = np.eye(3) * 0.1  # state covariance

        self.Q = np.diag([0.01, 0.01, 0.005])  # process noise
        self.R_odom = np.diag([0.05, 0.05, 0.02])  # odometry measurement noise
        self.R_imu = np.array([[0.01]])  # IMU measurement noise (theta only)

    def predict(self, v: float, omega: float):
        """Prediction step using differential-drive motion model."""
        theta = self.state[2]
        dx = v * math.cos(theta) * self.dt
        dy = v * math.sin(theta) * self.dt
        dtheta = omega * self.dt

        self.state[0] += dx
        self.state[1] += dy
        self.state[2] += dtheta
        self.state[2] = math.atan2(
            math.sin(self.state[2]), math.cos(self.state[2])
        )

        F = np.array([
            [1, 0, -v * math.sin(theta) * self.dt],
            [0, 1,  v * math.cos(theta) * self.dt],
            [0, 0, 1],
        ])

        self.P = F @ self.P @ F.T + self.Q

    def update_odometry(self, z_odom: np.ndarray):
        """Update step with odometry measurement [x, y, theta]."""
        H = np.eye(3)
        y = z_odom - self.state
        y[2] = math.atan2(math.sin(y[2]), math.cos(y[2]))

        S = H @ self.P @ H.T + self.R_odom
        K = self.P @ H.T @ np.linalg.inv(S)

        self.state += K @ y
        self.state[2] = math.atan2(
            math.sin(self.state[2]), math.cos(self.state[2])
        )
        self.P = (np.eye(3) - K @ H) @ self.P

    def update_imu(self, z_theta: float):
        """Update step with IMU orientation measurement."""
        H = np.array([[0, 0, 1]])
        y = np.array([z_theta - self.state[2]])
        y[0] = math.atan2(math.sin(y[0]), math.cos(y[0]))

        S = H @ self.P @ H.T + self.R_imu
        K = self.P @ H.T @ np.linalg.inv(S)

        self.state += (K @ y).flatten()
        self.state[2] = math.atan2(
            math.sin(self.state[2]), math.cos(self.state[2])
        )
        self.P = (np.eye(3) - K @ H) @ self.P


class KalmanFilterNode(Node):
    """
    ROS2 node wrapping the EKF.
    Placeholder for Stage 2 -- subscribes to odometry and IMU,
    publishes fused pose estimate.
    """

    def __init__(self):
        super().__init__('kalman_filter')

        self.declare_parameter('dt', 0.02)
        dt = self.get_parameter('dt').value

        self.ekf = ExtendedKalmanFilter(dt=dt)

        self.fused_pub = self.create_publisher(Odometry, 'odom/ekf', 10)
        self.create_subscription(Odometry, 'odom/wheel', self._odom_cb, 10)
        self.create_subscription(Imu, 'imu/data', self._imu_cb, 10)

        self.v = 0.0
        self.omega = 0.0

        self.timer = self.create_timer(dt, self._step)
        self.get_logger().info('EKF node initialized (Stage 2 scaffold)')

    def _odom_cb(self, msg: Odometry):
        self.v = msg.twist.twist.linear.x
        self.omega = msg.twist.twist.angular.z

        q = msg.pose.pose.orientation
        theta = 2.0 * math.atan2(q.z, q.w)
        z = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            theta,
        ])
        self.ekf.update_odometry(z)

    def _imu_cb(self, msg: Imu):
        q = msg.orientation
        theta = 2.0 * math.atan2(q.z, q.w)
        self.ekf.update_imu(theta)

    def _step(self):
        self.ekf.predict(self.v, self.omega)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(self.ekf.state[0])
        odom.pose.pose.position.y = float(self.ekf.state[1])
        odom.pose.pose.orientation.z = math.sin(self.ekf.state[2] / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.ekf.state[2] / 2.0)
        self.fused_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = KalmanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
