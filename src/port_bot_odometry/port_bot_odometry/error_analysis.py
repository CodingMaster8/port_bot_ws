"""
Odometry error analysis node.

Compares odometry-estimated position against a ground-truth source
(e.g., OptiTrack / manual measurement) to characterize systematic
and random errors in the odometry pipeline.

Publishes cumulative error metrics for the final report.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D


class ErrorAnalysis(Node):

    def __init__(self):
        super().__init__('error_analysis')

        self.declare_parameter('analysis_rate', 10.0)

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0

        self.gt_x = 0.0
        self.gt_y = 0.0
        self.gt_theta = 0.0

        self.error_samples = []
        self.cumulative_distance = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0

        self.create_subscription(
            Odometry, 'odom/wheel', self._odom_callback, 10
        )
        self.create_subscription(
            Pose2D, 'ground_truth', self._gt_callback, 10
        )

        analysis_rate = self.get_parameter('analysis_rate').value
        self.timer = self.create_timer(1.0 / analysis_rate, self._analyze)

        self.get_logger().info('Error analysis node initialized')

    def _odom_callback(self, msg: Odometry):
        dx = msg.pose.pose.position.x - self.prev_x
        dy = msg.pose.pose.position.y - self.prev_y
        self.cumulative_distance += math.hypot(dx, dy)

        self.prev_x = msg.pose.pose.position.x
        self.prev_y = msg.pose.pose.position.y

        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_theta = 2.0 * math.atan2(q.z, q.w)

    def _gt_callback(self, msg: Pose2D):
        self.gt_x = msg.x
        self.gt_y = msg.y
        self.gt_theta = msg.theta

    def _analyze(self):
        linear_error = math.hypot(
            self.odom_x - self.gt_x, self.odom_y - self.gt_y
        )
        angular_error = abs(self._normalize_angle(
            self.odom_theta - self.gt_theta
        ))

        self.error_samples.append({
            'linear': linear_error,
            'angular': angular_error,
            'distance': self.cumulative_distance,
        })

        if len(self.error_samples) % 100 == 0 and self.error_samples:
            avg_lin = sum(s['linear'] for s in self.error_samples) / len(self.error_samples)
            avg_ang = sum(s['angular'] for s in self.error_samples) / len(self.error_samples)
            self.get_logger().info(
                f'Samples: {len(self.error_samples)} | '
                f'Avg linear error: {avg_lin:.4f} m | '
                f'Avg angular error: {math.degrees(avg_ang):.2f}° | '
                f'Distance traveled: {self.cumulative_distance:.2f} m'
            )

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = ErrorAnalysis()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
