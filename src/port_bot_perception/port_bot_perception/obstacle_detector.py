"""
Obstacle detector node.

Monitors filtered LiDAR scans and determines if there is an obstacle
within a configurable danger zone. Publishes a boolean flag and the
closest obstacle distance for the navigation stack.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64
from geometry_msgs.msg import Twist


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')

        self.declare_parameter('danger_distance', 0.4)
        self.declare_parameter('warning_distance', 0.8)
        self.declare_parameter('front_angle_range', 1.0)  # radians, +/- from center
        self.declare_parameter('emergency_stop', True)

        self.danger_dist = self.get_parameter('danger_distance').value
        self.warning_dist = self.get_parameter('warning_distance').value
        self.front_angle = self.get_parameter('front_angle_range').value
        self.emergency_stop = self.get_parameter('emergency_stop').value

        self.obstacle_pub = self.create_publisher(Bool, 'obstacle/detected', 10)
        self.distance_pub = self.create_publisher(Float64, 'obstacle/distance', 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.create_subscription(
            LaserScan, 'scan/filtered', self._scan_callback, 10
        )

        self.get_logger().info(
            f'Obstacle detector: danger={self.danger_dist}m, '
            f'warning={self.warning_dist}m'
        )

    def _scan_callback(self, msg: LaserScan):
        min_front_dist = float('inf')
        n_ranges = len(msg.ranges)

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) <= self.front_angle:
                if not (math.isnan(r) or math.isinf(r)):
                    min_front_dist = min(min_front_dist, r)

        obstacle_detected = min_front_dist < self.warning_dist

        det_msg = Bool()
        det_msg.data = obstacle_detected
        self.obstacle_pub.publish(det_msg)

        dist_msg = Float64()
        dist_msg.data = min_front_dist if min_front_dist != float('inf') else -1.0
        self.distance_pub.publish(dist_msg)

        if self.emergency_stop and min_front_dist < self.danger_dist:
            stop_cmd = Twist()
            self.cmd_pub.publish(stop_cmd)
            self.get_logger().warn(
                f'EMERGENCY STOP: obstacle at {min_front_dist:.2f}m'
            )


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
