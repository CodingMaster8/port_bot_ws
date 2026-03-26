"""
LiDAR scan processor.

Filters raw LaserScan data, removes invalid readings, and publishes
a cleaned scan. Also extracts closest-point information per angular
sector for use in obstacle avoidance.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64


class LidarProcessor(Node):

    def __init__(self):
        super().__init__('lidar_processor')

        self.declare_parameter('min_range', 0.1)
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('num_sectors', 8)

        self.min_range = self.get_parameter('min_range').value
        self.max_range = self.get_parameter('max_range').value
        self.num_sectors = self.get_parameter('num_sectors').value

        self.filtered_pub = self.create_publisher(
            LaserScan, 'scan/filtered', 10
        )
        self.min_distance_pub = self.create_publisher(
            Float64, 'scan/min_distance', 10
        )

        self.create_subscription(
            LaserScan, 'scan', self._scan_callback, 10
        )

        self.get_logger().info('LiDAR processor initialized')

    def _scan_callback(self, msg: LaserScan):
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = self.min_range
        filtered.range_max = self.max_range

        filtered.ranges = []
        min_dist = float('inf')

        for r in msg.ranges:
            if math.isnan(r) or math.isinf(r):
                filtered.ranges.append(float('inf'))
            elif r < self.min_range or r > self.max_range:
                filtered.ranges.append(float('inf'))
            else:
                filtered.ranges.append(r)
                if r < min_dist:
                    min_dist = r

        self.filtered_pub.publish(filtered)

        dist_msg = Float64()
        dist_msg.data = min_dist if min_dist != float('inf') else -1.0
        self.min_distance_pub.publish(dist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
