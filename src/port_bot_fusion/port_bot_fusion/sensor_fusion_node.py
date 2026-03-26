"""
Basic sensor fusion node (Stage 1).

Combines odometry with IMU data using a complementary filter
to improve orientation estimation. This serves as the foundation
for the full Kalman filter implementation required in Stage 2.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class SensorFusionNode(Node):

    def __init__(self):
        super().__init__('sensor_fusion')

        self.declare_parameter('alpha', 0.98)
        self.declare_parameter('publish_rate', 50.0)

        self.alpha = self.get_parameter('alpha').value
        publish_rate = self.get_parameter('publish_rate').value

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.imu_theta = 0.0
        self.imu_omega = 0.0

        self.fused_x = 0.0
        self.fused_y = 0.0
        self.fused_theta = 0.0

        self.fused_pub = self.create_publisher(Odometry, 'odom/fused', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, 'odom/wheel', self._odom_cb, 10)
        self.create_subscription(Imu, 'imu/data', self._imu_cb, 10)

        self.timer = self.create_timer(1.0 / publish_rate, self._fuse)
        self.get_logger().info(
            f'Sensor fusion initialized (complementary filter, alpha={self.alpha})'
        )

    def _odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_theta = 2.0 * math.atan2(q.z, q.w)

    def _imu_cb(self, msg: Imu):
        q = msg.orientation
        self.imu_theta = 2.0 * math.atan2(q.z, q.w)
        self.imu_omega = msg.angular_velocity.z

    def _fuse(self):
        self.fused_x = self.odom_x
        self.fused_y = self.odom_y
        self.fused_theta = (
            self.alpha * self.odom_theta +
            (1.0 - self.alpha) * self.imu_theta
        )
        self.fused_theta = math.atan2(
            math.sin(self.fused_theta), math.cos(self.fused_theta)
        )

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.fused_x
        odom.pose.pose.position.y = self.fused_y
        odom.pose.pose.orientation.z = math.sin(self.fused_theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.fused_theta / 2.0)
        self.fused_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.fused_x
        t.transform.translation.y = self.fused_y
        t.transform.rotation.z = math.sin(self.fused_theta / 2.0)
        t.transform.rotation.w = math.cos(self.fused_theta / 2.0)
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
