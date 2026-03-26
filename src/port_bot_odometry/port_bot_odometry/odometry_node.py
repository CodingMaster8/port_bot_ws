"""
Odometry estimation node.

Computes the robot pose (x, y, theta) from wheel velocities
using differential-drive forward kinematics and publishes
nav_msgs/Odometry + TF broadcast.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdometryNode(Node):

    def __init__(self):
        super().__init__('odometry_node')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.3)
        self.declare_parameter('publish_rate', 50.0)

        self.R = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        publish_rate = self.get_parameter('publish_rate').value

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.left_vel = 0.0
        self.right_vel = 0.0

        self.odom_pub = self.create_publisher(Odometry, 'odom/wheel', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Float64, 'wheel/left_velocity', self._left_vel_cb, 10
        )
        self.create_subscription(
            Float64, 'wheel/right_velocity', self._right_vel_cb, 10
        )

        self.dt = 1.0 / publish_rate
        self.timer = self.create_timer(self.dt, self._update_odometry)

        self.get_logger().info('Odometry node initialized')

    def _left_vel_cb(self, msg: Float64):
        self.left_vel = msg.data

    def _right_vel_cb(self, msg: Float64):
        self.right_vel = msg.data

    def _update_odometry(self):
        v_left = self.left_vel * self.R
        v_right = self.right_vel * self.R

        v = (v_right + v_left) / 2.0
        omega = (v_right - v_left) / self.L

        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta += omega * self.dt
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = omega

        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        t.transform.rotation.w = math.cos(self.theta / 2.0)
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
