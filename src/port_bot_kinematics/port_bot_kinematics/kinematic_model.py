"""
Differential-drive kinematic model for the AMR.

Publishes odometry from wheel velocities using the forward kinematics
of a differential-drive robot:
    v = (v_r + v_l) / 2
    omega = (v_r - v_l) / L
where L is the wheel separation.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


class KinematicModel(Node):

    def __init__(self):
        super().__init__('kinematic_model')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.3)
        self.declare_parameter('publish_rate', 50.0)

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        publish_rate = self.get_parameter('publish_rate').value

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_linear = 0.0
        self.v_angular = 0.0

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel', self._cmd_vel_callback, 10
        )

        self.dt = 1.0 / publish_rate
        self.timer = self.create_timer(self.dt, self._update)

        self.get_logger().info(
            f'Kinematic model initialized: R={self.wheel_radius}, '
            f'L={self.wheel_separation}'
        )

    def _cmd_vel_callback(self, msg: Twist):
        self.v_linear = msg.linear.x
        self.v_angular = msg.angular.z

    def _update(self):
        self.x += self.v_linear * math.cos(self.theta) * self.dt
        self.y += self.v_linear * math.sin(self.theta) * self.dt
        self.theta += self.v_angular * self.dt
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self._publish_odometry()
        self._broadcast_tf()

    def _publish_odometry(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        odom.twist.twist.linear.x = self.v_linear
        odom.twist.twist.angular.z = self.v_angular

        self.odom_pub.publish(odom)

    def _broadcast_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        t.transform.rotation.w = math.cos(self.theta / 2.0)

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = KinematicModel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
