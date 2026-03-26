"""
Encoder reader node.

Reads raw encoder ticks from the hardware interface and publishes
wheel velocities (rad/s) for left and right wheels.
Adapt the subscription topic to match your specific hardware driver.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32


class EncoderReader(Node):

    def __init__(self):
        super().__init__('encoder_reader')

        self.declare_parameter('ticks_per_revolution', 1440)
        self.declare_parameter('publish_rate', 50.0)

        self.ticks_per_rev = self.get_parameter('ticks_per_revolution').value
        publish_rate = self.get_parameter('publish_rate').value

        self.left_ticks = 0
        self.right_ticks = 0
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0

        self.left_vel_pub = self.create_publisher(
            Float64, 'wheel/left_velocity', 10
        )
        self.right_vel_pub = self.create_publisher(
            Float64, 'wheel/right_velocity', 10
        )

        self.left_enc_sub = self.create_subscription(
            Int32, 'encoder/left_ticks', self._left_callback, 10
        )
        self.right_enc_sub = self.create_subscription(
            Int32, 'encoder/right_ticks', self._right_callback, 10
        )

        self.dt = 1.0 / publish_rate
        self.timer = self.create_timer(self.dt, self._compute_velocity)

        self.get_logger().info(
            f'Encoder reader initialized: {self.ticks_per_rev} ticks/rev'
        )

    def _left_callback(self, msg: Int32):
        self.left_ticks = msg.data

    def _right_callback(self, msg: Int32):
        self.right_ticks = msg.data

    def _compute_velocity(self):
        import math

        delta_left = self.left_ticks - self.prev_left_ticks
        delta_right = self.right_ticks - self.prev_right_ticks

        self.prev_left_ticks = self.left_ticks
        self.prev_right_ticks = self.right_ticks

        left_rad_s = (delta_left / self.ticks_per_rev) * 2.0 * math.pi / self.dt
        right_rad_s = (delta_right / self.ticks_per_rev) * 2.0 * math.pi / self.dt

        left_msg = Float64()
        left_msg.data = left_rad_s
        self.left_vel_pub.publish(left_msg)

        right_msg = Float64()
        right_msg.data = right_rad_s
        self.right_vel_pub.publish(right_msg)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
