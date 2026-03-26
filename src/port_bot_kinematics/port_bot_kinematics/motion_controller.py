"""
Proportional motion controller that drives the AMR toward a target (x, y, theta).

Subscribes to current odometry and a target pose, publishes cmd_vel commands.
Uses a simple proportional controller with separate linear and angular gains.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        self.declare_parameter('kp_linear', 0.5)
        self.declare_parameter('kp_angular', 1.0)
        self.declare_parameter('max_linear_vel', 0.3)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('goal_tolerance', 0.05)
        self.declare_parameter('control_rate', 20.0)

        self.kp_lin = self.get_parameter('kp_linear').value
        self.kp_ang = self.get_parameter('kp_angular').value
        self.max_lin = self.get_parameter('max_linear_vel').value
        self.max_ang = self.get_parameter('max_angular_vel').value
        self.tolerance = self.get_parameter('goal_tolerance').value
        control_rate = self.get_parameter('control_rate').value

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0

        self.target_x = None
        self.target_y = None
        self.target_theta = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self._odom_callback, 10
        )
        self.target_sub = self.create_subscription(
            Pose2D, 'target_pose', self._target_callback, 10
        )

        self.timer = self.create_timer(1.0 / control_rate, self._control_loop)
        self.get_logger().info('Motion controller initialized')

    def _odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_theta = 2.0 * math.atan2(q.z, q.w)

    def _target_callback(self, msg: Pose2D):
        self.target_x = msg.x
        self.target_y = msg.y
        self.target_theta = msg.theta
        self.get_logger().info(
            f'New target: ({self.target_x:.2f}, {self.target_y:.2f}, '
            f'{math.degrees(self.target_theta):.1f}°)'
        )

    def _control_loop(self):
        if self.target_x is None:
            return

        dx = self.target_x - self.current_x
        dy = self.target_y - self.current_y
        distance = math.hypot(dx, dy)

        cmd = Twist()

        if distance < self.tolerance:
            angle_error = self._normalize_angle(
                self.target_theta - self.current_theta
            )
            if abs(angle_error) > self.tolerance:
                cmd.angular.z = self._clamp(
                    self.kp_ang * angle_error, -self.max_ang, self.max_ang
                )
            else:
                self.get_logger().info('Goal reached!')
                self.target_x = None
        else:
            desired_heading = math.atan2(dy, dx)
            angle_error = self._normalize_angle(
                desired_heading - self.current_theta
            )
            cmd.linear.x = self._clamp(
                self.kp_lin * distance, -self.max_lin, self.max_lin
            )
            cmd.angular.z = self._clamp(
                self.kp_ang * angle_error, -self.max_ang, self.max_ang
            )

            if abs(angle_error) > math.pi / 4:
                cmd.linear.x *= 0.3

        self.cmd_pub.publish(cmd)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value: float, min_val: float, max_val: float) -> float:
        return max(min_val, min(max_val, value))


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
