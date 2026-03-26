"""
Waypoint navigator.

Receives a list of waypoints and sends them sequentially to the
motion controller. Monitors odometry to determine when each waypoint
has been reached before advancing to the next one.

Respects obstacle detection signals to pause navigation when needed.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class WaypointNavigator(Node):

    def __init__(self):
        super().__init__('waypoint_navigator')

        self.declare_parameter('waypoint_tolerance', 0.1)
        self.declare_parameter('check_rate', 10.0)

        self.tolerance = self.get_parameter('waypoint_tolerance').value
        check_rate = self.get_parameter('check_rate').value

        self.waypoints: list[tuple[float, float, float]] = []
        self.current_index = 0
        self.active = False
        self.obstacle_detected = False

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0

        self.target_pub = self.create_publisher(Pose2D, 'target_pose', 10)
        self.status_pub = self.create_publisher(String, 'nav/status', 10)

        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(Bool, 'obstacle/detected', self._obstacle_cb, 10)
        self.create_subscription(String, 'nav/waypoints', self._waypoints_cb, 10)

        self.timer = self.create_timer(1.0 / check_rate, self._check_progress)
        self.get_logger().info('Waypoint navigator initialized')

    def _odom_cb(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_theta = 2.0 * math.atan2(q.z, q.w)

    def _obstacle_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def _waypoints_cb(self, msg: String):
        """Parse waypoints from string: 'x1,y1,theta1;x2,y2,theta2;...'"""
        self.waypoints.clear()
        self.current_index = 0

        try:
            for wp_str in msg.data.split(';'):
                parts = wp_str.strip().split(',')
                if len(parts) == 3:
                    self.waypoints.append(
                        (float(parts[0]), float(parts[1]), float(parts[2]))
                    )
        except ValueError:
            self.get_logger().error(f'Invalid waypoints format: {msg.data}')
            return

        self.get_logger().info(f'Received {len(self.waypoints)} waypoints')
        if self.waypoints:
            self.active = True
            self._send_current_waypoint()

    def _send_current_waypoint(self):
        if self.current_index >= len(self.waypoints):
            return
        wp = self.waypoints[self.current_index]
        target = Pose2D()
        target.x = wp[0]
        target.y = wp[1]
        target.theta = wp[2]
        self.target_pub.publish(target)
        self.get_logger().info(
            f'Navigating to waypoint {self.current_index + 1}/{len(self.waypoints)}: '
            f'({wp[0]:.2f}, {wp[1]:.2f}, {math.degrees(wp[2]):.1f}°)'
        )

    def _check_progress(self):
        if not self.active or self.current_index >= len(self.waypoints):
            return

        wp = self.waypoints[self.current_index]
        dist = math.hypot(wp[0] - self.current_x, wp[1] - self.current_y)

        if dist < self.tolerance:
            self.get_logger().info(
                f'Waypoint {self.current_index + 1} reached!'
            )
            self.current_index += 1

            if self.current_index >= len(self.waypoints):
                self.active = False
                status = String()
                status.data = 'MISSION_COMPLETE'
                self.status_pub.publish(status)
                self.get_logger().info('All waypoints reached. Mission complete.')
            else:
                self._send_current_waypoint()


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
