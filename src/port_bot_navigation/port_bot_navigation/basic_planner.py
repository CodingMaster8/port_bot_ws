"""
Basic path planner for Stage 1.

Generates a straight-line path between origin and destination,
subdivided into intermediate waypoints. This is the foundation
for more advanced planners in later stages (A*, RRT, etc.).
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from std_msgs.msg import String


class BasicPlanner(Node):

    def __init__(self):
        super().__init__('basic_planner')

        self.declare_parameter('waypoint_spacing', 0.5)

        self.spacing = self.get_parameter('waypoint_spacing').value

        self.waypoints_pub = self.create_publisher(String, 'nav/waypoints', 10)

        self.create_subscription(Pose2D, 'goal_pose', self._goal_cb, 10)

        self.origin_x = 0.0
        self.origin_y = 0.0

        self.get_logger().info('Basic planner initialized')

    def _goal_cb(self, msg: Pose2D):
        goal_x = msg.x
        goal_y = msg.y
        goal_theta = msg.theta

        distance = math.hypot(goal_x - self.origin_x, goal_y - self.origin_y)
        num_points = max(1, int(distance / self.spacing))

        waypoints = []
        for i in range(1, num_points + 1):
            t = i / num_points
            wx = self.origin_x + t * (goal_x - self.origin_x)
            wy = self.origin_y + t * (goal_y - self.origin_y)
            wtheta = goal_theta if i == num_points else math.atan2(
                goal_y - self.origin_y, goal_x - self.origin_x
            )
            waypoints.append(f'{wx:.3f},{wy:.3f},{wtheta:.3f}')

        wp_msg = String()
        wp_msg.data = ';'.join(waypoints)
        self.waypoints_pub.publish(wp_msg)

        self.get_logger().info(
            f'Planned {len(waypoints)} waypoints to '
            f'({goal_x:.2f}, {goal_y:.2f})'
        )

        self.origin_x = goal_x
        self.origin_y = goal_y


def main(args=None):
    rclpy.init(args=args)
    node = BasicPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
