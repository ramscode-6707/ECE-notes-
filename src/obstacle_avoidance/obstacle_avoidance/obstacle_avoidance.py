import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.cmd_publisher = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.stop_distance = 0.70
        self.forward_speed = 0.25
        self.turn_speed = 0.80

        self.get_logger().info(
            'Obstacle avoidance node started.'
        )

    def get_sector_min(self, msg, min_angle, max_angle):

        distances = []

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            if min_angle <= angle <= max_angle:

                if math.isfinite(distance):

                    if msg.range_min <= distance <= msg.range_max:
                        distances.append(distance)

        if not distances:
            return msg.range_max

        return min(distances)

    def publish_stop(self):

        stop_cmd = TwistStamped()

        stop_cmd.twist.linear.x = 0.0
        stop_cmd.twist.angular.z = 0.0

        self.cmd_publisher.publish(stop_cmd)

    def scan_callback(self, msg):

        front_distance = self.get_sector_min(
            msg,
            math.radians(-30),
            math.radians(30)
        )

        left_distance = self.get_sector_min(
            msg,
            math.radians(30),
            math.radians(90)
        )

        right_distance = self.get_sector_min(
            msg,
            math.radians(-90),
            math.radians(-30)
        )

        cmd = TwistStamped()

        if front_distance < self.stop_distance:

            cmd.twist.linear.x = 0.0

            if left_distance > right_distance:

                cmd.twist.angular.z = self.turn_speed
                direction = 'LEFT'

            else:

                cmd.twist.angular.z = -self.turn_speed
                direction = 'RIGHT'

            self.get_logger().info(
                f'Obstacle! Front={front_distance:.2f} m | '
                f'Turning {direction}'
            )

        else:

            cmd.twist.linear.x = self.forward_speed
            cmd.twist.angular.z = 0.0

        self.cmd_publisher.publish(cmd)

    def destroy_node(self):

        self.get_logger().info(
            'Stopping robot before shutting down.'
        )

        self.publish_stop()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
