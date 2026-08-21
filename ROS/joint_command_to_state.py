#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


class JointCommandToState(Node):

    def __init__(self):
        super().__init__('joint_command_to_state')

        self.subscription = self.create_subscription(
            JointState,
            '/joint_commands',
            self.command_callback,
            10
        )

        self.publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

    def command_callback(self, msg):

        estado = JointState()

        estado.header.stamp = self.get_clock().now().to_msg()

        estado.name = msg.name
        estado.position = msg.position

        self.publisher.publish(estado)


def main(args=None):

    rclpy.init(args=args)

    node = JointCommandToState()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
