#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


class JointCommandToState(Node):

    def __init__(self):

        super().__init__(
            'joint_command_to_state'
        )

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

        self.get_logger().info(
            'Bridge /joint_commands -> /joint_states iniciado'
        )

    def command_callback(self, msg):

        estado = JointState()

        estado.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # Copiar nombres
        estado.name = list(
            msg.name
        )

        # Copiar posiciones
        estado.position = list(
            msg.position
        )

        # ==========================================
        # J5 - ESCALA SOLO PARA SIMULACIÓN
        # ==========================================
        #
        # Control / hardware:
        #   -1.57 ... +1.57 rad
        #
        # RViz:
        #   -3.14 ... +3.14 rad
        #
        # factor = 2
        # ==========================================

        if 'joint_5' in estado.name:

            indice_j5 = estado.name.index(
                'joint_5'
            )

            estado.position[indice_j5] = (
                estado.position[indice_j5]
                * -2.0
            )

        self.publisher.publish(
            estado
        )


def main(args=None):

    rclpy.init(
        args=args
    )

    node = JointCommandToState()

    try:

        rclpy.spin(
            node
        )

    except KeyboardInterrupt:

        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':

    main()
