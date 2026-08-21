#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


class ControlBarrido(Node):

    def __init__(self):
        super().__init__('control_barrido')

        self.publisher = self.create_publisher(
            JointState,
            '/joint_commands',
            10
        )

        self.nombres_ejes = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]

        # ==========================================
        # POSICIÓN DE REFERENCIA
        # ==========================================

        self.posiciones = [
            0.0,   # J1
            0.0,   # J2
            0.0,   # J3
            0.0,   # J4
            0.0,   # J5
            0.0    # J6
        ]

        # ==========================================
        # EJE A BARRER
        # ==========================================

        # 0 = joint_1
        # 1 = joint_2
        # ...
        self.eje_barrido = 0

        # ==========================================
        # BARRIDO
        # ==========================================

        # -180° a +180° = aproximadamente 360°
        self.limite_min = -math.pi
        self.limite_max = math.pi

        # Posición inicial
        self.posicion = self.limite_min

        # Incremento por actualización
        self.paso = math.radians(1.0)

        # Cada cuánto actualizar
        self.periodo = 0.05

        # Dirección:
        # +1 avance
        # -1 regreso
        self.direccion = 1

        self.timer = self.create_timer(
            self.periodo,
            self.actualizar
        )

        self.get_logger().info(
            'Control de secuencia iniciado'
        )

        self.get_logger().info(
            'Barrido J1: -180° -> +180° -> -180°'
        )

    def actualizar(self):

        # ==========================================
        # ACTUALIZAR POSICIÓN
        # ==========================================

        self.posicion += (
            self.paso * self.direccion
        )

        # Llegamos a +180°
        if self.posicion >= self.limite_max:

            self.posicion = self.limite_max

            self.direccion = -1

            self.get_logger().info(
                'Fin del barrido. Regresando.'
            )

        # Llegamos a -180°
        elif self.posicion <= self.limite_min:

            self.posicion = self.limite_min

            self.direccion = 1

            self.get_logger().info(
                'Inicio alcanzado. Nuevo barrido.'
            )

        # ==========================================
        # CREAR COMANDO
        # ==========================================

        posiciones = self.posiciones.copy()

        posiciones[self.eje_barrido] = self.posicion

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = self.nombres_ejes

        msg.position = posiciones

        # ==========================================
        # PUBLICAR
        # ==========================================

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    nodo = ControlBarrido()

    try:
        rclpy.spin(nodo)

    except KeyboardInterrupt:
        pass

    nodo.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
