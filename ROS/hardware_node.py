#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

from adafruit_servokit import ServoKit
import Jetson.GPIO as GPIO


class HardwareNode(Node):

    def __init__(self):

        super().__init__('hardware_node')

        # ==========================================
        # CONFIGURACIÓN DE CANALES
        # ==========================================

        # J2 - dos servos de 270°
        self.J2_SERVO_A = 0
        self.J2_SERVO_B = 1

        # J3 - dos servos de 180°
        self.J3_SERVO_A = 2
        self.J3_SERVO_B = 3

        # J4, J5 y J6 - un servo
        self.J4_SERVO = 5
        self.J5_SERVO = 4
        self.J6_SERVO = 6

        self.canales_servos = [
            self.J2_SERVO_A,
            self.J2_SERVO_B,
            self.J3_SERVO_A,
            self.J3_SERVO_B,
            self.J4_SERVO,
            self.J5_SERVO,
            self.J6_SERVO
        ]

        # ==========================================
        # INICIALIZAR GPIO
        # ==========================================

        GPIO.setwarnings(False)
        GPIO.cleanup()
        GPIO.setmode(GPIO.BOARD)

        self.OE_PIN = 7

        GPIO.setup(self.OE_PIN, GPIO.OUT)

        # PWM habilitado
        GPIO.output(self.OE_PIN, GPIO.LOW)

        # ==========================================
        # INICIALIZAR PCA9685
        # ==========================================

        self.kit = ServoKit(channels=16)

        # ==========================================
        # CONFIGURACIÓN DE SERVOS
        # ==========================================

        # Servos de 180°
        for canal in [2, 3, 4, 5, 6]:

            self.kit.servo[canal].set_pulse_width_range(
                410,
                2650
            )

            self.kit.servo[canal].actuation_range = 180

        # Servos de 270°
        for canal in [0, 1]:

            self.kit.servo[canal].set_pulse_width_range(
                700,
                3070
            )

            self.kit.servo[canal].actuation_range = 270

        # ==========================================
        # POSICIONES INTERNAS
        # ==========================================

        self.posicion_actual = [90.0] * 16

        self.servo_inicializado = [False] * 16

        # ==========================================
        # INICIALIZAR SERVOS EN 90°
        # ==========================================

        self.inicializar_servos()

        # ==========================================
        # SUSCRIPCIÓN A ROS
        # ==========================================

        self.subscription = self.create_subscription(
            JointState,
            '/joint_commands',
            self.command_callback,
            10
        )

        self.get_logger().info(
            'Hardware node iniciado'
        )

    # ==================================================
    # INICIALIZAR TODOS LOS SERVOS EN 90°
    # ==================================================

    def inicializar_servos(self):

        self.get_logger().info(
            'Moviendo servos a posición inicial de 90°...'
        )

        for canal in self.canales_servos:

            self.kit.servo[canal].angle = 90

            self.posicion_actual[canal] = 90.0

            self.servo_inicializado[canal] = True

            self.get_logger().info(
                f'Canal {canal} -> 90°'
            )

            # Pequeña pausa para evitar mandar
            # todos los comandos simultáneamente
            time.sleep(0.1)

        self.get_logger().info(
            'Todos los servos están en 90°'
        )

    # ==================================================
    # SERVO INDIVIDUAL
    # ==================================================

    def mover_servo(self, canal, destino):

        destino = float(destino)

        self.get_logger().info(
            f'Servo {canal} -> {destino:.1f}°'
        )

        actual = self.posicion_actual[canal]

        while abs(actual - destino) > 0.01:

            if actual < destino:
                actual += 1.0

                if actual > destino:
                    actual = destino

            elif actual > destino:
                actual -= 1.0

                if actual < destino:
                    actual = destino

            self.kit.servo[canal].angle = actual

            time.sleep(0.03)

        self.posicion_actual[canal] = destino

    # ==================================================
    # DOS SERVOS OPUESTOS
    # ==================================================

    def mover_servos_opuestos(
        self,
        canal1,
        canal2,
        destino
    ):

        destino = float(destino)

        # Segundo servo gira en sentido contrario
        destino_opuesto = 180.0 - destino

        self.get_logger().info(
            f'Servos {canal1}/{canal2} -> '
            f'{destino:.1f}° / '
            f'{destino_opuesto:.1f}°'
        )

        actual1 = self.posicion_actual[canal1]
        actual2 = self.posicion_actual[canal2]

        while (
            abs(actual1 - destino) > 0.01
            or
            abs(actual2 - destino_opuesto) > 0.01
        ):

            # Servo 1
            if actual1 < destino:

                actual1 += 1.0

                if actual1 > destino:
                    actual1 = destino

            elif actual1 > destino:

                actual1 -= 1.0

                if actual1 < destino:
                    actual1 = destino

            # Servo 2
            if actual2 < destino_opuesto:

                actual2 += 1.0

                if actual2 > destino_opuesto:
                    actual2 = destino_opuesto

            elif actual2 > destino_opuesto:

                actual2 -= 1.0

                if actual2 < destino_opuesto:
                    actual2 = destino_opuesto

            self.kit.servo[canal1].angle = actual1
            self.kit.servo[canal2].angle = actual2

            time.sleep(0.03)

        self.posicion_actual[canal1] = destino
        self.posicion_actual[canal2] = destino_opuesto

    # ==================================================
    # RECIBIR COMANDOS DE ROS
    # ==================================================

    def command_callback(self, msg):

        comandos = dict(
            zip(msg.name, msg.position)
        )

        # ==========================================
        # J1
        # ==========================================

        if 'joint_1' in comandos:

            angulo = comandos['joint_1']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j1(grados)

        # ==========================================
        # J2
        # ==========================================

        if 'joint_2' in comandos:

            angulo = comandos['joint_2']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j2(grados)

        # ==========================================
        # J3
        # ==========================================

        if 'joint_3' in comandos:

            angulo = comandos['joint_3']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j3(grados)

        # ==========================================
        # J4
        # ==========================================

        if 'joint_4' in comandos:

            angulo = comandos['joint_4']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j4(grados)

        # ==========================================
        # J5
        # ==========================================

        if 'joint_5' in comandos:

            angulo = comandos['joint_5']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j5(grados)

        # ==========================================
        # J6
        # ==========================================

        if 'joint_6' in comandos:

            angulo = comandos['joint_6']

            grados = angulo * 180.0 / 3.14159265359

            self.mover_j6(grados)

    # ==================================================
    # J1 - TB6600
    # ==================================================

    def mover_j1(self, angulo):

        # Todavía no implementado.
        #
        # Posteriormente:
        #
        # ángulo -> pasos -> STEP/DIR -> TB6600

        self.get_logger().info(
            f'J1 / TB6600 -> {angulo:.1f}°'
        )

    # ==================================================
    # J2
    # ==================================================

    def mover_j2(self, angulo):

        self.mover_servos_opuestos(
            self.J2_SERVO_A,
            self.J2_SERVO_B,
            angulo
        )

    # ==================================================
    # J3
    # ==================================================

    def mover_j3(self, angulo):

        self.mover_servos_opuestos(
            self.J3_SERVO_A,
            self.J3_SERVO_B,
            angulo
        )

    # ==================================================
    # J4
    # ==================================================

    def mover_j4(self, angulo):

        self.mover_servo(
            self.J4_SERVO,
            angulo
        )

    # ==================================================
    # J5
    # ==================================================

    def mover_j5(self, angulo):

        self.mover_servo(
            self.J5_SERVO,
            angulo
        )

    # ==================================================
    # J6
    # ==================================================

    def mover_j6(self, angulo):

        self.mover_servo(
            self.J6_SERVO,
            angulo
        )


# ======================================================
# MAIN
# ======================================================

def main(args=None):

    rclpy.init(args=args)

    node = HardwareNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        GPIO.cleanup()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
