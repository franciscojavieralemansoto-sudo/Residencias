#!/usr/bin/env python3

import time
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from adafruit_servokit import ServoKit
import Jetson.GPIO as GPIO

import board
import busio

from adafruit_ads1x15.ads1115 import ADS1115
from adafruit_ads1x15.analog_in import AnalogIn


class HardwareNode(Node):

    def __init__(self):

        super().__init__('hardware_node')

        # ==================================================
        # CANALES DE SERVOS
        # ==================================================

        # J2 - dos servos 270°
        self.J2_SERVO_A = 0
        self.J2_SERVO_B = 1

        # J3 - dos servos 180°
        self.J3_SERVO_A = 2
        self.J3_SERVO_B = 3

        # J4, J5, J6
        self.J4_SERVO = 4
        self.J5_SERVO = 5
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

        # ==================================================
        # GPIO
        # ==================================================

        GPIO.setwarnings(False)
        GPIO.cleanup()
        GPIO.setmode(GPIO.BOARD)

        # PCA9685
        self.OE_PIN = 7

        # TB6600
        self.STEP_PIN = 11

        # Relé DIR
        self.RELE_DIR_PIN = 13

        GPIO.setup(
            self.OE_PIN,
            GPIO.OUT
        )

        GPIO.setup(
            self.STEP_PIN,
            GPIO.OUT
        )

        GPIO.setup(
            self.RELE_DIR_PIN,
            GPIO.OUT
        )

        # PCA habilitado
        GPIO.output(
            self.OE_PIN,
            GPIO.LOW
        )

        # STEP inactivo
        GPIO.output(
            self.STEP_PIN,
            GPIO.HIGH
        )

        # Relé inicialmente apagado
        GPIO.output(
            self.RELE_DIR_PIN,
            GPIO.LOW
        )

        # ==================================================
        # PCA9685
        # ==================================================

        self.kit = ServoKit(
            channels=16
        )

        # Servos 180°
        for canal in [2, 3, 4, 5, 6]:

            self.kit.servo[
                canal
            ].set_pulse_width_range(
                410,
                2650
            )

            self.kit.servo[
                canal
            ].actuation_range = 180

        # Servos 270°
        for canal in [0, 1]:

            self.kit.servo[
                canal
            ].set_pulse_width_range(
                700,
                3070
            )

            self.kit.servo[
                canal
            ].actuation_range = 270

        # ==================================================
        # ADS1115
        # ==================================================

        self.i2c = busio.I2C(
            board.SCL,
            board.SDA
        )

        self.ads = ADS1115(
            self.i2c
        )

        # Potenciómetro J1 en A0
        self.pot_j1 = AnalogIn(
            self.ads,
            0
        )

        # ==================================================
        # CALIBRACIÓN J1
        # ==================================================
        #
        # 0°   = 1.308 V
        # 90°  = 1.712 V
        # 180° = 2.120 V
        # 270° = 2.548 V
        # 360° = 2.950 V
        # ==================================================

        self.calibracion_j1 = [
            (0.0,   1.308),
            (90.0,  1.712),
            (180.0, 2.120),
            (270.0, 2.548),
            (360.0, 2.950)
        ]

        self.TOLERANCIA_J1 = 0.015

        self.POT_SEGURIDAD_MIN = 1.25
        self.POT_SEGURIDAD_MAX = 3.02

        # ==================================================
        # CONFIGURACIÓN TB6600
        # ==================================================

        # Se conserva el pulso de la prueba que funcionó
        self.STEP_DELAY = 0.005

        # Tiempo de conmutación del relé
        self.RELE_DELAY = 0.20

        self.MAX_PASOS_J1 = 5000

        # Empezar con 1.
        # Después podemos aumentar a 2 o 3 si J1 queda muy lento.
        self.PASOS_J1_POR_CICLO = 1

        self.estado_rele_dir = False

        # Instante hasta el que hay que esperar
        # después de cambiar el relé
        self.rele_esperar_hasta = 0.0

        self.contador_pasos_j1 = 0

        self.j1_bloqueado = False
        self.j1_en_objetivo = True

        # ==================================================
        # CONFIGURACIÓN DEL MOVIMIENTO DE SERVOS
        # ==================================================

        # Igual que antes:
        # aproximadamente 1° cada 0.03 segundos
        self.PASO_SERVO = 1.0

        # Timer principal de hardware
        self.PERIODO_HARDWARE = 0.03

        # ==================================================
        # POSICIONES Y OBJETIVOS DE SERVOS
        # ==================================================

        self.posicion_actual = [
            90.0
        ] * 16

        self.objetivo_servo = [
            90.0
        ] * 16

        # ==================================================
        # INICIALIZAR SERVOS
        # ==================================================

        self.inicializar_servos()

        # ==================================================
        # POSICIÓN ACTUAL DE J1
        # ==================================================

        voltaje_j1 = (
            self.leer_voltaje_j1()
        )

        angulo_j1 = (
            self.voltaje_a_angulo_j1(
                voltaje_j1
            )
        )

        # Al arrancar NO suponemos posición.
        # El objetivo inicial es su posición real.
        self.objetivo_j1_fisico = angulo_j1
        self.objetivo_j1_voltaje = voltaje_j1

        self.get_logger().info(
            f'J1 inicial: '
            f'{voltaje_j1:.3f} V / '
            f'{angulo_j1:.1f}° físicos'
        )

        # ==================================================
        # SUSCRIPCIÓN
        # ==================================================

        self.subscription = (
            self.create_subscription(
                JointState,
                '/joint_commands',
                self.command_callback,
                10
            )
        )

        # ==================================================
        # TIMER DE HARDWARE
        # ==================================================
        #
        # Este es el cambio importante.
        #
        # El callback ROS NO mueve completamente
        # ningún motor.
        #
        # Este timer hace pequeños avances en todos.
        # ==================================================

        self.timer_hardware = (
            self.create_timer(
                self.PERIODO_HARDWARE,
                self.actualizar_hardware
            )
        )

        self.get_logger().info(
            'Hardware node sincronizado iniciado'
        )

    # ======================================================
    # INICIALIZAR SERVOS
    # ======================================================

    def inicializar_servos(self):

        self.get_logger().info(
            'Moviendo servos a posición inicial de 90°...'
        )

        for canal in self.canales_servos:

            self.kit.servo[
                canal
            ].angle = 90

            self.posicion_actual[
                canal
            ] = 90.0

            self.objetivo_servo[
                canal
            ] = 90.0

            time.sleep(0.1)

        self.get_logger().info(
            'Todos los servos están en 90°'
        )

    # ======================================================
    # LIMITAR ÁNGULO DE SERVO
    # ======================================================

    def limitar_servo(
        self,
        angulo
    ):

        return max(
            0.0,
            min(
                180.0,
                float(angulo)
            )
        )

    # ======================================================
    # ESTABLECER OBJETIVO SERVO INDIVIDUAL
    # ======================================================

    def establecer_objetivo_servo(
        self,
        canal,
        destino
    ):

        destino = (
            self.limitar_servo(
                destino
            )
        )

        self.objetivo_servo[
            canal
        ] = destino

    # ======================================================
    # ESTABLECER OBJETIVOS OPUESTOS
    # ======================================================

    def establecer_objetivos_opuestos(
        self,
        canal1,
        canal2,
        destino
    ):

        destino = (
            self.limitar_servo(
                destino
            )
        )

        destino_opuesto = (
            180.0 - destino
        )

        self.objetivo_servo[
            canal1
        ] = destino

        self.objetivo_servo[
            canal2
        ] = destino_opuesto

    # ======================================================
    # ACTUALIZAR UN SERVO UN SOLO PASO
    # ======================================================

    def actualizar_servo(
        self,
        canal
    ):

        actual = (
            self.posicion_actual[
                canal
            ]
        )

        destino = (
            self.objetivo_servo[
                canal
            ]
        )

        diferencia = (
            destino - actual
        )

        # Ya llegó
        if abs(diferencia) <= 0.01:

            self.posicion_actual[
                canal
            ] = destino

            return

        # Movimiento positivo
        if diferencia > 0:

            nuevo = (
                actual
                +
                min(
                    self.PASO_SERVO,
                    diferencia
                )
            )

        # Movimiento negativo
        else:

            nuevo = (
                actual
                -
                min(
                    self.PASO_SERVO,
                    abs(diferencia)
                )
            )

        self.kit.servo[
            canal
        ].angle = nuevo

        self.posicion_actual[
            canal
        ] = nuevo

    # ======================================================
    # ACTUALIZAR TODOS LOS SERVOS
    # ======================================================

    def actualizar_servos(self):

        # J2
        #
        # Los dos canales se actualizan en
        # el mismo ciclo del timer.

        self.actualizar_servo(
            self.J2_SERVO_A
        )

        self.actualizar_servo(
            self.J2_SERVO_B
        )

        # J3

        self.actualizar_servo(
            self.J3_SERVO_A
        )

        self.actualizar_servo(
            self.J3_SERVO_B
        )

        # J4

        self.actualizar_servo(
            self.J4_SERVO
        )

        # J5

        self.actualizar_servo(
            self.J5_SERVO
        )

        # J6

        self.actualizar_servo(
            self.J6_SERVO
        )

    # ======================================================
    # LEER POTENCIÓMETRO J1
    # ======================================================

    def leer_voltaje_j1(self):

        return self.pot_j1.voltage

    # ======================================================
    # ÁNGULO FÍSICO -> VOLTAJE
    # ======================================================

    def angulo_a_voltaje_j1(
        self,
        angulo
    ):

        angulo = max(
            0.0,
            min(
                360.0,
                float(angulo)
            )
        )

        for i in range(
            len(
                self.calibracion_j1
            ) - 1
        ):

            angulo_1, voltaje_1 = (
                self.calibracion_j1[i]
            )

            angulo_2, voltaje_2 = (
                self.calibracion_j1[
                    i + 1
                ]
            )

            if (
                angulo_1
                <= angulo
                <= angulo_2
            ):

                proporcion = (
                    (
                        angulo
                        - angulo_1
                    )
                    /
                    (
                        angulo_2
                        - angulo_1
                    )
                )

                return (
                    voltaje_1
                    +
                    proporcion
                    *
                    (
                        voltaje_2
                        - voltaje_1
                    )
                )

        return (
            self.calibracion_j1[
                -1
            ][1]
        )

    # ======================================================
    # VOLTAJE -> ÁNGULO FÍSICO
    # ======================================================

    def voltaje_a_angulo_j1(
        self,
        voltaje
    ):

        for i in range(
            len(
                self.calibracion_j1
            ) - 1
        ):

            angulo_1, voltaje_1 = (
                self.calibracion_j1[i]
            )

            angulo_2, voltaje_2 = (
                self.calibracion_j1[
                    i + 1
                ]
            )

            if (
                voltaje_1
                <= voltaje
                <= voltaje_2
            ):

                proporcion = (
                    (
                        voltaje
                        - voltaje_1
                    )
                    /
                    (
                        voltaje_2
                        - voltaje_1
                    )
                )

                return (
                    angulo_1
                    +
                    proporcion
                    *
                    (
                        angulo_2
                        - angulo_1
                    )
                )

        if (
            voltaje
            <
            self.calibracion_j1[
                0
            ][1]
        ):

            return 0.0

        return 360.0

    # ======================================================
    # CAMBIAR DIRECCIÓN J1
    # ======================================================
    #
    # Esta versión NO hace sleep(0.2).
    #
    # Cambia el relé y guarda el instante
    # hasta el que hay que esperar.
    # ======================================================

    def cambiar_direccion_j1(
        self,
        activar_rele
    ):

        activar_rele = bool(
            activar_rele
        )

        if (
            activar_rele
            ==
            self.estado_rele_dir
        ):

            return

        if activar_rele:

            GPIO.output(
                self.RELE_DIR_PIN,
                GPIO.HIGH
            )

            self.get_logger().info(
                'J1 DIR: relé ACTIVADO'
            )

        else:

            GPIO.output(
                self.RELE_DIR_PIN,
                GPIO.LOW
            )

            self.get_logger().info(
                'J1 DIR: relé DESACTIVADO'
            )

        self.estado_rele_dir = (
            activar_rele
        )

        self.rele_esperar_hasta = (
            time.monotonic()
            +
            self.RELE_DELAY
        )

    # ======================================================
    # PULSO STEP J1
    # ======================================================

    def pulso_step_j1(self):

        GPIO.output(
            self.STEP_PIN,
            GPIO.LOW
        )

        time.sleep(
            self.STEP_DELAY
        )

        GPIO.output(
            self.STEP_PIN,
            GPIO.HIGH
        )

        time.sleep(
            self.STEP_DELAY
        )

    # ======================================================
    # ACTUALIZAR J1
    # ======================================================
    #
    # IMPORTANTE:
    #
    # Ya NO existe un while que lleve al motor
    # completamente hasta su destino.
    #
    # Cada llamada da solamente uno o pocos pasos.
    # ======================================================

    def actualizar_j1(self):

        if self.j1_bloqueado:
            return

        voltaje_actual = (
            self.leer_voltaje_j1()
        )

        # ==========================================
        # SEGURIDAD DEL POTENCIÓMETRO
        # ==========================================

        if not (
            self.POT_SEGURIDAD_MIN
            <= voltaje_actual
            <= self.POT_SEGURIDAD_MAX
        ):

            self.j1_bloqueado = True

            GPIO.output(
                self.STEP_PIN,
                GPIO.HIGH
            )

            self.get_logger().error(
                f'J1 BLOQUEADO: voltaje '
                f'fuera del rango seguro '
                f'({voltaje_actual:.3f} V)'
            )

            return

        error = (
            self.objetivo_j1_voltaje
            -
            voltaje_actual
        )

        # ==========================================
        # OBJETIVO ALCANZADO
        # ==========================================

        if (
            abs(error)
            <=
            self.TOLERANCIA_J1
        ):

            GPIO.output(
                self.STEP_PIN,
                GPIO.HIGH
            )

            self.contador_pasos_j1 = 0

            if not self.j1_en_objetivo:

                angulo_actual = (
                    self.voltaje_a_angulo_j1(
                        voltaje_actual
                    )
                )

                self.get_logger().info(
                    f'J1 alcanzado: '
                    f'{angulo_actual:.1f}° '
                    f'/ {voltaje_actual:.3f} V'
                )

            self.j1_en_objetivo = True

            return

        self.j1_en_objetivo = False

        # ==========================================
        # DIRECCIÓN
        # ==========================================

        # Se conserva la dirección de tu prueba:
        #
        # error positivo
        # -> necesitamos aumentar voltaje
        # -> relé HIGH

        if error > 0:

            direccion_necesaria = True

        else:

            direccion_necesaria = False

        # Si hace falta cambiar dirección,
        # cambiamos el relé y salimos de este ciclo.
        #
        # Los pulsos empezarán después de que
        # hayan pasado los 0.2 segundos.

        if (
            direccion_necesaria
            !=
            self.estado_rele_dir
        ):

            self.cambiar_direccion_j1(
                direccion_necesaria
            )

            return

        # Esperar a que termine de cambiar el relé
        if (
            time.monotonic()
            <
            self.rele_esperar_hasta
        ):

            return

        # ==========================================
        # PROTECCIÓN POR NÚMERO DE PASOS
        # ==========================================

        if (
            self.contador_pasos_j1
            >=
            self.MAX_PASOS_J1
        ):

            self.j1_bloqueado = True

            GPIO.output(
                self.STEP_PIN,
                GPIO.HIGH
            )

            self.get_logger().error(
                'J1 BLOQUEADO: '
                'se alcanzó MAX_PASOS_J1 '
                'sin llegar al objetivo.'
            )

            return

        # ==========================================
        # DAR POCOS PASOS
        # ==========================================

        for _ in range(
            self.PASOS_J1_POR_CICLO
        ):

            self.pulso_step_j1()

            self.contador_pasos_j1 += 1

    # ======================================================
    # ACTUALIZAR TODO EL HARDWARE
    # ======================================================

    def actualizar_hardware(self):

        # Primero todos los servos
        self.actualizar_servos()

        # Después un pequeño avance del J1
        self.actualizar_j1()

    # ======================================================
    # CALLBACK ROS
    # ======================================================
    #
    # SOLO GUARDA LOS OBJETIVOS.
    #
    # NO HAY WHILE.
    # NO HAY MOVIMIENTOS COMPLETOS.
    # ======================================================

    def command_callback(
        self,
        msg
    ):

        comandos = dict(
            zip(
                msg.name,
                msg.position
            )
        )

        # ==================================================
        # J1
        # ==================================================

        if 'joint_1' in comandos:

            angulo_ros = (
                comandos[
                    'joint_1'
                ]
            )

            # Seguridad ROS:
            # -pi ... +pi

            angulo_ros = max(
                -math.pi,
                min(
                    math.pi,
                    angulo_ros
                )
            )

            grados_ros = (
                math.degrees(
                    angulo_ros
                )
            )

            # ROS -180 -> físico 0
            # ROS    0 -> físico 180
            # ROS +180 -> físico 360

            grados_fisicos = (
                grados_ros
                +
                180.0
            )

            nuevo_voltaje = (
                self.angulo_a_voltaje_j1(
                    grados_fisicos
                )
            )

            # Si cambió el objetivo
            if (
                abs(
                    nuevo_voltaje
                    -
                    self.objetivo_j1_voltaje
                )
                > 0.0001
            ):

                self.objetivo_j1_fisico = (
                    grados_fisicos
                )

                self.objetivo_j1_voltaje = (
                    nuevo_voltaje
                )

                self.j1_en_objetivo = False

        # ==================================================
        # J2
        # ==================================================

        if 'joint_2' in comandos:

            grados = (
                math.degrees(
                    comandos[
                        'joint_2'
                    ]
                )
                +
                90.0
            )

            self.establecer_objetivos_opuestos(
                self.J2_SERVO_A,
                self.J2_SERVO_B,
                grados
            )

        # ==================================================
        # J3
        # ==================================================

        if 'joint_3' in comandos:

            grados = (
                math.degrees(
                    comandos[
                        'joint_3'
                    ]
                )
                +
                90.0
            )

            self.establecer_objetivos_opuestos(
                self.J3_SERVO_A,
                self.J3_SERVO_B,
                grados
            )

        # ==================================================
        # J4
        # ==================================================

        if 'joint_4' in comandos:

            grados = (
                math.degrees(
                    comandos[
                        'joint_4'
                    ]
                )
                +
                90.0
            )

            self.establecer_objetivo_servo(
                self.J4_SERVO,
                grados
            )

        # ==================================================
        # J5
        # ==================================================

        if 'joint_5' in comandos:

            grados = (
                math.degrees(
                    comandos[
                        'joint_5'
                    ]
                )
                +
                90.0
            )

            self.establecer_objetivo_servo(
                self.J5_SERVO,
                grados
            )

        # ==================================================
        # J6
        # ==================================================

        if 'joint_6' in comandos:

            grados = (
                math.degrees(
                    comandos[
                        'joint_6'
                    ]
                )
                +
                90.0
            )

            self.establecer_objetivo_servo(
                self.J6_SERVO,
                grados
            )


# ==========================================================
# MAIN
# ==========================================================

def main(args=None):

    rclpy.init(args=args)

    node = HardwareNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        # STEP inactivo
        GPIO.output(
            node.STEP_PIN,
            GPIO.HIGH
        )

        # Relé apagado
        GPIO.output(
            node.RELE_DIR_PIN,
            GPIO.LOW
        )

        GPIO.cleanup()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
