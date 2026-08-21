import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

import threading
import time


class ControlRobot(Node):

    def __init__(self):
        super().__init__('control_robot')

        self.publisher = self.create_publisher(
            JointState,
            '/joint_commands',
            10
        )

        # Nombres de los 6 ejes
        self.nombres_ejes = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]

        # Posición actual de cada eje en radianes
        # 0 rad = posición física de 90°
        self.posiciones = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        # Límites de movimiento en radianes
        self.limites_min = [
            -1.57,
            -1.57,
            -1.57,
            -1.57,
            -1.57,
            -1.57
        ]

        self.limites_max = [
             1.57,
             1.57,
             1.57,
             1.57,
             1.57,
             1.57
        ]

        # Publicación periódica
        self.timer = self.create_timer(
            0.05,
            self.publicar_comandos
        )

        # Hilo independiente para recibir comandos
        self.hilo_comandos = threading.Thread(
            target=self.recibir_comandos,
            daemon=True
        )

        self.hilo_comandos.start()

        self.get_logger().info('===================================')
        self.get_logger().info(' CONTROL DEL ROBOT 6DOF')
        self.get_logger().info('===================================')
        self.get_logger().info('Comandos disponibles:')
        self.get_logger().info('  eje  posicion')
        self.get_logger().info('  Ejemplo: 1 0.8')
        self.get_logger().info('  home')
        self.get_logger().info('  ver')
        self.get_logger().info('  salir')
        self.get_logger().info('===================================')

    def publicar_comandos(self):

        msg = JointState()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.name = self.nombres_ejes

        msg.position = self.posiciones

        self.publisher.publish(msg)

    def mover_suave(self, eje, posicion_final):

        posicion_inicial = self.posiciones[eje]

        # Número de pasos
        pasos = 50

        # Tiempo entre pasos
        tiempo = 0.05

        for i in range(1, pasos + 1):

            # Interpolación lineal
            posicion = posicion_inicial + (
                posicion_final - posicion_inicial
            ) * i / pasos

            self.posiciones[eje] = posicion

            time.sleep(tiempo)

        # Asegurar posición final
        self.posiciones[eje] = posicion_final

    def mover_home(self):

        self.get_logger().info('Moviendo robot a HOME...')

        hilos = []

        for eje in range(6):

            hilo = threading.Thread(
                target=self.mover_suave,
                args=(eje, 0.0)
            )

            hilo.start()

            hilos.append(hilo)

        # Esperar a que terminen los 6 movimientos
        for hilo in hilos:
            hilo.join()

        self.get_logger().info('Robot en HOME.')

    def recibir_comandos(self):

        while rclpy.ok():

            try:

                comando = input('\nComando: ').strip()

                if not comando:
                    continue

                # =========================
                # HOME
                # =========================

                if comando.lower() == 'home':

                    self.mover_home()

                    continue

                # =========================
                # VER POSICIONES
                # =========================

                if comando.lower() == 'ver':

                    print('\nPosiciones actuales:')

                    for i in range(6):

                        print(
                            f'  Eje {i + 1}: '
                            f'{self.posiciones[i]:.3f} rad'
                        )

                    continue

                # =========================
                # SALIR
                # =========================

                if comando.lower() == 'salir':

                    rclpy.shutdown()

                    break

                # =========================
                # EJE + POSICIÓN
                # =========================

                partes = comando.split()

                if len(partes) != 2:

                    print(
                        'Formato incorrecto.'
                    )

                    print(
                        'Ejemplo: 1 0.8'
                    )

                    continue

                eje = int(partes[0])
                posicion = float(partes[1])

                # Convertir eje humano a índice
                indice = eje - 1

                # Comprobar eje
                if indice < 0 or indice >= 6:

                    print(
                        'Error: el eje debe estar '
                        'entre 1 y 6.'
                    )

                    continue

                # Comprobar límites
                if posicion < self.limites_min[indice]:

                    print(
                        f'Error: Eje {eje} por debajo '
                        f'del límite.'
                    )

                    print(
                        f'Mínimo: '
                        f'{self.limites_min[indice]:.2f} rad'
                    )

                    continue

                if posicion > self.limites_max[indice]:

                    print(
                        f'Error: Eje {eje} por encima '
                        f'del límite.'
                    )

                    print(
                        f'Máximo: '
                        f'{self.limites_max[indice]:.2f} rad'
                    )

                    continue

                # Mostrar movimiento
                print(
                    f'Moviendo eje {eje}: '
                    f'{self.posiciones[indice]:.3f} '
                    f'→ {posicion:.3f} rad'
                )

                # Movimiento suave
                self.mover_suave(
                    indice,
                    posicion
                )

                print(
                    f'Eje {eje} en '
                    f'{posicion:.3f} rad'
                )

            except ValueError:

                print(
                    'Error: introduce un eje y '
                    'una posición numérica.'
                )

            except EOFError:

                break


def main(args=None):

    rclpy.init(args=args)

    nodo = ControlRobot()

    try:

        rclpy.spin(nodo)

    except KeyboardInterrupt:

        pass

    nodo.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
