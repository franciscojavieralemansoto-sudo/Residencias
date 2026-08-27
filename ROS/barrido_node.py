#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

import threading
import time


class ControlSecuencia(Node):

    def __init__(self):

        super().__init__('control_barrido')

        # ==================================================
        # PUBLICADOR
        # ==================================================

        self.publisher = self.create_publisher(
            JointState,
            '/joint_commands',
            10
        )

        # ==================================================
        # NOMBRES DE LOS JOINTS
        # ==================================================

        self.nombres_ejes = [
            'joint_1',
            'joint_2',
            'joint_3',
            'joint_4',
            'joint_5',
            'joint_6'
        ]

        # ==================================================
        # POSICIÓN ACTUAL
        # ==================================================
        #
        # HOME = 0 rad para todos los joints
        #

        self.posiciones = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        # Protege self.posiciones porque la rutina y
        # el timer ROS trabajan en hilos diferentes.
        self.lock_posiciones = threading.Lock()

        # ==================================================
        # LÍMITES
        # ==================================================

        self.limites_min = [
            -3.14,   # J1
            -1.57,   # J2
            -1.57,   # J3
            -1.57,   # J4
            -1.57,   # J5
            -1.57    # J6
        ]

        self.limites_max = [
            3.14,    # J1
            1.57,    # J2
            1.57,    # J3
            1.57,    # J4
            1.57,    # J5
            1.57     # J6
        ]

        # ==================================================
        # POSTURAS DE J2 A J6
        # ==================================================
        #
        # Cada línea corresponde a:
        #
        # [J2, J3, J4, J5, J6]
        #
        # Para agregar más posturas simplemente agrega
        # otra línea dentro de la lista.
        #
        # Todos los valores están en radianes.
        # ==================================================

        self.posturas = [

            [-0.40, -0.30,  -0.35,  0, 0],

            [-0.40, -0.30, -0.30, 1.57,  -1.57],

            [-0.40, -0.30, -0.30, -1.57,  -1.57],

            [0.4, 0.50,  0.50, 0, 0],
            
            [0.4, 0.50,  0.50, 1.57, -1.57],
            
            [0.4, 0.50,  0.50, -1.57, 1.57],

        ]

        # ==================================================
        # CONFIGURACIÓN DE J1
        # ==================================================
        #
        # J1:
        #
        # -3.14 rad = -180°
        #  0.00 rad =    0°
        # +3.14 rad = +180°
        #
        # Recorrido total = 360°
        # ==================================================

        self.j1_min = -3.14
        self.j1_max = 3.14

        # Cuánto gira J1 después de terminar
        # TODAS las posturas.
        self.paso_j1 = 0.785

        # Dirección inicial:
        #
        #  1 = sentido positivo
        # -1 = sentido negativo

        self.direccion_j1 = 1

        # ==================================================
        # VELOCIDAD DE LAS POSTURAS J2-J6
        # ==================================================
        #
        # 30 pasos x 0.02 s ≈ 0.6 segundos
        # por transición.
        #
        # No existe una pausa adicional entre posturas.
        # ==================================================

        self.pasos_movimiento = 80
        self.tiempo_movimiento = 0.08

        # ==================================================
        # VELOCIDAD DE J1
        # ==================================================

        self.pasos_movimiento_j1 = 80
        self.tiempo_movimiento_j1 = 0.08

        # ==================================================
        # VELOCIDAD DE REGRESO A HOME
        # ==================================================
        #
        # HOME deliberadamente más lento.
        # ==================================================

        self.pasos_home = 100
        self.tiempo_home = 0.03

        # ==================================================
        # CONTROL DE LA RUTINA
        # ==================================================

        self.detener = threading.Event()

        # Estados posibles:
        #
        # esperando
        # rutina
        # home

        self.estado = 'esperando'

        self.lock_estado = threading.Lock()

        self.hilo_rutina = None

        # ==================================================
        # TIMER DE PUBLICACIÓN
        # ==================================================

        self.timer = self.create_timer(
            0.05,
            self.publicar_comandos
        )

        # ==================================================
        # HILO PARA LEER LA TERMINAL
        # ==================================================

        self.hilo_comandos = threading.Thread(
            target=self.recibir_comandos,
            daemon=True
        )

        self.hilo_comandos.start()

        # ==================================================
        # INFORMACIÓN INICIAL
        # ==================================================

        self.get_logger().info(
            '========================================'
        )

        self.get_logger().info(
            ' CONTROL AUTOMATICO DE SECUENCIA'
        )

        self.get_logger().info(
            '========================================'
        )

        self.get_logger().info(
            'Comandos disponibles:'
        )

        self.get_logger().info(
            '  iniciar'
        )

        self.get_logger().info(
            '  parar'
        )

        self.get_logger().info(
            '========================================'
        )

        self.get_logger().info(
            'Esperando comando "iniciar"...'
        )

    # ======================================================
    # PUBLICAR POSICIONES
    # ======================================================

    def publicar_comandos(self):

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = self.nombres_ejes

        with self.lock_posiciones:

            msg.position = self.posiciones.copy()

        self.publisher.publish(msg)

    # ======================================================
    # VALIDAR POSTURA
    # ======================================================

    def postura_valida(self, postura):

        # Deben existir exactamente 5 valores:
        # J2, J3, J4, J5 y J6.

        if len(postura) != 5:

            self.get_logger().error(
                'Cada postura debe contener '
                'exactamente 5 valores.'
            )

            return False

        for i in range(5):

            # i=0 corresponde a J2
            indice_joint = i + 1

            valor = postura[i]

            minimo = self.limites_min[indice_joint]
            maximo = self.limites_max[indice_joint]

            if valor < minimo or valor > maximo:

                self.get_logger().error(
                    f'Valor fuera de limite en J{i + 2}: '
                    f'{valor:.2f} rad'
                )

                return False

        return True

    # ======================================================
    # MOVER J2-J6 SIMULTÁNEAMENTE
    # ======================================================

    def mover_joints_2_a_6(self, destinos):

        if not self.postura_valida(destinos):

            self.detener.set()

            return False

        # Guardar posiciones iniciales.

        with self.lock_posiciones:

            iniciales = self.posiciones[1:6].copy()

        # Interpolación de los 5 joints al mismo tiempo.

        for paso in range(
            1,
            self.pasos_movimiento + 1
        ):

            # Si recibimos PARAR, abandonar
            # inmediatamente la postura.

            if self.detener.is_set():

                return False

            proporcion = (
                paso / self.pasos_movimiento
            )

            nuevas_posiciones = []

            for i in range(5):

                nueva = (
                    iniciales[i]
                    +
                    (
                        destinos[i]
                        - iniciales[i]
                    )
                    * proporcion
                )

                nuevas_posiciones.append(
                    nueva
                )

            # Actualizar J2-J6 juntos.

            with self.lock_posiciones:

                for i in range(5):

                    self.posiciones[i + 1] = (
                        nuevas_posiciones[i]
                    )

            time.sleep(
                self.tiempo_movimiento
            )

        # Asegurar posición exacta final.

        with self.lock_posiciones:

            for i in range(5):

                self.posiciones[i + 1] = (
                    destinos[i]
                )

        return True

    # ======================================================
    # MOVER J1 SUAVEMENTE
    # ======================================================

    def mover_j1(self, destino):

        # Seguridad de límites.

        destino = max(
            self.j1_min,
            min(
                self.j1_max,
                destino
            )
        )

        with self.lock_posiciones:

            inicial = self.posiciones[0]

        for paso in range(
            1,
            self.pasos_movimiento_j1 + 1
        ):

            if self.detener.is_set():

                return False

            proporcion = (
                paso / self.pasos_movimiento_j1
            )

            nueva_posicion = (
                inicial
                +
                (
                    destino
                    - inicial
                )
                * proporcion
            )

            with self.lock_posiciones:

                self.posiciones[0] = (
                    nueva_posicion
                )

            time.sleep(
                self.tiempo_movimiento_j1
            )

        with self.lock_posiciones:

            self.posiciones[0] = destino

        return True

    # ======================================================
    # CALCULAR SIGUIENTE POSICIÓN DE J1
    # ======================================================

    def siguiente_j1(self):

        with self.lock_posiciones:

            posicion_actual = (
                self.posiciones[0]
            )

        destino = (
            posicion_actual
            +
            (
                self.paso_j1
                * self.direccion_j1
            )
        )

        # ==========================================
        # LÍMITE POSITIVO
        # ==========================================

        if destino >= self.j1_max:

            destino = self.j1_max

            self.direccion_j1 = -1

            self.get_logger().info(
                'J1 llego al limite positivo. '
                'Invirtiendo direccion.'
            )

        # ==========================================
        # LÍMITE NEGATIVO
        # ==========================================

        elif destino <= self.j1_min:

            destino = self.j1_min

            self.direccion_j1 = 1

            self.get_logger().info(
                'J1 llego al limite negativo. '
                'Invirtiendo direccion.'
            )

        return destino

    # ======================================================
    # INICIAR RUTINA
    # ======================================================

    def iniciar_rutina(self):

        with self.lock_estado:

            if self.estado == 'rutina':

                self.get_logger().warning(
                    'La rutina ya esta ejecutandose.'
                )

                return

            if self.estado == 'home':

                self.get_logger().warning(
                    'El robot esta regresando a HOME. '
                    'Espera a que termine.'
                )

                return

            self.estado = 'rutina'

        # Limpiar cualquier paro anterior.

        self.detener.clear()

        # Crear un nuevo hilo.

        self.hilo_rutina = threading.Thread(
            target=self.ejecutar_rutina,
            daemon=True
        )

        self.hilo_rutina.start()

        self.get_logger().info(
            'Rutina iniciada.'
        )

    # ======================================================
    # EJECUTAR RUTINA
    # ======================================================

    def ejecutar_rutina(self):

        # ==================================================
        # CICLO INFINITO
        # ==================================================

        while (
            rclpy.ok()
            and not self.detener.is_set()
        ):

            # ==============================================
            # HACER TODAS LAS POSTURAS
            # ==============================================

            for numero, postura in enumerate(
                self.posturas,
                start=1
            ):

                if self.detener.is_set():

                    break

                self.get_logger().info(
                    f'Postura '
                    f'{numero}/{len(self.posturas)}'
                )

                resultado = (
                    self.mover_joints_2_a_6(
                        postura
                    )
                )

                if not resultado:

                    break

                # IMPORTANTE:
                #
                # No hay time.sleep() adicional aquí.
                #
                # Al terminar una postura comienza
                # inmediatamente la siguiente.

            # ==============================================
            # ¿SE RECIBIÓ PARAR?
            # ==============================================

            if self.detener.is_set():

                break

            # ==============================================
            # TERMINARON TODAS LAS POSTURAS
            #
            # AHORA J1 SE MUEVE UNA SOLA VEZ.
            # ==============================================

            destino_j1 = (
                self.siguiente_j1()
            )

            self.get_logger().info(
                f'Posturas terminadas. '
                f'J1 -> {destino_j1:.2f} rad'
            )

            resultado = self.mover_j1(
                destino_j1
            )

            if not resultado:

                break

        # ==================================================
        # SALIMOS DEL CICLO POR COMANDO PARAR
        # ==================================================

        if self.detener.is_set():

            with self.lock_estado:

                self.estado = 'home'

            self.get_logger().info(
                'Secuencia detenida.'
            )

            self.get_logger().info(
                'Iniciando regreso seguro a HOME.'
            )

            self.regresar_home()

            # Ya terminó HOME.

            self.detener.clear()

            with self.lock_estado:

                self.estado = 'esperando'

            self.get_logger().info(
                'Robot en HOME.'
            )

            self.get_logger().info(
                'Esperando comando "iniciar"...'
            )

        else:

            with self.lock_estado:

                self.estado = 'esperando'

    # ======================================================
    # REGRESO SEGURO A HOME
    # ======================================================

    def regresar_home(self):

        # ==================================================
        # ETAPA 1
        #
        # J2-J6 regresan simultáneamente a 0 rad.
        # J1 permanece donde está.
        # ==================================================

        self.get_logger().info(
            'HOME etapa 1: regresando J2-J6.'
        )

        with self.lock_posiciones:

            iniciales = (
                self.posiciones[1:6].copy()
            )

        for paso in range(
            1,
            self.pasos_home + 1
        ):

            proporcion = (
                paso / self.pasos_home
            )

            nuevas_posiciones = []

            for i in range(5):

                nueva = (
                    iniciales[i]
                    +
                    (
                        0.0
                        - iniciales[i]
                    )
                    * proporcion
                )

                nuevas_posiciones.append(
                    nueva
                )

            with self.lock_posiciones:

                for i in range(5):

                    self.posiciones[i + 1] = (
                        nuevas_posiciones[i]
                    )

            time.sleep(
                self.tiempo_home
            )

        # Asegurar 0 exacto.

        with self.lock_posiciones:

            for i in range(1, 6):

                self.posiciones[i] = 0.0

        self.get_logger().info(
            'J2-J6 en HOME.'
        )

        # Pequeña pausa de seguridad.

        time.sleep(0.5)

        # ==================================================
        # ETAPA 2
        #
        # Ahora regresar J1 a 0 rad.
        # ==================================================

        self.get_logger().info(
            'HOME etapa 2: regresando J1.'
        )

        with self.lock_posiciones:

            inicial_j1 = (
                self.posiciones[0]
            )

        for paso in range(
            1,
            self.pasos_home + 1
        ):

            proporcion = (
                paso / self.pasos_home
            )

            nueva_posicion = (
                inicial_j1
                +
                (
                    0.0
                    - inicial_j1
                )
                * proporcion
            )

            with self.lock_posiciones:

                self.posiciones[0] = (
                    nueva_posicion
                )

            time.sleep(
                self.tiempo_home
            )

        # Asegurar HOME completo.

        with self.lock_posiciones:

            self.posiciones = [
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0
            ]

        # Reiniciar dirección de J1 para
        # la próxima vez que se use INICIAR.

        self.direccion_j1 = 1

    # ======================================================
    # RECIBIR COMANDOS DE TERMINAL
    # ======================================================

    def recibir_comandos(self):

        while rclpy.ok():

            try:

                comando = input(
                    '\nComando: '
                ).strip().lower()

                # ==========================================
                # INICIAR
                # ==========================================

                if comando in [
                    'iniciar',
                    'inicio',
                    'start'
                ]:

                    self.iniciar_rutina()

                    continue

                # ==========================================
                # PARAR
                # ==========================================

                if comando in [
                    'parar',
                    'paro',
                    'stop'
                ]:

                    with self.lock_estado:

                        estado_actual = (
                            self.estado
                        )

                    if estado_actual == 'esperando':

                        print(
                            'La rutina no esta activa.'
                        )

                        continue

                    if estado_actual == 'home':

                        print(
                            'El robot ya esta '
                            'regresando a HOME.'
                        )

                        continue

                    self.get_logger().info(
                        'Comando PARAR recibido.'
                    )

                    self.detener.set()

                    continue

                # ==========================================
                # COMANDO DESCONOCIDO
                # ==========================================

                print(
                    'Comandos disponibles: '
                    'iniciar | parar'
                )

            except EOFError:

                break

            except KeyboardInterrupt:

                self.detener.set()

                break


# ==========================================================
# MAIN
# ==========================================================

def main(args=None):

    rclpy.init(args=args)

    nodo = ControlSecuencia()

    try:

        rclpy.spin(nodo)

    except KeyboardInterrupt:

        nodo.detener.set()

    finally:

        nodo.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
