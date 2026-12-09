"""Nodo ROS2 de bfmc_hardware_bridge: único dueño del puerto serial."""
from ackermann_msgs.msg import AckermannDriveStamped
from bfmc_hardware_bridge.hardware_bridge_logic import BridgeConfig, BridgeLogic, WARN
from bfmc_hardware_bridge.line_buffer import LineBuffer
from bfmc_hardware_bridge.serial_port import PySerialPort
from bfmc_hardware_bridge.units import Esp32Limits
from bfmc_interfaces.msg import HardwareStatus
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

PARAMETROS_DECIMALES = (
    'send_rate_hz', 'status_rate_hz', 'reconnect_period_s', 'link_timeout_s',
    'cmd_timeout_s', 'arm_retry_s', 'heartbeat_period_s', 'obstacle_reblock_window_s',
    'max_speed_mps', 'max_steer_rad',
)
PARAMETROS_ENTEROS = (
    'baud_rate', 'duty_start', 'duty_max', 'servo_left', 'servo_center', 'servo_right',
)
PARAMETROS_BOOLEANOS = ('start_stopped', 'auto_obstacle_reset')
PARAMETROS_TEXTO = (
    'serial_port', 'cmd_topic', 'status_topic', 'status_frame_id', 'arm_service',
    'stop_service', 'obstacle_reset_service', 'esp32_log_topic',
)


def abrir_puerto_real(ruta, baud_rate):
    return PySerialPort(ruta, baud_rate)


class HardwareBridgeNode(Node):
    """Traduce los comandos de ROS al protocolo del ESP32 y publica lo que este reporta.

    En cada ciclo lee el puerto, procesa lo recibido y envía velocidad y
    dirección: las del último comando, o 0 y centro si el comando es viejo.
    Eso alimenta el watchdog del ESP32. Además reenvía el pedido de stop vigente
    como latido, para que el ESP32 conteste y se sepa que sigue vivo. Si el
    ESP32 se detiene por un obstáculo, el nodo lo informa en /hardware/status.

    Todos los parámetros se declaran sin valor por defecto: los valores viven en
    config/params.yaml y, si falta alguno, el nodo falla al arrancar.

    Args:
        port_factory: función (ruta, baud_rate) que devuelve un puerto. Los tests
            inyectan uno simulado.
    """

    def __init__(self, port_factory=abrir_puerto_real):
        super().__init__('hardware_bridge')
        self._port_factory = port_factory

        for nombre in PARAMETROS_BOOLEANOS:
            self.declare_parameter(nombre, Parameter.Type.BOOL)
        for nombre in PARAMETROS_TEXTO:
            self.declare_parameter(nombre, Parameter.Type.STRING)
        for nombre in PARAMETROS_ENTEROS:
            self.declare_parameter(nombre, Parameter.Type.INTEGER)
        for nombre in PARAMETROS_DECIMALES:
            self.declare_parameter(nombre, Parameter.Type.DOUBLE)

        self._logic = BridgeLogic(BridgeConfig(
            link_timeout_s=self._param('link_timeout_s'),
            cmd_timeout_s=self._param('cmd_timeout_s'),
            arm_retry_s=self._param('arm_retry_s'),
            heartbeat_period_s=self._param('heartbeat_period_s'),
            auto_obstacle_reset=self._param('auto_obstacle_reset'),
            obstacle_reblock_window_s=self._param('obstacle_reblock_window_s'),
            limits=Esp32Limits(
                max_speed_mps=self._param('max_speed_mps'),
                max_steer_rad=self._param('max_steer_rad'),
                duty_start=self._param('duty_start'),
                duty_max=self._param('duty_max'),
                servo_left=self._param('servo_left'),
                servo_center=self._param('servo_center'),
                servo_right=self._param('servo_right'),
            ),
        ))
        if self._param('start_stopped'):
            # El auto arranca quieto: se mueve cuando alguien lo pide por /hardware/stop.
            self._logic.request_stop(True)
        self._lineas = LineBuffer()
        self._port = None
        self._ultimo_intento = None
        self._ultimo_estado = None
        self._estado_informado = None
        self._obstaculo_informado = False
        self._enlace_informado = None
        self._silencio_informado = False

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_estado = self.create_publisher(
            HardwareStatus, self._param('status_topic'), reliable)
        # Cada línea que llega del ESP32, tal cual, entienda el puente o no lo que dice.
        self._pub_log = self.create_publisher(
            String, self._param('esp32_log_topic'), QoSProfile(depth=100))
        self.create_subscription(
            AckermannDriveStamped, self._param('cmd_topic'), self._on_cmd, reliable)
        self.create_service(Trigger, self._param('arm_service'), self._on_arm)
        self.create_service(SetBool, self._param('stop_service'), self._on_stop)
        self.create_service(
            Trigger, self._param('obstacle_reset_service'), self._on_obstacle_reset)

        self._timer = self.create_timer(1.0 / self._param('send_rate_hz'), self._ciclo)
        self.get_logger().info('hardware_bridge iniciado')

    # --- parámetros ---------------------------------------------------------
    def _param(self, nombre):
        return self.get_parameter(nombre).value

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    # --- mensajes y servicios de ROS -----------------------------------------
    def _on_cmd(self, msg: AckermannDriveStamped):
        self._logic.on_drive_command(msg.drive.speed, msg.drive.steering_angle, self._now_s())

    def _on_arm(self, _request, response):
        # Es la salida de FAULT: el puente nunca rearma solo después de un fallo.
        self._logic.request_arm()
        response.success = True
        response.message = 'armado pedido; se confirma en %s' % self._param('status_topic')
        self.get_logger().info('armado del ESP32 pedido por servicio')
        return response

    def _on_stop(self, request, response):
        # true: detener (M:SYS_STOP, queda enganchado). false: arrancar (M:SYS_RESUME).
        self._logic.request_stop(request.data)
        accion = 'detener' if request.data else 'arrancar'
        response.success = True
        response.message = '%s pedido; el ESP32 lo confirma con STOPPED/RUNNING' % accion
        self.get_logger().info('%s el auto pedido por servicio' % accion)
        return response

    def _on_obstacle_reset(self, _request, response):
        # Suelta el bloqueo del ultrasónico; si el obstáculo sigue ahí, el ESP32 vuelve a frenar.
        self._logic.request_obstacle_reset()
        response.success = True
        response.message = 'destrabe pedido; si el obstáculo sigue, el ESP32 vuelve a frenar'
        self.get_logger().info('destrabe del obstáculo pedido por servicio')
        return response

    # --- puerto serial ------------------------------------------------------
    def _asegurar_puerto(self, now):
        if self._port is not None:
            return
        espera = self._param('reconnect_period_s')
        if self._ultimo_intento is not None and (now - self._ultimo_intento) < espera:
            return
        self._ultimo_intento = now
        try:
            self._port = self._port_factory(self._param('serial_port'), self._param('baud_rate'))
        except (OSError, ValueError) as error:
            self._port = None
            self.get_logger().warning('no se pudo abrir el puerto serial: %s' % error)
            return
        self._lineas = LineBuffer()
        self._logic.on_port_opened()
        self.get_logger().info('puerto serial abierto: %s' % self._param('serial_port'))

    def _cerrar_puerto(self, motivo):
        self.get_logger().warning('puerto serial caído: %s' % motivo)
        try:
            self._port.close()
        except OSError:
            pass
        self._port = None

    def _ciclo(self):
        now = self._now_s()
        self._asegurar_puerto(now)

        if self._port is not None:
            try:
                for linea in self._lineas.feed(self._port.read_available()):
                    self._pub_log.publish(String(data=linea))
                    self._logic.on_serial_line(linea, now)
                self._port.write(self._logic.next_frames(now))
            except OSError as error:
                self._cerrar_puerto(error)
        self._registrar_avisos()

        # Un cambio de estado o de obstáculo se publica enseguida: bfmc_decision no tiene que
        # esperar al próximo turno de status_rate_hz para enterarse.
        cambio = self._informar_cambio_de_estado(now)
        self._publicar_estado(now, forzar=cambio)

    # --- publicaciones --------------------------------------------------------
    def _registrar_avisos(self):
        """Pasa al log del nodo lo que la lógica registró del ESP32, una línea por evento."""
        for nivel, texto in self._logic.take_notices():
            if nivel == WARN:
                self.get_logger().warning(texto)
            else:
                self.get_logger().info(texto)

    def _informar_cambio_de_estado(self, now):
        """Registra los cambios de estado, enlace, obstáculo o sensor; True si hubo alguno."""
        estado = self._logic.state(now)
        cambio = (estado.esp32_state != self._estado_informado
                  or estado.obstacle != self._obstaculo_informado
                  or estado.link_up != self._enlace_informado
                  or estado.ultrasonic_silent != self._silencio_informado)
        if estado.link_up != self._enlace_informado:
            self._enlace_informado = estado.link_up
            if estado.link_up:
                self.get_logger().info('enlace con el ESP32 arriba')
            else:
                self.get_logger().warning('enlace con el ESP32 caído: no llegan eventos')
        if estado.ultrasonic_silent != self._silencio_informado:
            self._silencio_informado = estado.ultrasonic_silent
            if estado.ultrasonic_silent:
                self.get_logger().info(
                    'ultrasónico sin lecturas válidas (espacio abierto o sensor desconectado)')
            else:
                self.get_logger().info('ultrasónico con lecturas válidas otra vez')
        if estado.esp32_state != self._estado_informado:
            self._estado_informado = estado.esp32_state
            texto = 'ESP32 en estado %s' % (estado.esp32_state or '?')
            if estado.fault:
                self.get_logger().error(
                    texto + ': frenado; para rearmarlo, llamar a %s' % self._param('arm_service'))
            else:
                self.get_logger().info(texto)
        if estado.obstacle != self._obstaculo_informado:
            self._obstaculo_informado = estado.obstacle
            if estado.obstacle:
                distancia = '?' if estado.obstacle_cm is None else str(estado.obstacle_cm)
                self.get_logger().warning(
                    'obstáculo a %s cm: el ESP32 bloqueó el avance' % distancia)
            else:
                self.get_logger().info('obstáculo despejado')
        return cambio

    def _publicar_estado(self, now, forzar=False):
        periodo = 1.0 / self._param('status_rate_hz')
        reciente = self._ultimo_estado is not None and (now - self._ultimo_estado) < periodo
        if reciente and not forzar:
            return
        self._ultimo_estado = now
        estado = self._logic.state(now)
        msg = HardwareStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._param('status_frame_id')
        msg.link_up = estado.link_up
        # El firmware no distingue el motivo del FAULT (watchdog o E-STOP); en los dos
        # casos frenó y espera que lo rearmen. Un obstáculo no es FAULT: va aparte.
        msg.watchdog_tripped = estado.fault
        msg.obstacle_stop = estado.obstacle
        msg.ultrasonic_silent = estado.ultrasonic_silent
        msg.esp32_state = estado.esp32_state
        msg.obstacle_distance_m = (
            estado.obstacle_cm / 100.0
            if estado.obstacle and estado.obstacle_cm is not None else float('nan'))
        # El firmware no informa su versión ni confirma secuencias (ADR-0002).
        msg.firmware_version = ''
        msg.last_seq = 0
        msg.speed_pwm = estado.speed_pwm
        msg.steer_angle = estado.steer_angle
        msg.held_pwm = estado.held_pwm
        msg.stopped_by = estado.stopped_by
        msg.last_reject = estado.last_reject
        msg.reject_count = estado.reject_count
        msg.cmd_stale = estado.cmd_stale
        msg.cmd_age_s = float(estado.cmd_age_s)
        msg.stale_count = estado.stale_count
        msg.commanded_duty = estado.commanded_duty
        msg.commanded_servo = estado.commanded_servo
        self._pub_estado.publish(msg)

    def destroy_node(self):
        if self._port is not None:
            try:
                self._port.write(self._logic.shutdown_frames())
                self._port.close()
            except OSError:
                pass
            self._port = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
