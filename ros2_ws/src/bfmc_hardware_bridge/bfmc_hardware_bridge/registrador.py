"""Graba en disco todo lo del ESP32, con hora, junto con lo que explica una frenada.

Es aparte del puente: se puede arrancar y parar con el auto andando, sin tocar el puerto
serial ni el ESP32. Escribe una carpeta por corrida, ~/registros/esp32/<fecha_hora>/, con
un CSV por topic. Cada fila empieza con la hora de llegada (de la pared, con ms) y la del
reloj de ROS, así las filas de distintos archivos se pueden cruzar. Cada línea se guarda
enseguida en disco (flush): si la Jetson se reinicia, lo grabado queda.

    esp32_log.csv   cada línea cruda del ESP32 (/hardware/esp32_log)
    estado.csv      /hardware/status completo (con el duty y el servo aplicados y mandados)
    cmd_drive.csv   el comando final que recibe el puente (/cmd/drive)
    decision.csv    estado y motivo de bfmc_decision (/vehicle/state)
    carril.csv      lo principal de /perception/lane

Uso: ros2 run bfmc_hardware_bridge registrar_esp32 [carpeta_base]
"""
import csv
from datetime import datetime
import math
import os
import sys

# Campos de cada mensaje que van a su CSV, en orden. Un campo que el mensaje no tenga
# (por ejemplo, un HardwareStatus viejo) queda vacío.
CAMPOS_ESTADO = (
    'link_up', 'esp32_state', 'stopped_by', 'watchdog_tripped', 'obstacle_stop',
    'obstacle_distance_m', 'ultrasonic_silent', 'speed_pwm', 'commanded_duty', 'steer_angle',
    'commanded_servo', 'held_pwm', 'cmd_stale', 'cmd_age_s', 'stale_count', 'last_reject',
    'reject_count',
)
CAMPOS_CARRIL = (
    'mode', 'detected', 'left_valid', 'right_valid', 'lateral_error_m', 'heading_error_rad',
    'curvature', 'curvature_std', 'confidence', 'intersection_detected',
)
CAMPOS_DECISION = ('state', 'active_maneuver', 'reason')


def hora_de_pared(segundos: float) -> str:
    """Hora local con milisegundos, por ejemplo 2026-12-09 01:42:51.123."""
    return datetime.fromtimestamp(segundos).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def valor(objeto, campo):
    """El campo `campo` de `objeto` listo para el CSV: vacío si falta o no es finito."""
    dato = getattr(objeto, campo, '')
    if isinstance(dato, float) and not math.isfinite(dato):
        return ''
    if isinstance(dato, bool):
        return int(dato)
    if isinstance(dato, float):
        return round(dato, 4)
    return dato


def fila(t_pared: float, t_ros: float, objeto, campos) -> list:
    """Una fila de CSV: horas de llegada y los campos pedidos del mensaje."""
    return [hora_de_pared(t_pared), '%.3f' % t_ros] + [valor(objeto, c) for c in campos]


class ArchivoCsv:
    """Un CSV que se escribe línea por línea y se guarda en disco enseguida."""

    def __init__(self, ruta, encabezado):
        self._archivo = open(ruta, 'w', newline='', encoding='utf-8')
        self._csv = csv.writer(self._archivo)
        self.escribir(['hora', 't_ros'] + list(encabezado))

    def escribir(self, filas):
        self._csv.writerow(filas)
        self._archivo.flush()

    def cerrar(self):
        self._archivo.close()


def main(args=None):
    import time

    from ackermann_msgs.msg import AckermannDriveStamped
    from bfmc_interfaces.msg import HardwareStatus, LaneState, VehicleState
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    base = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else \
        os.path.expanduser('~/registros/esp32')
    carpeta = os.path.join(base, datetime.now().strftime('%Y-%m-%d_%H%M%S'))
    os.makedirs(carpeta, exist_ok=True)

    rclpy.init(args=args)
    nodo = rclpy.create_node('registrador_esp32')
    reloj = nodo.get_clock()
    archivos = {
        'log': ArchivoCsv(os.path.join(carpeta, 'esp32_log.csv'), ['linea']),
        'estado': ArchivoCsv(os.path.join(carpeta, 'estado.csv'), CAMPOS_ESTADO),
        'cmd': ArchivoCsv(os.path.join(carpeta, 'cmd_drive.csv'),
                          ['speed_mps', 'steering_rad']),
        'decision': ArchivoCsv(os.path.join(carpeta, 'decision.csv'), CAMPOS_DECISION),
        'carril': ArchivoCsv(os.path.join(carpeta, 'carril.csv'), CAMPOS_CARRIL),
    }

    def ahora():
        return time.time(), reloj.now().nanoseconds / 1e9

    def guardar(nombre, campos):
        def callback(msg):
            archivos[nombre].escribir(fila(*ahora(), msg, campos))
        return callback

    def guardar_comando(msg):
        archivos['cmd'].escribir(fila(*ahora(), msg.drive, ('speed', 'steering_angle')))

    # BEST_EFFORT recibe de publicadores confiables y no confiables; el log del ESP32 va
    # confiable para no perder líneas.
    confiable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
    nodo.create_subscription(String, '/hardware/esp32_log', guardar('log', ('data',)), confiable)
    nodo.create_subscription(HardwareStatus, '/hardware/status',
                             guardar('estado', CAMPOS_ESTADO), confiable)
    nodo.create_subscription(AckermannDriveStamped, '/cmd/drive', guardar_comando,
                             qos_profile_sensor_data)
    nodo.create_subscription(VehicleState, '/vehicle/state',
                             guardar('decision', CAMPOS_DECISION), qos_profile_sensor_data)
    nodo.create_subscription(LaneState, '/perception/lane',
                             guardar('carril', CAMPOS_CARRIL), qos_profile_sensor_data)
    nodo.get_logger().info('grabando en %s' % carpeta)
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        for archivo in archivos.values():
            archivo.cerrar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
