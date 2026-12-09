"""Lógica pura de bfmc_hardware_bridge: qué enviar al ESP32 y qué reporta.

No importa ROS, no toca el puerto serial y no lee el reloj: recibe el instante
actual como argumento.

Reglas (ADR-0002 y ADR-0003), para el firmware actual de Bosch-Aura/embedded:

- En cada ciclo se envían dirección y velocidad, aunque no hayan cambiado. Eso
  alimenta el watchdog del ESP32 (300 ms). El firmware deja la velocidad
  latcheada; si el último comando de ROS es viejo, se envía velocidad 0 y
  dirección al centro.
- El firmware solo emite eventos cuando algo cambia: andando a velocidad
  constante no dice nada. Para saber que sigue vivo, el puente reenvía cada
  `heartbeat_period_s` el pedido de stop vigente (M:SYS_STOP o M:SYS_RESUME).
  Como el ESP32 ya está así, no cambia nada, pero siempre lo confirma con
  EVENT:CMD_EXECUTED, y esa respuesta mantiene `link_up`.
- Al abrir el puerto, o si el ESP32 se reinicia, se lo arma. Si el ESP32 ya estaba
  armado (el puerto se abrió sin reiniciar la placa), confirma sin STATE_CHANGED: el
  puente le pide entonces el estado con M:STATUS hasta saberlo.
- Un FAULT por E-STOP no se rearma solo: hace falta `request_arm()`. Un FAULT por
  watchdog lo levanta el propio firmware cuando el enlace vuelve estable 500 ms
  (EVENT:WATCHDOG_RECOVERED + STATE_CHANGED), con la velocidad en 0; el puente solo
  refleja el estado nuevo y el auto se mueve con el próximo comando de /cmd/drive.
- Otro nodo puede pedir detener el auto (`request_stop(True)`) o que vuelva a
  arrancar (`request_stop(False)`). Se reintenta hasta que el ESP32 lo confirme.
  El ESP32 olvida el stop al reiniciarse, así que se le vuelve a enviar.
- Ante un obstáculo frena el firmware (bloquea el avance) y avisa con
  OBSTACLE_DETECTED:<cm> y OBSTACLE_CLEARED. El puente lo informa y no manda
  ningún freno por su cuenta.
- Desde el firmware del 07/11, si el obstáculo se va y adelante no queda nada al
  alcance, el ESP32 suelta solo el bloqueo (2 s sin eco). Con el sensor muerto
  (cable suelto) NO lo suelta, a propósito. `auto_obstacle_reset` (mandar
  M:OBSTACLE_RESET una vez cuando el sensor está en silencio) queda por
  compatibilidad con el firmware viejo y va apagado: prendido, destrabaría el auto
  con el sensor desconectado. `request_obstacle_reset()` sigue sirviendo a mano.
- Se envía como mucho un comando de gestión (M:) por ciclo, con esta prioridad:
  stop sin confirmar, armado, reset de obstáculo, pedido de estado y latido.
- Registro: todo lo que el ESP32 informa y antes se ignoraba (velocidad rechazada,
  STOPPED_BY, retención por obstáculo, recuperación del watchdog, E-STOP y las líneas
  de log "[Control] >>>" y "[Supervisor] watchdog") queda como aviso en `take_notices()`,
  una línea por evento. Lo aplicado (SET_SPEED, SET_STEER) llega seguido: solo se guarda
  el último valor. También avisa cuando el comando de ROS vence y se manda velocidad 0,
  y cuando vuelve a estar vigente (solo en el cambio).
"""
from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

from bfmc_hardware_bridge.protocol import (
    encode_arm, encode_direction, encode_disarm, encode_obstacle_reset, encode_resume,
    encode_speed, encode_status, encode_steer, encode_stop, Event, parse_line,
)
from bfmc_hardware_bridge.units import Esp32Limits, to_duty, to_servo

ESTADOS = ('DISARMED', 'RUNNING', 'STOPPED', 'FAULT')
# Armado: el ESP32 obedece o, en STOPPED, está armado pero quieto (obstáculo o
# M:SYS_STOP). En ninguno de estos hace falta armar.
ARMADOS = ('RUNNING', 'STOPPED')
# Líneas de log del firmware (sin "EVENT:") que explican una frenada y se registran.
LOGS_A_REGISTRAR = ('[Control] >>>', '[Supervisor] watchdog', '[LinkRx]')
INFO = 'info'
WARN = 'warn'


@dataclass(frozen=True)
class BridgeConfig:
    """Parámetros de la lógica. Sus valores vienen de config/params.yaml."""

    link_timeout_s: float
    cmd_timeout_s: float
    arm_retry_s: float
    heartbeat_period_s: float
    auto_obstacle_reset: bool
    obstacle_reblock_window_s: float
    limits: Esp32Limits

    def __post_init__(self):
        tiempos = (self.link_timeout_s, self.cmd_timeout_s, self.arm_retry_s,
                   self.heartbeat_period_s, self.obstacle_reblock_window_s)
        if min(tiempos) <= 0.0:
            raise ValueError('todos los tiempos deben ser positivos')
        if self.heartbeat_period_s >= self.link_timeout_s:
            raise ValueError('heartbeat_period_s debe ser menor que link_timeout_s')


@dataclass(frozen=True)
class HardwareState:
    """Estado del enlace con el ESP32.

    `obstacle` es verdadero mientras el ESP32 bloquea el avance por el
    ultrasónico; `obstacle_cm` es la distancia a la que lo vio, o None si no la
    informó. `ultrasonic_silent` indica que el sensor lleva 2 s sin ninguna
    lectura válida (espacio abierto o sensor desconectado).
    """

    link_up: bool
    esp32_state: str
    obstacle: bool = False
    obstacle_cm: Optional[int] = None
    ultrasonic_silent: bool = False
    # Lo que el ESP32 aplicó de verdad (EVENT:CMD_EXECUTED:SET_SPEED/SET_STEER) y la
    # velocidad que guarda mientras un obstáculo lo retiene (OBSTACLE_HOLD, STATUS HELD=).
    speed_pwm: int = 0
    steer_angle: int = 0
    held_pwm: int = 0
    stopped_by: str = ''            # EVENT:STOPPED_BY: por qué está en STOPPED
    last_reject: str = ''           # motivo del último EVENT:CMD_REJECTED
    reject_count: int = 0
    # El comando de ROS venció (más viejo que cmd_timeout_s): se manda velocidad 0.
    cmd_stale: bool = True
    cmd_age_s: float = math.nan     # NaN si nunca llegó un comando
    stale_count: int = 0            # veces que venció estando en uso
    commanded_duty: int = 0         # lo que el puente mandó en el último ciclo
    commanded_servo: int = 0

    @property
    def fault(self) -> bool:
        """Indica si el ESP32 está en FAULT: frenó y no acepta tracción hasta rearmarlo."""
        return self.esp32_state == 'FAULT'

    @property
    def stopped(self) -> bool:
        """Indica si el ESP32 está en STOPPED: armado pero quieto (obstáculo o SYS_STOP)."""
        return self.esp32_state == 'STOPPED'


class BridgeLogic:
    """Decide qué enviar al ESP32 y lleva el estado que este reporta."""

    def __init__(self, config: BridgeConfig):
        self._config = config
        self._speed_mps = 0.0
        self._steering_rad = 0.0
        self._cmd_time = None
        self._last_rx = None
        self._state = ''
        self._obstacle = False
        self._obstacle_cm = None
        self._silent = False
        self._direction = None
        self._want_arm = False
        self._last_arm = None
        # Stop pedido por otro nodo: None si nadie pidió nada todavía.
        self._stop_wanted = None
        self._stop_confirmed = True
        self._last_stop = None
        # Reset del obstáculo: pendiente hasta que el ESP32 lo confirme.
        self._reset_pending = False
        self._last_reset = None
        # Destrabe automático: cuándo se hizo el último y si quedó agotado
        # porque el ESP32 volvió a bloquear enseguida.
        self._auto_reset_time = None
        self._auto_reset_exhausted = False
        # Pedido de estado (M:STATUS): último envío.
        self._last_status = None
        # Registro de lo que informa el ESP32 y de lo que manda el puente.
        self._avisos: List[Tuple[str, str]] = []
        self._speed_pwm = 0
        self._steer_angle = 0
        self._held_pwm = 0
        self._stopped_by = ''
        self._last_reject = ''
        self._reject_count = 0
        self._cmd_stale = True
        self._stale_count = 0
        self._commanded_duty = 0
        self._commanded_servo = config.limits.servo_center

    # --- entradas -------------------------------------------------------------
    def on_drive_command(self, speed_mps: float, steering_rad: float, now: float) -> None:
        """Registra el último comando de conducción recibido en /cmd/drive."""
        self._speed_mps = speed_mps
        self._steering_rad = steering_rad
        self._cmd_time = now

    def on_port_opened(self) -> None:
        """El puerto se acaba de abrir: no se sabe nada del ESP32, hay que armarlo."""
        self._state = ''
        self._nueva_sesion()
        self._last_rx = None

    def request_arm(self) -> None:
        """Pide armar el ESP32, por ejemplo para salir de FAULT."""
        self._want_arm = True
        self._last_arm = None

    def request_stop(self, stop: bool) -> None:
        """Pide detener el auto (True: M:SYS_STOP) o que vuelva a arrancar (False: M:SYS_RESUME).

        El pedido queda guardado y se reenvía hasta que el ESP32 lo confirme;
        después se sigue reenviando como latido. Volver a arrancar solo suelta
        el stop: el auto se mueve con el próximo comando de /cmd/drive, y si hay
        un obstáculo delante sigue detenido.
        """
        if stop != self._stop_wanted:
            self._stop_wanted = stop
            self._stop_confirmed = False
            self._last_stop = None

    def request_obstacle_reset(self) -> None:
        """Pide soltar a mano el bloqueo por obstáculo (M:OBSTACLE_RESET).

        Si el obstáculo sigue ahí, el ESP32 vuelve a bloquear en unos 150 ms.
        También rehabilita el destrabe automático si se había agotado.
        """
        self._reset_pending = True
        self._last_reset = None
        self._auto_reset_exhausted = False
        self._auto_reset_time = None

    def on_serial_line(self, line: str, now: float) -> Optional[Event]:
        """Procesa una línea que llegó del ESP32.

        Solo los eventos cuentan como señal de vida del enlace; la depuración y
        el ruido se descartan.

        Returns:
            El evento interpretado, o None si la línea no era un evento.
        """
        evento = parse_line(line)
        if evento is None:
            texto = line.strip()
            if texto.startswith(LOGS_A_REGISTRAR):
                self._avisar(WARN if '>>>' in texto or 'overflow' in texto else INFO,
                             'ESP32: %s' % texto)
            return None
        self._last_rx = now
        self._aplicar(evento, now)
        return evento

    # --- salida -------------------------------------------------------------------
    def next_frames(self, now: float) -> bytes:
        """Devuelve las líneas que hay que enviar en este ciclo, ya concatenadas."""
        tramas: List[bytes] = []
        gestion = self._gestion(now)
        if gestion is not None:
            tramas.append(gestion)

        limits = self._config.limits
        comando_vigente = (self._cmd_time is not None
                           and (now - self._cmd_time) <= self._config.cmd_timeout_s)
        if comando_vigente:
            sentido, duty = to_duty(self._speed_mps, limits)
            servo = to_servo(self._steering_rad, limits)
        else:
            sentido, duty, servo = None, 0, limits.servo_center
        self._registrar_vencimiento(not comando_vigente, now)
        self._commanded_duty, self._commanded_servo = duty, servo

        # El sentido va antes que la velocidad, y solo cuando cambia: el firmware
        # lo recuerda y hace la inversión con su propio tiempo muerto.
        if sentido is not None and sentido != self._direction:
            tramas.append(encode_direction(sentido))
            self._direction = sentido
        tramas.append(encode_steer(servo))
        tramas.append(encode_speed(duty))
        return b''.join(tramas)

    def shutdown_frames(self) -> bytes:
        """Líneas para dejar el auto quieto y desarmado al cerrar el nodo."""
        return encode_speed(0) + encode_disarm()

    def state(self, now: float) -> HardwareState:
        """Estado del enlace en el instante `now`."""
        link_up = (self._last_rx is not None
                   and (now - self._last_rx) <= self._config.link_timeout_s)
        edad = math.nan if self._cmd_time is None else now - self._cmd_time
        return HardwareState(link_up=link_up, esp32_state=self._state,
                             obstacle=self._obstacle, obstacle_cm=self._obstacle_cm,
                             ultrasonic_silent=self._silent,
                             speed_pwm=self._speed_pwm, steer_angle=self._steer_angle,
                             held_pwm=self._held_pwm, stopped_by=self._stopped_by,
                             last_reject=self._last_reject, reject_count=self._reject_count,
                             cmd_stale=self._cmd_stale, cmd_age_s=edad,
                             stale_count=self._stale_count,
                             commanded_duty=self._commanded_duty,
                             commanded_servo=self._commanded_servo)

    def take_notices(self) -> List[Tuple[str, str]]:
        """Devuelve y vacía los avisos pendientes: pares (nivel, texto), nivel INFO o WARN."""
        avisos, self._avisos = self._avisos, []
        return avisos

    def stop_requested(self) -> Optional[bool]:
        """Último pedido de stop: True detener, False arrancar, None si nadie pidió nada."""
        return self._stop_wanted

    # --- internos -------------------------------------------------------------------
    def _avisar(self, nivel, texto):
        self._avisos.append((nivel, texto))

    def _registrar_vencimiento(self, vencido, now):
        """Avisa solo en el cambio entre comando vigente y vencido.

        Antes del primer comando no hay nada que avisar: el puente manda 0 porque nadie
        pidió moverse todavía.
        """
        if vencido == self._cmd_stale:
            return
        self._cmd_stale = vencido
        if self._cmd_time is None:
            return
        if vencido:
            self._stale_count += 1
            self._avisar(WARN, 'comando vencido: edad %d ms > cmd_timeout_s (%d ms), se manda '
                         'velocidad 0' % (round((now - self._cmd_time) * 1000),
                                          round(self._config.cmd_timeout_s * 1000)))
        else:
            self._avisar(INFO, 'comando vigente otra vez')

    def _nueva_sesion(self):
        """El ESP32 arrancó de cero: DISARMED, sin stop ni obstáculo, hacia adelante.

        Si se pidió detener, hay que volver a enviarlo antes de armar. Un pedido
        de arrancar ya está cumplido.
        """
        self._stop_confirmed = self._stop_wanted is not True
        self._last_stop = None
        self._direction = None
        self._obstacle = False
        self._obstacle_cm = None
        self._silent = False
        self._reset_pending = False
        self._last_reset = None
        self._auto_reset_time = None
        self._auto_reset_exhausted = False
        self._want_arm = self._state not in ARMADOS
        self._last_arm = None
        self._last_status = None

    def _encode_stop_vigente(self):
        # Sin pedido todavía, el ESP32 no tiene ningún stop: el latido lo confirma con RESUME.
        return encode_stop() if self._stop_wanted else encode_resume()

    def _gestion(self, now):
        """Como mucho un comando de gestión por ciclo, por orden de prioridad."""
        cfg = self._config

        # 1. Un pedido de stop o de arranque sin confirmar.
        if not self._stop_confirmed and (
                self._last_stop is None or (now - self._last_stop) >= cfg.arm_retry_s):
            self._last_stop = now
            return self._encode_stop_vigente()

        # 2. Armar.
        if self._want_arm and (
                self._last_arm is None or (now - self._last_arm) >= cfg.arm_retry_s):
            self._last_arm = now
            return encode_arm()

        # 3. Soltar el obstáculo (a mano o automático).
        if self._debe_destrabar_solo():
            self._reset_pending = True
            self._last_reset = None
            self._auto_reset_time = now
        if self._reset_pending and (
                self._last_reset is None or (now - self._last_reset) >= cfg.arm_retry_s):
            self._last_reset = now
            return encode_obstacle_reset()

        # 4. Estado desconocido con el ESP32 ya armado (se abrió el puerto sin reiniciar la
        #    placa): pedirlo. La respuesta también es señal de vida.
        if (self._state == '' and not self._want_arm and self._last_rx is not None
                and (self._last_status is None
                     or (now - self._last_status) >= cfg.arm_retry_s)):
            self._last_status = now
            return encode_status()

        # 5. Latido: el mismo pedido de stop, que el ESP32 siempre confirma.
        if self._stop_confirmed and (
                self._last_stop is None or (now - self._last_stop) >= cfg.heartbeat_period_s):
            self._last_stop = now
            return self._encode_stop_vigente()
        return None

    def _debe_destrabar_solo(self):
        return (self._config.auto_obstacle_reset and self._obstacle and self._silent
                and not self._reset_pending and not self._auto_reset_exhausted
                and self._auto_reset_time is None)

    def _aplicar(self, evento: Event, now: float):
        nombre, args = evento.name, evento.args
        if nombre == 'SYSTEM_READY':
            # El ESP32 se reinició. El estado inicial ya llegó: el firmware lo
            # emite antes de este evento.
            self._nueva_sesion()
            self._avisar(WARN, 'ESP32 reiniciado (SYSTEM_READY)')
        elif nombre == 'STATE_CHANGED' and args and args[0] in ESTADOS:
            self._cambiar_estado(args[0])
        elif nombre in ('WATCHDOG_TIMEOUT', 'ESTOP_TRIGGERED'):
            self._cambiar_estado('FAULT')
            self._avisar(WARN, 'ESP32: %s' % ':'.join((nombre,) + args))
        elif nombre in ('WATCHDOG_RECOVERED', 'ESTOP_RELEASED'):
            self._avisar(INFO, 'ESP32: %s' % nombre)
        elif nombre == 'STOPPED_BY':
            self._stopped_by = args[0] if args else ''
            self._avisar(INFO, 'ESP32 en STOPPED por %s' % (self._stopped_by or '?'))
        elif nombre == 'CMD_REJECTED':
            self._last_reject = ':'.join(args)
            self._reject_count += 1
            self._avisar(WARN, 'ESP32 rechazó %s' % (self._last_reject or '?'))
        elif nombre in ('OBSTACLE_HOLD', 'OBSTACLE_RESUMED'):
            pwm = _entero(args)
            self._held_pwm = pwm if nombre == 'OBSTACLE_HOLD' and pwm is not None else 0
            if nombre == 'OBSTACLE_HOLD':
                self._avisar(WARN, 'ESP32 frenó por obstáculo y guardó la velocidad %s'
                             % (pwm if pwm is not None else '?'))
            else:
                self._avisar(INFO, 'ESP32 retomó la velocidad %s después del obstáculo'
                             % (pwm if pwm is not None else '?'))
        elif nombre == 'FATAL':
            self._avisar(WARN, 'ESP32: %s' % ':'.join((nombre,) + args))
        elif nombre == 'OBSTACLE_DETECTED':
            self._al_detectar_obstaculo(args, now)
        elif nombre == 'OBSTACLE_CLEARED':
            self._obstacle = False
            self._obstacle_cm = None
            # Mientras está agotado no hay destrabes automáticos: este despeje lo
            # hizo el propio firmware o una persona, y la próxima frenada es otra.
            self._auto_reset_exhausted = False
        elif nombre == 'ULTRASONIC_SILENT':
            self._silent = True
        elif nombre == 'ULTRASONIC_OK':
            self._silent = False
        elif nombre == 'CMD_EXECUTED' and args:
            self._confirmado(args[0], args[1:])
        elif nombre == 'STATUS' and args and args[0] in ESTADOS:
            self._al_recibir_estado(args)

    def _al_recibir_estado(self, args):
        """EVENT:STATUS:<estado>:SYS_STOP=<0|1>:OBSTACLE=<0|1>:SPEED=<pwm>:HELD=<pwm>."""
        self._cambiar_estado(args[0])
        campos = dict(arg.split('=', 1) for arg in args[1:] if '=' in arg)
        if campos.get('OBSTACLE') in ('0', '1'):
            self._obstacle = campos['OBSTACLE'] == '1'
            if not self._obstacle:
                self._obstacle_cm = None
        if campos.get('SPEED', '').isdigit():
            self._speed_pwm = int(campos['SPEED'])
        if campos.get('HELD', '').isdigit():
            self._held_pwm = int(campos['HELD'])

    def _al_detectar_obstaculo(self, args, now):
        self._obstacle = True
        self._obstacle_cm = int(args[0]) if args and args[0].isdigit() else None
        # Detectar un obstáculo exige lecturas válidas: el sensor no está en silencio.
        self._silent = False
        if self._auto_reset_time is not None:
            # Volvió a bloquear justo después de un destrabe automático: es la
            # misma frenada y no se insiste. Si pasó más tiempo, es otra frenada.
            if (now - self._auto_reset_time) <= self._config.obstacle_reblock_window_s:
                self._auto_reset_exhausted = True
            self._auto_reset_time = None

    def _confirmado(self, comando, valores=()):
        if comando in ('SET_SPEED', 'SET_STEER'):
            # Llegan en cada cambio de velocidad o de dirección: se guarda el último, sin aviso.
            valor = _entero(valores)
            if valor is not None:
                if comando == 'SET_SPEED':
                    self._speed_pwm = valor
                else:
                    self._steer_angle = valor
        elif comando == 'BRAKE_NOW':
            self._avisar(WARN, 'ESP32 ejecutó BRAKE_NOW')
        elif comando in ('SYS_STOP', 'SYS_RESUME'):
            # El firmware confirma siempre, aunque el stop ya estuviera así. Una
            # confirmación del pedido anterior no cuenta para el nuevo.
            if (comando == 'SYS_STOP') == bool(self._stop_wanted):
                self._stop_confirmed = True
        elif comando == 'SYS_ARM':
            # Si ya estaba armado, el firmware confirma sin emitir STATE_CHANGED.
            self._want_arm = False
        elif comando == 'OBSTACLE_RESET':
            self._reset_pending = False

    def _cambiar_estado(self, estado):
        self._state = estado
        if estado != 'STOPPED':
            # STOPPED_BY explica un STOPPED; en otro estado ya no vale.
            self._stopped_by = ''
        # Armado conseguido: a partir de acá un FAULT no se rearma solo.
        if estado in ARMADOS:
            self._want_arm = False


def _entero(args) -> Optional[int]:
    """El primer argumento como entero, o None si no hay o no es un número."""
    return int(args[0]) if args and args[0].isdigit() else None
