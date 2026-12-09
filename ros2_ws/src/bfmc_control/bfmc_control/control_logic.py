"""Lógica pura de bfmc_control: dirección y velocidad sobre el estado del carril.

El giro lo calcula un algoritmo intercambiable (`algorithm`, ADR-0004), cada uno en su
archivo de algoritmos/: el PID sobre "desvío + peso × rumbo" (A2-138, pid.py) y Pure
Pursuit (A2-155, pure_pursuit.py). Esta clase hace lo que es igual para todos, así una
comparación entre algoritmos solo cambia el algoritmo:

- Sin carril (o con poca confianza): sostiene el último giro hold_steer_s y después
  endereza, a lost_speed_factor de la velocidad de crucero.
- Límite físico: si la curva del carril es más cerrada que R_min = L / tan(max_steer_rad)
  (informe, 4.12.1), baja la velocidad a infeasible_curve_speed_factor.
- Piso de velocidad con giro grande: con |giro| >= turn_min_speed_steer_rad la velocidad
  no baja del mínimo de ese lado (turn_min_speed_left_mps / turn_min_speed_right_mps),
  para que el motor pueda mover el auto con las ruedas giradas.
- Forma de la salida: saturación en max_steer_rad, filtro exponencial y límite de
  velocidad de giro.

No importa ROS ni lee el reloj: recibe el instante actual como argumento, así el
comportamiento en el tiempo se verifica sin esperar.

Convenciones (las mismas que bfmc_interfaces): unidades SI, y un error o un
ángulo positivo es hacia la izquierda.
"""
import math

from bfmc_control import algoritmos
from bfmc_control.algoritmos.base import limitar
from bfmc_control.tipos import (  # noqa: F401 (se reexportan: los usan el nodo y los tests)
    ALGORITMOS, ControlConfig, ControlOutput, curvatura_confiable, LaneInput, PID, PURE_PURSUIT,
)


class ControlLogic:
    """Convierte el estado del carril en un ángulo de dirección y una velocidad."""

    def __init__(self, config: ControlConfig):
        self._config = config
        self._algoritmo = algoritmos.crear(config.algorithm)
        self._last_steer = None
        self._last_time = None
        self._ultimo_giro_usable = 0.0
        self._ultimo_instante_usable = None

    @property
    def config(self) -> ControlConfig:
        """Configuración en uso."""
        return self._config

    @property
    def algoritmo(self):
        """El algoritmo de giro en uso (una instancia de algoritmos.AlgoritmoDeGiro)."""
        return self._algoritmo

    def set_config(self, config: ControlConfig) -> None:
        """Cambia la configuración sin reiniciar el filtro de la salida.

        Si cambia el algoritmo, el nuevo arranca limpio (sin integral ni curvatura vieja).
        Si no, sigue con su estado: cambiar una ganancia en vivo no reinicia el PID.
        """
        if config.algorithm != self._config.algorithm:
            self._algoritmo = algoritmos.crear(config.algorithm)
        self._config = config

    def update(self, lane: LaneInput, now: float, en_marcha: bool = True) -> ControlOutput:
        """Calcula el comando para el estado del carril recibido.

        Args:
            lane: estado del carril.
            now: instante actual en segundos. Lo provee quien llama.
            en_marcha: False con el auto detenido (el ESP32 no está en RUNNING). El giro se
                sigue calculando, pero el algoritmo no acumula memoria (el integral del PID):
                si no, se carga con el auto quieto y arranca girado.
        """
        cfg = self._config
        usable = lane.detected and lane.confidence >= cfg.min_confidence
        if not en_marcha:
            self._algoritmo.al_detenerse()

        if not usable:
            self._algoritmo.al_perder_el_carril()
            steer = self._dar_forma(self._giro_sin_carril(now), now)
            return ControlOutput(steer, cfg.cruise_speed_mps * cfg.lost_speed_factor)

        objetivo, velocidad = self._algoritmo.calcular(cfg, lane, now)
        if not en_marcha:
            self._algoritmo.al_detenerse()      # y al arrancar, empieza de cero
        steer = self._dar_forma(limitar(objetivo, cfg.max_steer_rad), now)
        if cfg.algorithm == PID:
            # El PID baja la velocidad según cuánto gira (slowdown_gain), como siempre.
            velocidad = cfg.cruise_speed_mps * (
                1.0 - cfg.slowdown_gain * abs(steer) / cfg.max_steer_rad)
        velocidad *= self._factor_curva_imposible(lane)
        velocidad = self._piso_con_giro(steer, velocidad)
        self._ultimo_giro_usable = steer
        self._ultimo_instante_usable = now
        return ControlOutput(steer, velocidad)

    def curvatura_maxima(self) -> float:
        """Curvatura más cerrada que el auto puede seguir: tan(max_steer_rad) / L [1/m]."""
        cfg = self._config
        if cfg.pure_pursuit is None:
            return math.inf
        return math.tan(cfg.max_steer_rad) / cfg.pure_pursuit.wheelbase_m

    def _factor_curva_imposible(self, lane: LaneInput) -> float:
        cfg = self._config
        if cfg.infeasible_curve_speed_factor >= 1.0:
            return 1.0
        # Solo con la curvatura confiable: si es ruido, frenaría en las rectas.
        if curvatura_confiable(cfg, lane) and abs(lane.curvature) > self.curvatura_maxima():
            return cfg.infeasible_curve_speed_factor
        return 1.0

    def _piso_con_giro(self, steer: float, velocidad: float) -> float:
        """Con giro grande, sube la velocidad al mínimo de ese lado.

        Con las ruedas giradas el motor necesita más duty para mover el auto, y en este auto
        más hacia la izquierda (giro positivo). Pruebas del 2026-12-09 sobre la tela, con el
        giro al tope: a la izquierda avanza desde duty 240 (0,435 m/s) y a la derecha desde 232
        (0,40 m/s). Solo sube una velocidad que ya es mayor que 0: un pedido de quedarse quieto
        se respeta.
        """
        cfg = self._config
        minimo = cfg.turn_min_speed_left_mps if steer > 0.0 else cfg.turn_min_speed_right_mps
        if minimo > 0.0 and velocidad > 0.0 and abs(steer) >= cfg.turn_min_speed_steer_rad:
            return max(velocidad, minimo)
        return velocidad

    def _giro_sin_carril(self, now):
        """Giro objetivo sin carril: el último usable durante hold_steer_s, después el centro.

        Perder el carril en plena curva suele ser porque las líneas salieron de la vista: si
        se endereza en ese momento el auto se va de la pista. Sostener el giro un rato le da
        tiempo a volver a ver las líneas.
        """
        ultimo = self._ultimo_instante_usable
        if ultimo is not None and 0.0 <= now - ultimo <= self._config.hold_steer_s:
            return self._ultimo_giro_usable
        return 0.0

    def _dar_forma(self, objetivo, now):
        """Filtra la salida y limita su velocidad de cambio."""
        cfg = self._config
        if self._last_steer is None:
            steer = objetivo
        else:
            filtrado = cfg.filter_alpha * objetivo + (1.0 - cfg.filter_alpha) * self._last_steer
            dt = now - self._last_time
            if dt > 0.0:
                maximo = cfg.max_steer_rate_rad_s * dt
                filtrado = self._last_steer + limitar(filtrado - self._last_steer, maximo)
            steer = filtrado
        steer = limitar(steer, cfg.max_steer_rad)
        self._last_steer = steer
        self._last_time = now
        return steer
