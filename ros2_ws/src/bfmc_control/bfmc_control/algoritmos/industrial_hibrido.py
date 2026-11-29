"""Algoritmo `industrial_hibrido`: el control lateral del informe de Ingeniería Industrial.

Es un algoritmo de REFERENCIA de la etapa anterior (informe "Desarrollo de vehículo autónomo
en escala 1:10", 5.2.4.5 y 5.2.4.6, Figura 29, Qualifications de marzo de 2026), reproducido
para compararlo con `pid` y `pure_pursuit` con el mismo resto del sistema. No es el de por
defecto.

El informe separa el problema en dos niveles (4.7.5):

1. Módulo geométrico: "hacia dónde debería dirigirse el vehículo". Combina la posición actual
   y la dirección futura del carril en una única variable de error (4.6.4, 4.6.5):
   - Dirección futura θC: el ángulo del segmento que une el centro del carril en el punto
     actual con el centro en el punto anticipado, `industrial_lookahead_m` más adelante,
     θC = atan2(Δx, Δy). "No es la curvatura matemática, sino una estimación económica".
   - Posición actual: el desvío lateral en el punto actual.
   - Error: e = θC + `industrial_lateral_gain` · desvío [rad].
2. Regulación: el flujo de la Figura 29, en este orden:
   filtro de la entrada (exponencial, `industrial_input_alpha`) → zona muerta
   (`industrial_deadband_rad`) → PID con el Δt real (4.7.1) y anti-windup por limitación del
   integral (`industrial_integral_limit_rad`) → suavizado exponencial de la salida
   (`industrial_output_alpha`, 4.7.6) → limitación al tope del servo (la hace ControlLogic,
   común a todos).

Cómo se lleva al contrato de este repo (ADR-0004: el algoritmo recibe LaneState, no la
imagen):
- El centro del carril se reconstruye con lo que publica bfmc_lane_detection en su fila de
  medición: x(s) = desvío + tan(rumbo) · s + curvatura · s² / 2. El "punto actual" es esa fila (la
  más cercana que la cámara ve bien, como el borde de abajo de la vista cenital del informe) y
  el anticipado está `industrial_lookahead_m` más adelante. Así θC = atan2(x(Ld) − x(0), Ld).
- La curvatura es la confiable (base.CurvaturaConfiable), la misma que usan los demás: con una
  sola línea se toma 0 y θC queda solo con el rumbo.
- Sin término de curvatura, espera antes de doblar ni corrimiento del error: eso es del `pid`
  de este repo, no del informe.

Valores: el informe dice que Kp, Ki, Kd y la zona muerta "se ajustaron experimentalmente en
pista" y no los publica. Todos los del params.yaml son [asumido].
"""
import math

from bfmc_control.algoritmos.base import AlgoritmoDeGiro, limitar


def direccion_futura(lane, curvatura: float, lookahead_m: float) -> float:
    """θC [rad]: ángulo del segmento del punto actual al anticipado sobre el centro del carril.

    Positivo hacia la izquierda, como el rumbo. Con x(s) = d + tan(ψ)·s + κ·s²/2, el
    corrimiento lateral entre los dos puntos es tan(ψ)·Ld + κ·Ld²/2 (el desvío d se cancela):
    en una recta θC es el rumbo.
    """
    corrimiento = (math.tan(lane.heading_error_rad) * lookahead_m
                   + 0.5 * curvatura * lookahead_m * lookahead_m)
    return math.atan2(corrimiento, lookahead_m)


class IndustrialHibrido(AlgoritmoDeGiro):
    """Módulo geométrico (desvío + dirección futura) seguido de un PID, como en el informe."""

    def __init__(self):
        super().__init__()
        self._reiniciar_regulador()

    def reiniciar(self) -> None:
        super().reiniciar()
        self._reiniciar_regulador()

    def al_perder_el_carril(self) -> None:
        """Descarga el integral, el derivativo y los filtros; la curvatura sostenida queda."""
        self._reiniciar_regulador()

    def _reiniciar_regulador(self):
        self._error_filtrado = None
        self._integral = 0.0
        self._error_previo = None
        self._instante_previo = None
        self._salida = None

    def error_geometrico(self, cfg, lane, curvatura) -> float:
        """Error angular sin filtrar: θC + industrial_lateral_gain · desvío [rad]."""
        theta = direccion_futura(lane, curvatura, cfg.industrial_lookahead_m)
        return theta + cfg.industrial_lateral_gain * lane.lateral_error_m

    def calcular(self, cfg, lane, now):
        curvatura = self.curvatura.actualizar(cfg, lane, now)
        crudo = self.error_geometrico(cfg, lane, curvatura)

        alfa = cfg.industrial_input_alpha
        self._error_filtrado = (crudo if self._error_filtrado is None
                                else alfa * crudo + (1.0 - alfa) * self._error_filtrado)
        error = self._error_filtrado
        if abs(error) < cfg.industrial_deadband_rad:
            error = 0.0

        dt = None if self._instante_previo is None else now - self._instante_previo
        if dt is None or dt <= 0.0 or dt > cfg.max_dt_s:
            # Primera medición o una pausa larga: el integral y la derivada arrancan de cero.
            self._integral = 0.0
            dt = None
        derivativo = 0.0
        if dt is not None:
            self._integral = limitar(self._integral + cfg.industrial_ki * error * dt,
                                     cfg.industrial_integral_limit_rad)
            derivativo = cfg.industrial_kd * (error - self._error_previo) / dt
        accion = cfg.industrial_kp * error + self._integral + derivativo

        beta = cfg.industrial_output_alpha
        self._salida = (accion if self._salida is None
                        else beta * accion + (1.0 - beta) * self._salida)
        self._error_previo = error
        self._instante_previo = now
        return limitar(self._salida, cfg.max_steer_rad), cfg.cruise_speed_mps
