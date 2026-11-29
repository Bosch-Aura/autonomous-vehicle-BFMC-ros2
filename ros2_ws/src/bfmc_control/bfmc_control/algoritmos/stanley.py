"""Algoritmo `stanley`: el controlador Stanley (Hoffmann et al., 2007; informe, 4.7.4).

Es un algoritmo de REFERENCIA: el informe de Ingeniería Industrial lo presenta en el marco
teórico y como "próximo paso" al cierre de Project Status 2 (5.2.4.6), y el Plan de Trabajo de
esta tesis lo prometía. El informe no llegó a implementarlo (eligió el híbrido,
`industrial_hibrido`); se agrega para poder compararlo.

Ley de control (informe, 4.7.4, forma simplificada; Hoffmann et al., 2007):

    δ = eψ + atan(k · ey / (v_s + v)) + k_ff · atan(L · κ)

- eψ y ey se miden en el eje delantero, como en el original (el informe lo remarca en 4.6.1).
  bfmc_lane_detection los mide en su fila, delante de la cámara; se llevan al eje delantero
  sobre el centro del carril x(s) = d + ψ·s + κ·s²/2 con s = (L − cámara al eje trasero) −
  distancia de la fila. Con una sola línea la curvatura es 0 (la confiable, como en los demás).
- v: no hay odometría, así que se usa la velocidad de crucero, que es la comandada
  [asumido]. v_s (`stanley_softening_mps`) evita que la corrección explote con v → 0
  (Hoffmann et al. lo llaman "softening constant").
- El último término es el giro de régimen en una curva de curvatura κ (modelo de bicicleta,
  informe 4.12.1), que el artículo original suma para seguir arcos sin error. El informe da
  la forma sin él: `stanley_ff_gain: 0` la reproduce tal cual.

Velocidad: la de crucero; la saturación, el filtro y el límite de la curva imposible son los
comunes de ControlLogic.
"""
import math

from bfmc_control.algoritmos.base import AlgoritmoDeGiro


def errores_en_el_eje_delantero(cfg, lane, curvatura) -> tuple:
    """(ey [m], eψ [rad]) del centro del carril en el eje delantero, positivos a la izquierda."""
    pp = cfg.pure_pursuit
    s = (pp.wheelbase_m - pp.camera_to_rear_axle_m) - lane.reference_distance_m
    desvio = lane.lateral_error_m + lane.heading_error_rad * s + 0.5 * curvatura * s * s
    return desvio, lane.heading_error_rad + curvatura * s


class Stanley(AlgoritmoDeGiro):
    """δ = eψ + atan(k · ey / (v_s + v)) + k_ff · atan(L · κ), en el eje delantero."""

    def calcular(self, cfg, lane, now):
        curvatura = self.curvatura.actualizar(cfg, lane, now)
        desvio, rumbo = errores_en_el_eje_delantero(cfg, lane, curvatura)
        velocidad = cfg.cruise_speed_mps
        giro = rumbo + math.atan2(cfg.stanley_k * desvio, cfg.stanley_softening_mps + velocidad)
        giro += cfg.stanley_ff_gain * math.atan(cfg.pure_pursuit.wheelbase_m * curvatura)
        return giro, velocidad
