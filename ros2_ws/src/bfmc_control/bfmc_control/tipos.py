"""Tipos de bfmc_control: lo que entra, lo que sale y la configuración.

Viven aparte para que la lógica común (control_logic.py) y los algoritmos de giro
(algoritmos/) los compartan sin importarse entre sí. Convenciones (las de
bfmc_interfaces): unidades SI, y un error o un ángulo positivo es hacia la izquierda.
"""
from dataclasses import dataclass
from typing import Optional

from bfmc_control.pure_pursuit import PurePursuitConfig


PID = 'pid'
PURE_PURSUIT = 'pure_pursuit'
# De referencia (etapa anterior, informe de Ingeniería Industrial): para comparar.
INDUSTRIAL_HIBRIDO = 'industrial_hibrido'
STANLEY = 'stanley'
# Nombres de los algoritmos de giro. Tienen que coincidir con algoritmos.REGISTRO (lo
# verifica un test): están acá para validar la configuración sin importar los algoritmos.
ALGORITMOS = (PID, PURE_PURSUIT, INDUSTRIAL_HIBRIDO, STANLEY)


@dataclass(frozen=True)
class LaneInput:
    """Lo que la lógica necesita del estado del carril."""

    detected: bool
    lateral_error_m: float
    heading_error_rad: float
    confidence: float
    curvature: float = 0.0               # [1/m], positiva a la izquierda (lo usa Pure Pursuit)
    reference_distance_m: float = 0.0    # del pie de la cámara al punto donde se midió


@dataclass(frozen=True)
class ControlOutput:
    """Comando de conducción en unidades SI."""

    steering_rad: float
    speed_mps: float


@dataclass(frozen=True)
class ControlConfig:
    """Parámetros de la lógica. Sus valores vienen de config/params.yaml."""

    kp: float
    ki: float
    kd: float
    heading_weight_m_per_rad: float
    deadband_m: float
    integral_limit_rad: float
    max_steer_rad: float
    max_steer_rate_rad_s: float
    filter_alpha: float
    min_confidence: float
    cruise_speed_mps: float
    lost_speed_factor: float
    slowdown_gain: float
    max_dt_s: float
    hold_steer_s: float = 0.0            # [s] giro sostenido al perder el carril (0: al centro ya)
    # Término de curvatura del PID: k · atan(wheelbase · curvatura). 0 = sin término.
    curvature_ff_gain: float = 0.0
    curvature_ff_min_confidence: float = 1.0  # confianza mínima para tomar la curvatura medida
    curvature_ff_max: float = 1.0        # [1/m] tope de la curvatura que se usa
    curvature_ff_hold_s: float = 0.0     # [s] cuánto se sigue usando la última curvatura confiable
    # Espera antes de doblar [m]: la curvatura se mide delante del auto y el término de
    # curvatura dobla apenas la ve. Con turn_delay_m > 0 ese término se retrasa
    # turn_delay_m / v, el tiempo que el auto tarda en avanzar esa distancia. El giro en la
    # curva ya establecida no cambia, solo cuándo empieza. 0 = como antes.
    turn_delay_m: float = 0.0
    # Además, evalúa el desvío y el rumbo esta distancia más cerca del auto sobre la misma
    # línea. Cambia también el giro de régimen en la curva (queda menor). 0 = como antes.
    error_shift_m: float = 0.0
    # error_shift_m en curva cerrada: se pasa de error_shift_m a error_shift_tight_m a medida que
    # |curvatura| va de error_shift_tight_kappa_start a error_shift_tight_kappa_full.
    # error_shift_tight_kappa_full <= 0 lo apaga (siempre error_shift_m).
    error_shift_tight_m: float = 0.0
    error_shift_tight_kappa_start: float = 0.0
    error_shift_tight_kappa_full: float = 0.0
    # Límite físico (informe, 4.12.1): con el tope de dirección max_steer_rad el auto no puede
    # seguir una curva más cerrada que R_min = L / tan(max_steer_rad). Si el carril pide más,
    # la velocidad baja a esta fracción: no hay controlador que la tome, así que se entra más
    # despacio para que el error sea menor. 1 = apagado.
    infeasible_curve_speed_factor: float = 1.0
    # industrial_hibrido (informe de Ingeniería Industrial, 5.2.4.6 y 4.7.5): un módulo
    # geométrico junta el desvío y la dirección futura del centro del carril en un error
    # angular, e = θC + industrial_lateral_gain · desvío, y un PID propio lo corrige. Sus
    # ganancias son adimensionales (rad de giro por rad de error), aparte de las del pid.
    industrial_lookahead_m: float = 0.30        # [m] del punto actual al anticipado
    industrial_lateral_gain: float = 1.5        # [rad/m] peso del desvío en el error
    industrial_kp: float = 1.0
    industrial_ki: float = 0.1                  # [1/s]
    industrial_kd: float = 0.05                 # [s]
    industrial_deadband_rad: float = 0.02       # errores menores se toman como 0
    industrial_integral_limit_rad: float = 0.1  # anti-windup por limitación (4.7.1)
    industrial_input_alpha: float = 0.6         # (0, 1] filtro de la entrada; 1 = sin filtro
    industrial_output_alpha: float = 0.7        # (0, 1] suavizado de la salida; 1 = sin filtro
    # stanley (Hoffmann et al., 2007; informe 4.7.4): δ = eψ + atan(k · ey / (v_s + v)) en el
    # eje delantero, más ff_gain · atan(L · curvatura) (el término de régimen del original).
    stanley_k: float = 2.5                      # [1/s] ganancia del desvío
    stanley_softening_mps: float = 0.1          # [m/s] evita dividir por 0 a baja velocidad
    stanley_ff_gain: float = 1.0                # 0 = la forma simplificada del informe
    algorithm: str = PID
    pure_pursuit: Optional[PurePursuitConfig] = None

    def __post_init__(self):
        if min(self.kp, self.ki, self.kd) < 0.0:
            raise ValueError('las ganancias kp, ki y kd no pueden ser negativas')
        if self.heading_weight_m_per_rad < 0.0 or self.deadband_m < 0.0:
            raise ValueError('heading_weight_m_per_rad y deadband_m no pueden ser negativos')
        if self.integral_limit_rad < 0.0:
            raise ValueError('integral_limit_rad no puede ser negativo')
        if self.max_steer_rad <= 0.0:
            raise ValueError('max_steer_rad debe ser positivo')
        if self.max_steer_rate_rad_s <= 0.0:
            raise ValueError('max_steer_rate_rad_s debe ser positivo')
        if not 0.0 < self.filter_alpha <= 1.0:
            raise ValueError('filter_alpha debe estar en (0, 1]')
        if not 0.0 <= self.min_confidence <= 1.0:
            raise ValueError('min_confidence debe estar en [0, 1]')
        if self.cruise_speed_mps < 0.0:
            raise ValueError('cruise_speed_mps no puede ser negativa')
        if not 0.0 <= self.lost_speed_factor <= 1.0:
            raise ValueError('lost_speed_factor debe estar en [0, 1]')
        if not 0.0 <= self.slowdown_gain < 1.0:
            raise ValueError('slowdown_gain debe estar en [0, 1)')
        if self.max_dt_s <= 0.0:
            raise ValueError('max_dt_s debe ser positivo')
        if self.hold_steer_s < 0.0:
            raise ValueError('hold_steer_s no puede ser negativo')
        if self.curvature_ff_gain < 0.0 or self.curvature_ff_hold_s < 0.0:
            raise ValueError('curvature_ff_gain y curvature_ff_hold_s no pueden ser negativos')
        if not 0.0 <= self.curvature_ff_min_confidence <= 1.0:
            raise ValueError('curvature_ff_min_confidence debe estar en [0, 1]')
        if self.curvature_ff_max <= 0.0:
            raise ValueError('curvature_ff_max debe ser positivo')
        if not 0.0 <= self.turn_delay_m <= 0.5 or not 0.0 <= self.error_shift_m <= 0.5:
            raise ValueError('turn_delay_m y error_shift_m deben estar en [0, 0,5] m')
        if not 0.0 <= self.error_shift_tight_m <= 0.5:
            raise ValueError('error_shift_tight_m debe estar en [0, 0,5] m')
        if self.error_shift_tight_kappa_full > 0.0 and not (
                0.0 <= self.error_shift_tight_kappa_start < self.error_shift_tight_kappa_full):
            raise ValueError('error_shift_tight_kappa_start debe ser >= 0 y menor que '
                             'error_shift_tight_kappa_full')
        if not 0.0 < self.infeasible_curve_speed_factor <= 1.0:
            raise ValueError('infeasible_curve_speed_factor debe estar en (0, 1]')
        if self.industrial_lookahead_m <= 0.0 or self.industrial_lateral_gain < 0.0:
            raise ValueError('industrial_lookahead_m debe ser positiva e industrial_lateral_gain '
                             'no negativa')
        if min(self.industrial_kp, self.industrial_ki, self.industrial_kd,
               self.industrial_deadband_rad, self.industrial_integral_limit_rad) < 0.0:
            raise ValueError('las ganancias, la zona muerta y el tope del integral de '
                             'industrial_hibrido no pueden ser negativos')
        if not (0.0 < self.industrial_input_alpha <= 1.0
                and 0.0 < self.industrial_output_alpha <= 1.0):
            raise ValueError('industrial_input_alpha e industrial_output_alpha deben estar en '
                             '(0, 1]')
        if (self.stanley_k < 0.0 or self.stanley_softening_mps <= 0.0
                or self.stanley_ff_gain < 0.0):
            raise ValueError('stanley_k y stanley_ff_gain no pueden ser negativos y '
                             'stanley_softening_mps debe ser positivo')
        if self.algorithm not in ALGORITMOS:
            raise ValueError('algorithm debe ser uno de: %s' % ', '.join(ALGORITMOS))
        if self.algorithm == PURE_PURSUIT and self.pure_pursuit is None:
            raise ValueError('pure_pursuit necesita sus parámetros')
        if self.algorithm == STANLEY and self.pure_pursuit is None:
            raise ValueError('stanley necesita wheelbase_m y camera_to_rear_axle_m (parámetros '
                             'de pure_pursuit)')
        if self.curvature_ff_gain > 0.0 and self.pure_pursuit is None:
            raise ValueError('el término de curvatura necesita wheelbase_m (parámetros de '
                             'pure_pursuit)')
        if self.infeasible_curve_speed_factor < 1.0 and self.pure_pursuit is None:
            raise ValueError('el límite de curvatura necesita wheelbase_m (parámetros de '
                             'pure_pursuit)')
