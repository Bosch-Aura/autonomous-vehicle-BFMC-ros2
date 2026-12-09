"""Filtro de Kalman del estado del carril (A2-154). Lógica pura: sin ROS ni reloj.

Estado x = [d, psi, kappa], en la fila de referencia del detector (dentro de la vista
cenital: medir en el auto obligaría a extrapolar el polinomio fuera de los datos):

- d: desvío lateral [m], positivo si el centro del carril está a la izquierda;
- psi: rumbo del carril respecto del auto [rad], positivo hacia la izquierda;
- kappa: curvatura del carril [1/m], positiva hacia la izquierda.

Modelo de proceso, ángulo chico, con el avance del auto s = v·dt y su giro
dθ = s·tan(δ)/L (modelo de bicicleta: δ el ángulo de dirección, L la distancia entre ejes):

    d' = d + s·psi - x_ref·dθ      psi' = psi + s·kappa - dθ      kappa' = kappa

x_ref es la distancia del eje trasero a la fila de referencia: cuando el auto gira, ese punto
se corre de costado x_ref·dθ. Sin el término del giro (wheelbase_m = 0, como antes de
2026-11-17), el filtro predice que el carril sigue donde estaba mientras el auto dobla: en
el simulador rechazaba las mediciones buenas de las curvas y empeoraba el seguimiento (ver
docs/ANALISIS-CARRIL-Y-CONTROL.md).

La medición es el estado completo (H = I). Q está por segundo, así el filtro se comporta
igual a cualquier cantidad de cuadros por segundo. Las mediciones demasiado lejos de la
predicción (distancia de Mahalanobis al cuadrado mayor a `gate_chi2`; 11,34 es el 99 %
de una chi-cuadrado con 3 grados de libertad) se descartan: es un reflejo o un salto.

Dos resguardos más (grabación del 2026-12-09 18:25, rama del Kalman):

- Salto de desvío imposible (`max_jump_m`): después de un rato sin mediciones la
  incertidumbre crece y la compuerta de Mahalanobis deja pasar casi cualquier cosa. Al salir
  de una curva el detector tomó otra línea como borde izquierdo y el desvío saltó 16 cm en
  medio segundo, cuando el auto avanza ~2 cm por cuadro. Se descarta toda medición cuyo
  desvío se aleja de la predicción más que `max_jump_m`, sin importar la incertidumbre.
- Curvatura sin medición (`curvature_hold_s`, `curvature_decay_s`): sin mediciones el filtro
  sostenía la última curvatura y la seguía integrando en el rumbo y el desvío. Al cruzar la
  senda peatonal "inventó" una curva a la derecha que después llevó el giro para ese lado.
  Pasado `curvature_hold_s` sin una medición aceptada, la curvatura decae hacia 0 con
  constante de tiempo `curvature_decay_s`.
"""
import math
from typing import Optional, Sequence

import numpy as np


def _diagonal(valores: Sequence[float], nombre: str) -> np.ndarray:
    if len(valores) != 3 or any(v <= 0.0 for v in valores):
        raise ValueError('%s debe tener 3 varianzas positivas: desvío, rumbo y curvatura'
                         % nombre)
    return np.diag(np.asarray(valores, dtype=np.float64))


class LaneKalman:
    """Estima [desvío, rumbo, curvatura] con predicción por el avance y corrección."""

    def __init__(self, q: Sequence[float], r_two_lines: Sequence[float],
                 r_one_line: Sequence[float], gate_chi2: float,
                 wheelbase_m: float = 0.0, x_ref_m: float = 0.0, max_jump_m: float = 0.0,
                 curvature_hold_s: float = 0.0, curvature_decay_s: float = 0.0):
        """`wheelbase_m` > 0 activa el término del giro propio; 0 lo apaga.

        `max_jump_m` > 0 descarta mediciones con un desvío más lejos que eso de la predicción;
        `curvature_decay_s` > 0 hace decaer la curvatura sin mediciones pasado
        `curvature_hold_s`. En 0, apagados.
        """
        if wheelbase_m < 0.0 or x_ref_m < 0.0:
            raise ValueError('kalman_wheelbase_m y la distancia a la fila de referencia no '
                             'pueden ser negativas')
        if min(max_jump_m, curvature_hold_s, curvature_decay_s) < 0.0:
            raise ValueError('kalman_max_jump_m, kalman_curvature_hold_s y '
                             'kalman_curvature_decay_s no pueden ser negativos')
        self._max_salto_m = max_jump_m
        self._sostener_curvatura_s = curvature_hold_s
        self._decaimiento_curvatura_s = curvature_decay_s
        self._sin_medicion_s = 0.0
        self._wheelbase_m = wheelbase_m
        self._x_ref_m = x_ref_m
        self._q = _diagonal(q, 'kalman_q')
        self._r = {True: _diagonal(r_two_lines, 'kalman_r_two_lines'),
                   False: _diagonal(r_one_line, 'kalman_r_one_line')}
        if gate_chi2 <= 0.0:
            raise ValueError('kalman_gate_chi2 debe ser positivo')
        self._gate = gate_chi2
        self._x: Optional[np.ndarray] = None
        self._p: Optional[np.ndarray] = None

    @property
    def inicializado(self) -> bool:
        return self._x is not None

    @property
    def estado(self) -> tuple:
        """(d, psi, kappa). Solo vale si `inicializado`."""
        return tuple(float(v) for v in self._x)

    @property
    def desvio_std_m(self) -> float:
        """Desviación estándar del desvío lateral [m]: qué tan seguro está el filtro."""
        return float(np.sqrt(self._p[0, 0]))

    @property
    def curvatura_std(self) -> float:
        """Desviación estándar de la curvatura [1/m]: qué tan segura es la estimada."""
        return float(np.sqrt(self._p[2, 2]))

    def reiniciar(self, medicion: Sequence[float], dos_lineas: bool) -> None:
        """Arranca de cero con la medición: el estado es ella y la incertidumbre, su R."""
        self._x = np.asarray(medicion, dtype=np.float64).copy()
        self._p = self._r[dos_lineas].copy()
        self._sin_medicion_s = 0.0

    def olvidar(self) -> None:
        self._x = None
        self._p = None

    def predecir(self, dt: float, velocidad_mps: float, giro_rad: float = 0.0) -> None:
        """Avanza el estado `dt` segundos con la velocidad y el giro comandados.

        Sin efecto si no está inicializado o dt <= 0.
        """
        if not self.inicializado or dt <= 0.0:
            return
        avance = velocidad_mps * dt
        f = np.array([[1.0, avance, 0.0], [0.0, 1.0, avance], [0.0, 0.0, 1.0]])
        self._x = f @ self._x
        if self._wheelbase_m > 0.0:
            giro_auto = avance * math.tan(giro_rad) / self._wheelbase_m
            self._x = self._x - np.array([self._x_ref_m * giro_auto, giro_auto, 0.0])
        self._p = f @ self._p @ f.T + self._q * dt
        self._atenuar_curvatura(dt)

    def _atenuar_curvatura(self, dt: float) -> None:
        """Sin mediciones, pasado curvature_hold_s la curvatura decae hacia 0."""
        antes = self._sin_medicion_s
        self._sin_medicion_s += dt
        if self._decaimiento_curvatura_s <= 0.0:
            return
        excedido = self._sin_medicion_s - max(antes, self._sostener_curvatura_s)
        if excedido > 0.0:
            self._x[2] *= math.exp(-excedido / self._decaimiento_curvatura_s)

    def corregir(self, medicion: Sequence[float], dos_lineas: bool) -> bool:
        """Corrige con la medición. Devuelve False si se descartó por estar demasiado lejos.

        `dos_lineas` elige R: la medición con una sola línea pesa menos.
        """
        z = np.asarray(medicion, dtype=np.float64)
        innovacion = z - self._x
        if self._max_salto_m > 0.0 and abs(innovacion[0]) > self._max_salto_m:
            return False
        s = self._p + self._r[dos_lineas]
        if float(innovacion @ np.linalg.solve(s, innovacion)) > self._gate:
            return False
        ganancia = self._p @ np.linalg.inv(s)
        self._x = self._x + ganancia @ innovacion
        p = (np.eye(3) - ganancia) @ self._p
        self._p = 0.5 * (p + p.T)    # simétrica, contra el error de redondeo acumulado
        self._sin_medicion_s = 0.0
        return True
