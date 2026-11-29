# bfmc_control

Convierte el estado del carril en un ángulo de dirección y una velocidad. Por ahora usa un PID; el algoritmo se puede cambiar sin afectar al resto del sistema, porque solo importan sus entradas y salidas.

## Responsabilidad

Calcular el comando de seguimiento de carril. **No decide** si el auto frena o maniobra: eso es de `bfmc_decision`, que reenvía este comando cuando corresponde.

## Topics

| Dirección | Parámetro | Topic | Tipo | Descripción |
|---|---|---|---|---|
| Se suscribe | `lane_topic` | `/perception/lane` | `bfmc_interfaces/LaneState` | Estado del carril |
| Publica | `cmd_topic` | `/control/lane_cmd` | `ackermann_msgs/AckermannDriveStamped` | Dirección (rad, positivo a la izquierda) y velocidad (m/s) |

## Cómo funciona

1. El error es `desvío lateral + heading_weight_m_per_rad * error de rumbo`.
2. Los errores menores a `deadband_m` se ignoran.
3. PID: `kp * error + integral + kd * derivada`, más el término de curvatura `curvature_ff_gain * atan(wheelbase_m * curvatura)`: el giro que la curva pide aunque el auto vaya centrado. La curvatura solo se toma con confianza ≥ `curvature_ff_min_confidence` (dos líneas; con una es ruido), se limita a `curvature_ff_max` y la última se sostiene `curvature_ff_hold_s`. No cambia la velocidad. El término integral está acotado por `integral_limit_rad` (anti-windup).
4. La salida se satura a `max_steer_rad`, se filtra con `filter_alpha` y se limita su velocidad de cambio a `max_steer_rate_rad_s`.
5. La velocidad baja al girar: `cruise_speed_mps * (1 - slowdown_gain * |giro| / max_steer_rad)`.

**Si el carril no se detecta** (o la confianza es menor a `min_confidence`), el PID se reinicia, se sostiene el último giro con carril durante `hold_steer_s` y después la dirección vuelve al centro respetando el límite de giro; la velocidad baja a `cruise_speed_mps * lost_speed_factor`. Sostener el giro evita enderezar en plena curva cuando la línea sale de la vista (pasaba en la grabación del 2026-11-08); con `hold_steer_s: 0` se endereza enseguida. Si pasa más de `max_dt_s` entre dos mediciones, también se reinicia.

Si el nodo deja de recibir mensajes de carril, **no publica nada**: `bfmc_decision` interpreta esa ausencia como entrada vencida.

## Algoritmos intercambiables (ADR-0004)

`algorithm` elige el giro: `pid` (el de siempre, por defecto hasta validar el otro en pista) o `pure_pursuit`. Cada uno es una clase en `algoritmos/` que hereda de `AlgoritmoDeGiro` y devuelve giro y velocidad. Lo demás lo hace `ControlLogic` igual para todos: qué hacer sin carril, la saturación, el filtro y el límite de velocidad de giro de la salida, y el **límite de la curva imposible**: si la curvatura medida supera `tan(max_steer_rad) / wheelbase_m` (radio mínimo ≈ 0,56 m con 25° y 0,26 m), la velocidad se multiplica por `infeasible_curve_speed_factor`.

Se elige al lanzar (`ros2 launch bfmc_control control.launch.py algorithm:=pure_pursuit`, o `control_algorithm:=` en `bfmc_bringup/system.launch.py`), desde el visor antes de Conectar, o en vivo (`ros2 param set /control algorithm pure_pursuit`): el algoritmo nuevo arranca sin estado y el filtro de la salida sigue, así no hay salto.

Para agregar uno: una clase en `algoritmos/`, una línea en `algoritmos.REGISTRO` y su nombre en `tipos.ALGORITMOS`. `test/test_algoritmos.py` le corre el contrato a todo el registro.

### Algoritmos de referencia: `industrial_hibrido` y `stanley`

Son de la etapa anterior, para comparar con `pid` y `pure_pursuit` con el mismo resto del sistema. Ninguno es el de por defecto. El informe no publica sus valores numéricos: todos los del YAML son supuestos.

- **`industrial_hibrido`** reproduce el control del informe de Ingeniería Industrial (5.2.4.5, 5.2.4.6 y Figura 29; marco teórico 4.6.4, 4.7.1, 4.7.2, 4.7.5 y 4.7.6). Un módulo geométrico junta la posición actual y la dirección futura en un error angular, `e = θC + industrial_lateral_gain · desvío`, donde θC es el ángulo del segmento entre el centro del carril en la fila de medición y `industrial_lookahead_m` más adelante (`atan2(Δx, Δy)`, sobre `x(s) = desvío + tan(rumbo)·s + curvatura·s²/2`). Después: filtro exponencial de la entrada, zona muerta, PID con el Δt real y anti-windup por limitación del integral, y suavizado exponencial de la salida. A diferencia de nuestro `pid`, no tiene término de curvatura, espera antes de doblar ni corrimiento del error. Con una sola línea no usa la curvatura (la misma regla que los demás).
- **`stanley`** (Hoffmann et al., 2007; informe 4.7.4, que el informe planteó como próximo paso y el Plan de Trabajo prometía): `δ = eψ + atan(stanley_k · ey / (stanley_softening_mps + v)) + stanley_ff_gain · atan(L · κ)`, con los errores llevados al eje delantero sobre la parábola del carril y `v = cruise_speed_mps` (no hay odometría). El último término es el giro de régimen del artículo original; con `stanley_ff_gain: 0` queda la forma simplificada del informe. Necesita `wheelbase_m` y `camera_to_rear_axle_m`.

Los dos devuelven la velocidad de crucero; la saturación, el filtro común (`filter_alpha`), el límite de velocidad de giro y el de la curva imposible son los de `ControlLogic`.

## Pure Pursuit (A2-155)

Marco del auto: origen en el eje trasero, x adelante, y a la izquierda.

1. **Dónde se midió el carril.** `LaneState` trae desvío, rumbo y curvatura medidos a `reference_distance_m` del pie de la cámara, no en el auto: el punto de medición está a `x_ref = camera_to_rear_axle_m + reference_distance_m` del eje trasero.
2. **Punto objetivo** a `Ld` del eje trasero: `y = d + ψ·s + κ·s²/2`, con `s = Ld − x_ref`. El desvío ya es la posición del centro respecto del auto (positivo a la izquierda): no se le cambia el signo.
3. **Giro:** `δ = atan(2·L·sin α / l)`, con `α = atan2(y, Ld)`, `l` la distancia al punto y `L = wheelbase_m`.
4. **Ld** `= clamp(lookahead_gain_s · v, lookahead_min_m, lookahead_max_m)`, y en las curvas baja hacia `lookahead_curve_m` a medida que |curvatura| llega a `lookahead_curve_kappa` (0 = sin acortar). Con Ld fija en 0,70 m y la curva más cerrada de ~0,46 m de radio, el punto objetivo caía más lejos que el radio y el auto cortaba camino. Arrancar con `lookahead_gain_s: 0` (Ld fija). Ld tiene que caer dentro de lo que ve la cámara: con la vista de 0,45 a 0,95 m delante de la cámara, de `camera_to_rear_axle_m + 0,45` a `camera_to_rear_axle_m + 0,95`; más cerca se extrapola a ciegas.
5. **Curvatura:** la misma que el término del PID (solo con confianza alta: con una línea es ruido).
6. **Velocidad:** en las curvas, la que no supera `max_lateral_accel_mps2` (`v = √(a / |κ|)`, la práctica común de adaptación en curvas); y con poca confianza baja hasta `speed_min_factor` de la de crucero.

**Pendiente de medir en el auto:** `wheelbase_m` (centro de la rueda de adelante al de la de atrás, ruedas derechas, los dos lados) y `camera_to_rear_axle_m` (del eje trasero a la vertical de la cámara).

**Latencia.** El encabezado de `/control/lane_cmd` lleva el instante de la imagen de la que salió (el de `LaneState`), y `bfmc_decision` lo pasa a `/cmd/drive`. Para medirla: `ros2 run bfmc_bringup medir_latencia` (promedio y p99).

## Parámetros

Los de la lógica (ganancias, velocidades, filtros) se pueden cambiar **en vivo** con `ros2 param set /control <nombre> <valor>` o con el servicio `set_parameters`: el nodo valida el valor, lo aplica en el ciclo siguiente y conserva el estado del PID. Un valor inválido (por ejemplo una velocidad negativa) se rechaza y queda el anterior. Es lo que usa el deslizador de velocidad del visor.

Viven en [`config/params.yaml`](config/params.yaml). El nodo no tiene valores por defecto en el código: si falta uno, falla al arrancar.

| Parámetro | Unidad | Descripción |
|---|---|---|
| `lane_topic`, `cmd_topic`, `frame_id` | — | Nombres de topics y frame |
| `kp`, `ki`, `kd` | rad/m, rad/(m·s), rad·s/m | Ganancias del PID |
| `heading_weight_m_per_rad` | m/rad | Peso del error de rumbo frente al desvío |
| `deadband_m` | m | Zona muerta |
| `integral_limit_rad` | rad | Tope del término integral |
| `max_steer_rad` | rad | Ángulo máximo de las ruedas: 25° (informe Etapa I), el mismo que el del puente. **Por verificar** en el auto |
| `infeasible_curve_speed_factor` | — | Factor de velocidad cuando la curva pide más giro que `max_steer_rad`, en (0, 1] |
| `max_steer_rate_rad_s` | rad/s | Límite de velocidad de giro |
| `filter_alpha` | — | Filtro de la salida, en (0, 1]. 1 = sin filtro |
| `cruise_speed_mps` | m/s | Velocidad de crucero |
| `slowdown_gain` | — | Cuánto baja la velocidad al girar al máximo, en [0, 1) |
| `min_confidence` | — | Confianza mínima para usar el carril |
| `lost_speed_factor` | — | Fracción de la velocidad de crucero sin carril. Con 1 no baja: el carril solo orienta y, sin él, el auto sigue a ciegas con la dirección al centro |
| `max_dt_s` | s | Pausa máxima entre mediciones antes de reiniciar el PID |
| `curvature_ff_gain` | — | Peso del término de curvatura del PID. 0 = sin término |
| `curvature_ff_min_confidence` | — | Confianza mínima para tomar la curvatura |
| `curvature_ff_max` | 1/m | Tope de la curvatura del término |
| `curvature_ff_hold_s` | s | Cuánto se sostiene la última curvatura confiable |
| `hold_steer_s` | s | Cuánto se sostiene el último giro con carril al perderlo. 0 = enderezar enseguida |
| `turn_delay_m` | m | Espera antes de doblar: el término de curvatura se retrasa `turn_delay_m / cruise_speed_mps`. La curva empieza más tarde y el giro de régimen no cambia. 0 = como antes. Solo en el PID |
| `error_shift_m` | m | Evalúa el desvío y el rumbo esta distancia más cerca del auto sobre la misma línea. Baja también el giro de régimen en la curva. 0 = apagado. Solo en el PID |
| `algorithm` | — | `pid`, `pure_pursuit`, o los de referencia `industrial_hibrido` y `stanley` |
| `industrial_lookahead_m` | m | Del punto actual al anticipado (`industrial_hibrido`) |
| `industrial_lateral_gain` | rad/m | Peso del desvío en el error angular (`industrial_hibrido`) |
| `industrial_kp`, `industrial_ki`, `industrial_kd` | —, 1/s, s | PID de `industrial_hibrido`, sobre el error en rad |
| `industrial_deadband_rad`, `industrial_integral_limit_rad` | rad | Zona muerta y tope del integral (`industrial_hibrido`) |
| `industrial_input_alpha`, `industrial_output_alpha` | — | Filtros exponenciales de la entrada y de la salida, en (0, 1]. 1 = sin filtro |
| `stanley_k` | 1/s | Ganancia del desvío de Stanley |
| `stanley_softening_mps` | m/s | Constante que evita dividir por 0 a baja velocidad |
| `stanley_ff_gain` | — | Peso del giro de régimen `atan(L · κ)`. 0 = forma simplificada del informe |
| `wheelbase_m`, `camera_to_rear_axle_m` | m | Medidas del auto para Pure Pursuit |
| `lookahead_min_m`, `lookahead_max_m`, `lookahead_gain_s` | m, m, s | Distancia de mirada |
| `lookahead_curve_m`, `lookahead_curve_kappa` | m, 1/m | Ld en la curva más cerrada y curvatura con la que se llega a ella |
| `max_lateral_accel_mps2` | m/s² | Aceleración lateral máxima en curvas (Pure Pursuit) |
| `speed_min_factor` | — | Fracción mínima de la velocidad con poca confianza (Pure Pursuit) |

**Los valores de las ganancias y los límites son una primera propuesta, sin calibrar.** Se afinan en el auto. Orden sugerido: con `ki` y `kd` en 0, subir `kp` hasta que siga el carril sin oscilar; después agregar `kd` para amortiguar y, al final, `ki` si queda un error sostenido en las curvas.

## Cómo probarlo

```bash
docker compose run --rm test
```

Para correr solo este paquete dentro del contenedor (`docker compose run --rm dev`):

```bash
cd ros2_ws
colcon build --symlink-install --packages-up-to bfmc_control
colcon test --packages-select bfmc_control --event-handlers console_direct+
```

Para lanzar el nodo con sus parámetros:

```bash
source install/setup.bash
ros2 launch bfmc_control control.launch.py
```

## Estructura

- `bfmc_control/control_logic.py`: lo común a todos los algoritmos (sin carril, saturación, filtro, límites), sin ROS. El tiempo entra como argumento.
- `bfmc_control/algoritmos/`: un algoritmo por archivo (`pid.py`, `pure_pursuit.py` y los de referencia `industrial_hibrido.py` y `stanley.py`), la base (`base.py`) y el registro (`__init__.py`). ADR-0004.
- `bfmc_control/tipos.py`: `LaneInput`, `ControlOutput` y `ControlConfig`.
- `bfmc_control/pure_pursuit.py`: las cuentas de Pure Pursuit (punto objetivo, ley de control, velocidad).
- `bfmc_control/control_node.py`: conecta mensajes con la lógica.
- `config/params.yaml`: parámetros.
- `launch/control.launch.py`: arranca el nodo con sus parámetros (`algorithm:=` elige el algoritmo).
- `test/`: tests de la lógica (con tiempo simulado), del nodo y de estilo.
