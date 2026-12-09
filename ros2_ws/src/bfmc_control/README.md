# bfmc_control

Convierte el estado del carril en un ángulo de dirección y una velocidad. Por ahora usa un PID; el algoritmo se puede cambiar sin afectar al resto del sistema, porque solo importan sus entradas y salidas.

## Responsabilidad

Calcular el comando de seguimiento de carril. **No decide** si el auto frena o maniobra: eso es de `bfmc_decision`, que reenvía este comando cuando corresponde.

## Topics

| Dirección | Parámetro | Topic | Tipo | Descripción |
|---|---|---|---|---|
| Se suscribe | `lane_topic` | `/perception/lane` | `bfmc_interfaces/LaneState` | Estado del carril |
| Se suscribe | `hardware_status_topic` | `/hardware/status` | `bfmc_interfaces/HardwareStatus` | Si el auto está en marcha (`esp32_state` RUNNING) |
| Publica | `cmd_topic` | `/control/lane_cmd` | `ackermann_msgs/AckermannDriveStamped` | Dirección (rad, positivo a la izquierda) y velocidad (m/s) |

## Cómo funciona

1. El error es `desvío lateral + heading_weight_m_per_rad * error de rumbo`.
2. Los errores menores a `deadband_m` se ignoran.
3. PID: `kp * error + integral + kd * derivada`, más el término de curvatura `curvature_ff_gain * atan(wheelbase_m * curvatura)`: el giro que la curva pide aunque el auto vaya centrado. La curvatura se toma si es confiable: con el Kalman de lane_detection, si su desviación estándar (`curvature_std` del LaneState) es ≤ `curvature_ff_max_std`, con una o dos líneas; sin filtro (o con `curvature_ff_max_std` en 0), con confianza ≥ `curvature_ff_min_confidence` (dos líneas; con una es ruido). Por la confianza sola el término se apagaba al entrar en cada curva cerrada, donde solo se ve la línea de afuera (prueba del 2026-12-08). Además, se limita a `curvature_ff_max` y la última se sostiene `curvature_ff_hold_s`. No cambia la velocidad. El término integral está acotado por `integral_limit_rad` (anti-windup) y, con el auto detenido (el ESP32 no está en RUNNING, o no hay estado), no se acumula: el giro se sigue calculando y mandando, pero el PID arranca de cero al ponerse en marcha. Antes se cargaba hasta el tope (~8°) con el auto quieto y arrancaba girado hacia un lado (prueba del 2026-12-09).
4. La salida se satura a `max_steer_rad`, se filtra con `filter_alpha` y se limita su velocidad de cambio a `max_steer_rate_rad_s`.
5. La velocidad baja al girar: `cruise_speed_mps * (1 - slowdown_gain * |giro| / max_steer_rad)`.
6. Piso con giro grande (con carril, para los dos algoritmos), distinto por lado: si `|giro| >= turn_min_speed_steer_rad`, la velocidad no baja de `turn_min_speed_left_mps` (giro a la izquierda, positivo) o de `turn_min_speed_right_mps` (a la derecha). Con las ruedas giradas el motor necesita más duty: el 2026-12-09, con 25° sobre la tela y 0,32 m/s (duty ~214), zumbaba y no movía el auto. Una velocidad 0 no se toca.

**Si el carril no se detecta** (o la confianza es menor a `min_confidence`), el PID se reinicia, se sostiene el último giro con carril durante `hold_steer_s` y después la dirección vuelve al centro respetando el límite de giro; la velocidad baja a `cruise_speed_mps * lost_speed_factor`. Sostener el giro evita enderezar en plena curva cuando la línea sale de la vista (pasaba en la grabación del 2026-11-08); con `hold_steer_s: 0` se endereza enseguida. Si pasa más de `max_dt_s` entre dos mediciones, también se reinicia.

Si el nodo deja de recibir mensajes de carril, **no publica nada**: `bfmc_decision` interpreta esa ausencia como entrada vencida.

## Algoritmos intercambiables (ADR-0004)

`algorithm` elige el giro: `pid` (el de siempre, por defecto hasta validar el otro en pista) o `pure_pursuit`. Cada uno es una clase en `algoritmos/` que hereda de `AlgoritmoDeGiro` y devuelve giro y velocidad. Lo demás lo hace `ControlLogic` igual para todos: qué hacer sin carril, la saturación, el filtro y el límite de velocidad de giro de la salida, y el **límite de la curva imposible**: si la curvatura medida supera `tan(max_steer_rad) / wheelbase_m` (radio mínimo ≈ 0,56 m con 25° y 0,26 m entre ejes), la velocidad se multiplica por `infeasible_curve_speed_factor`.

Se elige al lanzar (`ros2 launch bfmc_control control.launch.py algorithm:=pure_pursuit`, o `control_algorithm:=` en `bfmc_bringup/system.launch.py`), desde el visor antes de Conectar, o en vivo (`ros2 param set /control algorithm pure_pursuit`): el algoritmo nuevo arranca sin estado y el filtro de la salida sigue, así no hay salto.

Para agregar uno: una clase en `algoritmos/`, una línea en `algoritmos.REGISTRO` y su nombre en `tipos.ALGORITMOS`. `test/test_algoritmos.py` le corre el contrato a todo el registro.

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
| `lane_topic`, `cmd_topic`, `hardware_status_topic`, `frame_id` | — | Nombres de topics y frame |
| `kp`, `ki`, `kd` | rad/m, rad/(m·s), rad·s/m | Ganancias del PID |
| `derivative_filter_alpha` | — | Filtro de la derivada del error, en (0, 1]: 1 = sin filtro. 0,3: un salto de medición no se vuelve un golpe de giro |
| `derivative_limit_rad` | rad | Tope de lo que aporta el derivativo (0 = sin tope). 0,05 (~3°) desde la grabación del 2026-12-09 18:25 |
| `heading_weight_m_per_rad` | m/rad | Peso del error de rumbo frente al desvío |
| `deadband_m` | m | Zona muerta |
| `integral_limit_rad` | rad | Tope del término integral |
| `max_steer_rad` | rad | Giro máximo que pide el control y escala ángulo → servo: 25°, igual que el `max_steer_rad` del puente. Con mucho giro el motor necesita más duty: lo resuelve el piso de velocidad por lado |
| `infeasible_curve_speed_factor` | — | Factor de velocidad cuando la curva pide más giro que `max_steer_rad`, en (0, 1] |
| `max_steer_rate_rad_s` | rad/s | Límite de velocidad de giro |
| `filter_alpha` | — | Filtro de la salida, en (0, 1]. 1 = sin filtro |
| `cruise_speed_mps` | m/s | Velocidad de crucero |
| `slowdown_gain` | — | Cuánto baja la velocidad al girar al máximo, en [0, 1) |
| `turn_min_speed_left_mps` | m/s | Mínimo con giro grande a la izquierda (positivo, servo > 105): 0,435 (duty 240). El 2026-12-09, con el giro al tope sobre la tela, de ese lado el auto no avanzaba con 232. 0 = apagado |
| `turn_min_speed_right_mps` | m/s | Mínimo con giro grande a la derecha (negativo): 0,40 (duty 232). De ese lado avanzaba con 232 y se trababa con 225. 0 = apagado |
| `turn_min_speed_steer_rad` | rad | Giro, en valor absoluto, desde el que se aplica el mínimo de cada lado (~10°). No puede superar `max_steer_rad` |
| `min_confidence` | — | Confianza mínima para usar el carril |
| `lost_speed_factor` | — | Fracción de la velocidad de crucero sin carril. Con 1 no baja: el carril solo orienta y, sin él, el auto sigue a ciegas con la dirección al centro |
| `max_dt_s` | s | Pausa máxima entre mediciones antes de reiniciar el PID |
| `curvature_ff_gain` | — | Peso del término de curvatura del PID. 0 = sin término |
| `curvature_ff_min_confidence` | — | Confianza mínima para tomar la curvatura (solo sin filtro o con `curvature_ff_max_std` en 0) |
| `curvature_ff_max_std` | 1/m | Con el Kalman: incertidumbre máxima de la curvatura para tomarla (0 = mirar la confianza) |
| `curvature_log_period_s` | s | Cada cuánto deja en el log la curvatura, su incertidumbre, si se tomó y el giro (0 = no registra) |
| `curvature_ff_max` | 1/m | Tope de la curvatura del término |
| `curvature_ff_hold_s` | s | Cuánto se sostiene la última curvatura confiable |
| `hold_steer_s` | s | Cuánto se sostiene el último giro con carril al perderlo. 0 = enderezar enseguida |
| `turn_delay_m` | m | Espera antes de doblar: el término de curvatura se retrasa `turn_delay_m / cruise_speed_mps`. La curva empieza más tarde y el giro de régimen no cambia. 0 = como antes. Solo en el PID |
| `error_shift_m` | m | Evalúa el desvío y el rumbo esta distancia más cerca del auto sobre la misma línea. Baja también el giro de régimen en la curva. 0 = apagado. Solo en el PID |
| `algorithm` | — | `pid` o `pure_pursuit` |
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
- `bfmc_control/algoritmos/`: un algoritmo por archivo (`pid.py`, `pure_pursuit.py`), la base (`base.py`) y el registro (`__init__.py`). ADR-0004.
- `bfmc_control/tipos.py`: `LaneInput`, `ControlOutput` y `ControlConfig`.
- `bfmc_control/pure_pursuit.py`: las cuentas de Pure Pursuit (punto objetivo, ley de control, velocidad).
- `bfmc_control/control_node.py`: conecta mensajes con la lógica.
- `config/params.yaml`: parámetros.
- `launch/control.launch.py`: arranca el nodo con sus parámetros (`algorithm:=` elige el algoritmo).
- `test/`: tests de la lógica (con tiempo simulado), del nodo y de estilo.
