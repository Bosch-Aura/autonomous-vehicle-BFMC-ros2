# Recorridos por el código

Material de `entender-repo`. Es una guía para el tutor: **abrir cada archivo antes de citarlo**, porque el código pudo cambiar, y leer los valores en el `params.yaml`. Las respuestas no se muestran antes del intento.

Las rutas son relativas a `ros2_ws/src/`.

## Mapa general

```
cámara ─┬─> lane_detection ──> control ──┐
        │        └───────────────────────┤
        └─> sign_detection ──────────────┼─> decision ──/cmd/drive──> hardware_bridge ──> ESP32
                          maneuvers <────┘        ^                          │
                                                  └───── /hardware/status ───┘
```

Primera pregunta para cualquier nivel: "¿por qué todas las flechas hacia el puente salen de un solo nodo?". *(Para que no haya órdenes contradictorias: `bfmc_decision` es el único que publica `/cmd/drive`.)*

**Otras carpetas:** `frontend/` (visor de calibración), `herramientas/` (simulador de carril), `onboarding/` (página para quienes empiezan) y `docs/` (arquitectura y ADR). El firmware del ESP32 **no está acá**: vive en `Bosch-Aura/embedded`.

## 1. El auto ve un stop

**Predicción:** ¿quién detecta el cartel, quién decide frenar y quién frena? ¿Son el mismo?

| Paso | Dónde | Qué pasa |
|---|---|---|
| 1 | `bfmc_sign_detection/.../sign_detection_logic.py`, `SignProcessor.process` | Descarta lo poco confiable, traduce la clase y estima la distancia con la mediana de la profundidad. Publica en `/perception/signs` |
| 2 | `bfmc_decision/.../decision_node.py`, `_on_signs` | Guarda las señales con la hora de llegada. Todavía no decide |
| 3 | `bfmc_decision/.../decision_logic.py`, `step`, `_evento` y `_hay_senal` | En el ciclo siguiente: ¿etiqueta, confianza y distancia cumplen? Devuelve `ManeuverRequest('stop', '')`. Ya en este ciclo el comando es velocidad 0 |
| 4 | `decision_node.py`, `_pedir_maniobra` | Manda la acción `ManeuverExecute` |
| 5 | `bfmc_maneuvers/.../maneuvers_node.py`, `_on_goal` y `_execute`; `strategies/stop.py` | Acepta y ejecuta dos tramos: quieto `hold_s`, derecho `exit_s`. Publica en `/maneuver/cmd` |
| 6 | `decision_logic.py`, `_paso_de_maniobra` | Reenvía el comando de la maniobra a `/cmd/drive` |
| 7 | `bfmc_hardware_bridge/.../hardware_bridge_logic.py`, `next_frames`; `units.py` | Pasa de m/s y rad a duty y servo, y lo escribe en el puerto serie |
| 8 | `decision_logic.py`, `_terminar_maniobra` | Empieza la espera (`maneuver_cooldown_s`) y el auto vuelve a seguir el carril |

**Ejecutar** (sin ROS; necesita PyYAML: `pip install pyyaml`):

```bash
python3 .claude/skills/entender-repo/experimento_decision.py
```

Usa la lógica y los YAML reales, con un mundo muy simple: no modela la cámara, los motores ni la demora de los mensajes. Cubre los pasos 3 a 6 y 8, no el 1, el 2 ni el 7.

**Modificar:** predecir antes de cada una.

| Cambio | Qué enseña |
|---|---|
| `--confianza 0.5` | Debajo de `min_sign_confidence` el cartel no existe para la decisión: el auto no frena |
| `--sin-profundidad` | Ver el cartel no alcanza. Sin distancia (`NaN`) se ignora, y el auto no frena |
| `--cooldown 0` | Para qué sirve la espera: sin ella vuelve a frenar ante el mismo cartel |
| `--obstaculo 5 7` | La emergencia cancela la maniobra. Al despejarse no la retoma |

**Trampa:** "el nodo de señales frena el auto". Pedir que busque en `bfmc_sign_detection` dónde publica una velocidad. *(No lo hace.)*

**Caso nuevo:** ¿qué hace hoy con un cartel de prohibido entrar? *(Lo mismo que con un stop: `no_entry` está en `stop_labels`. Comprobarlo en el YAML de `bfmc_decision`.)*

**Crear:** ¿qué tocarías para que espere 5 segundos? *(Solo `stop.hold_s` en `bfmc_maneuvers/config/params.yaml`.)*

## 2. El auto sigue el carril

**Predicción:** entra una foto y sale un ángulo. ¿Qué números hay en el medio?

| Paso | Dónde | Qué pasa |
|---|---|---|
| 1 | `bfmc_lane_detection/.../lane_detection_node.py`, `_on_image` | Recibe la imagen |
| 2 | `lane_detection_logic.py`, `_procesar` | Segmenta, pasa a vista cenital, busca las líneas y mide el centro |
| 3 | `lane_tracker.py`, `update` | Agrega memoria: combina la medición con lo anterior y elige el modo |
| 4 | `bfmc_interfaces/msg/LaneState.msg` | El contrato: desvío, rumbo, curvatura y confianza |
| 5 | `bfmc_control/.../control_logic.py`, `update`; `algoritmos/pid.py` o `pure_pursuit.py` | Calcula giro y velocidad. Publica en `/control/lane_cmd` |
| 6 | `decision_logic.py`, `step` | Si no hay nada más importante, lo reenvía |

**Ejecutar:**

```bash
cd ros2_ws/src/bfmc_control
PYTHONPATH=. python3 -m pytest -q test/test_control_logic.py
```

Para ver el auto completo en una pista sintética, está `herramientas/simulador_carril/` (su README dice cómo correrlo y qué no modela).

**Investigar:** leer los nombres de los tests antes que el código: cada nombre describe una regla.

**Trampa:** "el error lateral se mide donde está el auto". Se mide adelante; leer `reference_distance_m` en `LaneState.msg`.

**Caso nuevo:** ¿qué cambia en `bfmc_decision` si se pasa de PID a pure pursuit? *(Nada: los dos publican el mismo mensaje. Ver el ADR-0004.)*

## 3. Aparece un obstáculo

**Predicción:** ¿frena la Jetson o el ESP32?

| Paso | Dónde | Qué pasa |
|---|---|---|
| 1 | Firmware (`Bosch-Aura/embedded`), descripto en `docs/ARQUITECTURA.md`, sección 7 | El ESP32 ve el obstáculo con el ultrasónico y bloquea el avance solo |
| 2 | `hardware_bridge_logic.py`, `_aplicar` | Llega el evento `OBSTACLE_DETECTED` |
| 3 | `hardware_bridge_node.py`, `_publicar_estado` | Informa `obstacle_stop` en `/hardware/status` |
| 4 | `decision_logic.py`, `_motivo_de_emergencia` | Emergencia: comando en cero y maniobra cancelada |

**Ejecutar:** el experimento del recorrido 1 con `--obstaculo 5 7`.

**Por qué está hecho así:** preguntar ventajas y desventajas antes de abrir el [ADR-0003](../../../docs/adr/0003-el-esp32-es-la-autoridad-ante-obstaculos.md).

**Trampa:** "si la Jetson se cuelga, el auto choca". El ESP32 no la necesita para frenar ante un obstáculo.

**Caso nuevo:** ¿dónde se cambia la distancia a la que frena? *(En el firmware, no en este repo, y hay que volver a flashear.)*

## 4. Se corta la comunicación

**Predicción:** se desconecta el USB con el auto andando. ¿Quién se entera primero y qué hace?

| Lado | Dónde | Qué pasa |
|---|---|---|
| ESP32 | `docs/ARQUITECTURA.md`, sección 7 | Pasa el tiempo del watchdog sin comandos válidos: frena y centra la dirección |
| Jetson | `hardware_bridge_logic.py`, `state` | Sin eventos durante `link_timeout_s`, `link_up` pasa a falso |
| Jetson | `decision_logic.py`, `_motivo_de_emergencia` | Emergencia por enlace caído |

**Ejecutar:**

```bash
cd ros2_ws/src/bfmc_hardware_bridge
PYTHONPATH=. python3 -m pytest -q test/test_hardware_bridge_logic.py
```

**Investigar:** andando a velocidad constante, el ESP32 no tiene nada nuevo que decir. ¿Cómo sabe el puente que sigue vivo? *(El latido: `heartbeat_period_s`.)*

**Caso nuevo:** el que se cuelga es `bfmc_decision` y el USB anda bien. ¿Quién frena? *(El puente: si el último comando supera `cmd_timeout_s`, manda velocidad 0. Ver `next_frames`.)*

## 5. Se pierde el carril

**Predicción:** las líneas desaparecen un instante. ¿El auto frena enseguida?

| Paso | Dónde | Qué pasa |
|---|---|---|
| 1 | `lane_tracker.py`, `_modo` | Sin líneas hace poco: `MODE_PREDICTED`. Pasado `lost_timeout_s`: `MODE_LOST` |
| 2 | `control_logic.py`, `_giro_sin_carril` | Sin carril usable, sostiene el último giro `hold_steer_s` y después endereza |
| 3 | `decision_logic.py`, `_motivo_de_emergencia` | Con el carril perdido, parada. Cuando vuelve, sigue |

**Ejecutar:** `cd ros2_ws/src/bfmc_decision && PYTHONPATH=. python3 -m pytest -q test/test_decision_logic.py`. Antes, predecir qué tests hablan del carril.

**Trampa:** "carril perdido es siempre emergencia". Durante una maniobra no: leer el comentario de `_motivo_de_emergencia` y explicar por qué en una intersección es normal no ver líneas.

**Caso nuevo:** ¿qué se gana y qué se arriesga al subir `lost_timeout_s`?

## 6. Quiero agregar una maniobra

Para quien ya hizo el recorrido 1.

1. Leer `strategies/base.py`, `legs.py` y `stop.py`. ¿Qué tiene que cumplir toda maniobra?
2. Leer `strategies/factory.py`. ¿Qué archivos hay que tocar para sumar una? ¿Cuáles no?
3. Preguntar qué falta del lado de `bfmc_decision` para que alguien la pida. *(Una etiqueta y una rama en `_evento`.)*
4. Pasar a la skill `nuevo-nodo`, que propone el diseño y arma el esqueleto.
