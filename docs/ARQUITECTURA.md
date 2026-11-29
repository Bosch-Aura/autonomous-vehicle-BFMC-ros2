# Arquitectura del sistema

Fuente única de la arquitectura del vehículo. Si otro documento la contradice, este tiene razón y el otro se corrige. Las decisiones puntuales se registran como ADR en [`adr/`](adr/).

## 1. Alcance

El sistema es un vehículo autónomo a escala 1:10 con dos equipos:

- **Jetson Orin Nano** (Ubuntu 22.04, ROS2 Humble): percepción, decisión y control.
- **ESP32** (único microcontrolador): motores vía puente H, dirección por servo y sensor ultrasónico.

Se comunican por **un único enlace serial**. El hardware está en el [ADR-0001](adr/0001-hardware-de-control-y-protocolo-serial.md) y el protocolo, que es el del firmware de `Bosch-Aura/embedded`, en el [ADR-0002](adr/0002-protocolo-serial-del-firmware-embedded.md).

El sistema funciona sin internet. Ninguna parte de la conducción depende de un servicio externo.

## 2. Principios

Todo nodo nuevo los respeta. Los revisores los usan como criterio de review.

1. **Un nodo, una responsabilidad.** Si un nodo necesita explicarse con "y", son dos nodos.
2. **Los nodos se comunican solo por mensajes.** Ningún paquete importa código de otro. Lo que comparten son tipos de mensaje.
3. **Los sensores no deciden.** La percepción y el hardware publican hechos. Solo `bfmc_decision` decide qué hace el auto.
4. **Un único escritor del puerto serial** (`bfmc_hardware_bridge`) y **un único publicador de `/cmd/drive`** (`bfmc_decision`).
5. **Unidades SI dentro de ROS** (m/s, rad, m). La conversión al formato del ESP32 ocurre solo en el bridge.
6. **Nada hardcodeado.** Umbrales, ganancias, tiempos y nombres de topics son parámetros de un YAML por paquete.
7. **El tiempo se puede simular.** La lógica recibe el instante actual como argumento y no llama a `time.sleep` ni lee el reloj por su cuenta, para poder testear una maniobra de 8 segundos en milisegundos.

## 3. Vista general

```mermaid
flowchart TB
  subgraph JETSON["Jetson Orin Nano · ROS2 Humble"]
    CAM["camera"]
    LANE["lane_detection"]
    SIGN["sign_detection"]
    DEC["decision<br/>(máquina de estados)"]
    CTRL["control"]
    MAN["maneuvers"]
    BR["hardware_bridge"]
  end
  RS(["RealSense"]) --> CAM
  CAM --> LANE
  CAM --> SIGN
  LANE --> DEC
  SIGN --> DEC
  LANE --> CTRL
  CTRL --> DEC
  DEC <--> MAN
  DEC -->|"/cmd/drive"| BR
  BR -->|"/hardware/status<br/>(enlace, obstáculo)"| DEC
  BR <-->|"USB serie · CANAL:COMANDO:VALOR"| ESP(["ESP32"])
  ESP --> ACT(["Motores · Servo"])
  US(["Ultrasónico"]) --> ESP
  DEC --> DASH(["Dashboard (rosbridge)"])
```

Los nombres van sin el prefijo `bfmc_`: el paquete real de `camera` es `bfmc_camera`.

## 4. Paquetes

| Paquete | Responsabilidad | Se suscribe a | Publica |
|---|---|---|---|
| `bfmc_interfaces` | Mensajes y acciones propios del proyecto. | — | — |
| `bfmc_camera` | Entrega color y profundidad (alineada al color) de la RealSense, con el driver oficial. | — | `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw` |
| `bfmc_lane_detection` | Imagen → estado del carril. No calcula comandos. El detector se elige con el parámetro `detector` (`hsv_ventanas`, `l_adaptativo` o el de referencia `industrial_dbscan`, [ADR-0004](adr/0004-algoritmos-intercambiables-por-parametro.md)). | `/camera/color/image_raw`, `/hardware/status` (solo para no calibrar con el auto andando) | `/perception/lane`, servicios `/lane_detection/calibrate_ground` y `/lane_detection/save_params` |
| `bfmc_sign_detection` | Detecta señales con YOLO y estima su distancia. No ejecuta maniobras. | `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw` | `/perception/signs` |
| `bfmc_control` | Estado del carril → ángulo de dirección y velocidad. El algoritmo se elige con el parámetro `algorithm` (`pid`, `pure_pursuit`, o los de referencia `industrial_hibrido` y `stanley`, [ADR-0004](adr/0004-algoritmos-intercambiables-por-parametro.md)); el filtro y los límites son comunes. | `/perception/lane` | `/control/lane_cmd` |
| `bfmc_maneuvers` | Ejecuta una maniobra puntual (stop, intersección) cuando se la piden. Patrón Strategy: una clase por maniobra. | — | `/maneuver/cmd`, action `ManeuverExecute` |
| `bfmc_decision` | Único nodo que decide. Arbitra por prioridad y publica el comando final. | `/perception/lane`, `/perception/signs`, `/control/lane_cmd`, `/maneuver/cmd`, `/hardware/status` | `/cmd/drive`, `/vehicle/state` |
| `bfmc_hardware_bridge` | Único dueño del puerto serial. Traduce unidades, envía comandos y publica lo que reporta el ESP32, incluido el obstáculo que lo detuvo. | `/cmd/drive` | `/hardware/status`, servicios `/hardware/arm`, `/hardware/stop` y `/hardware/obstacle_reset` |
| `bfmc_bringup` | Launch files y parámetros de todo el sistema. | — | — |

El dashboard vive en `frontend/`. Se conecta por `rosbridge_websocket`, solo lee `/vehicle/state` y no arranca ni controla nodos.

El visor de calibración (`frontend/visor-calibracion/`) es una herramienta de pista, no el dashboard: también por `rosbridge_websocket`, lee el carril y el estado del ESP32, cambia parámetros de `lane_detection` y `control` (con `set_parameters`, incluido qué detector y qué algoritmo corren, elegidos antes de conectar) y llama a los servicios del puente (Iniciar, Frenar, Rearmar, Destrabar). No publica topics ni arranca nodos, y la seguridad no depende de él.

## 5. Contratos

| Interfaz | Tipo | Quién publica |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | camera |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | camera |
| `/perception/lane` | `bfmc_interfaces/LaneState` | lane_detection |
| `/perception/signs` | `bfmc_interfaces/SignDetectionArray` | sign_detection |
| `/control/lane_cmd` | `ackermann_msgs/AckermannDriveStamped` | control |
| `/maneuver/cmd` | `ackermann_msgs/AckermannDriveStamped` | maneuvers (solo mientras hay una maniobra activa) |
| `ManeuverExecute` | Action de `bfmc_interfaces` | server: maneuvers; cliente: decision |
| `/hardware/status` | `bfmc_interfaces/HardwareStatus` | hardware_bridge. Enlace con el ESP32, FAULT (`watchdog_tripped`), obstáculo (`obstacle_stop`, `obstacle_distance_m`) y ultrasónico sin lecturas (`ultrasonic_silent`). Se publica a `status_rate_hz` y al instante cuando algo cambia |
| `/hardware/arm` | Servicio `std_srvs/Trigger` | server: hardware_bridge. Rearma el ESP32 después de un FAULT |
| `/hardware/stop` | Servicio `std_srvs/SetBool` | server: hardware_bridge. `true` detiene el auto (ESP32 en `STOPPED`, enganchado), `false` lo deja arrancar. Hoy lo llama el visor (Iniciar y Frenar) |
| `/hardware/obstacle_reset` | Servicio `std_srvs/Trigger` | server: hardware_bridge. Suelta a mano el bloqueo por obstáculo del ESP32. Hoy lo llama el visor |
| `/lane_detection/calibrate_ground` | Servicio `std_srvs/Trigger` | server: lane_detection. Mide la pose de la cámara con la profundidad alineada (solo mientras calibra) y la aplica en vivo; de ella salen el trapecio y la escala. Se rechaza con el ESP32 en `RUNNING`. Lo llama el botón Calibrar del visor o la terminal |
| `/lane_detection/save_params` | Servicio `std_srvs/Trigger` | server: lane_detection. Guarda las medidas y la geometría en `~/.config/bfmc/lane_detection.yaml`, fuera del repo; los launch lo cargan después del `params.yaml` |
| `/cmd/drive` | `ackermann_msgs/AckermannDriveStamped` | decision (único) |
| `/vehicle/state` | `bfmc_interfaces/VehicleState` | decision |

Convenciones:

- Velocidad en m/s, ángulo de dirección en rad (positivo a la izquierda), distancias en m.
- Se usan tipos estándar (`sensor_msgs`, `ackermann_msgs`) siempre que alcancen. Los tipos propios viven solo en `bfmc_interfaces`, y sus campos se definen en el PR que los crea.

## 6. Prioridad de decisión

En cada ciclo `bfmc_decision` elige una sola fuente para `/cmd/drive`, de mayor a menor prioridad:

1. **Emergencia.** El ESP32 se detuvo por un obstáculo (`obstacle_stop` en `/hardware/status`), se perdió la comunicación con el ESP32, hay una entrada vencida o el carril está perdido (`LaneState.mode == MODE_LOST`, fuera de una maniobra): parada.
2. **Maniobra activa.** Si hay una maniobra en curso, se usa `/maneuver/cmd` y se ignora el carril.
3. **Evento de señal o intersección.** Se inicia la maniobra correspondiente.
4. **Seguir carril.** Se reenvía `/control/lane_cmd`. Es el comportamiento por defecto.

Las dos detecciones de intersección (por señal y por geometría del carril) entran como eventos al mismo árbitro.

## 7. Seguridad

- **Arranque detenido:** el puente deja al ESP32 en `STOPPED` apenas lo arma (`start_stopped`). El auto se mueve cuando alguien llama a `/hardware/stop` con `false`; hoy lo hace el botón Iniciar del visor, que además fija la velocidad de crucero de `bfmc_control`. Frenar es la misma llamada con `true`.
- **Watchdog en el ESP32:** si pasan 300 ms sin un comando válido de la Jetson, frena, centra la dirección y queda en FAULT. Desde el firmware del 08/11 (`embedded` `839cfee`) sale solo cuando el enlace vuelve estable 500 ms (`WATCHDOG_RECOVERED`), con la velocidad en 0; un FAULT por E-STOP sigue necesitando `/hardware/arm`. Funciona aunque se caiga todo el software de la Jetson.
- **Enlace vivo:** el ESP32 solo habla cuando algo cambia, así que el puente reenvía cada 0,3 s el stop vigente y el ESP32 lo confirma. Si pasa 1 s sin ningún evento, `link_up` cae y `bfmc_decision` entra en emergencia ([ADR-0002](adr/0002-protocolo-serial-del-firmware-embedded.md)).
- **Frenado por obstáculo en el ESP32:** si el ultrasónico detecta algo a menos de 30 cm (3 lecturas válidas), el firmware pasa a `STOPPED` y bloquea el avance por su cuenta (la dirección sigue obedeciendo), y vuelve a `RUNNING` con 3 lecturas válidas a 35 cm o más. No es FAULT: no hay que rearmar. **Es la única autoridad ante obstáculos**: no hay un segundo detector en la Jetson ([ADR-0003](adr/0003-el-esp32-es-la-autoridad-ante-obstaculos.md)). Los umbrales viven en el firmware, así que cambiarlos exige volver a flashear.
- **Destrabe:** desde el firmware del 07/11, si el obstáculo se va y no queda nada al alcance, el ESP32 suelta solo el bloqueo (2 s sin eco). Con el sensor desconectado **no** lo suelta, a propósito. El puente ya no manda `M:OBSTACLE_RESET` por su cuenta (`auto_obstacle_reset: false`): lo haría también con el sensor muerto. El destrabe a mano (`/hardware/obstacle_reset`, botón del visor) sigue disponible.
- **La Jetson se entera, no frena:** `bfmc_hardware_bridge` informa el obstáculo en `/hardware/status` apenas cambia, y `bfmc_decision` lo trata como emergencia: el comando queda en cero y se cancela la maniobra en curso. Al despejarse, el firmware pide un `C:SET_SPEED` nuevo y el puente lo manda en cada ciclo, así que el auto retoma apenas `bfmc_decision` vuelve a seguir el carril.
- La seguridad no depende del dashboard ni de ningún cliente de red.

## 8. Estructura de un paquete

Todo paquete Python sigue esta forma. La skill `nuevo-nodo` la genera.

```
bfmc_<funcionalidad>/
├── bfmc_<funcionalidad>/
│   ├── __init__.py
│   ├── <nombre>_logic.py     # lógica pura: sin rclpy ni hardware, el tiempo entra como argumento
│   └── <nombre>_node.py      # envoltorio ROS: parámetros, subscripciones, publicaciones
├── config/params.yaml        # todos los parámetros y sus valores por defecto
├── launch/<nombre>.launch.py
├── test/                     # tests de la lógica, del nodo y de estilo
├── resource/bfmc_<funcionalidad>
├── package.xml
├── setup.py
├── setup.cfg
└── README.md                 # qué hace, topics, parámetros, cómo probarlo
```

- La lógica pura se testea sin ROS. El nodo solo conecta mensajes con esa lógica.
- Cada paquete documenta sus topics y parámetros en su propio `README.md`.

## 9. Fuera de la primera iteración

- **Dashboard:** conexión por `rosbridge_websocket`. No bloquea la conducción.
- **Maniobras de cruce peatonal, estacionamiento y rotonda:** primero stop e intersección.
- **Estimación y verificación en el auto:** los valores del protocolo marcados como asumidos en el ADR se confirman al probar en la Jetson.

## 10. Verificación

Cualquier cambio se verifica con los mismos comandos que corre el CI (ver `README.md`). Lo que depende del auto real (puerto serial, cámara, latencias) no se puede verificar en el CI y debe declararse como pendiente en el PR.
