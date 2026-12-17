# Áreas, diagnóstico y fuentes

Material de referencia de `aprender-av`. Las respuestas son para el tutor: no mostrarlas antes del intento.

Los números entre corchetes remiten a las fuentes del final. Lo que dice "En AURA" sale de [`docs/ARQUITECTURA.md`](../../../docs/ARQUITECTURA.md) y de los archivos indicados; leer los valores ahí antes de citarlos.

**Orden sugerido:** panorama, hardware, percepción, control, decisión, ROS2. Cada área necesita el panorama. Control necesita el error lateral, que se ve en percepción.

## 0. Panorama general

**Diagnóstico**

1. ¿Qué diferencia hay entre un auto autónomo y uno que repite un recorrido grabado? *(El autónomo mide lo que tiene alrededor y corrige; el otro no mira.)*
2. ¿Qué tres tareas repite un auto autónomo mientras anda? *(Percibir, decidir, actuar.)*
3. ¿Por qué importa cuánto tarda cada vuelta del ciclo? *(Actúa sobre información vieja: a 0,3 m/s, con 0,1 s de demora, ya avanzó 3 cm.)*

**Conceptos:** ciclo percibir, decidir, actuar; lazo cerrado; latencia; niveles SAE del 0 al 5 [1][2].

**Ideas equivocadas**

- "Autónomo es con inteligencia artificial." Se puede seguir un carril sin redes neuronales.
- "En nivel 2 maneja el auto." La persona sigue siendo responsable de vigilar todo el tiempo.

**Transferencia:** ¿una aspiradora robot cumple el ciclo? ¿Qué percibe, qué decide y con qué actúa?

**En AURA:** el diagrama de `docs/ARQUITECTURA.md`, sección 3.

## 1. Percepción

**Diagnóstico**

1. ¿Qué es una imagen para una computadora? *(Una grilla de píxeles con números.)*
2. ¿Cómo separarías las líneas blancas del piso? *(Con un umbral: poca saturación y mucho brillo en HSV.)*
3. Las líneas del carril parecen juntarse a lo lejos. ¿Qué problema trae para medir, y cómo se arregla? *(Un píxel no equivale a la misma distancia cerca que lejos; se pasa a vista cenital.)*

**Conceptos, en orden:** píxel; HSV y umbral [11]; vista cenital con 4 puntos [12]; búsqueda de las líneas; error lateral; rumbo y curvatura; detección de señales (clase, caja y confianza) [13]; cámara de profundidad [6].

**Ideas equivocadas**

- "La cámara ve el carril." Ve píxeles; el carril es una conclusión que puede ser errónea.
- "Confianza 0,9 es 90 % seguro de acertar." Es un puntaje del modelo, no una garantía.
- "Detectar es decidir." La percepción informa; frenar lo decide otra parte.

**Dos representaciones del error lateral**

- Números: el centro del carril está en el píxel 340 de la vista cenital, el auto en el 320 y cada píxel mide 0,002 m. Error = 20 × 0,002 = 0,04 m.
- Diagrama:

```
 línea izq.       centro del carril   línea der.
     |      auto →  A  |                  |
                    |<>|  error lateral
```

**Transferencia:** hay un reflejo blanco fuerte en el piso. ¿Qué paso falla primero? ¿Qué le llega al control?

**En AURA:** `bfmc_lane_detection` publica `/perception/lane`. Los campos están explicados en `ros2_ws/src/bfmc_interfaces/msg/LaneState.msg`. Las señales, en `bfmc_sign_detection`.

## 2. Control

**Diagnóstico**

1. El auto está corrido a la derecha del centro. ¿Hacia dónde gira? *(Izquierda.)*
2. ¿Qué pasa si corrige con demasiada fuerza? *(Se pasa, corrige al revés y zigzaguea.)*
3. ¿Qué aporta el término derivativo? *(Reacciona a qué tan rápido cambia el error y amortigua, así no se pasa.)*

**Conceptos, en orden:** lazo cerrado; P; oscilación; D; I y su tope (anti-windup) [20]; modelo de bicicleta [23]; pure pursuit y distancia de mirada [21][22]; límite físico de giro.

**Ejemplo resuelto (P).** Con Kp = 2 rad/m y el centro del carril 0,1 m a la izquierda: giro = 2 × 0,1 = 0,2 rad a la izquierda, unos 11°.

**Ejemplo con un paso en blanco (PD).** Mismo caso, con Kd = 0,3 rad·s/m y un error que baja 0,2 m por segundo: P = 0,2; D = 0,3 × (-0,2) = ___; giro total = ___. *(D = -0,06; total = 0,14 rad. Como ya se está acercando, gira menos.)*

**Segunda representación:** la ducha. Tocás el agua (medir), movés la canilla (corregir), esperás y volvés a tocar. **Dónde falla:** la ducha tarda segundos en responder; el auto, mucho menos.

**Ideas equivocadas**

- "Más ganancia es mejor." Pasado cierto punto, oscila.
- "El término I siempre ayuda." Si el error dura mucho, acumula de más; por eso se le pone un tope.
- "Pure pursuit mira el error actual." Apunta a un punto más adelante.

**Transferencia:** con la misma distancia de mirada, ¿qué le pasa a pure pursuit en una curva muy cerrada? *(Corta camino: el punto cae más allá de la curva.)*

**En AURA:** `bfmc_control` tiene los dos algoritmos, en `bfmc_control/algoritmos/`, y se elige con el parámetro `algorithm`. Las ganancias están en `config/params.yaml`.

## 3. Planificación y decisión

**Diagnóstico**

1. El carril dice "seguí" y hay un obstáculo adelante. ¿Quién gana? *(El obstáculo: la seguridad tiene más prioridad.)*
2. ¿Qué es una máquina de estados? *(Un conjunto de situaciones; se está en una por vez y se cambia con eventos.)*
3. ¿Qué tiene que hacer el auto si un sensor deja de mandar datos? *(Tratar el dato como vencido y pasar a un estado seguro, no seguir con el último valor.)*

**Conceptos, en orden:** un solo responsable de decidir; estado, evento y transición [17][18]; prioridades; datos vencidos; maniobras en lazo abierto; cuándo conviene un árbol de comportamiento [19].

**Dos representaciones:** el diagrama de estados de un semáforo y una tabla con estado actual, evento y estado siguiente. Pedir que la persona complete la tabla para el auto.

**Ideas equivocadas**

- "Sin datos nuevos, uso el último." El mundo siguió cambiando.
- "Todo tiene que pasar por la computadora principal." Un freno de emergencia puede estar en el microcontrolador.

**Transferencia:** aparece un obstáculo en medio de un stop. ¿Qué estado sigue? ¿Hay que retomar el stop cuando se despeja? Justificar.

**En AURA:** `bfmc_decision/decision_logic.py`. El orden de prioridades está en `docs/ARQUITECTURA.md`, sección 6. Hoy no hay planificador de ruta: la dirección en las intersecciones es un parámetro.

## 4. ROS2

**Diagnóstico**

1. ¿Por qué dividir el programa en varios en vez de hacer uno solo? *(Cada parte se prueba, cambia y falla por separado.)*
2. ¿Qué es un topic? *(Un canal con nombre y tipo de mensaje; uno publica y otros se suscriben sin conocerse.)*
3. ¿Cuándo usarías un servicio o una acción en vez de un topic? *(Servicio: pedido con respuesta corta. Acción: tarea larga, con avance y cancelación.)*

**Conceptos, en orden:** nodo [24]; topic y mensaje [25]; servicio [26]; acción y parámetros [27]; QoS; launch.

**Dos representaciones**

- Analogía: un topic es una radio. La emisora no sabe quién escucha. **Dónde falla:** en ROS2 un suscriptor puede pedir entrega confiable; en la radio no.
- Código mínimo:

```python
self.create_subscription(LaneState, '/perception/lane', self._on_lane, 10)
```

**Ideas equivocadas**

- "El publicador llama al suscriptor." Solo publica; no sabe si alguien escucha.
- "ROS2 es un sistema operativo." Es un conjunto de bibliotecas y herramientas que corre sobre uno, como Ubuntu.

**Transferencia:** hay que sumar un nodo que grabe el carril. ¿Qué archivos de los nodos existentes hay que cambiar? *(Ninguno: se suscribe a `/perception/lane`.)*

**En AURA:** la tabla de contratos de `docs/ARQUITECTURA.md`, sección 5. La acción `ManeuverExecute` es un buen ejemplo de tarea larga.

## 5. Hardware

**Diagnóstico**

1. ¿Qué pieza mira, cuál piensa y cuál mueve las ruedas? *(Cámara, Jetson, y ESP32 con motor y servo.)*
2. ¿Por qué usar dos computadoras? *(La Jetson procesa imágenes; el ESP32 maneja los motores con tiempos predecibles y sigue vivo si la Jetson se cuelga.)*
3. ¿Qué cambia en una señal PWM para mover un servo? *(El ancho del pulso.)*

**Conceptos, en orden:** Jetson [7]; ESP32 [8]; PWM y ciclo de trabajo [9]; servo [10]; puente H; comunicación serie; watchdog.

**Ejemplo resuelto:** 1 ms encendido cada 20 ms = 1 / 20 = 5 % de ciclo de trabajo. **Con un paso en blanco:** 1,5 ms cada 20 ms = ___. *(7,5 %.)*

**Segunda representación del watchdog:** un reloj que hay que volver a poner en cero antes de que llegue al límite. Si nadie lo hace, frena. Dibujar la línea de tiempo con un mensaje perdido.

**Ideas equivocadas**

- "La Jetson mueve el motor." Le manda un pedido al ESP32.
- "PWM baja el voltaje." Prende y apaga muy rápido; lo que cambia es el promedio.

**Transferencia:** se desconecta el cable USB con el auto andando. ¿Qué pasa, en orden, y quién frena?

**En AURA:** `docs/ARQUITECTURA.md`, sección 7, y el [ADR-0002](../../../docs/adr/0002-protocolo-serial-del-firmware-embedded.md).

## Fuentes

Misma numeración que las referencias de [`onboarding/index.html`](../../../onboarding/index.html), que además tiene versiones interactivas de varios conceptos.

- [1] SAE J3016: <https://saemobilus.sae.org/content/j3016_202104>
- [2] Koopman (CMU), guía de SAE J3016: <https://users.ece.cmu.edu/~koopman/j3016/index.html>
- [5] Documentación de la BFMC: <https://documentation.boschfuturemobility.com/>
- [6] RealSense D400, hoja de datos: <https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf>
- [7] NVIDIA, Jetson Orin Nano: <https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit>
- [8] Espressif, ESP32: <https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/index.html>
- [9] SparkFun, PWM: <https://learn.sparkfun.com/tutorials/pulse-width-modulation/all>
- [10] SparkFun, servos: <https://learn.sparkfun.com/tutorials/hobby-servo-tutorial>
- [11] OpenCV, espacios de color: <https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html>
- [12] OpenCV, transformaciones geométricas: <https://docs.opencv.org/4.x/da/d6e/tutorial_py_geometric_transformations.html>
- [13] Ultralytics, detección de objetos: <https://docs.ultralytics.com/tasks/detect/>
- [17] CMU, máquinas de estado: <https://www.cs.cmu.edu/afs/cs.cmu.edu/academic/class/15494-s22/lectures/fsm/fsm.pdf>
- [18] Brown, máquinas de estado: <https://cs.brown.edu/courses/cs148/lectures/cs148_6_finitestatemachines.pdf>
- [19] UW-Madison, arquitecturas de comportamiento: <https://pages.cs.wisc.edu/~jphanna/teaching/26spring_cs639/slides/lec18-behavior-architectures.pdf>
- [20] Algorithms for Automated Driving, PID: <https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/PID.html>
- [21] Coulter (CMU, 1992), pure pursuit: <https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/>
- [22] Algorithms for Automated Driving, pure pursuit: <https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/PurePursuit.html>
- [23] Algorithms for Automated Driving, modelo de bicicleta: <https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/BicycleModel.html>
- [24] ROS 2 Humble, nodos: <https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Nodes/Understanding-ROS2-Nodes.html>
- [25] ROS 2 Humble, topics: <https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html>
- [26] ROS 2 Humble, servicios: <https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html>
- [27] ROS 2 Humble, conceptos básicos: <https://docs.ros.org/en/humble/Concepts/Basic.html>
