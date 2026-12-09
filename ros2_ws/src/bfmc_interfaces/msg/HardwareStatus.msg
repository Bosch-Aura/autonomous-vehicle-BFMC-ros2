# Estado del ESP32 y del enlace con él, publicado por bfmc_hardware_bridge.

std_msgs/Header header

# true si llegaron mensajes del ESP32 dentro del tiempo límite.
bool link_up

# true si el ESP32 está en FAULT: lo cortó el watchdog (falta de comandos) o el E-STOP.
bool watchdog_tripped

# Versión del firmware que reporta el ESP32. Vacío si todavía no reportó.
string firmware_version

# Número de secuencia del último comando que el ESP32 confirmó haber recibido.
uint32 last_seq

# true si el ESP32 bloquea el avance porque el ultrasónico vio un obstáculo cerca. Lo decide el
# firmware, no la Jetson: frena solo y se libera con lecturas lejanas válidas o con
# M:OBSTACLE_RESET (ADR-0003).
bool obstacle_stop

# Distancia a la que el ESP32 detectó el obstáculo [m]. NaN si no hay obstáculo o si el
# firmware no informó la distancia.
float32 obstacle_distance_m

# true si el ultrasónico lleva 2 s sin ninguna lectura válida: espacio abierto o sensor
# desconectado. Es informativo; con el auto frenado por un obstáculo, el puente lo usa para
# destrabarlo solo.
bool ultrasonic_silent

# Estado que reporta el ESP32: DISARMED, RUNNING, STOPPED o FAULT. Vacío si todavía no
# informó ninguno. STOPPED es un auto armado pero quieto, por un pedido de detener o por un
# obstáculo (en ese caso obstacle_stop también es true).
string esp32_state

# --- Registro de lo que el ESP32 informa y de lo que manda el puente (A2-158) ---
# Lo que el ESP32 aplicó de verdad: último EVENT:CMD_EXECUTED:SET_SPEED (duty 0-255) y
# EVENT:CMD_EXECUTED:SET_STEER (posición del servo).
uint16 speed_pwm
uint16 steer_angle
# Velocidad que el ESP32 guarda mientras un obstáculo lo retiene (EVENT:OBSTACLE_HOLD o el
# HELD= de EVENT:STATUS). 0 si no retiene nada.
uint16 held_pwm
# Por qué está en STOPPED (EVENT:STOPPED_BY: SYS_STOP u OBSTACLE). Vacío en otro estado.
string stopped_by
# Motivo del último EVENT:CMD_REJECTED, por ejemplo "SET_SPEED:SYS_STOP", y cuántos hubo.
string last_reject
uint32 reject_count
# true mientras el puente manda velocidad 0 porque el último /cmd/drive es más viejo que
# cmd_timeout_s. cmd_age_s es su edad [s] (NaN si nunca llegó uno) y stale_count las veces
# que venció estando en uso.
bool cmd_stale
float32 cmd_age_s
uint32 stale_count
# Lo que el puente mandó al ESP32 en el último ciclo: duty de tracción y servo.
uint16 commanded_duty
uint16 commanded_servo
