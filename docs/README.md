# docs

Documentación del proyecto AURA — Bosch Future Mobility Challenge.

## Índice

- [`ARQUITECTURA.md`](ARQUITECTURA.md): arquitectura del sistema, paquetes, topics y reglas de diseño.
- [`TICKETS.md`](TICKETS.md): cómo quedó implementado cada ticket A2 (desde A2-151) y qué falta.
- [`ANALISIS-CARRIL-Y-CONTROL.md`](ANALISIS-CARRIL-Y-CONTROL.md): por qué el auto se sale en las curvas, gira al revés o frena (simulador, hallazgos y pasos a seguir, 2026-11-17).
- [`METODO-DE-ENSENANZA.md`](METODO-DE-ENSENANZA.md): cómo enseñan las skills `aprender-av` y `entender-repo`, y qué estudios lo respaldan.
- [`adr/`](adr/): decisiones de arquitectura numeradas.
  - [ADR-0001](adr/0001-hardware-de-control-y-protocolo-serial.md): hardware de control y protocolo serial Jetson ↔ ESP32 (el protocolo quedó reemplazado por el ADR-0002).
  - [ADR-0002](adr/0002-protocolo-serial-del-firmware-embedded.md): el bridge usa el protocolo del firmware de `Bosch-Aura/embedded`.
  - [ADR-0003](adr/0003-el-esp32-es-la-autoridad-ante-obstaculos.md): el ESP32 es la autoridad ante obstáculos y se elimina `bfmc_safety`.
  - [ADR-0004](adr/0004-algoritmos-intercambiables-por-parametro.md): detección de carril y control intercambiables por parámetro (`detector` y `algorithm`).

## Qué va acá

- Arquitectura del sistema (diagrama de nodos ROS2, flujo de datos)
- Guías de setup del entorno (Jetson, ESP32, dependencias)
- Decisiones de diseño y ADRs
- Manual de uso del vehículo
- Notas de la competencia

## Convención

Los documentos técnicos importantes van en Markdown (`.md`) para que sean versionables y legibles en GitHub.
