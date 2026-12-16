# Videos con señales de tránsito BFMC

Relevamiento de `/home/car/projects/reconocimiento-de-linea/videos/` (2026-12-07) para tener
material de prueba de detección de señales. Tiempos en segundos; los del simulador son ±2-4 s.

Casi todos son grabaciones de pantalla: la cámara está en un recuadro que hay que recortar
(`recorte` en la sección `probar_imagen` del yaml del video, fracciones x0, y0, x1, y1). Todos
traen dibujado encima el detector del equipo (cajas, etiquetas, líneas de carril).

## Los mejores

| Video | Vista | Señales [s] | Recorte |
|---|---|---|---|
| `bfmc/rAq8ZszLHjQ_BFMC 2026 Qualification Video - Team DaDas.mp4` (1280x720, 176 s) | Pista BFMC interior, buena luz. Recuadro ~326x259 | stop 6-11 y 149-156; entrada autopista 18-20 y 134-138; salida autopista 27-29 y 148-150; una vía 38-39; parking 58-69, 70-87 y 86-87; priority 97-98; paso peatonal 106-115 | 0.33, 0.0, 0.585, 0.36 |
| `bfmc/azqFjk5i9Kg_Updated Drivers - Qualification video for BFMC 2026.mp4` (854x480, 201 s) | Al aire libre con sol, señales grandes. Recuadro ~350x211 | stop 51-55, 66-71, 75-81; priority 61-62.5; paso peatonal 83-88 (con peatón); entrada autopista ~96-99; salida ~102 (dudosa); parking 108-113 | 0, 0.03, 0.41, 0.47 |
| `bfmc/xjAYdCH-X1w_BFMC 2025 Software V2.2.2 Simulator Demo.mp4` (1280x720, 643 s) | Simulador Gazebo. Recuadro ~436x295 | stop ~48, 72, 340, 396-412, 472, 528-536, 552-568, 616-628; priority ~52-56, 372-380, 420, 492; una vía ~56-60, 420, 496; paso peatonal ~64, 212-216, 232, 484, 504-524, 588-608; autopista ~128, 300, 316; rotonda ~292; parking ~428-436; semáforo ~348-356, 544 | 0.66, 0.06, 1.0, 0.47 |
| `bfmc/Tkuve_hN8ag_BFMC SUST Autodrive  February  Progress.mp4` (1280x720, 91 s) | Cámara a pantalla completa (la única) | una vía 0-3.3; autopista 3.5-6.3 (chica); parking 20.5-24.5; paso peatonal 26-28.3 | (no hace falta) |

## Otros

| Video | Señales [s] | Notas |
|---|---|---|
| `bfmc/LlrHEnVoWC4_BFMC 2025 Finals - Arena Fight - Team Pothole Avoidance.mp4` | paso peatonal 0-12; stop 14-22, 32-36, ~138, 170-182; entrada autopista 56-62; salida ~78, 114-116; priority 144-158; semáforo ~164 | Pista oficial; señales chicas, contraluz, vibra. Recorte 0.66, 0.06, 1.0, 0.47 |
| `bfmc/81L2iWEwJgI_BFMC SUST Autodrive 2026｜ December Progress.mp4` | rotonda 78.5-91.5 (clara 88-91.5); paso peatonal 108-112 (diminuta) | Celular vertical, zona útil ~540x720 |
| `no_cumplen/v5YS9xr2CzE_BFMC2026 uniMOVEpm Qualifications.mp4` | rotonda ~66; entrada autopista 87-90; semáforo 114-120; paso peatonal ~132; stop 195-198; parking 204-207; priority ~288 | Pista casera de cinta azul, señales chicas. Recorte 0.22, 0.16, 0.47, 0.47 |
| `no_cumplen/wDT3Vo_CNIw_B.E.A.M. Second report - BFMC 2025.mp4` | stop 9-22 | Piso de una casa. Recorte 0.655, 0.0, 1.0, 0.44 |

Contramano (no entry) no aparece claro en ningún video (en el simulador, posible a ~404 y 548 s).

Sin señales BFMC: `YFufC0GZ20Y` (Line detection BFMC), `5v2Qpvunj6k` (cámara a bordo, DIY
Robocars), `A2y_jctimyE_*` y el resto (Duckietown, Donkeycar, autopistas reales, Xycar; estos se
revisaron con 20 cuadros por video, se pudo escapar alguna señal breve). Con stops de otro estilo:
`2jjFZGPb8xg` (Duckietown, ~17, 77, 100, 106 s), `lDz9dRtPcSI` (~45-60 s), `5f6ar7jnNeI` (~95 s).
