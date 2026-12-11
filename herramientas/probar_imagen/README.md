# Probar la detección de carril con un video

Corre `bfmc_lane_detection` sobre un video y guarda cada cuadro como lo muestra el dashboard.
Importa los mismos módulos que el nodo (detector, tracker, Kalman y dibujo) con su
`params.yaml`: un cambio en esos archivos se ve acá igual que en el auto. No necesita ROS.

```bash
python3 -m venv ~/.venvs/sim && ~/.venvs/sim/bin/pip install numpy opencv-python-headless pyyaml
cd herramientas/probar_imagen
~/.venvs/sim/bin/python probar_imagen.py ruta.mp4                       # -> cuadros/
~/.venvs/sim/bin/python probar_imagen.py ruta.mp4 --velocidad 0.3       # Kalman con 0,3 m/s
~/.venvs/sim/bin/python probar_imagen.py ruta.mp4 --desde 10 --hasta 20 --cada 2
~/.venvs/sim/bin/python probar_imagen.py ruta.mp4 --sin-kalman --salida sin_filtro
```

En `--salida` (default `cuadros/`):

- `cuadro_NNNNNN.png`: a la izquierda, la cámara con lo detectado (= `/perception/lane_debug/overlay`);
  a la derecha, la vista desde arriba (= `/perception/lane_debug/birdview`).
- `carril.csv`: el `LaneState` de cada cuadro (filtrado si hay Kalman), lo medido sin filtrar
  (`medido_lateral_m`) y los chequeos que fallaron.

**Secuencia y Kalman.** Los cuadros se procesan en orden con la memoria del nodo: el tracker
busca cerca de las líneas del cuadro anterior y pasa por los modos predicho y perdido, y el
Kalman (si `kalman_enabled` está activo en el yaml) filtra con el tiempo del video. En el auto
el filtro predice con la velocidad y el giro comandados en `/cmd/drive`; en un video no los
hay, así que van por parámetro (`--velocidad` en m/s, `--giro` en rad; 0 por defecto).

**Geometría.** Cada cuadro se lleva a la resolución de `camera_intrinsics` (640 × 480) y la
vista desde arriba sale de la calibración de **nuestra** cámara (altura, inclinación, lente).
En un video de otra cámara las distancias en metros no son exactas y el trapecio puede no
caer sobre el carril: para eso, un yaml propio con `--params` (o `--guardados`) con la
geometría de esa cámara.

Otras opciones: `--detector l_adaptativo` y `--guardados ~/.config/bfmc/lane_detection.yaml`
(lo guardado con el visor, le gana al `params.yaml`).

**El script ya no modifica el detector.** Usa solo `detectores.crear(...)` y
`detector.analizar(...)` del paquete, como el nodo. Lo de abajo es la historia de cómo se
eligieron los pasos: los flags que se nombran se probaron con una clase que heredaba del
detector y que se sacó. Los seis elegidos ahora son parámetros del paquete (ver "Flags elegidos"
más abajo). El código de los demás (`--tapar`, `--filtro-ancho`, `--guiado`, `--tapar-lineas`,
`--tapar-recto`, `--un-trazo`) quedó en el commit `decd896` por si hace falta volver a probarlos.

**Filtros extra (historia; ya no existen como flags).**
`--filtro-ancho 0.06` borra en la vista cenital las manchas blancas más anchas que 6 cm (el
interior de cajas y barandas). `--tapar 0.10` pone en negro lo que esté a más de 10 cm hacia
afuera de una línea válida reciente; con `--guiado`, si solo una línea es válida, también lo
que quede más allá de donde debería estar la otra (a `lane_width_m`). Se implementan heredando
del detector elegido
(`_vista_cenital`), sin tocar el paquete. En A2y_jctimyE, `--filtro-ancho` solo no alcanza (los
bordes de las cajas son finos como una línea); `--tapar 0.08 --guiado` sí deja de seguir las cajas.

`--tapar-lineas 0.03` hace dos pasadas en el mismo cuadro: detecta, tapa lo que quede a la
izquierda de la línea izquierda y a la derecha de la derecha (a más de 3 cm), y detecta de nuevo.
Usa las líneas que pasaron sus chequeos o que solo fallaron el de ancho (`--tapar-todas`: cualquier
línea encontrada). En A2y_jctimyE sube de 30 % a 32 % los cuadros con dos líneas; no ayuda cuando
la primera pasada ya tomó el borde de una caja como línea.

`--tapar-recto 0.7` arma el borde de lo tapado con el 70 % cercano de la línea, prolongado recto
hasta el fondo, en vez de con la curva entera: si la línea se dobla lejos hacia una caja, lo tapado
no la sigue. En A2y_jctimyE sube de 32 % a 35 %. En una curva real puede tapar la línea al fondo:
revisar en videos con curvas.

**Resolución baja: revisar `morph_kernel_px`.** El detector hace una apertura morfológica que
borra lo que mida menos de `morph_kernel_px` píxeles. En un video de baja resolución la línea
puede medir 1-2 px y desaparecer entera, mientras los bordes de objetos más gruesos sobreviven.
En A2y_jctimyE (368x236), pasar de 3 a 1 y reajustar la geometría llevó de 35 % a 98 % los
cuadros con dos líneas, sin los filtros de arriba.

**Limpiar por forma en vez de por grosor.** `--componentes 0.03` separa la máscara de la vista
cenital en manchas conectadas y borra entera cada una cuyo ancho medio (área / alto) supere 3 cm.
Una línea pintada mide ~2 cm de ancho medio por larga que sea; las caras de las cajas, 3,5 cm o
más, y se van con sus bordes (el top-hat de `--filtro-ancho` dejaba los bordes). En A2y_jctimyE
evita que la línea derecha se doble hacia las cajas: 98 % -> 100 % de cuadros con dos líneas.

**Capó.** Un `--params` puede traer una sección `probar_imagen:` que el nodo no conoce, con
`capo: [[x, y], ...]` en fracciones de la imagen: ese polígono se pinta de negro antes de
detectar (el capó tiene partes blancas y está siempre en el mismo lugar del cuadro).
En la misma sección, `recorte: [x0, y0, x1, y1]` toma solo el panel de la cámara de una
grabación de pantalla, y `quitar_dibujos: true` rellena (inpaint) lo dibujado encima en colores
saturados: el trapecio rojo del detector de otro equipo salía "blanco" en el umbral de
luminancia (rAq8ZszLHjQ). Lo dibujado en blanco no se puede separar y queda.

**Ajuste paralelo.** `--paralelas`: con las dos líneas encontradas, las vuelve a ajustar juntas
con la misma forma (x = a y² + b y + c, mismos a y b, distinto c). La continua, con muchos más
píxeles, le presta la forma a la discontinua: con un solo trazo en la vista, la discontinua
extrapolaba la parábola y abría la punta cercana (A2y_jctimyE, cuadros 245-267). También
endereza la punta de la continua cuando una caja la tuerce (108-111).

**Trapecio ancho.** Ensanchar el trapecio mete más líneas en la vista. Dos cosas a cuidar:
`--pares` (arrancar las ventanas en el par de picos separado por un ancho de carril más
cercano al auto, no en los dos más fuertes) y `crosswalk_min_stripes`: el borrado de paso de
cebra quita las filas que cortan muchas franjas, y con la línea exterior, la del carril de al
lado y bordes de cajas una fila normal llega a 4 y se borra con la discontinua adentro.

### Flags elegidos: los mismos para todos los videos

```bash
--componentes 0.03 --paralelas --pares --ancla --sin-bordes 0.25 --cerca-manda
```

Con el mismo comando (solo cambia el yaml de la cámara de cada video) da lo mismo que con los
flags propios de cada uno: A2y_jctimyE cam1 100 % dos líneas; cam2 98 % dos, 2 % una;
YFufC0GZ20Y 32 % dos, 67 % una, 1 % predicho; rAq8ZszLHjQ (4-162 s) 52 % dos, 37 % una,
7 % predicho, 4 % perdido. Ninguno empeora con los flags de los otros. `--velocidad` queda en 0 solo
porque los videos no traen la velocidad: en el auto el Kalman usa la real.

**Ya están en el paquete.** Son los parámetros `blob_max_width_m`, `parallel_fit`,
`paired_start`, `anchor_mask`, `edge_bright_fraction` y `near_side_wins` del `params.yaml`,
prendidos por defecto: el script los hace sin flags y el auto también. Correr sin flags da el
mismo `carril.csv`, byte a byte, que antes con los flags (los tres videos). Los flags ya no
existen: para apagar uno, un `--params` con el parámetro en `0` / `false`.

### `--ancla`: tapar lo que está más allá de la línea más cercana

Antes de buscar las líneas, toma como ancla la mancha blanca que llega más abajo en la vista
cenital (la más cercana al auto; los pedazos a menos de 25 px se juntan en una sola), la
prolonga recta por sus dos puntas hasta los bordes y pinta de negro todo lo que no se alcanza
desde el auto sin cruzarla. Así el piso, la lona de otro color y las líneas de otros carriles
que quedan detrás no se confunden con una línea. Sirve con la línea en cualquier ángulo.
Además, el lado de la zona del auto dice si el ancla es la línea izquierda o la derecha:
cuando queda una sola línea y es el ancla, ese lado manda sobre la continuidad. Y una línea
previa que toca el ancla en algún tramo pero no sigue su forma se descarta, para no arrastrar
una forma vieja con la búsqueda cerca de la previa.
Contra: si la línea más cercana es la del otro lado del carril, tapa la que falta.

### `--sin-bordes F`: borrar bordes de lona, dejar líneas pintadas

El umbral adaptativo también marca blanco el borde entre dos pisos (la franja oscura y la lona
gris, la lona y el piso del salón). Una línea pintada es más clara que el piso a los dos lados;
un borde tiene de un lado algo tan claro como él. Para cada mancha de la máscara se mira un
anillo de 2 a 4 px alrededor y la fracción con brillo por encima de la mitad del contraste:
líneas 0,00-0,11, bordes 0,38-0,58 en YFufC0GZ20Y. Se borra la mancha si supera F (0,25).

### `--cerca-manda`: si no son pareja, queda la de cerca

Cuando las dos líneas no están a un ancho de carril, el paquete se queda con la de menor
residuo. Una curva cerrada cerca del auto ajusta peor que un trazo recto lejano, y la lejana
llega a la fila de medición extrapolada: el rumbo salía con el signo al revés (cuadros
1360-1376 de YFufC0GZ20Y). Con este flag queda la que tiene más píxeles en el tercio de abajo
de la vista cenital, donde se mide.

### `--componentes`: manchas anchas por fila

Una mancha más ancha que el límite (caja, línea de pare) se borra solo en las filas donde es
ancha, y lo que queda se conserva si mide al menos 8 cm de alto. Antes se medía el ancho como
área / alto y una curva cerrada que se pone horizontal se borraba entera (cuadro 820).

### `--un-trazo` (experimental, no recomendado)

Ajusta cada línea con su mancha más grande y las que siguen su forma. Con bordes de lona en la
máscara elegía a veces el borde; `--sin-bordes` resuelve el problema de raíz.

### `--velocidad 0` en videos sin dato de giro

El Kalman predice con la velocidad y el giro del auto. Sin el giro supone que va recto: en una
curva cerrada el rumbo previsto se aleja del medido y el filtro rechaza las mediciones.
