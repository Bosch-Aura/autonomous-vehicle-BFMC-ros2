"""Corre bfmc_lane_detection sobre un video y guarda cada cuadro como lo muestra el dashboard.

Importa los mismos módulos que usa el nodo (detectores, LaneTracker, LaneKalman, lane_debug)
con su params.yaml: un cambio en esos archivos se ve acá igual que en el auto. No necesita ROS.

Los cuadros se procesan en orden con la misma memoria que el nodo: el tracker busca cerca de
las líneas del cuadro anterior y el Kalman filtra la secuencia, con el tiempo del video.
Por cada cuadro guarda `cuadro_NNNNNN.png`: a la izquierda la cámara con lo detectado
(= /perception/lane_debug/overlay), a la derecha la vista desde arriba (= .../birdview).
Además escribe `carril.csv` con el LaneState de cada cuadro.

    python probar_imagen.py ruta.mp4
    python probar_imagen.py ruta.mp4 --salida cuadros --velocidad 0.3 --cada 2
"""
import argparse
import csv
import dataclasses
import math
import os
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
PAQUETE = REPO / 'ros2_ws' / 'src' / 'bfmc_lane_detection'
PARAMS_DEL_PAQUETE = PAQUETE / 'config' / 'params.yaml'
sys.path.insert(0, str(PAQUETE))

from bfmc_lane_detection import detectores  # noqa: E402
from bfmc_lane_detection.ground_calibration import lane_config_desde_parametros  # noqa: E402
from bfmc_lane_detection.lane_debug import dibujar_camara, dibujar_cenital  # noqa: E402
from bfmc_lane_detection.lane_kalman import LaneKalman  # noqa: E402
from bfmc_lane_detection.lane_tracker import LaneTracker, NOMBRES_DE_MODO  # noqa: E402


def leer_parametros(args) -> dict:
    # Base: el params.yaml del paquete. Encima, en orden: lo guardado con el visor y cada
    # --params (solo los valores que cambian, por ejemplo la geometría de otra cámara).
    # La sección `probar_imagen` de un --params es solo de este script (por ejemplo, el
    # polígono del capó): el nodo no la conoce.
    valores, extras = {}, {}
    for ruta in [PARAMS_DEL_PAQUETE, args.guardados] + args.params:
        if ruta:
            with open(os.path.expanduser(ruta), encoding='utf-8') as archivo:
                contenido = yaml.safe_load(archivo)
            valores.update(contenido.get('lane_detection', {}).get('ros__parameters', {}))
            extras.update(contenido.get('probar_imagen') or {})
    if args.detector:
        valores['detector'] = args.detector
    if args.sin_kalman:
        valores['kalman_enabled'] = False
    return valores, extras


def sin_dibujos(bgr):
    """Rellena lo dibujado encima del video en colores saturados (cajas, trapecios, texto).

    Para grabaciones de pantalla que traen el detector de otro equipo dibujado: en el umbral
    de luminancia un rojo sobre la lona sale "blanco". El blanco y el gris tienen saturación
    baja y no se tocan; lo saturado se rellena con lo de alrededor (inpaint), así una línea
    blanca que cruza el dibujo no queda cortada.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    marca = ((hsv[:, :, 1] > 110) & (hsv[:, :, 2] > 70)).astype(np.uint8) * 255
    if not marca.any():
        return bgr
    marca = cv2.dilate(marca, np.ones((3, 3), np.uint8))
    return cv2.inpaint(bgr, marca, 3, cv2.INPAINT_TELEA)


def mascara_capo(poligono, ancho: int, alto: int):
    """Máscara (255 = visible) que tapa el capó: un polígono fijo en fracciones de la imagen.

    El capó y lo que está montado sobre él aparecen siempre en el mismo lugar del cuadro y
    tienen partes blancas que el detector confunde con líneas.
    """
    if not poligono:
        return None
    mascara = np.full((alto, ancho), 255, dtype=np.uint8)
    puntos = np.round(np.array(poligono, dtype=np.float64) * [ancho, alto]).astype(np.int32)
    cv2.fillPoly(mascara, [puntos], 0)
    return mascara


def armar_tracker(v: dict) -> LaneTracker:
    """El tracker y el filtro como los arma lane_detection_node (_configurar_filtro)."""
    tracker = LaneTracker(v['lost_timeout_s'])
    tracker.memoria_lado_s = v['side_memory_s']
    filtro = None
    if v['kalman_enabled']:
        x_ref_m = (v['kalman_camera_to_rear_axle_m'] + v['calib_forward_near_m']
                   + v['reference_row_fraction']
                   * (v['calib_forward_far_m'] - v['calib_forward_near_m']))
        filtro = LaneKalman(v['kalman_q'], v['kalman_r_two_lines'], v['kalman_r_one_line'],
                            v['kalman_gate_chi2'], wheelbase_m=v['kalman_wheelbase_m'],
                            x_ref_m=x_ref_m)
    tracker.usar_kalman(filtro, v['kalman_max_std_m'])
    return tracker


def _sin_bordes(bgr, mascara, umbral):
    """Borra de la máscara las manchas que son bordes y no líneas pintadas.

    Una línea pintada es más clara que el piso a los dos lados. Un borde entre dos pisos (la
    franja oscura y la lona gris, la lona y el piso del salón) también sale blanco con el
    umbral adaptativo, pero de un lado tiene algo tan claro como él. Para cada mancha se mira
    un anillo de 2 a 4 px alrededor: la fracción de ese anillo con brillo por encima de la
    mitad del contraste. Líneas: 0,00-0,11; bordes: 0,38-0,58 (YFufC0GZ20Y). Se borra la
    mancha si la fracción supera `umbral`.
    """
    brillo = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[:, :, 0].astype(np.float32)
    cantidad, etiquetas, datos, _ = cv2.connectedComponentsWithStats(mascara, connectivity=8)
    salida = mascara.copy()
    grande, chico = np.ones((9, 9), np.uint8), np.ones((3, 3), np.uint8)
    libre = mascara == 0
    for k in range(1, cantidad):
        x, y, w, h, area = datos[k]
        if area < 30:
            continue
        x0, y0 = max(0, x - 5), max(0, y - 5)
        x1, y1 = min(mascara.shape[1], x + w + 5), min(mascara.shape[0], y + h + 5)
        mancha = (etiquetas[y0:y1, x0:x1] == k).astype(np.uint8)
        anillo = ((cv2.dilate(mancha, grande) > 0) & ~(cv2.dilate(mancha, chico) > 0)
                  & libre[y0:y1, x0:x1] & (bgr[y0:y1, x0:x1].max(axis=2) > 0))
        alrededor = brillo[y0:y1, x0:x1][anillo]
        if alrededor.size < 10:
            continue
        propio = float(np.median(brillo[y0:y1, x0:x1][mancha > 0]))
        contraste = propio - float(np.percentile(alrededor, 25))
        if np.mean(alrededor > propio - 0.5 * contraste) > umbral:
            salida[etiquetas == k] = 0
    return salida


def con_filtros(detector, ancho_max_m: float, margen_tapar_m: float,
                guiado: bool = False, parte_recta: float = 0.0,
                componentes_m: float = 0.0, paralelas: bool = False, pares: bool = False,
                ancla: bool = False, un_trazo: bool = False, tramo_corto: float = 0.35,
                sin_bordes: float = 0.0, cerca_manda: bool = False):
    """Devuelve el detector con dos filtros extra en la vista cenital, sin tocar el paquete.

    Hereda de la clase del detector elegido y reemplaza `_vista_cenital`, que devuelve la
    máscara de blancos ya vista desde arriba (ahí el ancho en píxeles es igual en toda la
    imagen y las líneas previas están en las mismas coordenadas):

    - Filtro por ancho (top-hat): borra las manchas blancas más anchas que `ancho_max_m` en
      cada fila (cajas, barandas, el capó). Una línea pintada mide ~2 cm.
    - Tapar afuera: con una línea válida reciente (las del tracker, `previas`), pone en negro
      lo que esté más allá de ella hacia afuera del carril, a más de `margen_tapar_m`. Sin
      línea reciente no tapa nada, para no quedar enganchado a un error.
    - Guiado (con `guiado`): si solo una línea es válida, la otra debería estar a
      `lane_width_m`; se tapa lo que quede más allá de esa posición más el margen.
    - Componentes (con `componentes_m`): separa la máscara en manchas conectadas y borra
      entera cada una cuyo ancho medio (área / alto) supere `componentes_m`. A diferencia del
      top-hat, se va la mancha completa con sus bordes (las caras de las cajas).
    - Paralelas (con `paralelas`): con las dos líneas encontradas, las vuelve a ajustar
      juntas con la misma forma (a, b) y distinta posición (c). Cada una aporta los píxeles
      cerca de su ajuste: la continua, con muchos más, le presta la forma a la discontinua,
      que con un solo trazo extrapolaba la punta cercana hacia afuera.
    - Pares (con `pares`): para arrancar las ventanas, en vez de los dos picos más fuertes
      del histograma, elige entre los picos el par separado por un ancho de carril cuyo
      centro quede más cerca del auto (o, si ya hay una línea, el pico a un ancho de carril
      de ella). Con un trapecio ancho, los picos más fuertes son las líneas continuas (la
      del carril y la exterior) y la discontinua pierde.
    - Ancla (con `ancla`): toma como ancla la mancha más cercana al auto (la que llega más
      abajo en la vista, con al menos min_pixels), la prolonga recta por sus dos puntas hasta
      los bordes y pinta de negro todo lo que no se alcanza desde el auto sin cruzarla: lo que
      está más allá de esa línea (piso, lona de otro color, otras líneas). Funciona con la
      línea en cualquier ángulo, también casi horizontal en una curva cerrada.
    - Borde recto (con `parte_recta`): el borde de lo tapado es la parte cercana de la línea
      prolongada recta hasta el fondo, en vez de la curva entera.
    """
    base = type(detector)

    class DetectorFiltrado(base):
        previas = (None, None)
        margen_m = margen_tapar_m  # la segunda pasada de --tapar-lineas usa el suyo

        def _buscar_lineas(self, cenital, trazas=None, previas=(None, None)):
            self._cenital = cenital
            if un_trazo:
                self._etiquetas = cv2.connectedComponents(cenital, connectivity=8)[1]
            if ancla and getattr(self, 'lado_ancla', None) is not None:
                # Una línea previa que toca el ancla de este cuadro en algún tramo pero no
                # sigue su forma es vieja: la búsqueda cerca de ella agarraría parte del
                # ancla con la forma equivocada. Se busca ese lado de cero.
                curva = self.curva_ancla
                margen = self.config.window_margin_px
                nuevas = []
                for previa in previas:
                    if previa is not None:
                        d = np.abs(np.polyval(previa, curva[:, 1]) - curva[:, 0])
                        if d.min() < margen and np.median(d) > 0.5 * margen:
                            previa = None
                    nuevas.append(previa)
                previas = tuple(nuevas)
            (izq, m_izq), (der, m_der) = super()._buscar_lineas(cenital, trazas, previas)
            if paralelas and izq is not None and der is not None:
                izq, der = self._ajuste_paralelo(cenital, izq, der)
            return (izq, m_izq), (der, m_der)

        def _solo_un_trazo(self, ys, xs):
            """Los píxeles del trazo principal y de los que siguen su forma.

            Una ventana puede juntar la línea con otro trazo cercano (el borde de la lona, una
            línea de otro carril): una parábola por los dos se dobla y la curvatura sale al
            revés (cuadros 1404-1424 de YFufC0GZ20Y). Se queda la mancha con más píxeles y
            las que caen sobre su ajuste (pedazos de una línea cortada o discontinua).
            """
            etiquetas = getattr(self, '_etiquetas', None)
            if etiquetas is None or ys.size == 0:
                return ys, xs
            cuales = etiquetas[ys, xs]
            ids, cuentas = np.unique(cuales[cuales > 0], return_counts=True)
            if ids.size < 2:
                return ys, xs
            principal = ids[np.argmax(cuentas)]
            en = cuales == principal
            alto_trazo = ys[en].max() - ys[en].min()
            grado = 2 if alto_trazo > 30 else 1
            if np.unique(ys[en]).size <= grado:
                return ys, xs
            forma = np.polyfit(ys[en], xs[en], grado)
            tolerancia = 0.5 * self.config.window_margin_px
            quedan = en.copy()
            for i in ids:
                if i == principal:
                    continue
                suyos = cuales == i
                if np.median(np.abs(np.polyval(forma, ys[suyos]) - xs[suyos])) < tolerancia:
                    quedan |= suyos
            return ys[quedan], xs[quedan]

        def _ajustar_pixeles(self, ys, xs, alto):
            if not un_trazo:
                return super()._ajustar_pixeles(ys, xs, alto)
            ys, xs = self._solo_un_trazo(np.asarray(ys), np.asarray(xs))
            linea = super()._ajustar_pixeles(ys, xs, alto)
            if linea is not None and ys.max() - ys.min() < tramo_corto * alto:
                # Un tramo corto no alcanza para medir la curvatura: la parábola dobla para
                # cualquier lado con el ruido. Se lo toma recto.
                b, c = np.polyfit(ys, xs, 1)
                coef = np.array([0.0, b, c])
                residuo = float(np.mean(np.abs(np.polyval(coef, ys) - xs)))
                linea = linea._replace(coef=coef, residuo_px=residuo)
            return linea

        def _ajustar(self, cenital, base, cfg, ventanas=None):
            linea = super()._ajustar(cenital, base, cfg, ventanas)
            if not un_trazo or linea is None:
                return linea
            # Los píxeles que juntaron las ventanas: los de cerca del ajuste.
            ys, xs = np.nonzero(cenital)
            cerca = np.abs(xs - np.polyval(linea.coef, ys)) <= cfg.window_margin_px
            nueva = self._ajustar_pixeles(ys[cerca], xs[cerca], cenital.shape[0])
            return linea if nueva is None else nueva

        def _validar(self, izquierda, derecha):
            izq_ok, der_ok, fallos, descartada = super()._validar(izquierda, derecha)
            cenital = getattr(self, '_cenital', None) if cerca_manda else None
            if descartada and cenital is not None and izquierda is not None \
                    and derecha is not None and self._fallo_de_linea(izquierda) is None \
                    and self._fallo_de_linea(derecha) is None:
                # No están a un ancho de carril: queda la que tiene más píxeles cerca del auto
                # (tercio de abajo), donde se mide. La que solo se ve lejos llega a la fila de
                # medición extrapolada (cuadros 1360-1376 de YFufC0GZ20Y: el rumbo salía con
                # el signo al revés). El residuo castigaba a la curva cerrada cercana.
                alto = cenital.shape[0]
                ys, xs = np.nonzero(cenital[int(alto * 2 / 3):])
                ys = ys + int(alto * 2 / 3)
                margen = self.config.window_margin_px
                cerca = [int((np.abs(xs - np.polyval(l.coef, ys)) < margen).sum())
                         for l in (izquierda, derecha)]
                if cerca[0] > cerca[1]:
                    izq_ok, der_ok, descartada = izquierda, None, 'right'
                elif cerca[1] > cerca[0]:
                    izq_ok, der_ok, descartada = None, derecha, 'left'
            return izq_ok, der_ok, fallos, descartada

        def _lado_por_continuidad(self, izquierda, derecha, centro_previo_m):
            lado = getattr(self, 'lado_ancla', None) if ancla else None
            if lado is not None and (izquierda is None) != (derecha is None):
                linea = izquierda if izquierda is not None else derecha
                deseado, px, py = lado
                # Solo si la línea que quedó es el ancla.
                if abs(np.polyval(linea.coef, py) - px) < self.config.window_margin_px:
                    return ('izq' if izquierda is not None else 'der') != deseado
            return super()._lado_por_continuidad(izquierda, derecha, centro_previo_m)

        def _tapar_detras_del_ancla(self, cenital):
            self.lado_ancla = None
            cfg = self.config
            alto, ancho = cenital.shape
            # Las manchas se agrupan engrosadas: una línea cortada en pedazos (por el capó
            # tapado o por un hueco) queda como una sola, y el ancla es la línea entera.
            union = cv2.dilate(cenital, np.ones((25, 25), np.uint8))
            cantidad, etiquetas, datos, _ = cv2.connectedComponentsWithStats(union, 8)
            etiquetas[cenital == 0] = 0
            if cantidad < 2:
                return cenital
            datos = datos.copy()
            for i in range(1, cantidad):
                ys_i, xs_i = np.nonzero(etiquetas == i)
                datos[i, cv2.CC_STAT_AREA] = ys_i.size
                if ys_i.size:
                    datos[i, cv2.CC_STAT_TOP] = ys_i.min()
                    datos[i, cv2.CC_STAT_HEIGHT] = ys_i.max() - ys_i.min() + 1
            grandes = [i for i in range(1, cantidad)
                       if datos[i, cv2.CC_STAT_AREA] >= cfg.min_pixels]
            if not grandes:
                return cenital
            # La más cercana al auto: la que llega más abajo en la vista.
            elegida = max(grandes, key=lambda i: datos[i, cv2.CC_STAT_TOP]
                          + datos[i, cv2.CC_STAT_HEIGHT])
            ys, xs = np.nonzero(etiquetas == elegida)
            puntos = np.column_stack([xs, ys]).astype(np.float64)
            centro = puntos.mean(axis=0)
            _, _, ejes = np.linalg.svd(puntos - centro, full_matrices=False)
            t = (puntos - centro) @ ejes[0]
            grado = 2 if np.unique(np.round(t)).size > 10 else 1
            fx, fy = np.polyfit(t, xs, grado), np.polyfit(t, ys, grado)
            tt = np.linspace(t.min(), t.max(), 60)
            curva = np.column_stack([np.polyval(fx, tt), np.polyval(fy, tt)])
            largo = 2.0 * (alto + ancho)
            puntas = []
            for extremo, signo in ((t.min(), -1.0), (t.max(), 1.0)):
                dx = np.polyval(np.polyder(fx), extremo)
                dy = np.polyval(np.polyder(fy), extremo)
                norma = math.hypot(dx, dy) or 1.0
                base = np.array([np.polyval(fx, extremo), np.polyval(fy, extremo)])
                puntas.append(base + signo * largo * np.array([dx, dy]) / norma)
            linea = np.vstack([puntas[0], curva, puntas[1]]).astype(np.int32)
            self.ultima_ancla = linea
            self.curva_ancla = curva
            barrera = np.zeros((alto + 2, ancho + 2), np.uint8)
            cv2.polylines(barrera[1:-1, 1:-1], [linea], False, 1, 3)
            semilla = (ancho // 2, alto - 1)
            if barrera[semilla[1] + 1, semilla[0] + 1]:
                return cenital
            alcanzado = np.zeros((alto, ancho), np.uint8)
            cv2.floodFill(alcanzado, barrera.copy(), semilla, 1)   # floodFill escribe la máscara
            # Lado del ancla: si la zona del auto queda a su derecha, es la línea izquierda.
            fondo = int(np.argmax(curva[:, 1]))
            px, py = curva[fondo]
            tx, ty = curva[min(fondo + 1, len(curva) - 1)] - curva[max(fondo - 1, 0)]
            norma = math.hypot(tx, ty) or 1.0
            nx, ny = -ty / norma, tx / norma       # normal a la línea
            if nx < 0:
                nx, ny = -nx, -ny                   # que apunte hacia la derecha
            def alcanza(signo):
                for d in range(6, 40, 3):
                    qx, qy = int(px + signo * d * nx), int(py + signo * d * ny)
                    if 0 <= qx < ancho and 0 <= qy < alto and not barrera[qy + 1, qx + 1]:
                        return bool(alcanzado[qy, qx])
                return False
            derecha_libre, izquierda_libre = alcanza(1.0), alcanza(-1.0)
            self.lado_ancla = None
            if derecha_libre != izquierda_libre:
                self.lado_ancla = ('izq' if derecha_libre else 'der', float(px), float(py))
            # Se conserva la línea ancla y un margen alrededor (su ancho y algo más).
            cerca = cv2.dilate(barrera[1:-1, 1:-1], np.ones((9, 9), np.uint8)) > 0
            cenital = cenital.copy()
            cenital[(alcanzado == 0) & ~cerca & (etiquetas != elegida)] = 0
            return cenital

        def _arranques(self, cenital, faltan, ya_encontradas):
            if not pares:
                return super()._arranques(cenital, faltan, ya_encontradas)
            cfg = self.config
            alto, ancho = cenital.shape
            # Toda la altura: con el trapecio estirado por debajo de la imagen, la mitad de
            # abajo de la vista cae fuera del cuadro o sobre el capó y casi no tiene líneas.
            por_columna = (cenital > 0).sum(axis=0).astype(np.float64)
            histograma = np.convolve(por_columna, np.ones(2 * cfg.window_margin_px + 1),
                                     mode='same')
            columnas = np.arange(ancho)
            # Candidatos: picos con al menos min_pixels, separados por más de una ventana.
            picos, h = [], histograma.copy()
            while len(picos) < 8 and h.max() >= cfg.min_pixels:
                x = int(np.argmax(h))
                cerca = np.abs(columnas - x) <= cfg.window_margin_px
                if por_columna[cerca].sum() > 0:
                    x = int(round(float((columnas[cerca] * por_columna[cerca]).sum()
                                        / por_columna[cerca].sum())))
                picos.append(x)
                h[np.abs(columnas - x) <= 2 * cfg.window_margin_px] = 0
            carril = self._ancho_carril_px
            tolerancia = cfg.lane_width_tolerance_m / (cfg.view_width_m / cfg.warp_width)
            if len(faltan) == 2 and not ya_encontradas:
                validos = [(abs((p + q) / 2.0 - ancho / 2.0), p, q)
                           for p in picos for q in picos
                           if p < q and abs(q - p - carril) <= tolerancia]
                if validos:
                    _, p, q = min(validos)
                    return {'izq': p, 'der': q}
            elif len(faltan) == 1 and len(ya_encontradas) == 1:
                (lado, x), = ya_encontradas.items()
                esperado = x + carril if lado == 'izq' else x - carril
                validos = [(abs(p - esperado), p) for p in picos
                           if abs(p - esperado) <= tolerancia]
                if validos:
                    return {faltan[0]: min(validos)[1]}
            return super()._arranques(cenital, faltan, ya_encontradas)

        def _ajuste_paralelo(self, cenital, izq, der):
            cfg = self.config
            margen = cfg.window_margin_px
            ys, xs = np.nonzero(cenital)
            grupos = []
            for linea in (izq, der):
                cerca = np.abs(xs - np.polyval(linea.coef, ys)) < margen
                y_g, x_g = ys[cerca], xs[cerca]
                if un_trazo:
                    y_g, x_g = self._solo_un_trazo(y_g, x_g)
                grupos.append((y_g.astype(np.float64), x_g.astype(np.float64)))
            if any(g[0].size < cfg.min_pixels for g in grupos):
                return izq, der
            # x = a y² + b y + c_izq (o c_der): mínimos cuadrados con las dos a la vez.
            filas, valores = [], []
            for i, (y, x) in enumerate(grupos):
                filas.append(np.column_stack([y * y, y, np.full_like(y, i == 0),
                                              np.full_like(y, i == 1)]))
                valores.append(x)
            a, b, c_izq, c_der = np.linalg.lstsq(np.vstack(filas), np.concatenate(valores),
                                                 rcond=None)[0]
            nuevas = []
            for linea, (y, x), c in zip((izq, der), grupos, (c_izq, c_der)):
                coef = np.array([a, b, c])
                residuo = float(np.mean(np.abs(np.polyval(coef, y) - x)))
                nuevas.append(linea._replace(coef=coef, residuo_px=residuo))
            return tuple(nuevas)

        def _borde(self, coef, filas):
            """Columna de la línea en cada fila, para tapar a partir de ella.

            Con `parte_recta` > 0, solo se usa esa fracción cercana de la línea (la de abajo
            de la vista, la más confiable) y se la prolonga recta hasta el fondo: si la línea
            se curva lejos hacia una caja, lo tapado no la sigue.
            """
            if parte_recta <= 0.0:
                return np.polyval(coef, filas)[:, None]
            alto = len(filas)
            cerca = np.linspace(alto * (1.0 - parte_recta), alto - 1, 20)
            recta = np.polyfit(cerca, np.polyval(coef, cerca), 1)
            return np.polyval(recta, filas)[:, None]

        def _mascara_blanca(self, bgr):
            mascara = super()._mascara_blanca(bgr)
            if sin_bordes <= 0.0:
                return mascara
            return _sin_bordes(bgr, mascara, sin_bordes)

        def _vista_cenital(self, mascara, ancho, alto):
            cenital = super()._vista_cenital(mascara, ancho, alto)
            cfg = self.config
            m_por_px = cfg.view_width_m / cfg.warp_width
            if ancho_max_m > 0.0:
                # Apertura horizontal: deja solo los tramos de al menos `nucleo` px de ancho;
                # restarla deja lo angosto (top-hat binario).
                nucleo = max(3, int(round(ancho_max_m / m_por_px)) | 1)
                anchos = cv2.morphologyEx(cenital, cv2.MORPH_OPEN,
                                          np.ones((1, nucleo), dtype=np.uint8))
                cenital = cv2.subtract(cenital, anchos)
            if componentes_m > 0.0:
                cantidad, etiquetas, datos, _ = cv2.connectedComponentsWithStats(cenital, 8)
                alto = np.maximum(datos[:, cv2.CC_STAT_HEIGHT], 1)
                ancho_medio = datos[:, cv2.CC_STAT_AREA] / alto * m_por_px
                borrar = ancho_medio > componentes_m
                borrar[0] = False  # el fondo
                limite_px = componentes_m / m_por_px
                for k in np.nonzero(borrar)[0]:
                    # De una mancha ancha se borran solo las filas donde es ancha: una caja o
                    # una línea de pare se van enteras, pero de una curva cerrada que se pone
                    # horizontal (cuadro 820 de YFufC0GZ20Y) queda el tramo empinado, el que
                    # el modelo x(y) puede seguir. Lo que queda se conserva si tiene alto.
                    ys, xs = np.nonzero(etiquetas == k)
                    por_fila = np.bincount(ys - ys.min())
                    angosta = por_fila[ys - ys.min()] <= limite_px
                    cenital[ys[~angosta], xs[~angosta]] = 0
                    if angosta.any() and np.ptp(ys[angosta]) * cfg.view_length_m \
                            / cfg.warp_height < 0.08:
                        cenital[ys[angosta], xs[angosta]] = 0
            if ancla:
                cenital = self._tapar_detras_del_ancla(cenital)
            if self.margen_m > 0.0:
                margen = self.margen_m / m_por_px
                filas = np.arange(cfg.warp_height, dtype=np.float64)
                columnas = np.arange(cfg.warp_width)[None, :]
                izquierda, derecha = self.previas
                if izquierda is not None:
                    x = self._borde(izquierda, filas)
                    cenital[columnas < x - margen] = 0
                if derecha is not None:
                    x = self._borde(derecha, filas)
                    cenital[columnas > x + margen] = 0
                if guiado:
                    # Con una sola línea previa, la otra debería estar a un ancho de carril:
                    # se tapa lo que quede más afuera de esa posición (paredes, cajas).
                    carril = cfg.lane_width_m / m_por_px
                    if izquierda is not None and derecha is None:
                        x = self._borde(izquierda, filas) + carril
                        cenital[columnas > x + margen] = 0
                    if derecha is not None and izquierda is None:
                        x = self._borde(derecha, filas) - carril
                        cenital[columnas < x - margen] = 0
            return cenital

    return DetectorFiltrado(detector.config)


def lineas_vistas(analisis, todas: bool):
    """Los polinomios (izquierdo, derecho) de las líneas vistas en el cuadro, o None.

    Con `todas`, cualquier línea encontrada; si no, solo las que pasaron sus chequeos o
    fallaron únicamente el de ancho de carril (ese chequeo descarta una de las dos aunque
    esté bien puesta, como en el cuadro 167).
    """
    r = analisis.resultado
    solo_ancho = (r.failed_checks or '') == 'ancho de carril'
    salida = []
    for linea, valida in ((analisis.izquierda, r.left_valid), (analisis.derecha, r.right_valid)):
        usar = linea is not None and (todas or valida or solo_ancho)
        salida.append(np.asarray(linea.coef) if usar else None)
    return tuple(salida)


def solo_validas(analisis):
    """El análisis sin las líneas que no pasaron los chequeos, para dibujarlo.

    El dibujo del paquete pinta toda línea encontrada con el color de su lado, también la
    que se descartó: cuando las dos búsquedas caen sobre la misma línea y el chequeo de
    ancho descarta una, la azul descartada tapa a la verde válida y parece que se tomó la
    línea como derecha (cuadro 1250 de YFufC0GZ20Y).
    """
    r = analisis.resultado

    def usada(linea, valida, ajuste):
        # La que se usó para medir: con --paralelas puede ser el ajuste propio y no el
        # compartido que guarda el análisis.
        if not valida or linea is None:
            return None
        return linea._replace(coef=np.asarray(ajuste)) if ajuste else linea

    return dataclasses.replace(
        analisis,
        izquierda=usada(analisis.izquierda, r.left_valid, r.left_fit),
        derecha=usada(analisis.derecha, r.right_valid, r.right_fit))


def dibujar_cenital_con_descartadas(detector, analisis, modo, filtrado):
    """La vista cenital con las líneas válidas en su color y las descartadas en gris."""
    imagen = dibujar_cenital(detector, solo_validas(analisis), modo, filtrado)
    r = analisis.resultado
    alto = imagen.shape[0]
    ys = np.arange(alto, dtype=np.float64)
    for linea, valida in ((analisis.izquierda, r.left_valid),
                          (analisis.derecha, r.right_valid)):
        if linea is not None and not valida:
            xs = np.clip(np.polyval(linea.coef, ys), -10000, 10000)
            puntos = np.stack([xs, ys], axis=1).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(imagen, [puntos], False, (110, 110, 110), 1, cv2.LINE_AA)
    return imagen


def lado_a_lado(camara, cenital):
    alto = camara.shape[0]
    cenital = cv2.resize(cenital, (int(cenital.shape[1] * alto / cenital.shape[0]), alto))
    return np.hstack([camara, cenital])


def numero(valor):
    return '' if math.isnan(valor) else '%.4f' % valor


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('video')
    parser.add_argument('--salida', default='cuadros', help='carpeta de salida')
    parser.add_argument('--velocidad', type=float, default=0.0,
                        help='[m/s] velocidad del auto para la predicción del Kalman (en el '
                             'auto es la comandada en /cmd/drive)')
    parser.add_argument('--giro', type=float, default=0.0,
                        help='[rad] ángulo de dirección para la predicción del Kalman')
    parser.add_argument('--cada', type=int, default=1, help='procesar uno de cada N cuadros')
    parser.add_argument('--desde', type=float, default=0.0, help='[s] empezar en este segundo')
    parser.add_argument('--hasta', type=float, default=math.inf, help='[s] terminar acá')
    parser.add_argument('--sin-kalman', action='store_true',
                        help='apagar el filtro aunque el yaml lo tenga activo')
    parser.add_argument('--detector', help='hsv_ventanas o l_adaptativo (default: el del yaml)')
    parser.add_argument('--params', action='append', default=[], type=Path,
                        help='yaml con valores que pisan a los del params.yaml del paquete '
                             '(se puede repetir); ver videos/')
    parser.add_argument('--guardados', type=Path,
                        help='yaml guardado con Guardar desde el visor (le gana al params.yaml)')
    parser.add_argument('--filtro-ancho', type=float, default=0.0, metavar='M',
                        help='[m] borrar manchas blancas más anchas que esto en la vista '
                             'cenital (cajas, barandas); 0 = apagado, como el nodo. Ej.: 0.06')
    parser.add_argument('--tapar-lineas', type=float, default=0.0, metavar='M',
                        help='[m] dos pasadas: con las líneas vistas en el mismo cuadro, tapar '
                             'lo que quede más allá de ellas (a más de M) y detectar de nuevo')
    parser.add_argument('--tapar-todas', action='store_true',
                        help='con --tapar-lineas: usar cualquier línea encontrada, aunque haya '
                             'fallado sus chequeos')
    parser.add_argument('--componentes', type=float, default=0.0, metavar='M',
                        help='[m] borrar entera cada mancha de la vista cenital con ancho medio '
                             '(área / alto) mayor a M: caras de cajas con sus bordes. Ej.: 0.03')
    parser.add_argument('--paralelas', action='store_true',
                        help='con las dos líneas, ajustarlas juntas con la misma forma '
                             '(solo cambia la posición): la continua guía a la discontinua')
    parser.add_argument('--pares', action='store_true',
                        help='arrancar las ventanas en el par de picos separado por un ancho de '
                             'carril más cercano al auto, no en los dos más fuertes')
    parser.add_argument('--sin-bordes', type=float, default=0.0, metavar='F',
                        help='borrar de la máscara las manchas con lado claro (bordes de lona, '
                             'no líneas pintadas) si la fracción supera F (0,25)')
    parser.add_argument('--cerca-manda', action='store_true',
                        help='si las dos líneas no están a un ancho de carril, quedarse con la '
                             'que tiene más píxeles cerca del auto (no la de menor residuo)')
    parser.add_argument('--un-trazo', action='store_true',
                        help='ajustar cada línea con su trazo principal y los que siguen su '
                             'forma, no con todo lo que juntan las ventanas')
    parser.add_argument('--ancla', action='store_true',
                        help='tapar de negro lo que está más allá de la línea más cercana al '
                             'auto (prolongada por sus puntas), antes de buscar las líneas')
    parser.add_argument('--tapar-recto', type=float, default=0.0, metavar='F',
                        help='borde de lo tapado: la fracción F cercana de la línea, prolongada '
                             'recta hasta el fondo (0 = la curva entera). Ej.: 0.5')
    parser.add_argument('--guiado', action='store_true',
                        help='con --tapar: con una sola línea válida, tapar también más allá '
                             'de donde debería estar la otra (a lane_width_m)')
    parser.add_argument('--tapar', type=float, default=0.0, metavar='M',
                        help='[m] tapar de negro más allá de la línea válida previa, con este '
                             'margen hacia afuera; 0 = apagado, como el nodo. Ej.: 0.10')
    args = parser.parse_args()

    valores, extras = leer_parametros(args)
    detector = detectores.crear(lane_config_desde_parametros(valores))
    if (args.filtro_ancho > 0.0 or args.tapar > 0.0 or args.tapar_lineas > 0.0
            or args.componentes > 0.0 or args.paralelas or args.pares or args.ancla or args.un_trazo or args.sin_bordes > 0.0 or args.cerca_manda):
        detector = con_filtros(detector, args.filtro_ancho, args.tapar, args.guiado,
                               args.tapar_recto, args.componentes, args.paralelas, args.pares,
                               args.ancla, args.un_trazo, sin_bordes=args.sin_bordes,
                               cerca_manda=args.cerca_manda)
    tracker = armar_tracker(valores)
    filtrado = valores['kalman_enabled']
    # La geometría (trapecio, escala) está calibrada para esta resolución de la cámara.
    ancho, alto = (int(x) for x in valores['camera_intrinsics'][4:6])
    capo = mascara_capo(extras.get('capo'), ancho, alto)
    # Recorte [x0, y0, x1, y1] en fracciones del cuadro: para videos que son grabaciones de
    # pantalla con la cámara en un panel. Se aplica antes de llevar a la resolución.
    recorte = extras.get('recorte')
    quitar_dibujos = bool(extras.get('quitar_dibujos', False))

    video = cv2.VideoCapture(str(args.video))
    if not video.isOpened():
        sys.exit('no se pudo abrir %s' % args.video)
    fps = video.get(cv2.CAP_PROP_FPS) or 30.0
    total = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    if args.desde > 0:
        video.set(cv2.CAP_PROP_POS_MSEC, args.desde * 1000.0)

    salida = Path(args.salida)
    salida.mkdir(parents=True, exist_ok=True)
    print('%s: %d cuadros a %.1f fps -> %s/  (detector %s, kalman %s, %.2f m/s)' % (
        args.video, total, fps, salida, valores['detector'], 'sí' if filtrado else 'no',
        args.velocidad))

    cuenta = {nombre: 0 for nombre in NOMBRES_DE_MODO.values()}
    with open(salida / 'carril.csv', 'w', newline='', encoding='utf-8') as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(['cuadro', 't_s', 'modo', 'detected', 'left_valid', 'right_valid',
                        'lateral_error_m', 'heading_error_rad', 'curvature', 'confidence',
                        'intersection_detected', 'medido_lateral_m', 'fallaron',
                        'medido_rumbo_rad', 'medida_curvatura'])
        indice = int(round(args.desde * fps))
        while True:
            ok, bgr = video.read()
            if not ok:
                break
            ahora = indice / fps
            if ahora > args.hasta:
                break
            if (indice - int(round(args.desde * fps))) % args.cada:
                indice += 1
                continue
            if recorte:
                h, w = bgr.shape[:2]
                bgr = bgr[int(recorte[1] * h):int(recorte[3] * h),
                          int(recorte[0] * w):int(recorte[2] * w)]
            if bgr.shape[1] != ancho or bgr.shape[0] != alto:
                bgr = cv2.resize(bgr, (ancho, alto), interpolation=cv2.INTER_AREA)
            if quitar_dibujos:
                bgr = sin_dibujos(bgr)
            if capo is not None:
                bgr = cv2.bitwise_and(bgr, bgr, mask=capo)

            # El mismo flujo que lane_detection_node._on_image, con el tiempo del video.
            previas = tracker.previas(ahora)
            centro = tracker.centro_previo(ahora)
            detector.previas = previas  # para --tapar; el detector del paquete lo ignora
            analisis = detector.analizar(bgr, previas, centro)
            if args.tapar_lineas > 0.0:
                # Segunda pasada: con las líneas que se ven en ESTE cuadro, tapar lo que quede
                # a la izquierda de la izquierda y a la derecha de la derecha, y detectar de
                # nuevo. Solo esta pasada llega al tracker y al Kalman.
                vistas = lineas_vistas(analisis, args.tapar_todas)
                if any(v is not None for v in vistas):
                    detector.previas, margen = vistas, detector.margen_m
                    detector.margen_m = args.tapar_lineas
                    analisis = detector.analizar(bgr, previas, centro)
                    detector.margen_m = margen
            carril = tracker.update(analisis.resultado, ahora, args.velocidad, args.giro)
            modo = NOMBRES_DE_MODO[carril.mode]
            cuenta[modo] += 1

            imagen = lado_a_lado(
                dibujar_camara(detector, bgr, solo_validas(analisis), modo,
                               carril if filtrado else None),
                dibujar_cenital_con_descartadas(detector, analisis, modo,
                                                carril if filtrado else None))
            # Compresión 1: PNG sin pérdida, mucho más rápido que el default (3).
            cv2.imwrite(str(salida / ('cuadro_%06d.png' % indice)), imagen,
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])

            r = analisis.resultado
            tabla.writerow([indice, '%.3f' % ahora, modo, carril.detected, carril.left_valid,
                            carril.right_valid, numero(carril.lateral_error_m),
                            numero(carril.heading_error_rad), numero(carril.curvature),
                            '%.3f' % carril.confidence, carril.intersection_detected,
                            numero(r.lateral_error_m) if r.detected else '', r.failed_checks or '',
                            numero(r.heading_error_rad) if r.detected else '',
                            numero(r.curvature) if r.detected else ''])
            if indice % 100 == 0:
                print('  cuadro %d/%d' % (indice, total), flush=True)
            indice += 1

    video.release()
    procesados = sum(cuenta.values())
    print('listo: %d cuadros. %s' % (procesados, ', '.join(
        '%s %.0f%%' % (m, 100.0 * n / procesados) for m, n in cuenta.items() if procesados)))


if __name__ == '__main__':
    main()
