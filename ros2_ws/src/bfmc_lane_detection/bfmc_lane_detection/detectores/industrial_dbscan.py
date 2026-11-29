"""Detector `industrial_dbscan`: el pipeline de percepción del informe de Ingeniería Industrial.

Es un algoritmo de REFERENCIA de la etapa anterior (informe "Desarrollo de vehículo autónomo
en escala 1:10", sección 5.2.4.4, Qualifications de marzo de 2026), reproducido para
compararlo con los detectores propios en la misma pista y con el mismo resto del sistema.
No es el detector por defecto.

Etapas del informe y cómo se implementan acá:

1. Segmentación multi umbral (5.2.4.4, 4.3.1). El informe dice que "combina varios criterios
   de umbral y los adapta a las condiciones de la imagen", sin dar cuáles. Se combinan tres,
   todos tienen que cumplirse (intersección):
   - Global adaptativo: umbral de Otsu (4.3.1) sobre el canal L de HLS, calculado solo con
     los píxeles que forman la vista cenital, y suavizado entre cuadros con la media móvil
     exponencial T(k) = α · Tm(k) + (1 − α) · T(k − 1) (`dbscan_threshold_alpha`). Nunca
     baja de `l_min`.
   - Local adaptativo: el píxel es `l_offset` más claro que el promedio de su zona de
     `l_block_size_px` (el mismo criterio que `l_adaptativo`, con sus mismos parámetros).
   - Color: poca saturación (S de HSV <= `white_hsv_max[1]`): la marca es blanca.
2. Franjas horizontales y puntos candidatos. La vista cenital se divide en `dbscan_strips`
   franjas. En cada una se buscan las transiciones (subida y bajada) del perfil de columnas
   ocupadas; cada marca de ancho entre `dbscan_mark_min_m` y `dbscan_mark_max_m` da un
   punto candidato en el punto medio entre sus bordes. Cada franja aporta sus candidatos por
   su cuenta, sin arranque por histograma.
3. DBSCAN sobre los candidatos, en metros (radio `dbscan_eps_m`, `dbscan_min_samples`
   vecinos contándose a sí mismo, como en scikit-learn). Los puntos aislados (reflejos) son
   ruido y no entran al ajuste.
4. Reconstrucción: cada grupo se asocia a la línea izquierda o derecha y se ajusta un
   polinomio de segundo grado a sus candidatos (4.5.1). La asociación usa, si los hay, los
   polinomios del cuadro anterior ("búsqueda guiada por las estimaciones anteriores",
   4.5.4); si no, la posición de cada grupo al pie de la vista. Los grupos de una misma
   línea discontinua se juntan.

Lo que sigue (chequeos de cada línea y del ancho, una sola línea con medio carril, Kalman,
medición del desvío, del rumbo y de la curvatura) es el pipeline común de LaneDetector: así,
al comparar, la única diferencia es la detección.

Diferencias con el informe, elegidas para respetar el contrato común (ADR-0004):
- El informe segmenta la imagen ya transformada; acá, como en todos los detectores, se
  segmenta la imagen de la cámara y después se transforma la máscara. Para que el umbral de
  Otsu vea los mismos píxeles que la vista cenital, se calcula solo dentro del trapecio.
- Es el único detector con memoria: el umbral suavizado. Se reinicia cuando se rehace el
  detector (cualquier cambio de parámetros). Con `dbscan_threshold_alpha: 1` no hay memoria.
"""
from typing import Optional

from bfmc_lane_detection.lane_detection_logic import LaneDetector, Linea
import cv2
import numpy as np

# Método con el que se encontró cada línea (para la depuración).
DBSCAN = 'dbscan'
DBSCAN_PREVIA = 'dbscan+previa'

# Fracción del ancho del carril: dos grupos cuyo pie está más cerca que esto son la misma línea
# (tramos de una línea discontinua).
FRACCION_MISMA_LINEA = 0.25


def dbscan(puntos: np.ndarray, eps: float, min_muestras: int) -> np.ndarray:
    """Etiqueta de grupo de cada punto (0, 1, ...) o -1 si es ruido.

    DBSCAN (Ester et al., 1996): un punto es núcleo si tiene al menos `min_muestras` puntos
    (contándose) a distancia <= `eps`; un grupo es todo lo que se alcanza de núcleo en núcleo,
    más los puntos de borde vecinos de algún núcleo. Lo demás es ruido. Con pocos cientos de
    puntos alcanza la matriz de distancias completa.
    """
    puntos = np.asarray(puntos, dtype=np.float64).reshape(-1, 2)
    cantidad = len(puntos)
    etiquetas = np.full(cantidad, -1, dtype=np.int64)
    if cantidad == 0:
        return etiquetas
    distancias = np.linalg.norm(puntos[:, None, :] - puntos[None, :, :], axis=2)
    vecinos = distancias <= eps
    nucleo = vecinos.sum(axis=1) >= min_muestras
    grupo = 0
    for inicio in range(cantidad):
        if etiquetas[inicio] != -1 or not nucleo[inicio]:
            continue
        etiquetas[inicio] = grupo
        pendientes = [inicio]
        while pendientes:
            actual = pendientes.pop()
            for vecino in np.flatnonzero(vecinos[actual]):
                if etiquetas[vecino] == -1:
                    etiquetas[vecino] = grupo
                    if nucleo[vecino]:
                        pendientes.append(vecino)
        grupo += 1
    return etiquetas


class IndustrialDbscan(LaneDetector):
    """Multi umbral + franjas con puntos candidatos + DBSCAN + polinomio (informe, 5.2.4.4)."""

    def __init__(self, config):
        super().__init__(config)
        self._umbral = None       # umbral global suavizado del cuadro anterior (0-255)
        self._regiones = {}       # (alto, ancho) -> máscara del trapecio de la vista cenital

    # --- 1. segmentación multi umbral ---------------------------------------------------
    @property
    def umbral_global(self) -> Optional[float]:
        """El umbral global vigente (Otsu suavizado), o None antes del primer cuadro."""
        return self._umbral

    def _region(self, alto, ancho):
        """Píxeles de la cámara que caen dentro de la vista cenital (y debajo de la ROI)."""
        clave = (alto, ancho)
        if clave not in self._regiones:
            esquinas = np.array(self.config.warp_src, dtype=np.float64).reshape(4, 2)
            esquinas = np.round(esquinas * [ancho, alto]).astype(np.int32)
            region = np.zeros((alto, ancho), dtype=np.uint8)
            cv2.fillPoly(region, [esquinas.reshape(-1, 1, 2)], 1)
            region[:int(alto * self.config.roi_top_fraction)] = 0
            self._regiones[clave] = region.astype(bool)
        return self._regiones[clave]

    def _segmentar(self, bgr):
        cfg = self.config
        luminosidad = cv2.cvtColor(bgr, cv2.COLOR_BGR2HLS)[:, :, 1]
        saturacion = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:, :, 1]

        valores = luminosidad[self._region(*luminosidad.shape)]
        if valores.size > 0:
            medido, _ = cv2.threshold(valores.reshape(-1, 1), 0, 255,
                                      cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            alfa = cfg.dbscan_threshold_alpha
            self._umbral = float(medido if self._umbral is None
                                 else alfa * medido + (1.0 - alfa) * self._umbral)
        umbral = max(float(cfg.l_min), self._umbral if self._umbral is not None else 255.0)

        global_ = luminosidad >= umbral
        local = cv2.adaptiveThreshold(
            luminosidad, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY,
            cfg.l_block_size_px, -float(cfg.l_offset)) > 0
        color = saturacion <= cfg.white_hsv_max[1]
        return np.where(global_ & local & color, 255, 0).astype(np.uint8)

    # --- 2. franjas y puntos candidatos ---------------------------------------------------
    def candidatos(self, cenital) -> np.ndarray:
        """Puntos candidatos de la vista cenital: filas (x, y, píxeles) en píxeles.

        `píxeles` es cuántos píxeles blancos respaldan el candidato (los de su marca en su
        franja): con ellos se calcula la confianza, igual que con los demás detectores.
        """
        cfg = self.config
        alto, ancho = cenital.shape
        minimo = max(1, int(round(cfg.dbscan_mark_min_m / self._mpp_x)))
        maximo = max(minimo, int(round(cfg.dbscan_mark_max_m / self._mpp_x)))
        bordes = np.linspace(alto, 0, cfg.dbscan_strips + 1).round().astype(int)
        filas = []
        for y_fin, y_ini in zip(bordes[:-1], bordes[1:]):
            franja = cenital[y_ini:y_fin] > 0
            if franja.shape[0] == 0:
                continue
            por_columna = franja.sum(axis=0)
            ocupada = por_columna >= max(1.0, cfg.dbscan_strip_fill * franja.shape[0])
            cambios = np.diff(np.concatenate(([0], ocupada.astype(np.int8), [0])))
            subidas = np.flatnonzero(cambios == 1)
            bajadas = np.flatnonzero(cambios == -1)       # una columna después del borde
            y_medio = 0.5 * (y_ini + y_fin - 1)
            for x_ini, x_fin in zip(subidas, bajadas):
                if minimo <= x_fin - x_ini <= maximo:
                    filas.append((0.5 * (x_ini + x_fin - 1), y_medio,
                                  float(por_columna[x_ini:x_fin].sum())))
        return np.array(filas, dtype=np.float64).reshape(-1, 3)

    # --- 3 y 4. DBSCAN y reconstrucción ---------------------------------------------------
    def _buscar_lineas(self, cenital, trazas=None, previas=(None, None)):
        """Devuelve ((línea izquierda, método), (línea derecha, método)), como LaneDetector."""
        cfg = self.config
        alto = cenital.shape[0]
        puntos = self.candidatos(cenital)
        en_metros = puntos[:, :2] * [self._mpp_x, self._mpp_y]
        etiquetas = dbscan(en_metros, cfg.dbscan_eps_m, cfg.dbscan_min_samples)
        grupos = [puntos[etiquetas == g] for g in range(int(etiquetas.max(initial=-1)) + 1)]

        encontradas = {}
        libres = list(range(len(grupos)))
        for lado, previa in (('izq', previas[0]), ('der', previas[1])):
            if previa is None:
                continue
            cerca = [i for i in libres if self._distancia_a_previa_m(grupos[i], previa)
                     < cfg.search_margin_m]
            linea = self._linea(np.vstack([grupos[i] for i in cerca]), alto) if cerca else None
            if linea is not None and self._fallo_de_linea(linea) is None:
                encontradas[lado] = (linea, DBSCAN_PREVIA, cerca, previa)
                libres = [i for i in libres if i not in cerca]

        faltan = [lado for lado in ('izq', 'der') if lado not in encontradas]
        if faltan:
            ya = {lado: float(np.polyval(datos[0].coef, alto - 1))
                  for lado, datos in encontradas.items()}
            for lado, (indices, base) in self._asignar(grupos, libres, faltan, ya, alto).items():
                linea = self._linea(np.vstack([grupos[i] for i in indices]), alto)
                encontradas[lado] = (linea, DBSCAN, indices, None, base)
        for lado in faltan:
            encontradas.setdefault(lado, (None, DBSCAN, [], None, None))

        if trazas is not None:
            ruido = puntos[etiquetas == -1]
            for lado, datos in encontradas.items():
                indices = datos[2]
                propios = (np.vstack([grupos[i] for i in indices]) if indices
                           else np.zeros((0, 3)))
                trazas[lado] = {
                    'metodo': datos[1], 'base': datos[4] if len(datos) > 4 else None,
                    'ventanas': [], 'previa': datos[3],
                    'candidatos': [(float(x), float(y)) for x, y, _ in propios]}
            trazas['ruido'] = [(float(x), float(y)) for x, y, _ in ruido]
        return ((encontradas['izq'][0], encontradas['izq'][1]),
                (encontradas['der'][0], encontradas['der'][1]))

    def _distancia_a_previa_m(self, grupo, previa) -> float:
        """Distancia horizontal media [m] de los candidatos del grupo al polinomio previo."""
        return float(np.mean(np.abs(grupo[:, 0] - np.polyval(previa, grupo[:, 1])))) * self._mpp_x

    @staticmethod
    def _pie(grupo, alto) -> float:
        """Columna del grupo extrapolada al pie de la vista (recta: un tramo corto no da curva)."""
        if np.unique(grupo[:, 1]).size < 2:
            return float(np.mean(grupo[:, 0]))
        return float(np.polyval(np.polyfit(grupo[:, 1], grupo[:, 0], 1), alto - 1))

    def _asignar(self, grupos, libres, faltan, ya_encontradas, alto) -> dict:
        """Junta los grupos en líneas y elige la de cada lado que falta.

        {lado: (índices de los grupos, columna al pie)}. Los grupos (de más a menos píxeles)
        cuyo pie está a menos de FRACCION_MISMA_LINEA carriles de una línea ya armada son
        tramos de esa línea. Se descartan las líneas a menos de medio carril de una ya
        encontrada o del lado equivocado de ella. Se quedan las de más píxeles, a más de
        medio carril entre sí; con dos, la de la izquierda es la izquierda; con una, su lado
        es la mitad de la vista donde cae (y `_lado_por_continuidad` la puede corregir).
        """
        ancho = self.config.warp_width
        lineas = []      # [índices, pie, píxeles]
        for i in sorted(libres, key=lambda j: -grupos[j][:, 2].sum()):
            pie = self._pie(grupos[i], alto)
            for linea in lineas:
                if abs(pie - linea[1]) < FRACCION_MISMA_LINEA * self._ancho_carril_px:
                    linea[0].append(i)
                    linea[2] += grupos[i][:, 2].sum()
                    break
            else:
                lineas.append([[i], pie, grupos[i][:, 2].sum()])

        separacion = 0.5 * self._ancho_carril_px
        elegidas = []
        for indices, pie, _ in sorted(lineas, key=lambda linea: -linea[2]):
            if len(elegidas) == len(faltan):
                break
            if any(abs(pie - x) < separacion
                   or (pie <= x if lado == 'izq' else pie >= x)
                   for lado, x in ya_encontradas.items()):
                continue
            if all(abs(pie - otra[1]) >= separacion for otra in elegidas):
                elegidas.append((indices, pie))
        elegidas.sort(key=lambda linea: linea[1])
        if len(faltan) == 2 and len(elegidas) == 2:
            return {'izq': elegidas[0], 'der': elegidas[1]}
        if len(elegidas) == 1:
            if len(faltan) == 1:
                return {faltan[0]: elegidas[0]}
            return {'izq' if elegidas[0][1] < ancho / 2.0 else 'der': elegidas[0]}
        return {}

    def _linea(self, candidatos, alto) -> Optional[Linea]:
        """Polinomio de segundo grado ajustado a los candidatos, o None si no alcanzan.

        Los chequeos comunes (`min_windows`, `max_residual_m`, `min_curve_radius_m`) se
        aplican igual que en los otros detectores: las "ventanas" son las mismas franjas de
        alto / n_windows, y el residuo es el de los candidatos.
        """
        cfg = self.config
        xs, ys, pixeles = candidatos[:, 0], candidatos[:, 1], candidatos[:, 2]
        if pixeles.sum() < cfg.min_pixels or np.unique(ys).size < 3:
            return None
        coeficientes = np.polyfit(ys, xs, 2)
        residuo = float(np.mean(np.abs(np.polyval(coeficientes, ys) - xs)))
        paso = max(1, alto // cfg.n_windows)
        ventanas = int(np.unique(np.minimum(ys.astype(int) // paso, cfg.n_windows - 1)).size)
        return Linea(coeficientes, int(pixeles.sum()), ventanas, residuo)
