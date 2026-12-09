"""Lógica pura de bfmc_lane_detection: de una imagen de cámara al estado del carril.

No importa ROS. Cada imagen se procesa sola, sin memoria de las anteriores.

Pipeline (común a todos los detectores de detectores/, ADR-0004; cada uno cambia solo el
paso 1, la segmentación):

1. Umbral de color: se aíslan las marcas blancas del carril. Este LaneDetector usa un
   umbral HSV fijo (el detector `hsv_ventanas`); `l_adaptativo` lo reemplaza.
2. Región de interés: se descarta la parte alta de la imagen (cielo, fondo).
3. Vista cenital: una transformación de perspectiva "aplana" el piso, así las
   líneas paralelas del carril quedan paralelas y las distancias son uniformes.
4. Ajuste: se buscan las líneas izquierda y derecha y se ajusta un polinomio de segundo
   grado a cada una. Si se conoce el polinomio de la línea en un cuadro anterior, se
   toman solo los píxeles cercanos a él (A2-153, `prior_search`): un reflejo lejano no
   la confunde. Si no hay previo, o lo encontrado cerca no pasa los chequeos, se busca
   en toda la imagen con ventanas deslizantes (`sliding_windows`).
5. Chequeos (A2-152): cada línea se descarta si tiene pocas ventanas con píxeles, si el
   polinomio ajusta mal (residuo) o si es más curva que la curva más cerrada de la pista.
   Si las dos pasan pero no están a un ancho de carril entre sí (medido perpendicular a
   las líneas, en varias alturas), se queda la que mejor ajusta.
6. Medición: a una fila de referencia se calculan el desvío lateral y el error de
   rumbo, en metros y radianes.

Convenciones (las de bfmc_interfaces): unidades SI, y un desvío o ángulo positivo
es hacia la izquierda del auto.

El detector no tiene memoria: los polinomios previos se los pasa quien llama, y el
fallback cuando no hay líneas válidas (repetir el último estado, perder el carril) está
en lane_tracker.py.

`detect` devuelve solo el resultado. `analizar` hace lo mismo pero además devuelve lo
que el detector vio por el camino (la máscara de blancos, las ventanas, las curvas),
para dibujarlo en las imágenes de depuración.
"""
from dataclasses import dataclass
import math
from typing import NamedTuple, Optional, Sequence

import cv2
import numpy as np

# Método con el que se encontró cada línea (para la depuración).
SLIDING_WINDOWS = 'sliding_windows'
PRIOR_SEARCH = 'prior_search'
# Se agrega al método de una línea que se pasó de lado por continuidad (ver _lado_por_continuidad).
CONTINUIDAD = '+continuidad'

# Un cuadrilátero de warp_src con un giro menor a esto (producto vectorial de dos lados
# consecutivos, en fracciones de la imagen) se toma por degenerado o cruzado.
GIRO_MINIMO_WARP = 1e-4


def cuadrilatero_valido(warp_src: Sequence[float]) -> bool:
    """Indica si los 4 puntos forman un cuadrilátero convexo en el orden esperado.

    El orden es arriba-izquierda, arriba-derecha, abajo-derecha, abajo-izquierda: en la
    imagen (con y hacia abajo) cada giro entre lados consecutivos es en el mismo sentido.
    Un trapecio degenerado (puntos alineados) o cruzado no se puede usar como
    transformación de perspectiva.
    """
    puntos = np.array(warp_src, dtype=np.float64).reshape(4, 2)
    lados = np.roll(puntos, -1, axis=0) - puntos
    giros = lados[:, 0] * np.roll(lados[:, 1], -1) - lados[:, 1] * np.roll(lados[:, 0], -1)
    return bool(np.all(giros > GIRO_MINIMO_WARP))


@dataclass(frozen=True)
class LaneConfig:
    """Parámetros de la visión. Sus valores vienen de config/params.yaml."""

    white_hsv_min: Sequence[int]
    white_hsv_max: Sequence[int]
    morph_kernel_px: int
    roi_top_fraction: float
    warp_src: Sequence[float]
    warp_width: int
    warp_height: int
    lane_width_m: float       # ancho real del carril (dato de la pista)
    view_width_m: float       # ancho del piso que cubre la vista cenital (dato de la cámara)
    view_length_m: float      # largo hacia adelante que cubre la vista cenital
    n_windows: int
    window_margin_px: int
    min_pixels: int
    # Chequeos de cada línea y del par (A2-152).
    min_windows: int                    # ventanas con píxeles que necesita una línea
    max_residual_m: float               # error medio del polinomio [m]
    min_curve_radius_m: float           # radio de la curva más cerrada de la pista [m]
    lane_width_tolerance_m: float       # cuánto puede diferir el ancho medido de lane_width_m
    width_check_fractions: Sequence[float]  # alturas (0 = cerca, 1 = lejos) donde se mide
    search_margin_m: float              # distancia al polinomio previo para buscar cerca (A2-153)
    reference_row_fraction: float
    full_confidence_pixels: int
    intersection_band_top_fraction: float
    intersection_row_fraction: float
    intersection_min_rows: int
    # Detector (ADR-0004): qué segmentación usa. Lo valida detectores.crear.
    detector: str = 'hsv_ventanas'
    # Segmentación de l_adaptativo (canal L de HLS, umbral adaptativo + piso fijo).
    l_block_size_px: int = 25      # lado de la zona con la que se compara cada píxel (impar)
    l_offset: int = 15             # cuánto más claro que su zona tiene que ser el píxel
    l_min: int = 120               # piso fijo: más oscuro que esto nunca es línea
    clahe_clip: float = 0.0        # ecualización local del contraste antes del umbral; 0 = sin
    # Piso blanco (2026-11-18): en la vista cenital se borran las zonas blancas más gruesas que
    # esto en las dos direcciones (el piso fuera de la pista). Una línea, una línea de pare o una
    # franja de la cebra son finas en alguna dirección y quedan. 0 = no se borra nada.
    floor_max_line_m: float = 0.0
    # Paso de cebra (2026-11-18): una fila de la vista cenital que corta al menos esta cantidad de
    # tiras blancas separadas es cebra; se borra, con crosswalk_margin_m arriba y abajo, antes de
    # buscar líneas e intersecciones. 0 = no se borra nada.
    crosswalk_min_stripes: int = 0
    crosswalk_margin_m: float = 0.08
    # Limpieza y búsqueda elegidas con herramientas/probar_imagen (A2-158, 2026-12): los mismos
    # valores andan en los tres videos de prueba. Apagados por defecto; el params.yaml los prende.
    # Bordes (--sin-bordes): una mancha cuyo anillo de alrededor tiene más que esta fracción tan
    # clara como ella es un borde entre dos pisos, no una línea pintada. 0 = no se borra nada.
    edge_bright_fraction: float = 0.0
    # Manchas anchas (--componentes): en la vista cenital, de cada mancha con ancho medio
    # (área / alto) mayor a esto se borran las filas donde es más ancha. 0 = apagado.
    blob_max_width_m: float = 0.0
    # Ancla (--ancla): se tapa todo lo que está más allá de la línea más cercana al auto.
    anchor_mask: bool = False
    # Pares (--pares): las ventanas arrancan en el par de picos a un ancho de carril.
    paired_start: bool = False
    # Paralelas (--paralelas): con las dos líneas, se ajustan juntas con la misma forma.
    parallel_fit: bool = False
    # Cerca manda (--cerca-manda): si no son pareja, queda la que tiene más píxeles cerca.
    near_side_wins: bool = False

    def __post_init__(self):
        if len(self.white_hsv_min) != 3 or len(self.white_hsv_max) != 3:
            raise ValueError('white_hsv_min y white_hsv_max deben tener 3 valores (H, S, V)')
        if any(lo > hi for lo, hi in zip(self.white_hsv_min, self.white_hsv_max)):
            raise ValueError('cada valor de white_hsv_min debe ser <= al de white_hsv_max')
        if self.morph_kernel_px < 1:
            raise ValueError('morph_kernel_px debe ser al menos 1')
        if not 0.0 <= self.roi_top_fraction < 1.0:
            raise ValueError('roi_top_fraction debe estar en [0, 1)')
        # Las esquinas lejanas (las dos primeras) tienen que estar en la imagen; las
        # cercanas pueden quedar afuera (esa parte de la vista cenital sale negra).
        if (len(self.warp_src) != 8 or not all(math.isfinite(v) for v in self.warp_src)
                or not all(0.0 <= v <= 1.0 for v in self.warp_src[:4])):
            raise ValueError('warp_src debe tener 8 valores, x, y de 4 puntos; los de las '
                             'dos esquinas de arriba, entre 0 y 1')
        if not cuadrilatero_valido(self.warp_src):
            raise ValueError('warp_src no forma un cuadrilátero válido: los puntos van en el '
                             'orden arriba-izquierda, arriba-derecha, abajo-derecha, '
                             'abajo-izquierda, sin cruzarse ni quedar alineados')
        if self.warp_width < 2 or self.warp_height < 2:
            raise ValueError('warp_width y warp_height deben ser al menos 2')
        if min(self.lane_width_m, self.view_width_m, self.view_length_m) <= 0.0:
            raise ValueError('lane_width_m, view_width_m y view_length_m deben ser positivos')
        if self.lane_width_m >= self.view_width_m:
            raise ValueError('el carril (%.2f m) no entra en la vista cenital (%.2f m de ancho): '
                             'las dos líneas tienen que verse' % (
                                 self.lane_width_m, self.view_width_m))
        if self.n_windows < 1 or self.window_margin_px < 1 or self.min_pixels < 1:
            raise ValueError('n_windows, window_margin_px y min_pixels deben ser positivos')
        if not 1 <= self.min_windows <= self.n_windows:
            raise ValueError('min_windows debe estar entre 1 y n_windows')
        if min(self.max_residual_m, self.min_curve_radius_m, self.lane_width_tolerance_m) <= 0:
            raise ValueError('max_residual_m, min_curve_radius_m y lane_width_tolerance_m '
                             'deben ser positivos')
        if self.search_margin_m <= 0.0:
            raise ValueError('search_margin_m debe ser positivo')
        if not self.width_check_fractions or not all(
                0.0 <= f <= 1.0 for f in self.width_check_fractions):
            raise ValueError('width_check_fractions debe tener al menos un valor entre 0 y 1')
        if not 0.0 <= self.reference_row_fraction < 1.0:
            raise ValueError('reference_row_fraction debe estar en [0, 1)')
        if self.full_confidence_pixels < 1:
            raise ValueError('full_confidence_pixels debe ser al menos 1')
        if not 0.0 <= self.intersection_band_top_fraction < 1.0:
            raise ValueError('intersection_band_top_fraction debe estar en [0, 1)')
        if self.l_block_size_px < 3 or self.l_block_size_px % 2 == 0:
            raise ValueError('l_block_size_px debe ser impar y al menos 3')
        if not 0 <= self.l_offset <= 255 or not 0 <= self.l_min <= 255:
            raise ValueError('l_offset y l_min deben estar entre 0 y 255')
        if self.crosswalk_min_stripes < 0 or self.crosswalk_margin_m < 0.0:
            raise ValueError('crosswalk_min_stripes y crosswalk_margin_m no pueden ser negativos')
        if self.floor_max_line_m < 0.0:
            raise ValueError('floor_max_line_m no puede ser negativo')
        if self.clahe_clip < 0.0:
            raise ValueError('clahe_clip no puede ser negativo')
        if not 0.0 <= self.edge_bright_fraction <= 1.0:
            raise ValueError('edge_bright_fraction debe estar entre 0 y 1')
        if self.blob_max_width_m < 0.0:
            raise ValueError('blob_max_width_m no puede ser negativo')
        if not 0.0 < self.intersection_row_fraction <= 1.0 or self.intersection_min_rows < 1:
            raise ValueError('intersection_row_fraction debe estar en (0, 1] y '
                             'intersection_min_rows ser al menos 1')


@dataclass(frozen=True)
class LaneResult:
    """Estado del carril en una imagen."""

    detected: bool
    lateral_error_m: float
    heading_error_rad: float
    confidence: float
    intersection_detected: bool
    left_valid: bool = False
    curvature: float = 0.0       # [1/m] del centro del carril; positiva: dobla a la izquierda
    right_valid: bool = False
    failed_checks: str = ''      # qué chequeos fallaron, para la depuración ('' si ninguno)
    # Polinomios (a, b, c) de las líneas válidas, en píxeles de la vista cenital, para
    # buscar cerca en el cuadro siguiente. None si la línea no es válida.
    left_fit: Optional[tuple] = None
    right_fit: Optional[tuple] = None
    left_method: str = ''        # cómo se buscó la línea: SLIDING_WINDOWS o PRIOR_SEARCH
    right_method: str = ''
    # 'left' o 'right' si el chequeo de ancho descartó esa línea: lo que se encontró no
    # es esa línea, así que su polinomio previo tampoco sirve más.
    width_discarded: str = ''


class Linea(NamedTuple):
    """Una línea ajustada en la vista cenital: x = a y² + b y + c, en píxeles."""

    coef: np.ndarray
    pixeles: int
    ventanas: int          # ventanas en las que se encontraron píxeles
    residuo_px: float      # error medio |x ajustada - x| de los píxeles


NOT_DETECTED = LaneResult(False, 0.0, 0.0, 0.0, False)


@dataclass
class Analisis:
    """Lo que el detector vio en una imagen, para dibujarlo.

    `izquierda` y `derecha` son None o la `Linea` encontrada (pase o no los chequeos) en la
    vista cenital. `trazas` guarda, para cada lado ('izq' y 'der'), la columna donde
    arranca la línea y las ventanas probadas: (x_ini, y_ini, x_fin, y_fin, píxeles).
    `centro` es None o el diccionario con el que se midió el carril.
    """

    resultado: LaneResult
    mascara: np.ndarray
    cenital: np.ndarray
    izquierda: Optional[tuple]
    derecha: Optional[tuple]
    trazas: dict
    centro: Optional[dict]


def _ajustar_polinomio(ys, xs):
    """Polinomio x(y) de segundo grado y su residuo: el error medio |x ajustada - x| [px]."""
    y = np.asarray(ys, dtype=np.float64)
    x = np.asarray(xs, dtype=np.float64)
    coeficientes = np.polyfit(y, x, 2)
    return coeficientes, float(np.mean(np.abs(np.polyval(coeficientes, y) - x)))


def _como_tupla(linea: Optional[Linea]) -> Optional[tuple]:
    """Los coeficientes como tupla de floats (así LaneResult se puede comparar con ==)."""
    return None if linea is None else tuple(float(v) for v in linea.coef)


class LaneDetector:
    """Estima el estado del carril a partir de una imagen BGR.

    Es el pipeline común. Su segmentación (`_mascara_blanca`) es la del detector
    `hsv_ventanas`; los demás detectores de detectores/ heredan de esta clase y solo
    reemplazan `_segmentar`.
    """

    def __init__(self, config: LaneConfig):
        self._config = config
        self._matrices = {}
        # La escala es solo de la cámara: qué parte del piso cubre la vista. El ancho del
        # carril es un dato de la pista y no la cambia.
        self._mpp_x = config.view_width_m / config.warp_width
        self._mpp_y = config.view_length_m / config.warp_height
        self._ancho_carril_px = config.lane_width_m / self._mpp_x
        # Lo que el ancla (anchor_mask) encontró en el cuadro que se está procesando: la curva
        # de la línea ancla y de qué lado del carril es ('izq' o 'der', con el punto (x, y)
        # donde se decidió). Se rehace en cada cuadro, en _vista_cenital.
        self._curva_ancla = None
        self._lado_ancla = None

    @property
    def config(self) -> LaneConfig:
        """La configuración con la que se creó el detector."""
        return self._config

    @property
    def lane_width_px(self) -> float:
        """Ancho del carril en píxeles de la vista cenital (calculado, no un parámetro)."""
        return self._ancho_carril_px

    # --- geometría ----------------------------------------------------------------
    def warp_matrix(self, width: int, height: int):
        """Matriz de perspectiva de la imagen de cámara a la vista cenital."""
        clave = (width, height)
        if clave not in self._matrices:
            cfg = self._config
            origen = np.array(cfg.warp_src, dtype=np.float32).reshape(4, 2)
            origen = origen * np.array([width, height], dtype=np.float32)
            destino = np.array(
                [[0, 0], [cfg.warp_width, 0], [cfg.warp_width, cfg.warp_height],
                 [0, cfg.warp_height]], dtype=np.float32)
            self._matrices[clave] = cv2.getPerspectiveTransform(origen, destino)
        return self._matrices[clave]

    # --- detección ------------------------------------------------------------------
    def detect(self, bgr: np.ndarray, previas=(None, None),
               centro_previo_m: Optional[float] = None) -> LaneResult:
        """Devuelve el estado del carril. `bgr` es una imagen alto x ancho x 3 de uint8.

        `previas` son los polinomios (a, b, c) de la línea izquierda y derecha en un cuadro
        anterior, o None: con ellos se busca cerca en vez de en toda la imagen.

        `centro_previo_m` es el desvío lateral del centro del carril medido hace poco (el
        mismo signo que `lateral_error_m`), o None. Con una sola línea, decide de qué lado
        es (ver `_lado_por_continuidad`).
        """
        return self._procesar(bgr, None, previas, centro_previo_m).resultado

    def analizar(self, bgr: np.ndarray, previas=(None, None),
                 centro_previo_m: Optional[float] = None) -> Analisis:
        """Igual que `detect`, pero devuelve además lo que el detector vio."""
        return self._procesar(bgr, {}, previas, centro_previo_m)

    def _lado_por_continuidad(self, izquierda, derecha, centro_previo_m) -> bool:
        """Con una sola línea válida, indica si hay que pasarla al otro lado.

        Sin memoria, el lado de una línea es la mitad de la vista donde arranca. Pero si el
        auto se corrió o va cruzado (en una curva), una línea cruza el centro de la vista y
        se la toma por la del otro lado: el centro del carril queda del lado contrario y el
        auto gira al revés. Con el centro de hace un momento se elige el lado que deja el
        centro cerca de donde estaba: las dos hipótesis están a un ancho de carril entre sí.
        Si ninguna queda a menos de medio carril del centro previo (memoria vieja o algo
        cambió de golpe), no se toca y vale la mitad de la vista.

        Con anchor_mask, si la línea que quedó es el ancla, manda el lado del ancla: se sabe
        de qué lado está el auto respecto de ella (ver `_tapar_detras_del_ancla`).
        """
        if (izquierda is None) == (derecha is None):
            return False
        if self._lado_ancla is not None:
            linea = izquierda if izquierda is not None else derecha
            deseado, px, py = self._lado_ancla
            if abs(np.polyval(linea.coef, py) - px) < self._config.window_margin_px:
                return ('izq' if izquierda is not None else 'der') != deseado
        if centro_previo_m is None:
            return False
        cfg = self._config
        linea = izquierda if izquierda is not None else derecha
        x = float(np.polyval(linea.coef, self._fila_de_referencia()))
        previo_px = cfg.warp_width / 2.0 - centro_previo_m / self._mpp_x
        medio = 0.5 * self._ancho_carril_px
        distancia_como_izq = abs(x + medio - previo_px)
        distancia_como_der = abs(x - medio - previo_px)
        actual, otra = ((distancia_como_izq, distancia_como_der) if izquierda is not None
                        else (distancia_como_der, distancia_como_izq))
        return otra < actual and otra < medio

    def _procesar(self, bgr, trazas, previas, centro_previo_m=None):
        if bgr.ndim != 3 or bgr.shape[2] != 3:
            raise ValueError('se esperaba una imagen BGR de alto x ancho x 3')
        alto, ancho = bgr.shape[:2]
        mascara = self._mascara_blanca(bgr)
        cenital = self._vista_cenital(mascara, ancho, alto)
        interseccion = self._hay_interseccion(cenital)
        cenital = self._solo_lineas(cenital)

        (izquierda, metodo_izq), (derecha, metodo_der) = self._buscar_lineas(
            cenital, trazas, previas)
        izquierda_ok, derecha_ok, fallos, descartada = self._validar(izquierda, derecha, cenital)
        if self._lado_por_continuidad(izquierda_ok, derecha_ok, centro_previo_m):
            izquierda_ok, derecha_ok = derecha_ok, izquierda_ok
            izquierda, derecha = derecha, izquierda
            metodo_izq, metodo_der = metodo_der, metodo_izq
            if izquierda_ok is not None:
                metodo_izq += CONTINUIDAD
            else:
                metodo_der += CONTINUIDAD
            if trazas is not None:
                trazas['izq'], trazas['der'] = trazas.get('der'), trazas.get('izq')
        centro = self._centro(izquierda_ok, derecha_ok)
        validas = {'left_valid': izquierda_ok is not None, 'right_valid': derecha_ok is not None,
                   'failed_checks': '; '.join(fallos),
                   'left_fit': _como_tupla(izquierda_ok), 'right_fit': _como_tupla(derecha_ok),
                   'left_method': metodo_izq, 'right_method': metodo_der,
                   'width_discarded': descartada}
        if centro is None:
            resultado = LaneResult(False, 0.0, 0.0, 0.0, interseccion, **validas)
        else:
            lateral, rumbo, confianza, curvatura = self._medir(centro)
            resultado = LaneResult(True, lateral, rumbo, confianza, interseccion,
                                   curvature=curvatura, **validas)
        return Analisis(resultado, mascara, cenital, izquierda, derecha,
                        trazas if trazas is not None else {}, centro)

    def _segmentar(self, bgr):
        """Máscara (0 o 255) de lo que parece marca blanca. Umbral HSV fijo."""
        cfg = self._config
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        return cv2.inRange(hsv, np.array(cfg.white_hsv_min, dtype=np.uint8),
                           np.array(cfg.white_hsv_max, dtype=np.uint8))

    def _mascara_blanca(self, bgr):
        """Segmentación del detector + región de interés + apertura + bordes (es común)."""
        cfg = self._config
        mascara = self._segmentar(bgr)
        mascara[:int(bgr.shape[0] * cfg.roi_top_fraction)] = 0
        if cfg.morph_kernel_px > 1:
            nucleo = np.ones((cfg.morph_kernel_px, cfg.morph_kernel_px), dtype=np.uint8)
            mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, nucleo)
        if cfg.edge_bright_fraction > 0.0:
            mascara = self._sin_bordes(bgr, mascara)
        return mascara

    def _sin_bordes(self, bgr, mascara):
        """Borra de la máscara las manchas que son bordes y no líneas pintadas.

        Una línea pintada es más clara que el piso a los dos lados. Un borde entre dos pisos (la
        franja oscura y la lona gris, la lona y el piso del salón) también sale blanco con el
        umbral adaptativo, pero de un lado tiene algo tan claro como él. Para cada mancha se mira
        un anillo de 2 a 4 px alrededor: la fracción de ese anillo con brillo por encima de la
        mitad del contraste. Líneas: 0,00-0,11; bordes: 0,38-0,58 (video YFufC0GZ20Y). Se borra
        la mancha si la fracción supera edge_bright_fraction. Lo negro de la imagen (un capó
        tapado) no cuenta como alrededor.
        """
        umbral = self._config.edge_bright_fraction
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

    def _vista_cenital(self, mascara, ancho, alto):
        cfg = self._config
        cenital = cv2.warpPerspective(
            mascara, self.warp_matrix(ancho, alto), (cfg.warp_width, cfg.warp_height),
            flags=cv2.INTER_NEAREST)
        return self._sin_cebra(self._sin_piso(cenital))

    def _solo_lineas(self, cenital):
        """La vista cenital limpia para buscar las líneas del carril.

        Borra las manchas anchas (blob_max_width_m) y lo que está detrás del ancla
        (anchor_mask). La intersección se mide antes de esto: una línea de pare es una mancha
        ancha y se borraría.
        """
        cenital = self._sin_manchas_anchas(cenital)
        self._curva_ancla = self._lado_ancla = None
        if self._config.anchor_mask:
            cenital = self._tapar_detras_del_ancla(cenital)
        return cenital

    def _sin_manchas_anchas(self, cenital):
        """Borra las filas anchas de las manchas más anchas que blob_max_width_m.

        Una línea pintada mide ~2 cm de ancho medio (área / alto) por larga que sea; las caras de
        una caja, 3,5 cm o más. De una mancha ancha se borran solo las filas donde es ancha: una
        caja o una línea de pare se van enteras, pero de una curva cerrada que se pone horizontal
        queda el tramo empinado, el que el polinomio x(y) puede seguir. Lo que queda se conserva
        si mide al menos 8 cm de alto.
        """
        cfg = self._config
        if cfg.blob_max_width_m <= 0.0:
            return cenital
        cantidad, etiquetas, datos, _ = cv2.connectedComponentsWithStats(cenital, 8)
        altos = np.maximum(datos[:, cv2.CC_STAT_HEIGHT], 1)
        borrar = datos[:, cv2.CC_STAT_AREA] / altos * self._mpp_x > cfg.blob_max_width_m
        borrar[0] = False  # el fondo
        if not borrar.any():
            return cenital
        cenital = cenital.copy()
        limite_px = cfg.blob_max_width_m / self._mpp_x
        for k in np.nonzero(borrar)[0]:
            ys, xs = np.nonzero(etiquetas == k)
            por_fila = np.bincount(ys - ys.min())
            angosta = por_fila[ys - ys.min()] <= limite_px
            cenital[ys[~angosta], xs[~angosta]] = 0
            if angosta.any() and np.ptp(ys[angosta]) * self._mpp_y < 0.08:
                cenital[ys[angosta], xs[angosta]] = 0
        return cenital

    def _tapar_detras_del_ancla(self, cenital):
        """Tapa todo lo que está más allá de la línea más cercana al auto (anchor_mask).

        El ancla es la mancha que llega más abajo en la vista (la más cercana al auto; los
        pedazos a menos de 25 px se juntan, así una línea cortada es una sola), con al menos
        min_pixels. Se la prolonga recta por sus dos puntas hasta los bordes y se pinta de
        negro lo que no se alcanza desde el auto sin cruzarla: piso, lona de otro color, otras
        líneas. Anda con la línea en cualquier ángulo, también casi horizontal en una curva.
        Deja en `_curva_ancla` la curva y en `_lado_ancla` de qué lado del carril es.
        """
        cfg = self._config
        alto, ancho = cenital.shape
        union = cv2.dilate(cenital, np.ones((25, 25), np.uint8))
        cantidad, etiquetas, datos, _ = cv2.connectedComponentsWithStats(union, 8)
        etiquetas[cenital == 0] = 0
        if cantidad < 2:
            return cenital
        datos = datos.copy()
        for i in range(1, cantidad):
            ys_i = np.nonzero(etiquetas == i)[0]
            datos[i, cv2.CC_STAT_AREA] = ys_i.size
            if ys_i.size:
                datos[i, cv2.CC_STAT_TOP] = ys_i.min()
                datos[i, cv2.CC_STAT_HEIGHT] = ys_i.max() - ys_i.min() + 1
        grandes = [i for i in range(1, cantidad) if datos[i, cv2.CC_STAT_AREA] >= cfg.min_pixels]
        if not grandes:
            return cenital
        elegida = max(grandes, key=lambda i: datos[i, cv2.CC_STAT_TOP]
                      + datos[i, cv2.CC_STAT_HEIGHT])
        ys, xs = np.nonzero(etiquetas == elegida)
        # La curva de la mancha, parametrizada a lo largo de su eje principal.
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
        self._curva_ancla = curva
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
        if derecha_libre != izquierda_libre:
            self._lado_ancla = ('izq' if derecha_libre else 'der', float(px), float(py))
        # Se conserva la línea ancla y un margen alrededor (su ancho y algo más).
        cerca = cv2.dilate(barrera[1:-1, 1:-1], np.ones((9, 9), np.uint8)) > 0
        cenital = cenital.copy()
        cenital[(alcanzado == 0) & ~cerca & (etiquetas != elegida)] = 0
        return cenital

    def _sin_cebra(self, cenital):
        """Borra las filas del paso de cebra (y crosswalk_margin_m alrededor).

        Una fila del carril corta 1 a 3 líneas (las dos del carril y, a veces, una del vecino);
        una fila de la cebra corta muchas franjas. Esas franjas, verticales en la vista, son
        iguales a una línea para las ventanas, y la banda que las une llena la fila como una línea
        de pare (prueba del 2026-11-18). Sin esas filas, cada línea se ajusta con lo que se ve
        antes y después de la cebra; si no queda nada, el tracker predice.
        """
        cfg = self._config
        if cfg.crosswalk_min_stripes <= 0:
            return cenital
        blanco = cenital > 0
        # Tiras de menos de 1 cm son ruido: no cuentan como franja.
        minimo = max(1, int(round(0.01 / self._mpp_x)))
        if minimo > 1:
            blanco = cv2.morphologyEx(blanco.astype(np.uint8), cv2.MORPH_OPEN,
                                      np.ones((1, minimo), np.uint8)) > 0
        tiras = (np.diff(blanco.astype(np.int8), axis=1, prepend=0) == 1).sum(axis=1)
        cebra = tiras >= cfg.crosswalk_min_stripes
        if not cebra.any():
            return cenital
        margen = int(round(cfg.crosswalk_margin_m / self._mpp_y))
        if margen > 0:
            cebra = np.convolve(cebra.astype(np.int32), np.ones(2 * margen + 1), 'same') > 0
        limpia = cenital.copy()
        limpia[cebra] = 0
        return limpia

    def _sin_piso(self, cenital):
        """Borra las zonas blancas más gruesas que floor_max_line_m en x y en y (el piso).

        Una apertura con un cuadrado de ese lado deja solo lo que es grueso en las dos
        direcciones; eso (agrandado ~1 cm para llevarse su borde) se resta de la máscara.
        Sin esto, un piso blanco fuera de la pista se toma por línea y llena filas enteras, que
        el detector de intersección toma por una línea de pare (prueba del 2026-11-18).
        """
        cfg = self._config
        if cfg.floor_max_line_m <= 0.0:
            return cenital
        lado_x = max(3, int(round(cfg.floor_max_line_m / self._mpp_x)))
        lado_y = max(3, int(round(cfg.floor_max_line_m / self._mpp_y)))
        grueso = cv2.morphologyEx(cenital, cv2.MORPH_OPEN, np.ones((lado_y, lado_x), np.uint8))
        if not grueso.any():
            return cenital
        borde = 2 * max(1, int(round(0.01 / self._mpp_x))) + 1
        grueso = cv2.dilate(grueso, np.ones((borde, borde), np.uint8))
        return cv2.bitwise_and(cenital, cv2.bitwise_not(grueso))

    # --- líneas ---------------------------------------------------------------------
    def _buscar_lineas(self, cenital, trazas=None, previas=(None, None)):
        """Devuelve ((línea izquierda, método), (línea derecha, método)).

        Cada línea es None o una Linea. Con polinomio previo se busca cerca de él; si no
        hay previo, o lo encontrado cerca no pasa los chequeos de la línea, se buscan las
        ventanas deslizantes desde un arranque (ver `_arranques`). Las reglas son por
        línea: perder una no reinicia la otra. Si `trazas` es un diccionario, se completa
        con el método, la columna de arranque y las ventanas de cada lado.

        Con anchor_mask, una línea previa que toca el ancla de este cuadro en algún tramo pero
        no sigue su forma es vieja: buscar cerca de ella agarraría parte del ancla con la forma
        equivocada, así que ese lado se busca de cero. Con parallel_fit, si salen las dos, se
        vuelven a ajustar juntas (ver `_ajuste_paralelo`).
        """
        cfg = self._config
        alto, ancho = cenital.shape
        ys, xs = np.nonzero(cenital)
        if self._lado_ancla is not None:
            nuevas = []
            for previa in previas:
                if previa is not None:
                    d = np.abs(np.polyval(previa, self._curva_ancla[:, 1])
                               - self._curva_ancla[:, 0])
                    margen = cfg.window_margin_px
                    if d.min() < margen and np.median(d) > 0.5 * margen:
                        previa = None
                nuevas.append(previa)
            previas = tuple(nuevas)
        encontradas = {}
        for lado, previa in (('izq', previas[0]), ('der', previas[1])):
            if previa is None:
                continue
            linea = self._buscar_cerca(ys, xs, previa, alto)
            if linea is not None and self._fallo_de_linea(linea) is None:
                encontradas[lado] = (linea, PRIOR_SEARCH)
                if trazas is not None:
                    trazas[lado] = {'metodo': PRIOR_SEARCH, 'base': None, 'ventanas': [],
                                    'previa': previa}

        faltan = [lado for lado in ('izq', 'der') if lado not in encontradas]
        if faltan:
            bases = self._arranques(cenital, faltan, {
                lado: float(np.polyval(linea.coef, alto - 1))
                for lado, (linea, _) in encontradas.items()})
            for lado in faltan:
                base = bases.get(lado)
                ventanas = [] if trazas is not None else None
                linea = None if base is None else self._ajustar(cenital, base, cfg, ventanas)
                encontradas[lado] = (linea, SLIDING_WINDOWS)
                if trazas is not None:
                    trazas[lado] = {'metodo': SLIDING_WINDOWS, 'base': base,
                                    'ventanas': ventanas, 'previa': None}
        (izquierda, metodo_izq), (derecha, metodo_der) = encontradas['izq'], encontradas['der']
        if cfg.parallel_fit and izquierda is not None and derecha is not None:
            izquierda, derecha = self._ajuste_paralelo(ys, xs, izquierda, derecha)
        return (izquierda, metodo_izq), (derecha, metodo_der)

    def _ajuste_paralelo(self, ys, xs, izquierda, derecha):
        """Ajusta las dos líneas juntas: x = a y² + b y + c, mismos a y b, distinto c.

        Cada una aporta los píxeles a menos de window_margin_px de su ajuste propio. La continua,
        con muchos más píxeles, le presta la forma a la discontinua: con un solo trazo en la
        vista, la discontinua extrapolaba la parábola y abría la punta cercana (video
        A2y_jctimyE, cuadros 245-267). Si alguna no llega a min_pixels, quedan como estaban.
        """
        cfg = self._config
        grupos = []
        for linea in (izquierda, derecha):
            cerca = np.abs(xs - np.polyval(linea.coef, ys)) < cfg.window_margin_px
            grupos.append((ys[cerca].astype(np.float64), xs[cerca].astype(np.float64)))
        if any(y.size < cfg.min_pixels for y, _ in grupos):
            return izquierda, derecha
        filas, valores = [], []
        for i, (y, x) in enumerate(grupos):
            filas.append(np.column_stack([y * y, y, np.full_like(y, i == 0),
                                          np.full_like(y, i == 1)]))
            valores.append(x)
        a, b, c_izq, c_der = np.linalg.lstsq(np.vstack(filas), np.concatenate(valores),
                                             rcond=None)[0]
        nuevas = []
        for linea, (y, x), c in zip((izquierda, derecha), grupos, (c_izq, c_der)):
            coef = np.array([a, b, c])
            residuo = float(np.mean(np.abs(np.polyval(coef, y) - x)))
            nuevas.append(linea._replace(coef=coef, residuo_px=residuo))
        return tuple(nuevas)

    def _arranques(self, cenital, faltan, ya_encontradas) -> dict:
        """Columna donde arranca cada línea que falta: {'izq': x, 'der': x} (o sin la clave).

        Se cuentan los píxeles de la mitad cercana sumados en el ancho de una ventana, no
        por columna: una línea en diagonal (auto cruzado en una curva) reparte sus píxeles
        en muchas columnas y ninguna sola llega a min_pixels, aunque la línea se vea entera.
        Se toman los picos más fuertes de todo el ancho, a más de medio carril entre sí y de
        las líneas ya encontradas: así dos búsquedas nunca arrancan sobre la misma línea. Con
        dos picos, el de la izquierda es la línea izquierda. Con uno, su lado es el de la
        mitad de la vista donde cae (y del lado libre si la otra línea ya está), y
        `_lado_por_continuidad` lo puede corregir después.

        Con paired_start primero se prueba `_arranques_por_pares`; si no encuentra un par, se
        sigue como arriba.
        """
        if self._config.paired_start:
            pares = self._arranques_por_pares(cenital, faltan, ya_encontradas)
            if pares:
                return pares
        cfg = self._config
        alto, ancho = cenital.shape
        por_columna = (cenital[alto // 2:] > 0).sum(axis=0)
        histograma = np.convolve(
            por_columna, np.ones(2 * cfg.window_margin_px + 1), mode='same')
        columnas = np.arange(ancho)
        separacion = 0.5 * self._ancho_carril_px
        for lado, x in ya_encontradas.items():
            histograma[np.abs(columnas - x) < separacion] = 0
            # La línea que falta está del otro lado de la que ya se encontró.
            histograma[columnas <= x if lado == 'izq' else columnas >= x] = 0
        picos = []
        for _ in faltan:
            if histograma.max() < cfg.min_pixels:
                break
            x = int(np.argmax(histograma))
            # La suma por ventana es plana alrededor de una línea fina: el máximo cae en el
            # borde de esa meseta. El arranque es el centro de los píxeles de esa ventana.
            cerca = np.abs(columnas - x) <= cfg.window_margin_px
            pesos = por_columna[cerca]
            if pesos.sum() > 0:
                x = int(round(float((columnas[cerca] * pesos).sum() / pesos.sum())))
            picos.append(x)
            histograma[np.abs(columnas - x) < separacion] = 0
        picos.sort()
        if len(faltan) == 2 and len(picos) == 2:
            return {'izq': picos[0], 'der': picos[1]}
        if len(picos) == 1:
            if len(faltan) == 1:
                return {faltan[0]: picos[0]}
            return {'izq' if picos[0] < ancho / 2.0 else 'der': picos[0]}
        return {}

    def _arranques_por_pares(self, cenital, faltan, ya_encontradas) -> dict:
        """Arranques elegidos por el ancho de carril, no por los picos más fuertes (paired_start).

        Con la vista ancha, los picos más fuertes son las líneas continuas (la del carril y la
        exterior) y la discontinua pierde. Se toman hasta 8 picos de toda la altura (con el
        trapecio estirado por debajo de la imagen, la mitad de abajo casi no tiene líneas). Si
        faltan las dos, el par separado por un ancho de carril (± lane_width_tolerance_m) cuyo
        centro queda más cerca del auto; si falta una, el pico a un ancho de carril de la que
        ya está. {} si no hay.
        """
        cfg = self._config
        alto, ancho = cenital.shape
        por_columna = (cenital > 0).sum(axis=0).astype(np.float64)
        histograma = np.convolve(por_columna, np.ones(2 * cfg.window_margin_px + 1),
                                 mode='same')
        columnas = np.arange(ancho)
        picos = []
        while len(picos) < 8 and histograma.max() >= cfg.min_pixels:
            x = int(np.argmax(histograma))
            cerca = np.abs(columnas - x) <= cfg.window_margin_px
            if por_columna[cerca].sum() > 0:
                x = int(round(float((columnas[cerca] * por_columna[cerca]).sum()
                                    / por_columna[cerca].sum())))
            picos.append(x)
            histograma[np.abs(columnas - x) <= 2 * cfg.window_margin_px] = 0
        carril = self._ancho_carril_px
        tolerancia = cfg.lane_width_tolerance_m / self._mpp_x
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
            validos = [(abs(p - esperado), p) for p in picos if abs(p - esperado) <= tolerancia]
            if validos:
                return {faltan[0]: min(validos)[1]}
        return {}

    def _buscar_cerca(self, ys, xs, previa, alto) -> Optional[Linea]:
        """Ajusta la línea con los píxeles a menos de search_margin_m del polinomio previo."""
        cfg = self._config
        margen_px = cfg.search_margin_m / self._mpp_x
        cerca = np.abs(xs - np.polyval(previa, ys)) < margen_px
        return self._ajustar_pixeles(ys[cerca], xs[cerca], alto)

    def _ajustar_pixeles(self, ys, xs, alto) -> Optional[Linea]:
        """Ajusta el polinomio a los píxeles dados, o None si no alcanzan."""
        cfg = self._config
        if ys.size < cfg.min_pixels or np.unique(ys).size < 3:
            return None
        coeficientes, residuo = _ajustar_polinomio(ys, xs)
        # Ventanas con píxeles: las mismas franjas que usan las ventanas deslizantes.
        paso = max(1, alto // cfg.n_windows)
        ventanas = int(np.unique(np.minimum(ys // paso, cfg.n_windows - 1)).size)
        return Linea(coeficientes, int(ys.size), ventanas, residuo)

    @staticmethod
    def _ajustar(cenital, base, cfg, ventanas=None):
        alto, ancho = cenital.shape
        paso = alto // cfg.n_windows
        x_actual = base
        xs, ys = [], []
        con_pixeles = 0
        for ventana in range(cfg.n_windows):
            y_fin = alto - ventana * paso
            y_ini = max(0, y_fin - paso)
            x_ini = max(0, x_actual - cfg.window_margin_px)
            x_fin = min(ancho, x_actual + cfg.window_margin_px)
            fy, fx = np.nonzero(cenital[y_ini:y_fin, x_ini:x_fin])
            if ventanas is not None:
                ventanas.append((x_ini, y_ini, x_fin, y_fin, int(fy.size)))
            con_pixeles += int(fy.size > 0)
            if fy.size >= cfg.min_pixels:
                x_actual = int(fx.mean()) + x_ini
            xs.extend((fx + x_ini).tolist())
            ys.extend((fy + y_ini).tolist())

        if len(ys) < cfg.min_pixels or len(set(ys)) < 3:
            return None
        coeficientes, residuo = _ajustar_polinomio(ys, xs)
        return Linea(coeficientes, len(ys), con_pixeles, residuo)

    # --- medición -------------------------------------------------------------------
    def _centro(self, izquierda, derecha) -> Optional[dict]:
        """Decide dónde está el centro del carril en la fila de referencia.

        Recibe solo líneas que pasaron los chequeos. Devuelve None si no hay ninguna. Si
        no, un diccionario con la columna del centro (`centro_px`), la pendiente de la
        curva (`pendiente`), los píxeles que la respaldan, la confianza base, la fila
        (`y_px`) y qué líneas se usaron (`modo`: 'ambas', 'izquierda' o 'derecha').
        """
        cfg = self._config
        if izquierda is None and derecha is None:
            return None

        y = cfg.warp_height * (1.0 - cfg.reference_row_fraction)
        ancho_carril_px = self._ancho_carril_px

        def evaluar(ajuste):
            a, b, c = ajuste[0]
            return a * y * y + b * y + c, 2.0 * a * y + b

        # Las líneas ya pasaron los chequeos (ver _validar): si llegan las dos, son un carril.
        if izquierda is not None and derecha is not None:
            x_izq, pendiente_izq = evaluar(izquierda)
            x_der, pendiente_der = evaluar(derecha)
            centro = 0.5 * (x_izq + x_der)
            pendiente = 0.5 * (pendiente_izq + pendiente_der)
            cuadratico = 0.5 * (izquierda.coef[0] + derecha.coef[0])
            pixeles = izquierda[1] + derecha[1]
            base_confianza = 1.0
            modo = 'ambas'
        else:
            ajuste, signo = (izquierda, +1.0) if izquierda is not None else (derecha, -1.0)
            x_linea, pendiente = evaluar(ajuste)
            cuadratico = self._cuadratico_del_centro(ajuste.coef[0], pendiente, signo)
            # El centro está a medio carril de la línea medido perpendicular a ella: sobre la
            # fila, con la línea inclinada, eso es más que medio carril.
            pendiente_m = pendiente * self._mpp_x / self._mpp_y
            centro = x_linea + signo * 0.5 * ancho_carril_px * math.sqrt(1.0 + pendiente_m ** 2)
            pixeles = ajuste[1]
            base_confianza = 0.5
            modo = 'izquierda' if signo > 0 else 'derecha'
        return {'centro_px': centro, 'pendiente': pendiente, 'cuadratico': cuadratico,
                'pixeles': pixeles,
                'base_confianza': base_confianza, 'y_px': y, 'modo': modo}

    def _cuadratico_del_centro(self, cuadratico_px, pendiente_px, signo) -> float:
        """El coeficiente cuadrático del centro del carril a partir del de una sola línea.

        Con una sola línea la curvatura medida es la de esa línea, no la del centro: en la
        curva, la de adentro dobla más y la de afuera menos (pista 2026-12-09: solo con la de
        afuera el auto doblaba poco y se salía; solo con la de adentro, doblaba de más). El
        centro es la curva paralela a medio carril; su curvatura es κ / (1 - n κ), con κ
        positiva a la izquierda (como en _medir) y n la distancia con signo de la línea al
        centro, positiva a la izquierda: la línea izquierda tiene el centro a su derecha.
        """
        mpp_x, mpp_y = self._mpp_x, self._mpp_y
        pendiente_m = pendiente_px * mpp_x / mpp_y
        factor = (1.0 + pendiente_m ** 2) ** 1.5
        curvatura = -2.0 * cuadratico_px * mpp_x / mpp_y ** 2 / factor
        n = -signo * 0.5 * self._config.lane_width_m
        denominador = 1.0 - n * curvatura
        if denominador <= 0.1:      # más cerrada que medio carril: no es una línea del carril
            return cuadratico_px
        return -0.5 * curvatura / denominador * factor * mpp_y ** 2 / mpp_x

    def _validar(self, izquierda, derecha, cenital=None):
        """Aplica los chequeos. Devuelve (izquierda, derecha, fallos, descartada).

        Cada línea es la Linea válida o None. `descartada` es 'left' o 'right' si el
        chequeo de ancho descartó esa línea, o ''. Una línea que no pasa sus chequeos se
        descarta. Si las dos pasan pero no están a un ancho de carril entre sí, se
        descarta la que ajusta peor (mayor residuo; a igual residuo, la de menos píxeles):
        una mancha de reflejo puede tener muchos píxeles, pero no tiene forma de línea.

        Con near_side_wins (y la vista `cenital`), en ese caso queda en cambio la que tiene
        más píxeles en el tercio de abajo de la vista, donde se mide: una curva cerrada cerca
        del auto ajusta peor que un trazo recto lejano, y la lejana llega a la fila de medición
        extrapolada (video YFufC0GZ20Y, cuadros 1360-1376: el rumbo salía con el signo al
        revés). A igual cantidad, vale el residuo.
        """
        izquierda_ok, derecha_ok, fallos, descartada = self._validar_por_residuo(
            izquierda, derecha)
        if descartada and cenital is not None and self._config.near_side_wins:
            alto = cenital.shape[0]
            desde = int(alto * 2 / 3)
            ys, xs = np.nonzero(cenital[desde:])
            ys = ys + desde
            margen = self._config.window_margin_px
            cerca = [int((np.abs(xs - np.polyval(linea.coef, ys)) < margen).sum())
                     for linea in (izquierda, derecha)]
            if cerca[0] > cerca[1]:
                izquierda_ok, derecha_ok, descartada = izquierda, None, 'right'
            elif cerca[1] > cerca[0]:
                izquierda_ok, derecha_ok, descartada = None, derecha, 'left'
        return izquierda_ok, derecha_ok, fallos, descartada

    def _validar_por_residuo(self, izquierda, derecha):
        fallos = []
        validas = []
        for nombre, linea in (('izq', izquierda), ('der', derecha)):
            motivo = None if linea is None else self._fallo_de_linea(linea)
            if motivo is not None:
                fallos.append('%s: %s' % (nombre, motivo))
            validas.append(None if motivo is not None else linea)
        izquierda, derecha = validas
        descartada = ''
        if izquierda is not None and derecha is not None and not self._ancho_ok(
                izquierda, derecha):
            fallos.append('ancho de carril')
            if ((izquierda.residuo_px, -izquierda.pixeles)
                    > (derecha.residuo_px, -derecha.pixeles)):
                izquierda, descartada = None, 'left'
            else:
                derecha, descartada = None, 'right'
        return izquierda, derecha, fallos, descartada

    def _fallo_de_linea(self, linea: Linea) -> Optional[str]:
        """El motivo por el que la línea no pasa sus chequeos, o None si los pasa."""
        cfg = self._config
        if linea.ventanas < cfg.min_windows:
            return 'pocas ventanas (%d)' % linea.ventanas
        if linea.residuo_px * self._mpp_x > cfg.max_residual_m:
            return 'residuo %.3f m' % (linea.residuo_px * self._mpp_x)
        if self._curvatura_m(linea, self._fila_de_referencia()) > 1.0 / cfg.min_curve_radius_m:
            return 'demasiado curva'
        return None

    def _fila_de_referencia(self):
        return self._config.warp_height * (1.0 - self._config.reference_row_fraction)

    def _pendiente_m(self, linea: Linea, y_px: float) -> float:
        """dx/dy en metros (la escala puede ser distinta en cada eje)."""
        a, b, _ = linea.coef
        return (2.0 * a * y_px + b) * self._mpp_x / self._mpp_y

    def _curvatura_m(self, linea: Linea, y_px: float) -> float:
        """|curvatura| [1/m] de la línea en la fila `y_px`."""
        a_m = linea.coef[0] * self._mpp_x / (self._mpp_y ** 2)    # d²x/dy² en metros
        pendiente = self._pendiente_m(linea, y_px)
        return abs(2.0 * a_m) / (1.0 + pendiente ** 2) ** 1.5

    def _ancho_ok(self, izquierda: Linea, derecha: Linea) -> bool:
        """Las dos líneas están a un ancho de carril, medido perpendicular a ellas.

        En la misma fila, la distancia horizontal entre dos líneas paralelas inclinadas un
        ángulo θ es ancho / cos θ: en una curva con θ = 30°, un carril de 0,37 m mide 0,43 m
        en horizontal. Por eso se corrige por cos θ antes de comparar.
        """
        cfg = self._config
        for fraccion in cfg.width_check_fractions:
            y = cfg.warp_height * (1.0 - fraccion)
            horizontal = (np.polyval(derecha.coef, y) - np.polyval(izquierda.coef, y))
            angulo = math.atan(0.5 * (self._pendiente_m(izquierda, y)
                                      + self._pendiente_m(derecha, y)))
            ancho = horizontal * self._mpp_x * math.cos(angulo)
            if abs(ancho - cfg.lane_width_m) > cfg.lane_width_tolerance_m:
                return False
        return True

    def _medir(self, centro: dict) -> tuple:
        cfg = self._config
        lateral = (cfg.warp_width / 2.0 - centro['centro_px']) * self._mpp_x
        rumbo = math.atan(centro['pendiente'] * self._mpp_x / self._mpp_y)
        confianza = centro['base_confianza'] * min(
            1.0, centro['pixeles'] / cfg.full_confidence_pixels)
        # En la vista cenital x crece a la derecha e y hacia el auto. Hacia adelante (-y)
        # y a la izquierda (-x) la segunda derivada no cambia de signo por y pero sí por x:
        # un carril que dobla a la izquierda tiene d²x/dy² < 0 y curvatura positiva.
        pendiente_m = centro['pendiente'] * self._mpp_x / self._mpp_y
        cuadratico_m = centro['cuadratico'] * self._mpp_x / (self._mpp_y ** 2)
        curvatura = -2.0 * cuadratico_m / (1.0 + pendiente_m ** 2) ** 1.5
        return lateral, rumbo, confianza, curvatura

    # --- intersección ---------------------------------------------------------------
    def _hay_interseccion(self, cenital) -> bool:
        """Una intersección es una franja horizontal blanca que cruza buena parte de la vista."""
        cfg = self._config
        banda = cenital[int(cenital.shape[0] * cfg.intersection_band_top_fraction):]
        if banda.size == 0:
            return False
        fraccion_por_fila = (banda > 0).mean(axis=1)
        filas = int((fraccion_por_fila >= cfg.intersection_row_fraction).sum())
        return filas >= cfg.intersection_min_rows
