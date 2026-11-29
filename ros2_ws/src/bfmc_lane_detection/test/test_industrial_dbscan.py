"""Tests del detector de referencia industrial_dbscan (informe de Ingeniería Industrial, 5.2.4.4).

El contrato común (mide el desvío y el rumbo, no detecta nada sin líneas) ya lo prueba
test_detectores.py para todo el REGISTRO. Acá se prueban sus partes propias: DBSCAN, los
puntos candidatos por franja, que descarte reflejos y líneas de pare, las líneas
discontinuas, la búsqueda guiada por el cuadro anterior, el umbral suavizado y la
configuración real del params.yaml. Misma escala que test_detectores.py.
"""
from pathlib import Path

from bfmc_lane_detection import detectores
from bfmc_lane_detection.detectores.industrial_dbscan import (
    DBSCAN, dbscan, DBSCAN_PREVIA, IndustrialDbscan,
)
from bfmc_lane_detection.ground_calibration import lane_config_desde_parametros
from bfmc_lane_detection.lane_debug import renderizar
import numpy as np
import pytest
from synthetic_lanes import a_vista_de_camara, carril_cenital, linea
from test_detectores import ALTO, ANCHO, con_piso, con_sombra_a_la_izquierda, configuracion
import yaml

PARAMS = Path(__file__).resolve().parents[1] / 'config' / 'params.yaml'
M_POR_PX = 0.004


def detector(**cambios):
    return detectores.crear(configuracion(detector='industrial_dbscan', **cambios))


# --- DBSCAN ------------------------------------------------------------------------------

def test_dbscan_separa_dos_grupos_y_marca_el_ruido():
    izquierda = [(0.0, 0.03 * i) for i in range(6)]
    derecha = [(0.4, 0.03 * i) for i in range(6)]
    aislado = [(0.2, 0.5)]
    etiquetas = dbscan(np.array(izquierda + derecha + aislado), eps=0.05, min_muestras=3)
    assert len(set(etiquetas[:6])) == 1 and len(set(etiquetas[6:12])) == 1
    assert etiquetas[0] != etiquetas[6]
    assert etiquetas[0] >= 0 and etiquetas[6] >= 0
    assert etiquetas[12] == -1


def test_dbscan_sin_puntos_no_falla():
    assert dbscan(np.zeros((0, 2)), eps=0.05, min_muestras=3).size == 0


def test_dbscan_con_puntos_dispersos_es_todo_ruido():
    puntos = np.array([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)])
    assert (dbscan(puntos, eps=0.05, min_muestras=2) == -1).all()


# --- franjas y puntos candidatos ---------------------------------------------------------

def test_una_linea_vertical_da_un_candidato_por_franja_en_su_centro():
    cenital = np.zeros((ALTO, ANCHO), dtype=np.uint8)
    cenital[:, 46:54] = 255
    candidatos = detector(dbscan_strips=10).candidatos(cenital)
    assert len(candidatos) == 10
    assert candidatos[:, 0] == pytest.approx(49.5)
    assert sorted(candidatos[:, 1]) == pytest.approx([9.5 + 20 * i for i in range(10)])


def test_una_franja_mas_ancha_que_una_marca_no_da_candidatos():
    cenital = np.zeros((ALTO, ANCHO), dtype=np.uint8)
    cenital[100:120, :] = 255       # línea de pare: cruza toda la vista
    assert len(detector().candidatos(cenital)) == 0


# --- detección -----------------------------------------------------------------------------

def test_mide_el_carril_centrado_con_dos_lineas():
    resultado = detector().detect(con_piso(carril_cenital(ANCHO, ALTO, 50, 150)))
    assert resultado.left_valid and resultado.right_valid
    assert resultado.lateral_error_m == pytest.approx(0.0, abs=0.01)
    assert resultado.left_method == DBSCAN and resultado.right_method == DBSCAN


def test_un_reflejo_aislado_es_ruido_y_no_mueve_el_carril():
    imagen = con_piso(carril_cenital(ANCHO, ALTO, 50, 150))
    imagen[60:66, 96:104] = 255      # mancha chica en el medio del carril
    analisis = detector().analizar(imagen)
    assert analisis.resultado.left_valid and analisis.resultado.right_valid
    assert analisis.resultado.lateral_error_m == pytest.approx(0.0, abs=0.01)
    assert any(abs(x - 99.5) < 2 for x, _ in analisis.trazas['ruido'])


def test_una_linea_discontinua_se_junta_en_una_sola():
    imagen = carril_cenital(ANCHO, ALTO, 50, None)
    for y in range(0, ALTO, 50):     # tramos de 25 px (10 cm) cada 50 px
        linea(imagen, (150, y), (150, y + 25), 8)
    resultado = detector().detect(con_piso(imagen))
    assert resultado.left_valid and resultado.right_valid
    assert resultado.lateral_error_m == pytest.approx(0.0, abs=0.01)


def test_con_sombra_encuentra_las_dos_lineas():
    imagen = con_sombra_a_la_izquierda(con_piso(carril_cenital(ANCHO, ALTO, 50, 150)))
    resultado = detector().detect(imagen)
    assert resultado.left_valid and resultado.right_valid
    assert resultado.lateral_error_m == pytest.approx(0.0, abs=0.01)


def test_con_el_polinomio_previo_busca_guiado():
    imagen = con_piso(carril_cenital(ANCHO, ALTO, 50, 150))
    primero = detector().detect(imagen)
    segundo = detector().detect(imagen, previas=(primero.left_fit, primero.right_fit))
    assert segundo.left_method == DBSCAN_PREVIA and segundo.right_method == DBSCAN_PREVIA
    assert segundo.lateral_error_m == pytest.approx(primero.lateral_error_m, abs=1e-6)


def test_un_previo_lejano_no_se_usa_y_se_busca_sin_guia():
    imagen = con_piso(carril_cenital(ANCHO, ALTO, 50, 150))
    lejos = (0.0, 0.0, 100.0)         # una línea en x = 100, donde no hay nada
    resultado = detector().detect(imagen, previas=(lejos, None))
    assert resultado.left_method == DBSCAN and resultado.left_valid


def test_con_una_sola_linea_estima_el_centro_con_medio_carril():
    resultado = detector().detect(con_piso(carril_cenital(ANCHO, ALTO, 50, None)))
    assert resultado.left_valid and not resultado.right_valid
    assert resultado.lateral_error_m == pytest.approx(0.0, abs=0.01)


# --- umbral suavizado ------------------------------------------------------------------------

def test_el_umbral_global_se_suaviza_entre_cuadros():
    clara = con_piso(carril_cenital(ANCHO, ALTO, 50, 150), gris=40)
    oscura = (clara * 0.6).astype(np.uint8)
    solo_oscura = detector(dbscan_threshold_alpha=1.0, l_min=0)
    solo_oscura.detect(oscura)
    suavizado = detector(dbscan_threshold_alpha=0.5, l_min=0)
    suavizado.detect(clara)
    umbral_clara = suavizado.umbral_global
    suavizado.detect(oscura)
    assert solo_oscura.umbral_global < suavizado.umbral_global < umbral_clara


def test_con_alfa_uno_no_tiene_memoria():
    imagen = con_piso(carril_cenital(ANCHO, ALTO, 50, 150))
    sin_memoria = detector(dbscan_threshold_alpha=1.0)
    otro = detector(dbscan_threshold_alpha=1.0)
    sin_memoria.detect((imagen * 0.5).astype(np.uint8))
    assert sin_memoria.detect(imagen) == otro.detect(imagen)


@pytest.mark.parametrize('cambio', [
    {'dbscan_strips': 2}, {'dbscan_min_samples': 0}, {'dbscan_strip_fill': 0.0},
    {'dbscan_threshold_alpha': 0.0}, {'dbscan_threshold_alpha': 1.5},
    {'dbscan_mark_min_m': 0.0}, {'dbscan_mark_min_m': 0.1, 'dbscan_mark_max_m': 0.05},
    {'dbscan_eps_m': 0.0},
])
def test_una_configuracion_de_dbscan_invalida_se_rechaza(cambio):
    with pytest.raises(ValueError):
        configuracion(detector='industrial_dbscan', **cambio)


# --- con la configuración real del params.yaml -------------------------------------------------

@pytest.fixture(scope='module')
def con_yaml():
    with open(PARAMS, encoding='utf-8') as archivo:
        parametros = yaml.safe_load(archivo)['lane_detection']['ros__parameters']
    parametros = {**parametros, 'detector': 'industrial_dbscan'}
    return detectores.crear(lane_config_desde_parametros(parametros))


def vista(det, centro_px, desvio_arriba=0):
    cfg = det.config
    medio = det.lane_width_px / 2
    cenital = carril_cenital(cfg.warp_width, cfg.warp_height, int(centro_px - medio),
                             int(centro_px + medio), desvio_arriba, grosor=16)
    return con_piso(a_vista_de_camara(cenital, det.warp_matrix(640, 480), 640, 480))


def test_el_yaml_arma_el_detector_industrial(con_yaml):
    assert isinstance(con_yaml, IndustrialDbscan)


@pytest.mark.parametrize('corrimiento_px, signo', [(0, 0), (40, -1), (-40, 1)])
def test_con_el_yaml_mide_el_desvio(con_yaml, corrimiento_px, signo):
    cfg = con_yaml.config
    resultado = con_yaml.detect(vista(con_yaml, cfg.warp_width / 2 + corrimiento_px))
    assert resultado.detected
    esperado = -corrimiento_px * cfg.lane_width_m / con_yaml.lane_width_px
    assert resultado.lateral_error_m == pytest.approx(esperado, abs=0.03)


def test_con_el_yaml_ve_el_rumbo(con_yaml):
    cfg = con_yaml.config
    assert con_yaml.detect(vista(con_yaml, cfg.warp_width / 2, 60)).heading_error_rad < -0.05
    assert con_yaml.detect(vista(con_yaml, cfg.warp_width / 2, -60)).heading_error_rad > 0.05


def test_la_vista_de_depuracion_dibuja_los_candidatos():
    imagen = con_piso(carril_cenital(ANCHO, ALTO, 50, 150))
    imagen[60:66, 96:104] = 255
    camara, cenital = renderizar(detector(), imagen)
    assert camara.shape == imagen.shape
    assert cenital.shape == (ALTO, ANCHO, 3)
