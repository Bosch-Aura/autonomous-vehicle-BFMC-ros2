"""Tests del filtro de Kalman del carril (lane_kalman.py) y su uso en LaneTracker, sin ROS.

Las mediciones son secuencias sintéticas generadas acá: constantes, con ruido, con un salto
aislado y con huecos, a 30 cuadros por segundo.
"""
import math

from bfmc_lane_detection.lane_detection_logic import LaneResult
from bfmc_lane_detection.lane_kalman import LaneKalman
from bfmc_lane_detection.lane_tracker import (
    LaneTracker, MODE_LOST, MODE_PREDICTED, MODE_TWO_LINES,
)
import numpy as np
import pytest

DT = 1.0 / 30.0
Q = (0.0004, 0.01, 0.25)
R_DOS = (0.0001, 0.0025, 0.25)
R_UNA = (0.0004, 0.01, 1.0)
GATE = 11.34


def filtro():
    return LaneKalman(Q, R_DOS, R_UNA, GATE)


def medicion(d, psi=0.0, kappa=0.0, dos=True):
    return LaneResult(True, d, psi, 1.0, False, left_valid=True, right_valid=dos,
                      curvature=kappa)


SIN_LINEAS = LaneResult(False, 0.0, 0.0, 0.0, False)


def tracker_con_filtro(timeout_s=0.3):
    tracker = LaneTracker(timeout_s)
    tracker.usar_kalman(filtro(), max_std_m=0.1)
    return tracker


# --- el filtro solo ------------------------------------------------------------------------

def test_con_mediciones_constantes_converge_y_la_incertidumbre_baja():
    kf = filtro()
    kf.reiniciar((0.0, 0.0, 0.0), dos_lineas=True)
    inicial = kf.desvio_std_m
    for _ in range(60):
        kf.predecir(DT, 0.3)
        assert kf.corregir((0.05, 0.02, 0.0), dos_lineas=True)
    assert kf.estado == pytest.approx((0.05, 0.02, 0.0), abs=0.005)
    assert kf.desvio_std_m < inicial


def test_con_ruido_el_filtrado_varia_menos_que_lo_medido():
    azar = np.random.default_rng(0)
    medidas = 0.05 + azar.normal(0.0, 0.01, 200)
    kf = filtro()
    kf.reiniciar((medidas[0], 0.0, 0.0), dos_lineas=True)
    filtradas = []
    for d in medidas[1:]:
        kf.predecir(DT, 0.3)
        kf.corregir((d, 0.0, 0.0), dos_lineas=True)
        filtradas.append(kf.estado[0])
    assert np.std(filtradas[50:]) < 0.5 * np.std(medidas[50:])


def test_un_salto_aislado_de_20_cm_se_descarta_y_no_mueve_la_estimacion():
    kf = filtro()
    kf.reiniciar((0.0, 0.0, 0.0), dos_lineas=True)
    for _ in range(30):
        kf.predecir(DT, 0.3)
        kf.corregir((0.0, 0.0, 0.0), dos_lineas=True)
    kf.predecir(DT, 0.3)
    assert kf.corregir((0.20, 0.0, 0.0), dos_lineas=True) is False
    assert kf.estado[0] == pytest.approx(0.0, abs=0.005)


def test_sin_mediciones_predice_con_el_avance_y_la_incertidumbre_crece():
    kf = filtro()
    kf.reiniciar((0.0, 0.1, 0.0), dos_lineas=True)
    incertidumbres = [kf.desvio_std_m]
    for _ in range(5):
        kf.predecir(DT, 0.3)
        incertidumbres.append(kf.desvio_std_m)
    # d' = d + v·dt·psi en cada cuadro: 5 cuadros a 0,3 m/s con 0,1 rad.
    assert kf.estado[0] == pytest.approx(5 * 0.3 * DT * 0.1)
    assert incertidumbres == sorted(incertidumbres)
    assert incertidumbres[-1] > incertidumbres[0]


def test_con_una_linea_la_medicion_pesa_menos():
    con_dos, con_una = filtro(), filtro()
    for kf in (con_dos, con_una):
        kf.reiniciar((0.0, 0.0, 0.0), dos_lineas=True)
    con_dos.corregir((0.02, 0.0, 0.0), dos_lineas=True)
    con_una.corregir((0.02, 0.0, 0.0), dos_lineas=False)
    assert 0.0 < con_una.estado[0] < con_dos.estado[0]


@pytest.mark.parametrize('q, r_dos, r_una, gate', [
    ((0.0, 0.01, 0.25), R_DOS, R_UNA, GATE),
    (Q, (0.0001, 0.0025), R_UNA, GATE),
    (Q, R_DOS, R_UNA, 0.0),
])
def test_parametros_invalidos_se_rechazan(q, r_dos, r_una, gate):
    with pytest.raises(ValueError):
        LaneKalman(q, r_dos, r_una, gate)


# --- en el tracker -------------------------------------------------------------------------

def test_sin_filtro_el_tracker_se_comporta_como_antes():
    tracker = LaneTracker(0.3)
    estado = tracker.update(medicion(0.05, kappa=0.4), 10.0)
    assert (estado.lateral_error_m, estado.curvature) == (0.05, 0.4)


def test_con_filtro_un_salto_aislado_no_llega_a_lo_publicado():
    tracker = tracker_con_filtro()
    for i in range(30):
        tracker.update(medicion(0.0), 10.0 + i * DT, 0.3)
    estado = tracker.update(medicion(0.20), 10.0 + 30 * DT, 0.3)
    assert estado.mode == MODE_TWO_LINES
    assert estado.lateral_error_m == pytest.approx(0.0, abs=0.005)


def test_con_filtro_en_predicho_sigue_la_prediccion_y_baja_la_confianza():
    tracker = tracker_con_filtro()
    for i in range(30):
        tracker.update(medicion(0.0, psi=0.1), 10.0 + i * DT, 0.3)
    antes = tracker.update(medicion(0.0, psi=0.1), 11.0, 0.3)
    despues = tracker.update(SIN_LINEAS, 11.0 + 5 * DT, 0.3)
    assert despues.mode == MODE_PREDICTED
    assert despues.lateral_error_m > antes.lateral_error_m      # avanzó con el rumbo
    assert despues.confidence < antes.confidence


def test_con_filtro_al_salir_de_perdido_con_dos_lineas_se_reinicia():
    tracker = tracker_con_filtro()
    tracker.update(medicion(0.0), 10.0, 0.3)
    assert tracker.update(SIN_LINEAS, 11.0, 0.3).mode == MODE_LOST
    estado = tracker.update(medicion(0.15), 11.03, 0.3)
    assert estado.lateral_error_m == pytest.approx(0.15)       # arranca de la medición


def test_con_filtro_si_descarta_mediciones_por_mas_del_plazo_se_reinicia():
    # La realidad cambió de golpe (por ejemplo, después de una intersección): sin
    # reiniciar, el filtro quedaría aferrado a su estimación vieja para siempre.
    tracker = tracker_con_filtro(timeout_s=0.3)
    for i in range(30):
        tracker.update(medicion(0.0), 10.0 + i * DT, 0.0)
    instante = 10.0 + 30 * DT
    estado = None
    for i in range(15):                                          # 0,5 s de saltos
        estado = tracker.update(medicion(0.20), instante + i * DT, 0.0)
    assert estado.lateral_error_m == pytest.approx(0.20, abs=0.01)


def test_con_filtro_olvidar_previas_tambien_reinicia_el_filtro():
    tracker = tracker_con_filtro()
    tracker.update(medicion(0.0), 10.0, 0.3)
    tracker.olvidar_previas()
    assert tracker.update(medicion(0.12), 10.03, 0.3).lateral_error_m == pytest.approx(0.12)


# --- giro propio del auto (2026-11-17, docs/ANALISIS-CARRIL-Y-CONTROL.md) ------------------

L = 0.26          # distancia entre ejes [m]
X_REF = 0.58      # del eje trasero a la fila de medición [m]


def filtro_con_giro():
    return LaneKalman(Q, R_DOS, R_UNA, GATE, wheelbase_m=L, x_ref_m=X_REF)


def test_al_girar_a_la_izquierda_el_carril_se_ve_mas_a_la_derecha():
    kf = filtro_con_giro()
    kf.reiniciar((0.0, 0.0, 0.0), dos_lineas=True)
    kf.predecir(DT, 0.3, 0.2)
    giro_auto = 0.3 * DT * np.tan(0.2) / L
    assert kf.estado[1] == pytest.approx(-giro_auto)
    assert kf.estado[0] == pytest.approx(-X_REF * giro_auto)


def test_sin_distancia_entre_ejes_el_giro_no_cambia_la_prediccion():
    sin_giro, con_cero = filtro(), LaneKalman(Q, R_DOS, R_UNA, GATE, wheelbase_m=0.0)
    for kf, giro in ((sin_giro, 0.0), (con_cero, 0.3)):
        kf.reiniciar((0.02, 0.1, 0.5), dos_lineas=True)
        kf.predecir(DT, 0.3, giro)
    assert con_cero.estado == pytest.approx(sin_giro.estado)


def test_siguiendo_una_curva_las_mediciones_buenas_no_se_descartan():
    # El auto recorre una curva de 0,5 m de radio centrado: el carril se ve siempre igual.
    kappa = 2.0
    giro = np.arctan(L * kappa)
    z = (0.5 * kappa * X_REF ** 2, kappa * X_REF, kappa)
    kf = filtro_con_giro()
    kf.reiniciar(z, dos_lineas=True)
    aceptadas = []
    for _ in range(90):
        kf.predecir(DT, 0.3, giro)
        aceptadas.append(kf.corregir(z, dos_lineas=True))
    assert all(aceptadas)
    assert kf.estado == pytest.approx(z, abs=0.01)


@pytest.mark.parametrize('ancho, x_ref', [(-0.1, 0.5), (0.26, -0.1)])
def test_distancias_negativas_se_rechazan(ancho, x_ref):
    with pytest.raises(ValueError):
        LaneKalman(Q, R_DOS, R_UNA, GATE, wheelbase_m=ancho, x_ref_m=x_ref)


def test_una_medicion_descartada_no_se_guarda_para_buscar_cerca():
    # Saltar al carril de al lado (0,38 m) es imposible en un cuadro: el filtro lo descarta y
    # la búsqueda del cuadro siguiente sigue arrancando de las líneas buenas.
    tracker = tracker_con_filtro(timeout_s=1.0)
    buenas = ((0.0, 0.0, 170.0), (0.0, 0.0, 474.0))
    vecino = ((0.0, 0.0, 474.0), (0.0, 0.0, 778.0))
    for i in range(30):
        tracker.update(LaneResult(True, 0.0, 0.0, 1.0, False, left_valid=True, right_valid=True,
                                  left_fit=buenas[0], right_fit=buenas[1]), 10.0 + i * DT, 0.3)
    instante = 10.0 + 30 * DT
    tracker.update(LaneResult(True, -0.38, 0.0, 1.0, False, left_valid=True, right_valid=True,
                              left_fit=vecino[0], right_fit=vecino[1]), instante, 0.3)
    assert tracker.previas(instante) == buenas


# --- incertidumbre de la curvatura (A2-158) ------------------------------------------------

def test_sin_filtro_la_incertidumbre_de_la_curvatura_es_nan():
    assert math.isnan(LaneTracker(0.3).update(medicion(0.0, kappa=1.0), 10.0).curvature_std)


def test_la_incertidumbre_de_la_curvatura_crece_con_una_linea_y_mas_al_predecir():
    tracker = tracker_con_filtro(timeout_s=1.0)
    t = 10.0
    for _ in range(90):
        t += DT
        dos = tracker.update(medicion(0.0, kappa=1.5), t, 0.3).curvature_std
    for _ in range(90):
        t += DT
        una = tracker.update(medicion(0.0, kappa=1.5, dos=False), t, 0.3).curvature_std
    for _ in range(15):
        t += DT
        predicho = tracker.update(SIN_LINEAS, t, 0.3)
    assert predicho.mode == MODE_PREDICTED
    assert dos < una < 0.4 < predicho.curvature_std


def test_perdido_la_incertidumbre_de_la_curvatura_es_nan():
    tracker = tracker_con_filtro()
    tracker.update(medicion(0.0), 10.0, 0.3)
    estado = tracker.update(SIN_LINEAS, 11.0, 0.3)
    assert estado.mode == MODE_LOST and math.isnan(estado.curvature_std)


# --- resguardos: salto de desvío imposible y curvatura sin mediciones --------------------
# Grabación del 2026-12-09 18:25: al salir de una curva el desvío saltó 16 cm y el filtro lo
# aceptó porque venía con incertidumbre grande; en la senda peatonal sostuvo una curvatura
# vieja que llevó el giro al lado equivocado.

def filtro_con_resguardos(**cambios):
    valores = {'max_jump_m': 0.08, 'curvature_hold_s': 0.3, 'curvature_decay_s': 0.3}
    valores.update(cambios)
    return LaneKalman(Q, R_DOS, R_UNA, GATE, **valores)


def test_con_incertidumbre_grande_un_salto_de_16_cm_se_descarta_igual():
    kf = filtro_con_resguardos()
    kf.reiniciar((0.04, 0.3, 0.85), True)
    for _ in range(180):                      # 6 s solo prediciendo: la incertidumbre crece
        kf.predecir(DT, 0.0)                  # tanto que la compuerta de Mahalanobis lo deja
    assert not kf.corregir((-0.12, 0.3, 0.85), True)
    assert kf.estado[0] == pytest.approx(0.04)


def test_sin_el_limite_de_salto_la_misma_medicion_se_acepta():
    kf = filtro_con_resguardos(max_jump_m=0.0)
    kf.reiniciar((0.04, 0.3, 0.85), True)
    for _ in range(180):
        kf.predecir(DT, 0.0)
    assert kf.corregir((-0.12, 0.3, 0.85), True)


def test_un_cambio_de_desvio_chico_pasa_el_limite_de_salto():
    kf = filtro_con_resguardos()
    kf.reiniciar((0.0, 0.0, 0.0), True)
    kf.predecir(DT, 0.0)
    assert kf.corregir((0.03, 0.0, 0.0), True)


def test_sin_mediciones_la_curvatura_se_sostiene_y_despues_decae_a_cero():
    kf = filtro_con_resguardos()
    kf.reiniciar((0.0, 0.0, 1.0), True)
    for _ in range(int(round(0.3 / DT))):        # dentro del plazo: se sostiene
        kf.predecir(DT, 0.0)
    assert kf.estado[2] == pytest.approx(1.0)
    for _ in range(int(round(0.3 / DT))):        # una constante de tiempo después
        kf.predecir(DT, 0.0)
    assert kf.estado[2] == pytest.approx(math.exp(-1.0), rel=0.02)
    for _ in range(60):
        kf.predecir(DT, 0.0)
    assert abs(kf.estado[2]) < 0.01


def test_una_medicion_aceptada_vuelve_a_contar_el_plazo_de_la_curvatura():
    kf = filtro_con_resguardos()
    kf.reiniciar((0.0, 0.0, 1.0), True)
    for _ in range(int(round(0.25 / DT))):
        kf.predecir(DT, 0.0)
    assert kf.corregir((0.0, 0.0, 1.0), True)
    for _ in range(int(round(0.25 / DT))):
        kf.predecir(DT, 0.0)
    assert kf.estado[2] == pytest.approx(1.0, abs=0.02)


def test_sin_decaimiento_la_curvatura_se_sostiene_como_antes():
    kf = filtro_con_resguardos(curvature_decay_s=0.0)
    kf.reiniciar((0.0, 0.0, 1.0), True)
    for _ in range(60):
        kf.predecir(DT, 0.0)
    assert kf.estado[2] == pytest.approx(1.0)


@pytest.mark.parametrize('cambio', [
    {'max_jump_m': -0.1}, {'curvature_hold_s': -0.1}, {'curvature_decay_s': -0.1},
])
def test_resguardos_negativos_se_rechazan(cambio):
    with pytest.raises(ValueError):
        filtro_con_resguardos(**cambio)
