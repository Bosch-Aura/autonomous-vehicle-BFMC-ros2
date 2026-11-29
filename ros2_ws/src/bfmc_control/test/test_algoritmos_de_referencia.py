"""Tests de los algoritmos de referencia: industrial_hibrido y stanley, sin ROS.

El contrato común (signos, tope, velocidad, curva imposible) ya lo prueba
test_algoritmos.py para todo el REGISTRO. Acá se prueban sus cuentas propias: el módulo
geométrico y la cadena filtro → zona muerta → PID → suavizado del informe de Ingeniería
Industrial (5.2.4.6), y la ley de Stanley en el eje delantero (informe 4.7.4).
"""
import math

from bfmc_control.algoritmos.industrial_hibrido import direccion_futura, IndustrialHibrido
from bfmc_control.algoritmos.stanley import errores_en_el_eje_delantero
from bfmc_control.control_logic import ControlConfig, ControlLogic
import pytest
from test_algoritmos import carril, configuracion, PP, REFERENCIA_M

# Solo el proporcional, sin filtros ni zona muerta: el giro es kp · e.
SOLO_P = {'industrial_kp': 1.0, 'industrial_ki': 0.0, 'industrial_kd': 0.0,
          'industrial_deadband_rad': 0.0, 'industrial_input_alpha': 1.0,
          'industrial_output_alpha': 1.0}
LD = 0.30
# Del eje delantero a la fila de medición (negativo: la fila está adelante).
S_EJE = (PP.wheelbase_m - PP.camera_to_rear_axle_m) - REFERENCIA_M


def industrial(**cambios):
    return ControlLogic(configuracion('industrial_hibrido', **{**SOLO_P, **cambios}))


def stanley(**cambios):
    return ControlLogic(configuracion('stanley', **cambios))


# --- industrial_hibrido: módulo geométrico ---------------------------------------------------

def test_en_una_recta_alineada_la_direccion_futura_es_cero():
    assert direccion_futura(carril(lateral=0.1), 0.0, LD) == pytest.approx(0.0)


def test_la_direccion_futura_es_el_rumbo_en_una_recta():
    assert direccion_futura(carril(rumbo=0.2), 0.0, LD) == pytest.approx(0.2)


def test_la_direccion_futura_ve_la_curva_que_viene():
    # θC = atan2(κ·Ld²/2, Ld) = atan(κ·Ld/2).
    assert direccion_futura(carril(), 1.5, LD) == pytest.approx(math.atan(1.5 * LD / 2))
    assert direccion_futura(carril(), -1.5, LD) < 0.0


def test_el_error_junta_la_direccion_futura_y_el_desvio():
    cfg = configuracion('industrial_hibrido', industrial_lateral_gain=2.0)
    error = IndustrialHibrido().error_geometrico(cfg, carril(lateral=0.05, rumbo=0.1), 0.0)
    assert error == pytest.approx(0.1 + 2.0 * 0.05)


def test_con_solo_proporcional_el_giro_es_kp_por_el_error():
    salida = industrial(industrial_kp=0.8).update(carril(lateral=0.05, rumbo=0.1), now=0.0)
    assert salida.steering_rad == pytest.approx(0.8 * (0.1 + 1.5 * 0.05))


def test_un_error_menor_que_la_zona_muerta_no_gira():
    logica = industrial(industrial_deadband_rad=0.05)
    assert logica.update(carril(rumbo=0.04), now=0.0).steering_rad == 0.0
    assert logica.update(carril(rumbo=0.06), now=0.05).steering_rad > 0.0


def test_con_una_sola_linea_no_usa_la_curvatura():
    con_curva = industrial().update(carril(curvatura=2.0, confianza=0.5), 0.0).steering_rad
    assert con_curva == pytest.approx(0.0)


# --- industrial_hibrido: regulación ----------------------------------------------------------

def test_el_integral_corrige_un_error_persistente_y_tiene_tope():
    logica = industrial(industrial_kp=0.0, industrial_ki=1.0,
                        industrial_integral_limit_rad=0.05)
    giros = [logica.update(carril(rumbo=0.1), now=0.05 * paso).steering_rad
             for paso in range(40)]
    assert giros[0] == 0.0
    assert giros[3] == pytest.approx(0.1 * 0.15)
    assert giros[-1] == pytest.approx(0.05)       # anti-windup: no pasa del tope


def test_el_derivativo_frena_un_error_que_crece():
    logica = industrial(industrial_kp=0.0, industrial_kd=0.1)
    logica.update(carril(rumbo=0.0), now=0.0)
    assert logica.update(carril(rumbo=0.1), now=0.1).steering_rad == pytest.approx(0.1)


def test_el_filtro_de_entrada_suaviza_un_salto():
    logica = industrial(industrial_input_alpha=0.5)
    logica.update(carril(rumbo=0.0), now=0.0)
    assert logica.update(carril(rumbo=0.2), now=0.05).steering_rad == pytest.approx(0.1)


def test_el_suavizado_de_la_salida_promedia_con_la_anterior():
    logica = industrial(industrial_output_alpha=0.25)
    logica.update(carril(rumbo=0.0), now=0.0)
    assert logica.update(carril(rumbo=0.2), now=0.05).steering_rad == pytest.approx(0.05)


def test_perder_el_carril_descarga_el_integral():
    logica = industrial(industrial_kp=0.0, industrial_ki=1.0, industrial_integral_limit_rad=1.0)
    for paso in range(10):
        logica.update(carril(rumbo=0.1), now=0.05 * paso)
    logica.update(carril(confianza=0.0), now=0.5)
    assert logica.algoritmo._integral == 0.0


def test_una_pausa_larga_reinicia_el_integral():
    logica = industrial(industrial_kp=0.0, industrial_ki=1.0, industrial_integral_limit_rad=1.0)
    for paso in range(10):
        logica.update(carril(rumbo=0.1), now=0.05 * paso)
    assert logica.update(carril(rumbo=0.1), now=10.0).steering_rad == pytest.approx(0.0)


# --- stanley ---------------------------------------------------------------------------------

def test_los_errores_se_llevan_al_eje_delantero():
    cfg = configuracion('stanley')
    desvio, rumbo = errores_en_el_eje_delantero(cfg, carril(lateral=0.05, rumbo=0.1), 0.0)
    assert desvio == pytest.approx(0.05 + 0.1 * S_EJE)
    assert rumbo == pytest.approx(0.1)


def test_sobre_un_arco_centrado_gira_lo_que_pide_la_curva():
    # El auto va sobre el centro de un arco de curvatura κ: en la fila de medición, a D del
    # eje delantero, el centro está a κD²/2 y con rumbo κD. En el eje los dos errores son 0.
    kappa, distancia = 1.0, -S_EJE
    lane = carril(lateral=kappa * distancia ** 2 / 2, rumbo=kappa * distancia, curvatura=kappa)
    giro = stanley().update(lane, now=0.0).steering_rad
    assert giro == pytest.approx(math.atan(PP.wheelbase_m * kappa), abs=1e-9)


def test_sin_termino_de_regimen_es_la_forma_del_informe():
    cfg = configuracion('stanley', stanley_ff_gain=0.0)
    giro = ControlLogic(cfg).update(carril(lateral=0.05, rumbo=0.1), now=0.0).steering_rad
    desvio = 0.05 + 0.1 * S_EJE
    assert giro == pytest.approx(0.1 + math.atan(2.5 * desvio / (0.1 + 0.3)))


def test_a_mas_velocidad_corrige_menos_el_desvio():
    lento = stanley(cruise_speed_mps=0.2).update(carril(lateral=0.05), 0.0).steering_rad
    rapido = stanley(cruise_speed_mps=0.6).update(carril(lateral=0.05), 0.0).steering_rad
    assert lento > rapido > 0.0


def test_stanley_sin_los_datos_del_auto_se_rechaza():
    with pytest.raises(ValueError, match='stanley'):
        configuracion('stanley', pure_pursuit=None, curvature_ff_gain=0.0)


# --- configuración ---------------------------------------------------------------------------

@pytest.mark.parametrize('cambio', [
    {'industrial_lookahead_m': 0.0}, {'industrial_lateral_gain': -1.0},
    {'industrial_kp': -1.0}, {'industrial_deadband_rad': -0.1},
    {'industrial_input_alpha': 0.0}, {'industrial_output_alpha': 1.5},
    {'stanley_k': -1.0}, {'stanley_softening_mps': 0.0}, {'stanley_ff_gain': -1.0},
])
def test_una_configuracion_invalida_se_rechaza(cambio):
    with pytest.raises(ValueError):
        configuracion('pid', **cambio)


def test_los_algoritmos_de_referencia_no_son_el_de_por_defecto():
    assert ControlConfig.__dataclass_fields__['algorithm'].default == 'pid'
