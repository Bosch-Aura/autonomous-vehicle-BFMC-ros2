"""Tests de las filas que escribe el registrador del ESP32 (sin ROS)."""
from types import SimpleNamespace

from bfmc_hardware_bridge.registrador import ArchivoCsv, fila, valor


def test_un_nan_queda_vacio_y_un_booleano_como_0_o_1():
    estado = SimpleNamespace(cmd_age_s=float('nan'), cmd_stale=True, speed_pwm=214)
    assert valor(estado, 'cmd_age_s') == ''
    assert valor(estado, 'cmd_stale') == 1
    assert valor(estado, 'speed_pwm') == 214


def test_un_campo_que_falta_queda_vacio():
    assert valor(SimpleNamespace(), 'stopped_by') == ''


def test_la_fila_empieza_con_las_dos_horas():
    resultado = fila(0.0, 12.3456, SimpleNamespace(data='EVENT:SYSTEM_READY'), ('data',))
    assert resultado[1] == '12.346'
    assert resultado[2] == 'EVENT:SYSTEM_READY'
    assert len(resultado[0]) == len('2026-12-09 01:42:51.123')


def test_el_csv_se_escribe_con_encabezado(tmp_path):
    ruta = tmp_path / 'x.csv'
    archivo = ArchivoCsv(str(ruta), ['linea'])
    archivo.escribir(['a', 'b', 'EVENT:STOPPED_BY:SYS_STOP'])
    archivo.cerrar()
    assert ruta.read_text(encoding='utf-8').splitlines() == [
        'hora,t_ros,linea', 'a,b,EVENT:STOPPED_BY:SYS_STOP']
