"""Experimento de la skill entender-repo: qué decide el auto frente a un cartel de stop.

Usa la lógica real de bfmc_decision y bfmc_maneuvers con los params.yaml del repositorio.
No necesita ROS ni el auto: el tiempo es simulado. Solo necesita Python 3 y PyYAML.

El mundo es un modelo muy simple: el auto avanza derecho exactamente a la velocidad que
decide, y el detector ve el cartel hasta que el auto lo pasa.

Uso, desde la raíz del repositorio:

    python3 .claude/skills/entender-repo/experimento_decision.py
    python3 .claude/skills/entender-repo/experimento_decision.py --confianza 0.5
    python3 .claude/skills/entender-repo/experimento_decision.py --obstaculo 5 7
"""
import argparse
import math
from pathlib import Path
import sys

import yaml

SRC = Path(__file__).resolve().parents[3] / 'ros2_ws' / 'src'
sys.path[:0] = [str(SRC / 'bfmc_decision'), str(SRC / 'bfmc_maneuvers')]

from bfmc_decision.decision_logic import (  # noqa: E402
    DecisionConfig, DecisionLogic, Drive, HardwareObservation, LaneObservation, SignObservation,
)
from bfmc_maneuvers.strategies.stop import StopParams, StopStrategy  # noqa: E402


def parametros(paquete, nodo):
    """Lee los parámetros de un nodo de su config/params.yaml."""
    texto = (SRC / paquete / 'config' / 'params.yaml').read_text(encoding='utf-8')
    return yaml.safe_load(texto)[nodo]['ros__parameters']


def argumentos():
    parser = argparse.ArgumentParser(description='Qué decide el auto frente a un stop.')
    parser.add_argument('--distancia', type=float, default=2.0, help='distancia inicial [m]')
    parser.add_argument('--confianza', type=float, default=0.9, help='confianza del detector')
    parser.add_argument('--sin-profundidad', action='store_true',
                        help='ve el cartel pero no sabe a qué distancia está')
    parser.add_argument('--obstaculo', type=float, nargs=2, metavar=('DESDE', 'HASTA'),
                        help='el ESP32 informa un obstáculo entre esos segundos')
    parser.add_argument('--cooldown', type=float,
                        help='reemplaza maneuver_cooldown_s solo en este experimento')
    parser.add_argument('--duracion', type=float, default=15.0, help='segundos a simular')
    return parser.parse_args()


def main():
    args = argumentos()
    p_decision = parametros('bfmc_decision', 'decision')
    p_stop = parametros('bfmc_maneuvers', 'maneuvers')['stop']
    crucero = parametros('bfmc_control', 'control')['cruise_speed_mps']

    valores = {campo: p_decision[campo] for campo in DecisionConfig.__dataclass_fields__}
    if args.cooldown is not None:
        valores['maneuver_cooldown_s'] = args.cooldown
    logica = DecisionLogic(DecisionConfig(**valores))

    dt = 1.0 / p_decision['rate_hz']
    distancia, maniobra, anterior = args.distancia, None, None
    print('%7s  %-12s %9s  %12s  %s' % ('t [s]', 'estado', 'vel [m/s]', 'al cartel', 'motivo'))

    for ciclo in range(int(round(args.duracion / dt)) + 1):
        ahora = ciclo * dt
        obstaculo = args.obstaculo is not None and (
            args.obstaculo[0] <= ahora < args.obstaculo[1])
        logica.on_hardware(HardwareObservation(True, False, obstaculo), ahora)
        logica.on_lane(LaneObservation(True, False), ahora)
        logica.on_lane_command(Drive(crucero, 0.0), ahora)
        vista = math.nan if args.sin_profundidad else distancia
        logica.on_signs(
            [SignObservation('stop', args.confianza, vista)] if distancia > 0.0 else [], ahora)

        if maniobra is not None:
            paso = maniobra.tick(ahora)
            logica.on_maneuver_command(Drive(paso.output.speed, paso.output.steering), ahora)
            if paso.finished:
                logica.on_maneuver_result(ahora)
                maniobra = None

        decision = logica.step(ahora)
        if decision.cancel_maneuver:
            maniobra = None
        if decision.maneuver_request is not None:
            maniobra = StopStrategy(StopParams(**p_stop))
            maniobra.start(ahora)
            logica.on_maneuver_goal_response(True, ahora)

        velocidad = decision.command.speed_mps
        fila = (decision.state.name, velocidad, decision.reason)
        if fila != anterior:
            lugar = '%.2f m' % distancia if distancia > 0.0 else 'ya pasó'
            print('%7.2f  %-12s %9.2f  %12s  %s' % (ahora, fila[0], velocidad, lugar, fila[2]))
            anterior = fila
        distancia -= velocidad * dt


if __name__ == '__main__':
    main()
