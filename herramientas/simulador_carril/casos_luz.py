"""Barrido de luz: cada caso con cada luz y cada configuración de detector.

Uso (desde esta carpeta): python3 casos_luz.py [--filtro texto] [--luces a,b] [--det texto]
Imprime una línea por (pista, luz, detector) y al final una tabla resumen por detector.
"""
import argparse
import math
from multiprocessing import Pool

import luz as L
from sim import correr, Marcas, Seg

P = math.pi


def curva(k, R):
    return [Seg('S', 1.2), Seg(k, P / 2, R), Seg('S', 1.5)]


PISTAS = [
    ('recta, sin piso', [Seg('S', 3.5)], Marcas()),
    ('recta, piso a 5cm', [Seg('S', 3.5)], Marcas(piso_der=0.05)),
    ('recta, piso a los dos lados', [Seg('S', 3.5)], Marcas(piso_der=0.05, piso_izq=0.05)),
    ('curva izq R0.66, piso', curva('L', 0.66), Marcas(piso_der=0.05)),
    ('curva der R0.66, piso', curva('R', 0.66), Marcas(piso_der=0.05)),
]


def hsv(v):
    return (f'HSV V>={v}', dict(detector='hsv_ventanas', lane_cambios=dict(white_hsv_min=[0, 0, v])))


def lad(off, mn, bloque=73):
    return (f'L {off}/{mn}/{bloque}', dict(detector='l_adaptativo', lane_cambios=dict(
        l_offset=off, l_min=mn, l_block_size_px=bloque)))


DETECTORES = [hsv(200), hsv(230), hsv(114), lad(15, 120), lad(20, 77), lad(20, 120),
              lad(25, 150)]
LUCES = {x.nombre: x for x in L.PRESETS}


def uno(arg):
    (pista, segs, marcas), luz, (det_nombre, kw) = arg
    r = correr(f'{pista} | {luz.nombre} | {det_nombre}', segs, marcas, foto=L.foto(luz), fps=15.0, **kw)
    return pista, luz.nombre, det_nombre, r


def linea(pista, luz, det, r):
    n = max(1, r.frames)
    pm = [round(100 * r.modos[k] / n) for k in range(4)]
    estado = 'SALE' if r.salio else ('ok  ' if r.completo else 'corta')
    return (f'{estado} {pista:<28} {luz:<18} {det:<14} max|d|={r.max_abs_d:.2f} '
            f'[2L,1L,PRED,LOST]%={pm} LOST={r.lost_max_s:.1f}s inter={r.inter_streak_max}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--filtro', default='')
    ap.add_argument('--luces', default='')
    ap.add_argument('--det', default='')
    ap.add_argument('--resumen', action='store_true')
    a = ap.parse_args()
    luces = [LUCES[n] for n in a.luces.split(',')] if a.luces else L.PRESETS
    trabajos = [(p, l, d) for p in PISTAS if a.filtro in p[0] for l in luces
                for d in DETECTORES if a.det in d[0]]
    with Pool() as pool:
        res = pool.map(uno, trabajos)
    if not a.resumen:
        for r in res:
            print(linea(*r))
    print('\nResumen: pistas SIN salirse y sin carril perdido > 1 s y sin intersección falsa')
    por = {}
    for pista, luz, det, r in res:
        bien = (not r.salio) and r.lost_max_s <= 1.0 and r.inter_streak_max < 3 and not r.errores
        por.setdefault(det, [0, 0]); por[det][1] += 1; por[det][0] += bien
    for det, (b, n) in por.items():
        print(f'  {det:<14} {b}/{n}')
    print()
    for luz in luces:
        fila = []
        for det in por:
            xs = [r for p, l, d, r in res if l == luz.nombre and d == det]
            fila.append(sum((not r.salio) and r.lost_max_s <= 1.0 and r.inter_streak_max < 3 for r in xs))
        print(f'  {luz.nombre:<18}', ' '.join(f'{v}/{len([1 for p in PISTAS if a.filtro in p[0]])}' for v in fila))
    print('  columnas:', list(por))
