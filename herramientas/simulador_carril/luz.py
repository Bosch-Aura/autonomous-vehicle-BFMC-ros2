"""Imagen con luz para el simulador: la misma pista de sim.py, pero con colores y brillos.

sim.render() devuelve la vista cenital en blanco y negro puro. Esto devuelve una imagen BGR
como la vería la cámara: asfalto oscuro, línea clara, piso claro afuera de la pista, y encima
exposición, gamma, gradiente de luz, sombras, reflejos, desenfoque y ruido. Se pasa a `correr`
con `foto=Luz(...)`, y el detector (HSV o L adaptativo) segmenta por color como en el auto.

Los tonos salen de cuadros reales (grabación del 2026-11-17 con poca luz y video del entorno
con luz del 2026-11-18). Es una APROXIMACIÓN: sirve para comparar detectores y parámetros bajo
la misma luz, no para fijar el valor final de un umbral.
Límite: la segmentación corre sobre la vista cenital, no sobre la imagen en perspectiva de la
cámara; los parámetros en píxeles del L adaptativo (`l_block_size_px`) son aproximados.
"""
import math
from dataclasses import dataclass, field, replace

import cv2
import numpy as np

import sim


@dataclass
class Luz:
    nombre: str = 'poca luz'
    asfalto: tuple = (55, 55, 55)         # BGR del asfalto
    linea: tuple = (175, 175, 175)        # BGR de la línea pintada
    piso: tuple = (150, 153, 156)         # BGR del piso de afuera (solo si Marcas.piso_*)
    ganancia: float = 1.0                 # exposición: multiplica todo
    gamma: float = 1.0
    gradiente: float = 0.0                # +-: más luz lejos (+) o cerca (-), fracción
    sombras: list = field(default_factory=list)   # [(s, d, radio_m, factor)]
    reflejos: list = field(default_factory=list)  # [(s, d, radio_m, suma 0-255)]
    desenfoque_px: float = 1.0
    ruido: float = 2.0                    # desvío estándar
    semilla: int = 0


# Tonos medidos: poca luz (grabación 2026-11-17): asfalto ~55, línea ~175. Con luz (video del
# 2026-11-18): asfalto BGR (67, 65, 62), línea saturada (~255), piso BGR (195, 201, 207).
POCA = Luz('poca luz')  # piso gris medio (sin medir: no se veía piso)
CON_LUZ = Luz('con luz', asfalto=(67, 65, 62), linea=(255, 255, 255), piso=(195, 201, 207))
LUZ_FUERTE = Luz('luz fuerte', asfalto=(80, 78, 74), linea=(255, 255, 255), piso=(225, 230, 235),
                 ganancia=1.1)
SOL_DIRECTO = Luz('sol directo', asfalto=(95, 93, 88), linea=(255, 255, 255), piso=(240, 244, 248),
                  ganancia=1.2, gradiente=0.2)
PENUMBRA = Luz('penumbra', asfalto=(35, 35, 35), linea=(120, 120, 120), piso=(120, 124, 128))
MIXTA = Luz('con luz + sombra', asfalto=(67, 65, 62), linea=(255, 255, 255), piso=(195, 201, 207),
            sombras=[(2.0, 0.0, 0.35, 0.45)])
REFLEJO = Luz('con luz + reflejo', asfalto=(67, 65, 62), linea=(255, 255, 255), piso=(195, 201, 207),
              reflejos=[(2.2, -0.10, 0.07, 150)])
PRESETS = [POCA, CON_LUZ, LUZ_FUERTE, SOL_DIRECTO, PENUMBRA, MIXTA, REFLEJO]


def _campo(track, pose):
    X0, Y0, th = pose
    c, s_ = math.cos(th), math.sin(th)
    X = X0 + sim.PX_X * c - sim.PX_Y * s_
    Y = Y0 + sim.PX_X * s_ + sim.PX_Y * c
    return track.sd(X, Y)


def imagen(luz: Luz, track, marcas, pose, t):
    """Imagen BGR (uint8) de la vista cenital con la luz dada."""
    # Líneas y demás marcas (sin el piso blanco en blanco puro: el piso lo pone la luz).
    base = sim.render(track, replace(marcas, piso_der=None, piso_izq=None), pose, t)
    if not base.any():
        return base                       # cuadro ciego
    mascara = base[:, :, 0] > 0
    S, D = _campo(track, pose)
    w = sim.LANE_W
    piso = np.zeros(S.shape, bool)
    if marcas.piso_der is not None:
        piso |= D < -w / 2 - marcas.piso_der
    if marcas.piso_izq is not None:
        piso |= D > 1.5 * w + marcas.piso_izq
    albedo = np.empty(S.shape + (3,), np.float32)
    albedo[:] = luz.asfalto
    albedo[piso] = luz.piso
    albedo[mascara] = luz.linea
    if luz.desenfoque_px > 0:
        albedo = cv2.GaussianBlur(albedo, (0, 0), luz.desenfoque_px)
    # Iluminación: gradiente a lo largo de la vista y sombras.
    ilum = np.ones(S.shape, np.float32)
    if luz.gradiente:
        ilum *= 1.0 + luz.gradiente * (sim.PX_X - sim.PX_X.mean()) / max(np.ptp(sim.PX_X), 1e-6)
    for s0, d0, r, f in luz.sombras:
        dentro = ((S - s0) ** 2 + (D - d0) ** 2) < r * r
        ilum[dentro] *= f
    img = albedo * ilum[..., None] * luz.ganancia
    for s0, d0, r, suma in luz.reflejos:
        g = np.exp(-(((S - s0) ** 2 + (D - d0) ** 2) / (2 * (r / 2) ** 2)))
        img += (suma * g)[..., None]
    img = np.clip(img, 0, 255)
    if luz.gamma != 1.0:
        img = 255.0 * (img / 255.0) ** luz.gamma
    if luz.ruido > 0:
        img += np.random.default_rng(luz.semilla + int(t * 1000)).normal(0, luz.ruido, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def foto(luz: Luz):
    """Función `foto` para sim.correr(..., foto=foto(luz))."""
    return lambda track, marcas, pose, t: imagen(luz, track, marcas, pose, t)
