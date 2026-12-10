"""Geometría del cuadrado con variación de orientación (sin ROS, se prueba con pytest).

Poses [x, y, z (mm), rx, ry, rz (grados)] en base_link, convención Fairino R = Rz·Ry·Rx.
El cuadrado empieza y termina en 'inicio' (una esquina).

Variación de orientación, con s = fracción del perímetro recorrida (0 -> 1):
    Δrx = A · sin(2π·s)      Δry = A · sin(4π·s)      Δrz = A_rz · sin(2π·s)
Los giros se componen sobre los EJES DE LA HERRAMIENTA (R = R0·Rx·Ry·Rz), no se suman
ángulos de Euler. En s = 0 y s = 1 valen 0: la herramienta vuelve a la orientación inicial.
"""
import math

from an5_bridge import cinematica

PLANOS = {'xy': (0, 1), 'xz': (0, 2), 'yz': (1, 2)}

# Posición por defecto del robot real (home), en grados
Q_HOME = [-96.09, -109.57, 113.19, -122.9, -89.58, -129.61]


def variacion(s, amp, amp_rz):
    return (amp * math.sin(2 * math.pi * s),
            amp * math.sin(4 * math.pi * s),
            amp_rz * math.sin(2 * math.pi * s))


def punto_en_cuadrado(s, lado):
    """Desplazamiento (a, b) sobre el contorno para la fracción s del perímetro."""
    d = (s % 1.0) * 4.0 * lado
    if d < lado:
        return d, 0.0
    if d < 2 * lado:
        return lado, d - lado
    if d < 3 * lado:
        return 3 * lado - d, lado
    return 0.0, 4 * lado - d


def puntos_cuadrado(inicio, lado_mm=60.0, plano='xy', puntos_por_lado=6,
                    amp_deg=5.0, amp_rz_deg=0.0):
    """Cuadrado con la pose inicial como esquina. Devuelve [(s, pose), ...] SIN el inicio;
    el último punto es una copia exacta del inicio (cierra el cuadrado)."""
    a, b = PLANOS[plano]
    n = 4 * int(puntos_por_lado)
    puntos = []
    for k in range(1, n + 1):
        s = k / n
        p = list(inicio)
        if k < n:
            da, db = punto_en_cuadrado(s, lado_mm)
            p[a] += da
            p[b] += db
            p[3:] = cinematica.girar_en_herramienta(inicio[3:], *variacion(s, amp_deg, amp_rz_deg))
        puntos.append((s, p))
    return puntos


def inclinacion_deg(inicio, pose):
    """Ángulo real entre la orientación inicial y la de 'pose'."""
    return cinematica.angulo_entre_deg(inicio[3:6], pose[3:6])


def distancia_a_segmento(p, a, b):
    """Distancia (mm) del punto p al segmento a-b (solo x, y, z)."""
    ab = [b[i] - a[i] for i in range(3)]
    ap = [p[i] - a[i] for i in range(3)]
    n2 = sum(v * v for v in ab)
    t = 0.0 if n2 < 1e-12 else max(0.0, min(1.0, sum(ap[i] * ab[i] for i in range(3)) / n2))
    return math.dist(p[:3], [a[i] + t * ab[i] for i in range(3)])


def puntos_circulo(inicio, radio_mm=30.0, plano='xz', n_puntos=24, amp_deg=5.0, amp_rz_deg=0.0,
                   sentido=1):
    """Círculo con la pose inicial sobre el contorno. En xz / yz (verticales) el inicio es el punto
    MÁS BAJO y el centro queda radio_mm por encima (+Z); en xy el centro queda en +Y.
    sentido=+1 arranca hacia el eje positivo (+X o +Y), -1 al revés.
    Devuelve [(s, pose), ...] SIN el inicio; el último punto es una copia exacta del inicio."""
    a, b = PLANOS[plano]
    puntos = []
    for k in range(1, int(n_puntos) + 1):
        s = k / int(n_puntos)
        p = list(inicio)
        if k < int(n_puntos):
            th = 2 * math.pi * s
            p[a] += sentido * radio_mm * math.sin(th)
            p[b] += radio_mm * (1.0 - math.cos(th))
            p[3:] = cinematica.girar_en_herramienta(inicio[3:], *variacion(s, amp_deg, amp_rz_deg))
        puntos.append((s, p))
    return puntos
