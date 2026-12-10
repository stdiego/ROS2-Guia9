"""Procesado de rutas enseñadas a mano (sin ROS; se prueba con pytest).

Una ruta es una lista de poses [x, y, z (mm), rx, ry, rz (grados)] en base_link (convención Fairino).
"""
import csv
import math

import numpy as np

from an5_bridge import cinematica

CAMPOS_POSE = ['x', 'y', 'z', 'rx', 'ry', 'rz']
CAMPOS_Q = ['q1', 'q2', 'q3', 'q4', 'q5', 'q6']
EJES = {'xy': 2, 'xz': 1, 'yz': 0}          # índice del eje perpendicular a cada plano


# ---------------------------------------------------------------- archivos
def leer(ruta_csv):
    """Devuelve (poses, qs). qs es None si el archivo no tiene q1..q6."""
    with open(ruta_csv, newline='') as f:
        filas = list(csv.DictReader(f))
    if not filas:
        raise ValueError(f'{ruta_csv} no tiene puntos.')
    poses = [[float(r[k]) for k in CAMPOS_POSE] for r in filas]
    qs = [[float(r[k]) for k in CAMPOS_Q] for r in filas] if 'q1' in filas[0] else None
    if not all(math.isfinite(v) for p in poses for v in p):
        raise ValueError(f'{ruta_csv} tiene valores no numéricos.')
    return poses, qs


def escribir(ruta_csv, poses):
    with open(ruta_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['punto'] + CAMPOS_POSE)
        for i, p in enumerate(poses, 1):
            w.writerow([i] + [round(float(v), 4) for v in p])


# ---------------------------------------------------------------- orientación
def interpolar(a, b, t):
    """Pose intermedia: posición lineal y orientación por el giro más corto (slerp)."""
    qa = np.array(cinematica.rpy_deg_a_cuaternion(*a[3:]))
    qb = np.array(cinematica.rpy_deg_a_cuaternion(*b[3:]))
    d = float(qa @ qb)
    if d < 0:
        qb, d = -qb, -d
    if d > 0.9995:
        q = qa + t * (qb - qa)
    else:
        th = math.acos(d)
        q = (math.sin((1 - t) * th) * qa + math.sin(t * th) * qb) / math.sin(th)
    q = q / np.linalg.norm(q)
    return ([a[i] + (b[i] - a[i]) * t for i in range(3)]
            + list(cinematica.cuaternion_a_rpy_deg(*q)))


def distancia(a, b):
    """(mm, grados) entre dos poses."""
    return math.dist(a[:3], b[:3]), cinematica.angulo_entre_deg(a[3:], b[3:])


# ---------------------------------------------------------------- limpieza
def quitar_repetidos(poses, min_mm=2.0, min_deg=1.0):
    """Quita las pausas: puntos que casi no cambian respecto al anterior conservado."""
    sal = [list(poses[0])]
    for p in poses[1:]:
        d, a = distancia(sal[-1], p)
        if d >= min_mm or a >= min_deg:
            sal.append(list(p))
    if len(sal) > 1 and sal[-1] != list(poses[-1]):
        sal[-1] = list(poses[-1])                       # el final enseñado se conserva
    return sal


def suavizar(poses, ventana=3):
    """Media móvil (reduce el temblor de la mano). Los extremos no cambian."""
    if ventana < 3 or len(poses) < 3:
        return [list(p) for p in poses]
    m = int(ventana) // 2
    sal = [list(poses[0])]
    for i in range(1, len(poses) - 1):
        k = min(m, i, len(poses) - 1 - i)               # ventana simétrica cerca de los extremos
        grupo = poses[i - k:i + k + 1]
        pos = [sum(g[j] for g in grupo) / len(grupo) for j in range(3)]
        quats = [np.array(cinematica.rpy_deg_a_cuaternion(*g[3:])) for g in grupo]
        ref = quats[k]
        q = sum(v if v @ ref >= 0 else -v for v in quats)
        q = q / np.linalg.norm(q)
        sal.append(pos + list(cinematica.cuaternion_a_rpy_deg(*q)))
    sal.append(list(poses[-1]))
    return sal


def _dist_segmento(p, a, b):
    p, a, b = np.array(p[:3]), np.array(a[:3]), np.array(b[:3])
    ab = b - a
    n = float(ab @ ab)
    t = 0.0 if n < 1e-12 else min(1.0, max(0.0, float((p - a) @ ab) / n))
    return float(np.linalg.norm(p - a - t * ab))


def simplificar(poses, tol_mm=3.0, tol_deg=3.0):
    """Ajuste a tramos RECTOS (Ramer-Douglas-Peucker): conserva solo los vértices necesarios
    para que la ruta no se aleje más de tol_mm ni gire más de tol_deg de lo interpolado."""
    if len(poses) < 3:
        return [list(p) for p in poses]
    conservar = {0, len(poses) - 1}
    pila = [(0, len(poses) - 1)]
    while pila:
        i, j = pila.pop()
        peor, k_peor = 1.0, None
        for k in range(i + 1, j):
            t = (k - i) / (j - i)
            e = max(_dist_segmento(poses[k], poses[i], poses[j]) / tol_mm,
                    cinematica.angulo_entre_deg(interpolar(poses[i], poses[j], t)[3:], poses[k][3:]) / tol_deg)
            if e > peor:
                peor, k_peor = e, k
        if k_peor is not None:
            conservar.add(k_peor)
            pila += [(i, k_peor), (k_peor, j)]
    return [list(poses[k]) for k in sorted(conservar)]


def remuestrear(poses, paso_mm=10.0, paso_deg=5.0):
    """Intercala puntos para que ningún tramo supere paso_mm ni paso_deg."""
    sal = [list(poses[0])]
    for a, b in zip(poses, poses[1:]):
        d, ang = distancia(a, b)
        n = max(1, math.ceil(max(d / paso_mm, ang / paso_deg) - 1e-9))
        sal += [interpolar(a, b, k / n) for k in range(1, n)] + [list(b)]
    return sal


# ---------------------------------------------------------------- proyección y círculo
def plano_ajustado(poses):
    """Plano de mínimos cuadrados: (centro, u, v, normal)."""
    P = np.array([p[:3] for p in poses])
    c = P.mean(axis=0)
    _, s, vt = np.linalg.svd(P - c)
    if len(poses) < 3 or s[1] < 1e-6:
        raise ValueError('Los puntos están en línea recta: no definen un plano.')
    return c, vt[0], vt[1], vt[2]


def proyectar(poses, plano='ninguno'):
    """xy | xz | yz: el eje perpendicular toma el valor del PRIMER punto.
    ajuste: plano que mejor se ajusta a la ruta. La orientación no cambia."""
    if plano == 'ninguno':
        return [list(p) for p in poses]
    if plano in EJES:
        e = EJES[plano]
        return [[poses[0][i] if i == e else p[i] for i in range(6)] for p in poses]
    if plano != 'ajuste':
        raise ValueError(f'plano desconocido: {plano}')
    c, _, _, n = plano_ajustado(poses)
    return [list(np.array(p[:3]) - float((np.array(p[:3]) - c) @ n) * n) + list(p[3:]) for p in poses]


def ajustar_circulo(poses, plano='ajuste', n_puntos=24, cobertura_min_deg=270.0):
    """Círculo de mínimos cuadrados en el plano pedido. Empieza y termina en el punto del círculo
    más cercano al primer punto grabado, en el mismo sentido y con la orientación del primero.
    Devuelve (poses, info). Falla si lo grabado cubre menos de cobertura_min_deg."""
    if len(poses) < 6:
        raise ValueError('Se necesitan al menos 6 puntos para ajustar un círculo.')
    plano = 'ajuste' if plano == 'ninguno' else plano
    if plano == 'ajuste':
        origen, u, v, _ = plano_ajustado(poses)
    else:
        e = EJES[plano]
        u, v = (np.eye(3)[i] for i in range(3) if i != e)
        origen = np.array(poses[0][:3])
    P = np.array([p[:3] for p in poses]) - origen
    a, b = P @ u, P @ v
    A = np.column_stack([2 * a, 2 * b, np.ones_like(a)])
    sol = np.linalg.lstsq(A, a * a + b * b, rcond=None)[0]
    ca, cb = sol[0], sol[1]
    r = math.sqrt(max(0.0, sol[2] + ca * ca + cb * cb))
    ang = np.unwrap(np.arctan2(b - cb, a - ca))
    cobertura = math.degrees(ang.max() - ang.min())
    if cobertura < cobertura_min_deg:
        raise ValueError(f'La ruta cubre solo {cobertura:.0f}° del círculo (mínimo {cobertura_min_deg:.0f}°).')
    sentido = 1.0 if ang[-1] >= ang[0] else -1.0
    sal = []
    for k in range(int(n_puntos) + 1):
        th = ang[0] + sentido * 2 * math.pi * k / int(n_puntos)
        pos = origen + (ca + r * math.cos(th)) * u + (cb + r * math.sin(th)) * v
        sal.append(list(pos) + list(poses[0][3:]))
    sal[-1] = list(sal[0])
    centro = origen + ca * u + cb * v
    err = np.abs(np.hypot(a - ca, b - cb) - r)
    return sal, {'radio_mm': r, 'centro': [float(x) for x in centro], 'cobertura_deg': cobertura,
                 'error_radial_rms_mm': float(np.sqrt(np.mean(err ** 2))),
                 'error_radial_max_mm': float(err.max())}


def desviacion_maxima_mm(originales, procesada):
    """Cuánto se aleja la ruta procesada de lo enseñado (distancia máx. a la poligonal original)."""
    segs = list(zip(originales, originales[1:])) or [(originales[0], originales[0])]
    densa = remuestrear(procesada, 5.0, 360.0)
    return max(min(_dist_segmento(p, a, b) for a, b in segs) for p in densa)


def longitud_mm(poses):
    return sum(math.dist(a[:3], b[:3]) for a, b in zip(poses, poses[1:]))
