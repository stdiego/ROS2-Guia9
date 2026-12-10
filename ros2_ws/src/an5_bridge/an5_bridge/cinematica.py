"""Cinemática directa del Fairino FR5 v6 (tabla DH estándar) y utilidades de rotación.

Convención de orientación del controlador Fairino: (rx, ry, rz) en grados,
ángulos fijos X-Y-Z, es decir  R = Rz(rz) · Ry(ry) · Rx(rx).
Las posiciones del controlador están en milímetros.

Este módulo solo usa la librería estándar de Python (sin numpy) para que se
pueda probar en cualquier PC.
"""
import math

# a [m], alpha [rad], d [m], offset theta [rad]
DH_FR5 = (
    (0.0,    math.pi / 2,  0.152,  0.0),
    (-0.425, 0.0,          0.0,    0.0),
    (-0.395, 0.0,          0.0,    0.0),
    (0.0,    math.pi / 2,  0.102,  0.0),
    (0.0,   -math.pi / 2,  0.102,  0.0),
    (0.0,    0.0,          0.100,  0.0),   # brida (sin herramienta)
)


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _dh(a, alpha, d, theta):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def fk_matriz(joints_deg, herramienta_z_m=0.0):
    """Matriz homogénea 4x4 de la herramienta respecto a base_link."""
    t = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for i, (a, alpha, d, off) in enumerate(DH_FR5):
        if i == 5:
            d += herramienta_z_m
        t = _mat_mul(t, _dh(a, alpha, d, math.radians(joints_deg[i]) + off))
    return t


def matriz_a_rpy_deg(r):
    """Rotación 3x3 -> (rx, ry, rz) en grados, convención Fairino."""
    ry = math.atan2(-r[2][0], math.hypot(r[0][0], r[1][0]))
    rx = math.atan2(r[2][1], r[2][2])
    rz = math.atan2(r[1][0], r[0][0])
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def fk_pose_mm_deg(joints_deg, herramienta_z_m=0.0):
    """[x, y, z] en mm y [rx, ry, rz] en grados, como los reporta el controlador."""
    t = fk_matriz(joints_deg, herramienta_z_m)
    rx, ry, rz = matriz_a_rpy_deg(t)
    return [t[0][3] * 1000.0, t[1][3] * 1000.0, t[2][3] * 1000.0, rx, ry, rz]


def rpy_deg_a_cuaternion(rx, ry, rz):
    """(rx, ry, rz) Fairino en grados -> cuaternión (x, y, z, w)."""
    hx, hy, hz = (math.radians(v) / 2.0 for v in (rx, ry, rz))
    cx, sx = math.cos(hx), math.sin(hx)
    cy, sy = math.cos(hy), math.sin(hy)
    cz, sz = math.cos(hz), math.sin(hz)
    # q = qz * qy * qx
    w = cz * cy * cx + sz * sy * sx
    x = cz * cy * sx - sz * sy * cx
    y = cz * sy * cx + sz * cy * sx
    z = sz * cy * cx - cz * sy * sx
    return x, y, z, w


def cuaternion_a_rpy_deg(x, y, z, w):
    """Cuaternión (x, y, z, w) -> (rx, ry, rz) Fairino en grados."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    r = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    return matriz_a_rpy_deg(r)


def rpy_deg_a_matriz(rx, ry, rz):
    """(rx, ry, rz) Fairino en grados -> matriz de rotación 3x3 (R = Rz·Ry·Rx)."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
            [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
            [-sb, cb * sa, cb * ca]]


def mat3_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def girar_en_herramienta(rpy_base_deg, d_rx, d_ry, d_rz):
    """Aplica giros pequeños (grados) sobre los EJES DE LA HERRAMIENTA:
    R_nueva = R_base · Rx(d_rx) · Ry(d_ry) · Rz(d_rz). Devuelve (rx, ry, rz)."""
    r = rpy_deg_a_matriz(*rpy_base_deg)
    r = mat3_mul(r, rpy_deg_a_matriz(d_rx, 0, 0))
    r = mat3_mul(r, rpy_deg_a_matriz(0, d_ry, 0))
    r = mat3_mul(r, rpy_deg_a_matriz(0, 0, d_rz))
    return matriz_a_rpy_deg(r)


def angulo_entre_deg(rpy_a, rpy_b):
    """Ángulo (grados) de la rotación que lleva la orientación A a la B."""
    ra, rb = rpy_deg_a_matriz(*rpy_a), rpy_deg_a_matriz(*rpy_b)
    traza = sum(ra[k][i] * rb[k][i] for i in range(3) for k in range(3))   # tr(Raᵀ·Rb)
    return math.degrees(math.acos(max(-1.0, min(1.0, (traza - 1.0) / 2.0))))
