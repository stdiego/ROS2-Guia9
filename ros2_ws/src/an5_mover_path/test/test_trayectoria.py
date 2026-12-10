"""Pruebas sin ROS de la geometría y de la cinemática copiada (python3 -m pytest -p no:anyio test)."""
import math

import pytest

from an5_bridge import cinematica
from an5_mover_path import cinematicas as C
from an5_mover_path.trayectoria import distancia_a_segmento, puntos_circulo, puntos_cuadrado

Q_HOME = [-96.09, -109.57, 113.19, -122.9, -89.58, -129.61]
INICIO = cinematica.fk_pose_mm_deg(Q_HOME)


def test_cuadrado_cierra_y_tiene_lado():
    pts = puntos_cuadrado(INICIO, 60.0, 'xy', 6, 5.0)
    assert len(pts) == 24
    assert pts[-1][1] == INICIO                      # vuelve exactamente al inicio
    esquina = pts[5][1]                              # s = 1/4 -> esquina (+60, 0)
    assert esquina[0] == pytest.approx(INICIO[0] + 60.0)
    assert esquina[1] == pytest.approx(INICIO[1])


def test_inclinacion_acotada():
    for s, p in puntos_cuadrado(INICIO, 60.0, 'xy', 6, 5.0):
        assert cinematica.angulo_entre_deg(INICIO[3:], p[3:]) < 7.5


def test_distancia_a_segmento():
    assert distancia_a_segmento([5, 3, 0], [0, 0, 0], [10, 0, 0]) == pytest.approx(3.0)
    assert distancia_a_segmento([-4, 3, 0], [0, 0, 0], [10, 0, 0]) == pytest.approx(5.0)


def test_fr5_brida_coincide_con_fk_del_puente_y_vuelve_por_ik():
    k = C.cargar('fr5', herramienta_mm=0.0)          # TCP = brida, como la FK del puente
    ev = C.evaluar(k, Q_HOME, INICIO)
    assert ev['err_mm'] < 0.5 and ev['err_deg'] < 0.01
    assert ev['err_ik_deg'] < 0.05


# Lectura REAL del AN5 (2026-11-12, tool 2, robot quieto): q y TCP de nonrt_state_data.
Q_REAL = [-88.78323, -84.76898, 78.18328, -82.10877, -89.06736, 82.19013]
TCP_REAL = [-117.51488, 524.65344, 351.22299, 178.89861, -1.16669, -80.97279]


def test_fr5_con_herramienta_coincide_con_el_robot_real():
    """Con la herramienta (167.1 mm, lectura histórica 2026-11-12) fr5 reproduce el robot real."""
    ev = C.evaluar(C.cargar('fr5', herramienta_mm=167.1), Q_REAL, TCP_REAL)
    assert ev['err_mm'] < 0.5 and ev['err_deg'] < 0.05 and ev['err_ik_deg'] < 0.05
    ev0 = C.evaluar(C.cargar('fr5', herramienta_mm=0.0), Q_REAL, TCP_REAL)
    assert ev0['err_mm'] > 150 and ev0['err_herr'][2] < -150 and ev0['err_deg'] < 0.05


def test_fr5_plan_por_defecto_respeta_dq_max():
    """Con 6 puntos por lado y ±5°, ningún punto mueve una articulación más de 5° (con herramienta)."""
    k = C.cargar('fr5')
    inicio = k.fk(Q_HOME)                            # TCP de la herramienta en home
    for escala in (0.1, 0.5, 1.0):
        q = list(Q_HOME)
        for _, p in puntos_cuadrado(inicio, 60.0 * escala, 'xy', 6, 5.0):
            qn = k.ik(p, q)
            assert qn is not None
            assert max(abs(a - b) for a, b in zip(qn, q)) <= 5.0
            q = qn
        assert max(abs(a - b) for a, b in zip(q, Q_HOME)) < 0.05


def test_ur5_es_otro_robot():
    """El modelo UR5 no reproduce la pose del FR5 (decenas de mm); si no está instalado, se omite."""
    try:
        k = C.cargar('ur5')
    except ImportError:
        pytest.skip('roboticstoolbox no instalado')
    ev = C.evaluar(k, Q_HOME, INICIO)
    assert ev['err_mm'] > 20.0
    assert not math.isnan(ev['err_mm'])


def test_circulo_cierra_y_tiene_radio():
    pts = puntos_circulo(INICIO, 30.0, 'xz', 24, 5.0)
    assert len(pts) == 24 and pts[-1][1] == INICIO
    centro = (INICIO[0], INICIO[2] + 30.0)
    for _, p in pts:
        assert math.hypot(p[0] - centro[0], p[2] - centro[1]) == pytest.approx(30.0)
        assert p[1] == pytest.approx(INICIO[1])
    assert pts[11][1][2] == pytest.approx(INICIO[2] + 60.0)      # s = 1/2: punto más alto
