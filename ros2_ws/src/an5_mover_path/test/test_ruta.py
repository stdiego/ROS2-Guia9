"""Pruebas sin ROS del procesado de rutas (python3 -m pytest -p no:anyio test)."""
import math
import random

import pytest

from an5_bridge import cinematica
from an5_mover_path import cinematicas as C
from an5_mover_path import procesar_ruta, ruta as R
from an5_mover_path.reproducir_ruta import planear, validar_con_puente
from an5_mover_path.seguro import Abortar

Q_HOME = [-96.09, -109.57, 113.19, -122.9, -89.58, -129.61]
K = C.cargar('fr5')
P0 = list(K.fk(Q_HOME))


def mover(dx=0.0, dy=0.0, dz=0.0):
    return [P0[0] + dx, P0[1] + dy, P0[2] + dz] + P0[3:]


def test_quita_pausas_y_conserva_extremos():
    r = [mover()] * 4 + [mover(10)] + [mover(10.5)] * 3 + [mover(20)]
    s = R.quitar_repetidos(r, 2.0, 1.0)
    assert len(s) == 3 and s[0] == mover() and s[-1] == mover(20)


def test_suavizar_reduce_ruido_sin_mover_extremos():
    random.seed(1)
    r = [mover(5 * i, random.uniform(-2, 2)) for i in range(20)]
    s = R.suavizar(r, 5)
    ruido = lambda v: sum(abs(p[1] - P0[1]) for p in v[1:-1])
    assert ruido(s) < ruido(r) and s[0] == r[0] and s[-1] == r[-1]


def test_simplificar_en_L_deja_tres_vertices():
    r = [mover(i * 5) for i in range(11)] + [mover(50, i * 5) for i in range(1, 11)]
    s = R.simplificar(r, 1.0, 3.0)
    assert [p[:2] for p in s] == [mover()[:2], mover(50)[:2], mover(50, 50)[:2]]


def test_remuestrear_respeta_el_paso():
    s = R.remuestrear([mover(), mover(35)], 10.0, 5.0)
    assert len(s) == 5 and max(math.dist(a[:3], b[:3]) for a, b in zip(s, s[1:])) <= 10.0


def test_proyectar_a_plano_y_a_ajuste():
    r = [mover(i, 0.3 * (-1) ** i, i * i / 10) for i in range(10)]
    assert all(p[1] == r[0][1] for p in R.proyectar(r, 'xz'))
    aj = R.proyectar(r, 'ajuste')
    _, _, _, n = R.plano_ajustado(aj)
    c = [sum(p[i] for p in aj) / len(aj) for i in range(3)]
    assert max(abs(sum((p[i] - c[i]) * n[i] for i in range(3))) for p in aj) < 1e-6


def test_ajusta_circulo_dibujado_a_mano():
    random.seed(2)
    r = [mover(30 * math.sin(t) + random.uniform(-1, 1), 0.0, 30 * (1 - math.cos(t)) + random.uniform(-1, 1))
         for t in [2 * math.pi * i / 30 for i in range(31)]]
    s, info = R.ajustar_circulo(r, 'xz', 24)
    assert info['radio_mm'] == pytest.approx(30.0, abs=1.0)
    assert len(s) == 25 and s[0] == s[-1]
    assert math.dist(s[0][:3], r[0][:3]) < 2.0 and (s[2][0] - s[0][0]) > 0      # mismo inicio y sentido


def test_arco_corto_no_es_circulo():
    r = [mover(30 * math.sin(t), 0.0, 30 * (1 - math.cos(t))) for t in [i * 0.1 for i in range(10)]]
    with pytest.raises(ValueError):
        R.ajustar_circulo(r, 'xz')


def test_procesar_genera_csv_y_figura(tmp_path):
    e = tmp_path / 'r.csv'
    R.escribir(e, [mover(i * 6) for i in range(8)])
    assert procesar_ruta.main([str(e), '--rectas', '2']) == 0
    assert (tmp_path / 'r_procesada.csv').is_file() and (tmp_path / 'r_procesada.png').is_file()
    assert procesar_ruta.main([str(tmp_path / 'no_existe.csv')]) == 1


def test_plan_de_reproduccion_subdivide_y_valida():
    plan = planear(K, [P0, mover(60), mover(60, 0, 40)], Q_HOME, 5.0, 400)
    assert len(plan) > 2 and max(p[2] for p in plan) <= 5.0
    assert cinematica.angulo_entre_deg(plan[-1][0][3:], P0[3:]) < 0.01
    validar_con_puente(plan, Q_HOME, C.HERRAMIENTA_MM)


def test_plan_rechaza_punto_inalcanzable():
    with pytest.raises(Abortar):
        planear(K, [P0, mover(2000)], Q_HOME, 5.0, 400)
