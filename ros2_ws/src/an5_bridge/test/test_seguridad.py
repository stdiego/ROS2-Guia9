"""Pruebas de las reglas de seguridad (no necesitan ROS ni robot):
    cd ros2_ws/src/an5_bridge && python3 -m pytest test
"""
from an5_bridge import cinematica
from an5_bridge.seguridad import (LimitesSeguridad, limitar_velocidad,
                                  validar_articular, validar_cartesiano)

LIM = LimitesSeguridad(caja_x_mm=(-700, 700), caja_y_mm=(-700, 700), caja_z_mm=(0, 1200))
HOME = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0]


def test_fk_conocida():
    # Valor de referencia verificado contra la FK del proyecto Unity (d6 = 0.267 m)
    pose = cinematica.fk_pose_mm_deg([-89.76, -76.38, 108.07, -119.16, -88.74, -69.72], 0.167)
    assert abs(pose[0] + 110.07) < 0.05 and abs(pose[1] - 525.85) < 0.05
    assert abs(pose[2] - 86.37) < 0.05


def test_cuaternion_ida_y_vuelta():
    q = cinematica.rpy_deg_a_cuaternion(-179.7, 2.81, 69.94)
    rpy = cinematica.cuaternion_a_rpy_deg(*q)
    assert all(abs(a - b) < 1e-6 for a, b in zip(rpy, (-179.7, 2.81, 69.94)))


def test_velocidad_limitada():
    assert limitar_velocidad(80, LIM) == LIM.velocidad_max_pct
    assert limitar_velocidad(-3, LIM) <= LIM.velocidad_max_pct


def test_limite_articular():
    ok, motivo = validar_articular([200, -90, 90, -90, -90, 0], HOME, LIM)
    assert not ok and 'J1' in motivo


def test_salto_maximo():
    ok, motivo = validar_articular([0, -90, 90, -90, -90, 120], HOME, LIM)
    assert not ok and 'J6' in motivo


def test_movimiento_pequeno_aceptado():
    ok, motivo = validar_articular([5, -90, 90, -90, -90, 0], HOME, LIM)
    assert ok, motivo


def test_cartesiano_fuera_de_caja():
    ok, motivo = validar_cartesiano([0, 400, -50, 180, 0, 0], LIM)
    assert not ok and 'Z' in motivo
