"""Reglas de seguridad del puente AN5 (independientes de ROS para poder probarlas).

Cada función devuelve (ok, motivo). Si ok es False, motivo explica por qué
se rechazó el comando, en un texto pensado para el estudiante.
"""
from dataclasses import dataclass, field
from typing import List, Tuple

from . import cinematica


@dataclass
class LimitesSeguridad:
    # Límites articulares [min, max] en grados para j1..j6
    articulares_deg: List[Tuple[float, float]] = field(default_factory=lambda: [
        (-170.0, 170.0), (-260.0, 80.0), (-155.0, 155.0),
        (-260.0, 80.0), (-170.0, 170.0), (-170.0, 170.0)])
    # Caja de trabajo de la herramienta en mm, en el marco base_link
    caja_x_mm: Tuple[float, float] = (-600.0, 600.0)
    caja_y_mm: Tuple[float, float] = (-600.0, 600.0)
    caja_z_mm: Tuple[float, float] = (100.0, 900.0)
    # Cambio máximo permitido en una articulación por comando
    max_salto_articular_deg: float = 90.0
    # Velocidad máxima (porcentaje del controlador)
    velocidad_max_pct: float = 20.0
    # Longitud de la herramienta más allá de la brida (para la FK)
    herramienta_z_mm: float = 0.0
    # Muestras intermedias para revisar la trayectoria de un MoveJ
    muestras_trayectoria: int = 20


def limitar_velocidad(vel_pct: float, lim: LimitesSeguridad) -> float:
    if vel_pct != vel_pct or vel_pct <= 0.0:  # NaN o no positiva
        return min(5.0, lim.velocidad_max_pct)
    return min(float(vel_pct), lim.velocidad_max_pct)


def dentro_de_caja(x_mm, y_mm, z_mm, lim: LimitesSeguridad):
    for nombre, v, (lo, hi) in (('X', x_mm, lim.caja_x_mm),
                                ('Y', y_mm, lim.caja_y_mm),
                                ('Z', z_mm, lim.caja_z_mm)):
        if not (lo <= v <= hi):
            return False, (f'{nombre}={v:.1f} mm está fuera de la caja de trabajo '
                           f'[{lo:.0f}, {hi:.0f}] mm')
    return True, ''


def validar_articular(objetivo_deg, actual_deg, lim: LimitesSeguridad):
    """Valida un MoveJ: límites, salto máximo y que la herramienta no salga de la caja
    en ningún punto de la interpolación articular."""
    if len(objetivo_deg) != 6:
        return False, f'se esperaban 6 ángulos y llegaron {len(objetivo_deg)}'
    for i, v in enumerate(objetivo_deg):
        if v != v:
            return False, f'J{i + 1} no es un número'
        lo, hi = lim.articulares_deg[i]
        if not (lo <= v <= hi):
            return False, f'J{i + 1}={v:.2f}° fuera del límite [{lo:.0f}, {hi:.0f}]°'
    if actual_deg is None:
        return False, 'todavía no se conoce la posición actual del robot'
    for i in range(6):
        salto = abs(objetivo_deg[i] - actual_deg[i])
        if salto > lim.max_salto_articular_deg:
            return False, (f'J{i + 1} cambiaría {salto:.1f}° de una vez (máximo '
                           f'{lim.max_salto_articular_deg:.0f}°); divide el movimiento')
    herr_m = lim.herramienta_z_mm / 1000.0
    n = max(1, lim.muestras_trayectoria)
    for k in range(1, n + 1):
        t = k / n
        q = [actual_deg[i] + (objetivo_deg[i] - actual_deg[i]) * t for i in range(6)]
        x, y, z = cinematica.fk_pose_mm_deg(q, herr_m)[:3]
        ok, motivo = dentro_de_caja(x, y, z, lim)
        if not ok:
            donde = 'el destino' if k == n else f'el {t * 100:.0f} % del recorrido'
            return False, f'en {donde}: {motivo}'
    return True, ''


def validar_cartesiano(pose_mm_deg, lim: LimitesSeguridad):
    """Valida un MoveL. Como la caja es convexa y MoveL va en línea recta,
    basta con que el destino esté dentro (la posición actual ya lo está)."""
    if len(pose_mm_deg) != 6:
        return False, f'se esperaban 6 valores (x,y,z,rx,ry,rz) y llegaron {len(pose_mm_deg)}'
    if any(v != v for v in pose_mm_deg):
        return False, 'la pose contiene valores que no son números'
    return dentro_de_caja(pose_mm_deg[0], pose_mm_deg[1], pose_mm_deg[2], lim)
