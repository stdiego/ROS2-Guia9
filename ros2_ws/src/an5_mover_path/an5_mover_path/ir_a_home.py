"""Lleva el robot a home en ARTICULAR desde donde esté, en un solo recorrido.

  ros2 run an5_mover_path ir_a_home --ros-args -p solo_mostrar:=true   # no mueve
  ros2 run an5_mover_path ir_a_home                                    # escribir "si" una vez

Antes de mover: sin error ni paro de emergencia, robot quieto, fr5 coincide con la pose del
controlador y TODO el recorrido cumple los límites articulares y la caja del puente.
Un solo MoveJ al 1 % (si alguna articulación debe girar más de 85° se divide en las partes
mínimas, seguidas y sin preguntar, porque el puente no acepta saltos mayores de 90°).
Durante el movimiento se vigila /joint_states (StopMotion si algo sale del rango).
NO detecta obstáculos.
"""
import math

from an5_bridge import seguridad as reglas_puente
from an5_mover_path import cinematicas as C
from an5_mover_path.seguro import Abortar, Enlace, Q_HOME, correr, fmt

PARTE_MAX_DEG = 85.0      # el puente rechaza saltos > 90° en un comando


class IrAHome(Enlace):
    def __init__(self):
        super().__init__('ir_a_home')
        self.declare_parameter('q_home', Q_HOME)
        self.declare_parameter('velocidad_pct', 1.0)
        self.declare_parameter('solo_mostrar', False)
        self.declare_parameter('herramienta_mm', C.HERRAMIENTA_MM)
        self.declare_parameter('margen_deg', 2.0)
        self.declare_parameter('tol_deg', 0.5)


def tramos(q0, q1, paso_max):
    n = max(1, math.ceil(max(abs(b - a) for a, b in zip(q0, q1)) / paso_max - 1e-9))
    return [[a + (b - a) * k / n for a, b in zip(q0, q1)] for k in range(1, n + 1)]


def recorrido_tcp(k, q0, q1, muestras=100):
    """Posiciones del TCP a lo largo de la interpolación articular (con la FK del usuario)."""
    return [k.fk([a + (b - a) * i / muestras for a, b in zip(q0, q1)])[:3] for i in range(muestras + 1)]


def logica(n):
    log = n.get_logger()
    home = [float(v) for v in n.p('q_home')]
    vel = float(n.p('velocidad_pct'))
    if len(home) != 6:
        raise Abortar('q_home debe tener 6 valores.')
    if not 1.0 <= vel <= 5.0:
        raise Abortar('velocidad_pct debe estar entre 1 y 5 %.')
    n.esperar_datos()
    n.revisar_estado()
    q0, pose0 = n.promedio_quieto(10)
    dq = [b - a for a, b in zip(q0, home)]
    dmax = max(abs(v) for v in dq)
    log.info(f'\n  q actual  {fmt(q0)}\n  q home    {fmt(home)}\n  Δq        {fmt(dq)}  (máx {dmax:.2f}°)')
    if dmax <= 0.05:
        log.info('Ya está en home. Nada que hacer.')
        return

    # La revisión de la caja solo sirve si el modelo coincide con el robot y su herramienta.
    k = C.cargar('fr5', n.p('herramienta_mm'))
    dif_mm, dif_deg = C.error_pose(k.fk(q0), pose0)
    if dif_mm > 2.0 or dif_deg > 0.5:
        raise Abortar(f'El modelo y el controlador no coinciden: {dif_mm:.2f} mm / {dif_deg:.2f}°. '
                      'No se mueve. Revisa la herramienta activa (verificar_cinematica).')

    plan = tramos(q0, home, PARTE_MAX_DEG)
    lim = reglas_puente.LimitesSeguridad(herramienta_z_mm=n.p('herramienta_mm'))
    anterior = q0
    for q in plan:
        ok, motivo = reglas_puente.validar_articular(q, anterior, lim)
        if not ok:
            raise Abortar(f'El recorrido directo no es válido ({motivo}). No se envía ningún movimiento.')
        anterior = q
    p = recorrido_tcp(k, q0, home)
    rangos = ', '.join(f'{e} [{min(v[i] for v in p):.0f}, {max(v[i] for v in p):.0f}]' for i, e in enumerate('xyz'))
    log.info(f'\n  Recorrido de la herramienta [mm]: {rangos}'
             f'\n  Punto más bajo: z = {min(v[2] for v in p):.0f} mm'
             f'\n  Movimientos: {len(plan)} a {vel:.0f} %. Cumple límites y caja del puente. NO revisa obstáculos.')
    if n.p('solo_mostrar'):
        log.info('solo_mostrar:=true -> no se envía ningún movimiento.')
        return
    if input('Mano en el paro de emergencia. Escribe  si  y Enter para IR A HOME: ').strip().lower() != 'si':
        log.info('Cancelado: no se envió ningún movimiento.')
        return
    for q in plan:
        n.mover_articular(q, vel, n.p('margen_deg'), n.p('tol_deg'), timeout_s=600.0)
    err = max(abs(a - b) for a, b in zip(n.q_actual(), home))
    log.info(f'En home (error máx {err:.3f}°). PASA')


def main():
    raise SystemExit(correr(IrAHome, logica))
