"""Reproduce en ARTICULAR (MoveJ) una ruta de procesar_ruta, con la IK del usuario.

  ros2 run an5_mover_path reproducir_ruta --ros-args -p archivo:=rutas/mia_procesada.csv     # SOLO verifica
  ros2 run an5_mover_path reproducir_ruta --ros-args -p archivo:=... -p solo_verificar:=false

Por defecto NO mueve (solo_verificar:=true). Antes de mover: estado sin error, cinemática válida en la
pose actual, robot EN el primer punto de la ruta, IK de toda la ruta con saltos <= dq_max_deg (si un
tramo salta más, se subdivide) y todos los puntos dentro de los límites y la caja del puente.
No detecta obstáculos: el camino lo revisan las personas.
"""
from an5_bridge import seguridad as reglas_puente
from an5_mover_path import ruta as R
from an5_mover_path.cinematicas import error_pose
from an5_mover_path.cuadrado_comun import NodoCuadrado
from an5_mover_path.seguro import Abortar, Registro, correr, esperar_enter, fmt


class ReproducirRuta(NodoCuadrado):
    def __init__(self):
        super().__init__('reproducir_ruta')
        self.set_defaults()

    def set_defaults(self):
        self.declare_parameter('archivo', '')
        self.declare_parameter('solo_verificar', True)
        self.declare_parameter('tol_inicio_deg', 5.0)
        self.declare_parameter('max_puntos', 400)
        self.declare_parameter('margen_deg', 2.0)


def planear(k, poses, q0, dq_max, max_puntos):
    """[(pose, q, dq)] encadenando la IK desde q0; subdivide los tramos con salto > dq_max."""
    plan = []

    def tramo(pose_a, qa, pose_b, nivel):
        qb = k.ik(pose_b, qa)
        if qb is None:
            raise Abortar(f'La IK no tiene solución para {fmt(pose_b)}.')
        dq = max(abs(x - y) for x, y in zip(qb, qa))
        if dq <= dq_max:
            plan.append((pose_b, list(qb), dq))
            if len(plan) > max_puntos:
                raise Abortar(f'La ruta necesita más de {max_puntos} puntos: acórtala o simplifícala.')
            return list(qb)
        if nivel >= 5:
            raise Abortar(f'Salto articular de {dq:.1f}° cerca de {fmt(pose_b)} aun subdividiendo '
                          '(posible singularidad o cambio de rama de la IK). Cambia la ruta.')
        medio = R.interpolar(pose_a, pose_b, 0.5)
        qm = tramo(pose_a, qa, medio, nivel + 1)
        return tramo(medio, qm, pose_b, nivel + 1)

    q, anterior = list(q0), poses[0]
    for p in poses[1:]:
        q = tramo(anterior, q, p, 0)
        anterior = p
    return plan


def validar_con_puente(plan, q0, herramienta_mm):
    lim = reglas_puente.LimitesSeguridad(herramienta_z_mm=herramienta_mm)
    q = list(q0)
    for i, (_, qn, _) in enumerate(plan, 1):
        ok, motivo = reglas_puente.validar_articular(qn, q, lim)
        if not ok:
            raise Abortar(f'Punto {i}: el puente lo rechazaría ({motivo}).')
        q = qn


def logica(n):
    log = n.get_logger()
    if not n.p('archivo'):
        raise Abortar('Falta -p archivo:=ruta_procesada.csv')
    try:
        poses, _ = R.leer(n.p('archivo'))
    except (OSError, ValueError, KeyError) as e:
        raise Abortar(f'No se pudo leer la ruta: {e}')
    if len(poses) < 2:
        raise Abortar('La ruta necesita al menos 2 puntos.')
    vel, modo = float(n.p('velocidad_pct')), n.p('modo')
    if not 1.0 <= vel <= 5.0:
        raise Abortar('velocidad_pct debe estar entre 1 y 5 % para reproducir rutas.')
    if modo not in ('paso', 'continuo'):
        raise Abortar('modo debe ser "paso" o "continuo".')
    if not 0 < n.p('dq_max_deg') <= 5.0 or not 0 < n.p('tol_inicio_deg') <= 5.0:
        raise Abortar('dq_max_deg y tol_inicio_deg deben estar en (0, 5]°.')
    n.esperar_datos()
    n.revisar_estado()
    q0, pose0 = n.promedio_quieto()
    k = n.cargar_y_comprobar_cinematica(q0, pose0)

    q_ini = k.ik(poses[0], q0)
    if q_ini is None:
        raise Abortar('La IK no tiene solución para el primer punto de la ruta.')
    d = max(abs(a - b) for a, b in zip(q_ini, q0))
    if d > n.p('tol_inicio_deg'):
        raise Abortar(f'El robot no está en el inicio de la ruta: falta mover hasta {d:.1f}° en alguna '
                      f'articulación.\n  q del inicio: {fmt(q_ini)}\n  Llévalo a mano, o desde cerca con:\n'
                      f'  ros2 run an5_mover_path ir_a_home --ros-args -p "q_home:={fmt(q_ini)}" -p solo_mostrar:=true')
    plan = planear(k, poses, q_ini, n.p('dq_max_deg'), n.p('max_puntos'))
    if d > n.p('tol_q_deg'):                            # primero, el pequeño ajuste al inicio exacto
        plan.insert(0, (poses[0], list(q_ini), d))
    validar_con_puente(plan, q0, n.p('herramienta_mm'))

    puntos = [pose0[:3]] + [p[0][:3] for p in plan]
    rangos = ', '.join(f'{e} [{min(p[i] for p in puntos):.0f}, {max(p[i] for p in puntos):.0f}]'
                       for i, e in enumerate('xyz'))
    log.info(f'\nPlan: {len(plan)} puntos, {R.longitud_mm(puntos):.0f} mm, velocidad {vel:.0f} %, modo {modo}'
             f'\n  Rango del TCP [mm]: {rangos}\n  Salto articular máximo: {max(p[2] for p in plan):.2f}°'
             '\n  Dentro de los límites y la caja por defecto del puente. NO se revisan obstáculos.')
    if n.p('solo_verificar'):
        log.info('solo_verificar:=true -> plan válido; no se envía ningún movimiento.')
        return
    if modo == 'continuo':
        esperar_enter('Revisa el espacio libre. Enter para recorrer TODA la ruta (Ctrl+C detiene) ')
    reg = Registro(n.p('csv'), ['punto'] + [f'{e}_ped' for e in R.CAMPOS_POSE]
                   + [f'{e}_med' for e in R.CAMPOS_POSE] + ['err_mm', 'err_deg'])
    peor = (0.0, 0.0)
    for i, (pose, q, dq) in enumerate(plan, 1):
        if modo == 'paso':
            esperar_enter(f'[punto {i}/{len(plan)}] Δq={dq:.2f}°  Enter para mover (Ctrl+C cancela) ')
        n.mover_articular(q, vel, n.p('margen_deg'), n.p('tol_q_deg'))
        _, medida = n.promedio_quieto(5)
        ep, er = error_pose(medida, pose)
        peor = (max(peor[0], ep), max(peor[1], er))
        reg.fila([i, *pose, *medida, ep, er])
        log.info(f'punto {i}/{len(plan)} OK  pose medida - pedida: {ep:.2f} mm, {er:.2f}°')
        if ep > n.p('tol_pos_mm') or er > n.p('tol_rot_deg'):
            raise Abortar(f'La pose real difiere de la pedida {ep:.2f} mm / {er:.2f}°. Detenido.')
    log.info(f'\nRUTA TERMINADA. PASA. Peor error de pose: {peor[0]:.2f} mm, {peor[1]:.2f}°')


def main():
    raise SystemExit(correr(ReproducirRuta, logica))
