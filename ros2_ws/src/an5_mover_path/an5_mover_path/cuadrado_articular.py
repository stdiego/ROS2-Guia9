"""Paso 4 de la guía — cuadrado en ESPACIO ARTICULAR (MoveJ), un punto a la vez.

Usa la IK del usuario (fr5 o ur5) para convertir cada punto del cuadrado en articulares y
manda MoveJ al 1 %, con Enter antes de cada punto. Tras cada punto compara la pose que
reporta el controlador con la pedida: es la evaluación de la cinemática "en movimiento".

  ros2 run an5_mover_path cuadrado_articular --ros-args -p solo_verificar:=true   # no mueve
  ros2 run an5_mover_path cuadrado_articular                                      # escala 0.1 = 6 mm
  ros2 run an5_mover_path cuadrado_articular --ros-args -p escala:=0.5 -p csv:=articular.csv

Antes de mover: estado sin error, robot en home, cinemática válida en la pose actual,
plan completo con IK y Δq <= dq_max_deg en todos los puntos. Micro-prueba inicial: J6 +2° y vuelta.
"""
from an5_mover_path.cinematicas import error_pose
from an5_mover_path.cuadrado_comun import NodoCuadrado
from an5_mover_path.seguro import Abortar, Registro, correr, esperar_enter


class CuadradoArticular(NodoCuadrado):
    def __init__(self, nombre='cuadrado_articular'):
        super().__init__(nombre)
        self.declare_parameter('solo_verificar', False)
        self.declare_parameter('micro_prueba', True)
        self.declare_parameter('solo_micro_prueba', False)   # true: solo J6 +2° y vuelta, sin cuadrado
        self.declare_parameter('margen_deg', 2.0)

    def comprobar_partida(self):
        self.revisar_home([float(v) for v in self.p('q_home')], self.p('tol_home_deg'))


def logica(n):
    log = n.get_logger()
    n.validar_parametros()
    n.esperar_datos()
    n.revisar_estado()
    n.comprobar_partida()
    q0, inicio = n.promedio_quieto()
    k = n.cargar_y_comprobar_cinematica(q0, inicio)
    # Se planea desde la pose del MODELO en la q actual, no desde la que reporta el controlador:
    # difieren ~0,1 mm y, si se mezclan, el último punto ("volver al inicio") cae en otra q y
    # cada corrida arranca 0,1 mm más lejos (deriva acumulada). Así la vuelta es exacta en q.
    inicio_modelo = k.fk(q0)
    log.info(f'Pose de partida: modelo {k.nombre} en la q actual (difiere '
             f'{error_pose(inicio_modelo, inicio)[0]:.2f} mm de la que reporta el controlador).')
    plan = n.planear(inicio_modelo, q0, k)
    n.mostrar_plan(inicio_modelo, q0, plan)
    log.info(f'Vuelta al inicio: el último punto difiere {max(abs(a - b) for a, b in zip(plan[-1][2], q0)):.4f}° de la q inicial.')
    if n.p('solo_verificar'):
        log.info('solo_verificar:=true -> plan válido; no se envía ningún movimiento.')
        return
    vel, paso = n.p('velocidad_pct'), n.p('modo') == 'paso'
    margen, tq = n.p('margen_deg'), n.p('tol_q_deg')
    reg = Registro(n.p('csv'), ['modo', 'punto', 's', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6',
                                'x_ped', 'y_ped', 'z_ped', 'rx_ped', 'ry_ped', 'rz_ped',
                                'x_med', 'y_med', 'z_med', 'rx_med', 'ry_med', 'rz_med',
                                'err_mm', 'err_deg', 'cinematica'])

    if n.p('micro_prueba') or n.p('solo_micro_prueba'):
        if paso:
            esperar_enter('[micro-prueba] Enter para mover J6 +2° y volver (Ctrl+C cancela) ')
        q6 = list(q0)
        q6[5] += 2.0
        n.mover_articular(q6, vel, margen, tq)
        n.mover_articular(q0, vel, margen, tq)
        log.info('micro-prueba OK: J6 se movió 2° y volvió.')
        if n.p('solo_micro_prueba'):
            log.info(f'solo_micro_prueba:=true -> termino aquí; no se hace el {n.FIGURA}.')
            return

    peor = (0.0, 0.0)
    for i, (s, pose, q, dq, inc) in enumerate(plan, 1):
        if paso:
            esperar_enter(f'[punto {i}/{len(plan)}] s={s:.3f} Δq={dq:.2f}° incl={inc:.2f}°  '
                          'Enter para mover (Ctrl+C cancela) ')
        n.mover_articular(q, vel, margen, tq)
        _, medida = n.promedio_quieto(5)
        ep, er = error_pose(medida, pose)
        peor = (max(peor[0], ep), max(peor[1], er))
        reg.fila(['articular', i, s, *q, *pose, *medida, ep, er, k.nombre])
        log.info(f'punto {i}/{len(plan)} OK  pose medida - pedida: {ep:.2f} mm, {er:.2f}°')
        if ep > n.p('tol_pos_mm') or er > n.p('tol_rot_deg'):
            raise Abortar(f'La pose real difiere de la pedida {ep:.2f} mm / {er:.2f}°: la cinemática '
                          f'{k.nombre} no coincide con el robot. Detenido.')
    log.info(f'\n{n.FIGURA.upper()} ARTICULAR TERMINADO. PASA. Peor error de pose: {peor[0]:.2f} mm, {peor[1]:.2f}°'
             + (f'\n  Registro: {reg.ruta}' if reg.ruta else ''))


def main():
    raise SystemExit(correr(CuadradoArticular, logica))
