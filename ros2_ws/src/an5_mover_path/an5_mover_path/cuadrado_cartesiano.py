"""Paso 5 de la guía — cuadrado en CARTESIANO (MoveL), un punto a la vez.

El controlador resuelve la IK (MoveL). Este script vigila durante cada tramo que el TCP no se
aleje de la línea recta (desvio_max_mm) y, con la IK del usuario, que las articulaciones no
salgan de la envolvente esperada (detecta volteos de muñeca). Solo hacerlo DESPUÉS de que
cuadrado_articular haya pasado con la misma escala.

  ros2 run an5_mover_path cuadrado_cartesiano --ros-args -p solo_mostrar:=true    # no mueve
  ros2 run an5_mover_path cuadrado_cartesiano                                     # escala 0.1
  ros2 run an5_mover_path cuadrado_cartesiano --ros-args -p escala:=1.0 -p csv:=cartesiano.csv
"""
from an5_mover_path.cinematicas import error_pose
from an5_mover_path.cuadrado_comun import NodoCuadrado
from an5_mover_path.seguro import TOOL_DRIVER, Registro, correr, esperar_enter


class CuadradoCartesiano(NodoCuadrado):
    def __init__(self):
        super().__init__('cuadrado_cartesiano')
        self.declare_parameter('solo_mostrar', False)
        self.declare_parameter('tool_driver', TOOL_DRIVER)
        self.declare_parameter('desvio_max_mm', 5.0)
        self.declare_parameter('margen_deg', 5.0)


def logica(n):
    log = n.get_logger()
    n.validar_parametros()
    n.esperar_datos()
    n.revisar_estado()
    n.revisar_home([float(v) for v in n.p('q_home')], n.p('tol_home_deg'))
    n.revisar_tool(int(n.p('tool_driver')))
    q0, inicio = n.promedio_quieto()
    k = n.cargar_y_comprobar_cinematica(q0, inicio)
    plan = n.planear(inicio, q0, k)            # la IK solo se usa para vigilar las articulaciones
    n.mostrar_plan(inicio, q0, plan)
    if n.p('solo_mostrar'):
        log.info('solo_mostrar:=true -> no se envía ningún movimiento.')
        return
    vel, paso = n.p('velocidad_pct'), n.p('modo') == 'paso'
    reg = Registro(n.p('csv'), ['modo', 'punto', 's', 'x_ped', 'y_ped', 'z_ped', 'rx_ped', 'ry_ped',
                                'rz_ped', 'x_med', 'y_med', 'z_med', 'rx_med', 'ry_med', 'rz_med',
                                'err_mm', 'err_deg', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6'])
    peor = (0.0, 0.0)
    for i, (s, pose, q, dq, inc) in enumerate(plan, 1):
        if paso:
            esperar_enter(f'[punto {i}/{len(plan)}] s={s:.3f} incl={inc:.2f}°  Enter para MoveL '
                          '(Ctrl+C cancela) ')
        medida = n.mover_cartesiano(pose, vel, n.p('desvio_max_mm'), n.p('tol_pos_mm'),
                                    n.p('tol_rot_deg'), q_esperada=q, margen_deg=n.p('margen_deg'))
        ep, er = error_pose(medida, pose)
        peor = (max(peor[0], ep), max(peor[1], er))
        reg.fila(['cartesiano', i, s, *pose, *medida, ep, er, *n.q_actual()])
        log.info(f'punto {i}/{len(plan)} OK  error {ep:.2f} mm, {er:.2f}°')
    log.info(f'\nCUADRADO CARTESIANO TERMINADO. PASA. Peor error: {peor[0]:.2f} mm, {peor[1]:.2f}°'
             + (f'\n  Registro: {reg.ruta}' if reg.ruta else ''))


def main():
    raise SystemExit(correr(CuadradoCartesiano, logica))
