"""Graba las posiciones del robot mientras se mueve A MANO. NO envía ningún comando al robot.

  ros2 run an5_mover_path capturar_ruta --ros-args -p archivo:=rutas/mia.csv                 # cada 1 s
  ros2 run an5_mover_path capturar_ruta --ros-args -p archivo:=rutas/mia.csv -p modo:=puntos # con Enter

modo continuo: Enter para empezar, una muestra cada periodo_s (1 s), Ctrl+C para terminar.
modo puntos:   Enter guarda la posición actual (robot quieto); "f" + Enter termina.
Guarda por muestra: t, q1..q6 (grados) y x, y, z (mm), rx, ry, rz (grados) del controlador.
"""
import csv
import os
import time

from an5_mover_path.ruta import CAMPOS_POSE, CAMPOS_Q
from an5_mover_path.seguro import Abortar, Enlace, correr, fmt


class CapturarRuta(Enlace):
    def __init__(self):
        super().__init__('capturar_ruta')
        self.declare_parameter('archivo', '')
        self.declare_parameter('modo', 'continuo')      # continuo | puntos
        self.declare_parameter('periodo_s', 1.0)


def logica(n):
    log = n.get_logger()
    modo, periodo = n.p('modo'), float(n.p('periodo_s'))
    if modo not in ('continuo', 'puntos'):
        raise Abortar('modo debe ser "continuo" o "puntos".')
    if not 0.2 <= periodo <= 10.0:
        raise Abortar('periodo_s debe estar entre 0.2 y 10 s.')
    archivo = n.p('archivo') or time.strftime('rutas/ruta_%Y%m%d_%H%M%S.csv')
    if os.path.exists(archivo):
        raise Abortar(f'{archivo} ya existe: usa otro nombre (no se sobrescribe).')
    n.esperar_datos()
    os.makedirs(os.path.dirname(os.path.abspath(archivo)), exist_ok=True)
    total = 0
    with open(archivo, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + CAMPOS_Q + CAMPOS_POSE)
        t0 = time.monotonic()

        def guardar(q, pose):
            nonlocal total
            w.writerow([round(time.monotonic() - t0, 2)] + [round(v, 4) for v in list(q) + list(pose)])
            f.flush()
            total += 1
            log.info(f'muestra {total:3d}  pose {fmt(pose, 1)}')

        # Ctrl+C se atiende aquí para NO enviar StopMotion: este programa no comanda el robot.
        try:
            if modo == 'continuo':
                input(f'Enter para EMPEZAR a grabar cada {periodo} s (Ctrl+C termina) ')
                t0 = siguiente = time.monotonic()
                while True:
                    guardar(n.q_actual(), n.pose_controlador())
                    siguiente += periodo
                    time.sleep(max(0.0, siguiente - time.monotonic()))
            while True:
                if input(f'[punto {total + 1}] Enter guarda, f + Enter termina: ').strip().lower() == 'f':
                    break
                try:
                    guardar(*n.promedio_quieto(10))
                except Abortar as e:
                    log.warn(f'No se guardó: {e}')
        except (KeyboardInterrupt, EOFError):
            print()
    if total == 0:
        os.remove(archivo)
        raise Abortar('No se grabó ningún punto.')
    log.info(f'{total} muestras guardadas en {archivo}\n  Siguiente: '
             f'ros2 run an5_mover_path procesar_ruta {archivo}')


def main():
    raise SystemExit(correr(CapturarRuta, logica))
