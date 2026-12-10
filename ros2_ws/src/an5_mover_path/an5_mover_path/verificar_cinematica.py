"""Paso 2 de la guía — evalúa las cinemáticas contra el robot SIN MOVERLO (no envía comandos).

Con el robot quieto lee la q real (/joint_states) y la pose real del TCP según el controlador
(nonrt_state_data) y, para cada cinemática:
  FK : FK(q_real)              vs pose_real  -> error en mm y grados
  IK : IK(pose_real, q_real)   vs q_real     -> error articular (rama más cercana)
PASA si FK <= tol_pos_mm y tol_rot_deg, e IK <= tol_q_deg.

  ros2 run an5_mover_path verificar_cinematica                         # una lectura
  ros2 run an5_mover_path verificar_cinematica --ros-args -p continuo:=true -p csv:=lecturas.csv
      # mueve el robot A MANO a varias poses; cada vez que se queda quieto en una pose nueva
      # (> cambio_min_deg) se compara automáticamente. Ctrl+C -> resumen.
"""
import time

from an5_mover_path import cinematicas as C
from an5_mover_path.seguro import Abortar, Enlace, Q_HOME, Registro, correr, fmt


# Rangos del puente del curso (an5_seguridad.yaml), algo dentro de los límites del FR5.
# Solo para explicar un error_code del controlador (p. ej. J6 > 175° -> límite de software).
RANGO_AVISO_DEG = [(-170, 170), (-260, 80), (-155, 155), (-260, 80), (-170, 170), (-170, 170)]


class Verificador(Enlace):
    def __init__(self):
        super().__init__('verificar_cinematica')
        self.declare_parameter('cinematicas', ['fr5', 'ur5', 'puente'])
        self.declare_parameter('muestras', 20)
        self.declare_parameter('tol_pos_mm', 2.0)
        self.declare_parameter('tol_rot_deg', 0.5)
        self.declare_parameter('tol_q_deg', 0.5)
        self.declare_parameter('csv', '')
        self.declare_parameter('continuo', False)
        self.declare_parameter('cambio_min_deg', 2.0)
        self.declare_parameter('n_poses', 0)            # 0 = hasta Ctrl+C
        self.declare_parameter('herramienta_mm', C.HERRAMIENTA_MM)  # fr5: TCP = brida + esto en z


def evaluar_lectura(n, kins, q, pose, num, reg):
    log = n.get_logger()
    tp, tr, tq = n.p('tol_pos_mm'), n.p('tol_rot_deg'), n.p('tol_q_deg')
    tool = getattr(n.fr, 'tool_num', '?')
    log.info(f'\n===== Lectura {num} (robot quieto) =====\n'
             f'  q real    [°]      {fmt(q)}\n'
             f'  TCP real  [mm, °]  {fmt(pose)}   (controlador, tool={tool})\n'
             f'  distancia a home: {max(abs(a - b) for a, b in zip(q, Q_HOME)):.2f}°')
    res = {}
    for k in kins:
        ev = C.evaluar(k, q, pose)
        ok = C.pasa(ev, k, tp, tr, tq)
        res[k.nombre] = (ev, ok)
        eh = ev['err_herr']
        txt_ik = ('no tiene' if not k.tiene_ik else 'SIN SOLUCIÓN' if ev['err_ik_deg'] is None
                  else f'{ev["err_ik_deg"]:6.3f}°')
        log.info(f'  [{k.nombre:6s}] FK {ev["err_mm"]:7.2f} mm {ev["err_deg"]:5.2f}°  '
                 f'(ejes herr. x={eh[0]:+.1f} y={eh[1]:+.1f} z={eh[2]:+.1f})  IK {txt_ik}  '
                 f'=> {"PASA" if ok else "FALLA"}')
        if not ok and ev['err_deg'] <= tr and ev['err_mm'] > tp and abs(eh[2]) > 0.8 * ev['err_mm']:
            log.warn(f'  [{k.nombre}] orientación correcta y error casi todo en z de la herramienta '
                     f'({eh[2]:+.1f} mm): el TCP activo del controlador (tool {tool}) no es la brida '
                     'del modelo.' + (f' Prueba -p herramienta_mm:={getattr(k, "herramienta_mm", 0.0) - eh[2]:.1f}'
                                      if k.nombre == 'fr5' else ''))
        reg.fila([num, tool, *q, *pose, k.nombre, *ev['fk'], ev['err_mm'], ev['err_deg'],
                  '' if ev['err_ik_deg'] is None else ev['err_ik_deg'], 'PASA' if ok else 'FALLA'])
    return res


def logica(n):
    log = n.get_logger()
    kins = []
    for nombre in n.p('cinematicas'):
        try:
            kins.append(C.cargar(nombre, n.p('herramienta_mm')))
            log.info(f'cinemática {nombre}: {kins[-1].origen}')
        except Exception as e:
            log.warn(f'{nombre}: no se pudo cargar ({e})')
    if not kins:
        raise Abortar('No se pudo cargar ninguna cinemática.')
    n.esperar_datos()
    if not n.p('continuo'):
        n.revisar_estado()           # en continuo, el ciclo avisa y espera (ver abajo)
    reg = Registro(n.p('csv'), ['lectura', 'tool', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6',
                                'x', 'y', 'z', 'rx', 'ry', 'rz', 'cinematica',
                                'fk_x', 'fk_y', 'fk_z', 'fk_rx', 'fk_ry', 'fk_rz',
                                'err_mm', 'err_deg', 'err_ik_deg', 'veredicto'])
    hist = []
    if not n.p('continuo'):
        q, pose = n.promedio_quieto(int(n.p('muestras')))
        hist.append(evaluar_lectura(n, kins, q, pose, 1, reg))
    else:
        limite = int(n.p('n_poses'))
        log.info('MODO CONTINUO: mueve el robot a mano a otra pose y déjalo quieto unos 2 s. '
                 'Ctrl+C para terminar.')
        q_ult = None
        en_error = False
        try:
            while not limite or len(hist) < limite:
                # Este programa no mueve el robot: ante un error del controlador avisa y espera
                # (no aborta), para no perder las lecturas ya tomadas.
                f = n.fr
                if f is not None and (f.emg != 0 or f.error_code != 0):
                    if not en_error:
                        q_err = n.q_actual()
                        topes = [f'J{i + 1}={v:.1f}°' for i, v in enumerate(q_err)
                                 if not RANGO_AVISO_DEG[i][0] <= v <= RANGO_AVISO_DEG[i][1]]
                        log.warn(f'El controlador reporta error_code={f.error_code} emg={f.emg}. '
                                 'No tomo lecturas hasta que se despeje.\n'
                                 f'  q actual {fmt(q_err)}'
                                 + (f'\n  Cerca o fuera del límite: {", ".join(topes)}. Regrésala a mano '
                                    'dentro del rango y resetea el error en el teach pendant.' if topes else ''))
                        en_error = True
                    time.sleep(0.5)
                    continue
                if en_error:
                    log.info('Error despejado: sigo tomando lecturas.')
                    en_error = False
                    q_ult = None
                q_ahora = n.q_actual()
                if q_ult is not None and \
                        max(abs(a - b) for a, b in zip(q_ahora, q_ult)) < n.p('cambio_min_deg'):
                    time.sleep(0.2)
                    continue
                try:
                    q, pose = n.promedio_quieto(int(n.p('muestras')))
                except Abortar:                  # todavía se mueve
                    time.sleep(0.3)
                    continue
                hist.append(evaluar_lectura(n, kins, q, pose, len(hist) + 1, reg))
                q_ult = q
                log.info('  -> mueve el robot a la siguiente pose (Ctrl+C termina).')
        except KeyboardInterrupt:
            pass
    if not hist:
        log.info('No se tomó ninguna lectura.')
        return
    tp, tr, tq = n.p('tol_pos_mm'), n.p('tol_rot_deg'), n.p('tol_q_deg')
    lineas, pasan = [], []
    for k in kins:
        r = [h[k.nombre] for h in hist]
        ok = sum(1 for _, b in r if b)
        eqs = [ev['err_ik_deg'] for ev, _ in r if ev['err_ik_deg'] is not None]
        lineas.append(f'  {k.nombre:6s}  PASA {ok}/{len(r)}   FK máx {max(ev["err_mm"] for ev, _ in r):7.2f} mm '
                      f'{max(ev["err_deg"] for ev, _ in r):5.2f}°   IK máx '
                      + (f'{max(eqs):6.3f}°' if eqs else ('  —' if not k.tiene_ik else 'sin solución')))
        if ok == len(r) and k.tiene_ik:
            pasan.append(k.nombre)
    log.info(f'\n===== RESUMEN ({len(hist)} lecturas; tolerancias {tp} mm, {tr}°, IK {tq}°) =====\n'
             + '\n'.join(lineas) + '\n  Cinemática válida para mover (pasa todas las lecturas): '
             + (', '.join(pasan) if pasan else 'NINGUNA') +
             (f'\n  Lecturas guardadas en {reg.ruta}' if reg.ruta else ''))
    if not pasan:
        raise Abortar('Ninguna cinemática con IK coincide con el robot: NO mover con cuadrado_articular.')


def main():
    raise SystemExit(correr(Verificador, logica))
