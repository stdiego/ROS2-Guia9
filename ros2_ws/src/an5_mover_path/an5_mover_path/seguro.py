"""Enlace secuencial y prudente con el puente AN5 (lectura de topics, MoveJ y MoveL vigilados).

rclpy gira en un hilo aparte y la lógica del script es secuencial en el hilo principal.
Ctrl+C en cualquier momento -> StopMotion (ver correr()).

Capas de seguridad que aplica este módulo (además de las del puente an5_puente):
  - antes de mover: llegan los topics, sin error ni paro de emergencia, robot quieto,
    cerca de home, herramienta activa = la del driver (para MoveL);
  - durante el movimiento: envolvente articular (MoveJ y, con IK, también MoveL) y, en MoveL,
    desvío de la línea recta; si algo sale de rango -> StopMotion inmediato;
  - al llegar: error articular y de pose dentro de tolerancia.
"""
import csv
import datetime
import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from frhal_msgs.msg import FRState

from an5_bridge import cinematica
from an5_mover_path.trayectoria import Q_HOME, distancia_a_segmento   # noqa: F401 (Q_HOME se reexporta)

TOOL_DRIVER = 2          # MoveJLC_tool por defecto del driver fr_ros2 (ROS_API.cpp)


class Abortar(Exception):
    """Detiene el script con un mensaje claro."""


def fmt(v, dec=2):
    return '[' + ', '.join(f'{x:.{dec}f}' for x in v) + ']'


class Enlace(Node):
    def __init__(self, nombre):
        super().__init__(nombre)
        self._lock = threading.Lock()
        self.q = None            # grados, de /joint_states
        self.t_q = 0.0
        self.pose = None         # mm y grados, de /an5/pose_tcp
        self.fr = None           # último FRState (nonrt_state_data)
        self.en_mov = False
        self.resultados = []
        self.moviendo = False
        self.vigilante_q = None      # función(q) con cada /joint_states durante un movimiento
        self.vigilante_pose = None   # función(pose) con cada /an5/pose_tcp durante un MoveL
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.create_subscription(PoseStamped, '/an5/pose_tcp', self._on_pose, 10)
        self.create_subscription(FRState, 'nonrt_state_data', self._on_fr, 10)
        self.create_subscription(Bool, '/an5/en_movimiento', self._on_mov, 10)
        self.create_subscription(String, '/an5/resultado', self._on_res, 10)
        self.pub_art = self.create_publisher(Float64MultiArray, '/an5/cmd/articular', 10)
        self.pub_cart = self.create_publisher(Float64MultiArray, '/an5/cmd/cartesiano', 10)
        self.pub_stop = self.create_publisher(Empty, '/an5/cmd/detener', 10)

    def p(self, nombre):
        return self.get_parameter(nombre).value

    # ---------- callbacks (hilo de rclpy) ----------
    def _on_js(self, m):
        orden = {n: i for i, n in enumerate(m.name)}
        try:
            q = [math.degrees(m.position[orden[f'j{k}']]) for k in range(1, 7)]
        except KeyError:
            q = [math.degrees(v) for v in m.position[:6]]
        with self._lock:
            self.q, self.t_q = q, time.monotonic()
        if self.vigilante_q is not None:
            self.vigilante_q(q)

    def _on_pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        self.pose = [p.x * 1000.0, p.y * 1000.0, p.z * 1000.0,
                     *cinematica.cuaternion_a_rpy_deg(o.x, o.y, o.z, o.w)]
        if self.vigilante_pose is not None:
            self.vigilante_pose(self.pose)

    def _on_fr(self, m):
        self.fr = m

    def _on_mov(self, m):
        self.en_mov = m.data

    def _on_res(self, m):
        self.resultados.append(m.data)

    # ---------- lectura y chequeos previos ----------
    def esperar_datos(self, timeout=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.q is not None and self.pose is not None and self.fr is not None:
                return
            time.sleep(0.05)
        faltan = [n for n, v in (('/joint_states', self.q), ('/an5/pose_tcp', self.pose),
                                 ('nonrt_state_data', self.fr)) if v is None]
        if self.q is None or self.pose is None:
            raise Abortar(f'No llegan datos de: {", ".join(faltan)}. ¿Está corriendo '
                          '"ros2 launch an5_bringup an5_real.launch.py" (o el simulador)?')
        self.get_logger().warn('No llega nonrt_state_data: no se pueden verificar error, '
                               'paro de emergencia ni herramienta activa.')

    def q_actual(self):
        with self._lock:
            if self.q is None or time.monotonic() - self.t_q > 1.0:
                raise Abortar('/joint_states dejó de llegar (más de 1 s sin datos).')
            return list(self.q)

    def pose_controlador(self):
        """Pose del TCP según el controlador (FRState en mm y °; si no, /an5/pose_tcp)."""
        f = self.fr
        if f is None:
            return list(self.pose)
        return [f.cart_x_cur_pos, f.cart_y_cur_pos, f.cart_z_cur_pos,
                f.cart_a_cur_pos, f.cart_b_cur_pos, f.cart_c_cur_pos]

    def revisar_estado(self):
        """Aborta si el controlador reporta error o paro de emergencia."""
        f = self.fr
        if f is None:
            return
        if f.emg != 0:
            raise Abortar('Paro de emergencia activo (emg != 0).')
        if f.error_code != 0:
            raise Abortar(f'El controlador reporta error_code={f.error_code}. Revisa la causa y '
                          'resetea: ros2 topic pub --once /an5/cmd/reset_errores std_msgs/msg/Empty')

    def revisar_home(self, q_home, tol_deg):
        q = self.q_actual()
        d = [abs(a - b) for a, b in zip(q, q_home)]
        if max(d) > tol_deg:
            j = d.index(max(d))
            raise Abortar(f'El robot está lejos de home: J{j + 1} difiere {d[j]:.1f}° '
                          f'(tolerancia {tol_deg}°).\n  q actual {fmt(q)}\n  q home   {fmt(q_home)}\n'
                          '  Llévalo con:  ros2 run an5_mover_path ir_a_home')

    def revisar_tool(self, tool_driver):
        """Para MoveL: la pose se reporta en la herramienta activa (tool_num) y el driver mueve
        con MoveJLC_tool. Si difieren, el primer MoveL da un salto."""
        f = self.fr
        if f is None:
            raise Abortar('Sin nonrt_state_data no se puede verificar la herramienta: no se hace MoveL.')
        if f.tool_num != tool_driver or f.work_num != 0:
            raise Abortar(f'Herramienta activa tool={f.tool_num}, user={f.work_num}, pero el driver '
                          f'mueve con tool={tool_driver}, user=0: el primer MoveL daría un salto.\n'
                          f'  Selecciona en el teach pendant la herramienta {tool_driver} y user 0.')

    def promedio_quieto(self, muestras=20, periodo=0.05, max_dispersion_deg=0.05):
        """Promedia q y la pose del controlador con el robot quieto; aborta si se mueve."""
        qs, ps = [], []
        for _ in range(muestras):
            qs.append(self.q_actual())
            ps.append(self.pose_controlador())
            time.sleep(periodo)
        disp = max(max(q[i] for q in qs) - min(q[i] for q in qs) for i in range(6))
        if self.en_mov or disp > max_dispersion_deg:
            raise Abortar(f'El robot se está moviendo (dispersión {disp:.3f}°). Espera a que esté quieto.')
        q = [sum(v[i] for v in qs) / len(qs) for i in range(6)]
        pose = [sum(v[i] for v in ps) / len(ps) for i in range(3)] + ps[-1][3:]
        return q, pose

    # ---------- movimiento ----------
    def detener(self, motivo=''):
        self.pub_stop.publish(Empty())
        self.moviendo = False
        if motivo:
            self.get_logger().error(f'StopMotion: {motivo}')

    def _esperar_fin(self, t0, fallo, timeout_s):
        while not self.resultados:                       # respuesta del puente
            if time.monotonic() - t0 > 3.0:
                raise Abortar('El puente no respondió al comando (¿an5_puente corriendo?).')
            time.sleep(0.02)
        if self.resultados[0].startswith('RECHAZADO'):
            raise Abortar(f'El puente rechazó el punto: {self.resultados[0]}')
        time.sleep(0.5)                                  # dar tiempo a que arranque
        while self.en_mov or time.monotonic() - t0 < 1.0:
            if fallo:
                raise Abortar(fallo[0])
            self.revisar_estado()
            if time.monotonic() - t0 > timeout_s:
                self.detener('el movimiento no terminó a tiempo')
                raise Abortar(f'Timeout de {timeout_s:.0f} s.')
            time.sleep(0.02)
        if fallo:
            raise Abortar(fallo[0])
        time.sleep(0.3)

    def _vigilar_q(self, q_ini, q_obj, margen_deg, fallo):
        lo = [min(a, b) - margen_deg for a, b in zip(q_ini, q_obj)]
        hi = [max(a, b) + margen_deg for a, b in zip(q_ini, q_obj)]

        def vigilar(q):
            if fallo or not self.moviendo:
                return
            for i in range(6):
                if not lo[i] <= q[i] <= hi[i]:
                    fallo.append(f'J{i + 1}={q[i]:.2f}° salió de [{lo[i]:.2f}, {hi[i]:.2f}]°')
                    self.detener(fallo[0])
                    return
        return vigilar

    def mover_articular(self, q_obj, vel_pct, margen_deg=2.0, tol_deg=0.5, timeout_s=120.0):
        """MoveJ a q_obj vigilado. Devuelve la q medida al llegar. Lanza Abortar si falla.
        Cada articulación debe quedar en [min(q_ini, q_obj) - margen, max(...) + margen]."""
        self.revisar_estado()
        q_ini = self.q_actual()
        fallo = []
        self.resultados.clear()
        self.vigilante_q = self._vigilar_q(q_ini, q_obj, margen_deg, fallo)
        self.moviendo = True
        self.pub_art.publish(Float64MultiArray(data=[float(v) for v in q_obj] + [float(vel_pct)]))
        try:
            self._esperar_fin(time.monotonic(), fallo, timeout_s)
            q_fin = self.q_actual()
        finally:
            self.vigilante_q = None
            self.moviendo = False
        err = max(abs(a - b) for a, b in zip(q_fin, q_obj))
        if err > tol_deg:
            raise Abortar(f'Llegó con error articular {err:.2f}° (> {tol_deg}°): q={fmt(q_fin)}')
        return q_fin

    def mover_cartesiano(self, pose_obj, vel_pct, desvio_max_mm=5.0, tol_mm=1.0, tol_deg=0.5,
                         q_esperada=None, margen_deg=5.0, timeout_s=120.0):
        """MoveL a pose_obj vigilado. Durante el movimiento el TCP no puede alejarse más de
        desvio_max_mm de la línea recta; con q_esperada (IK del usuario) además se vigila la
        envolvente articular (detecta volteos de muñeca). Devuelve la pose medida al llegar."""
        self.revisar_estado()
        p_ini = self.pose_controlador()
        q_ini = self.q_actual()
        fallo = []

        def vigilar_pose(p):
            if fallo or not self.moviendo:
                return
            d = distancia_a_segmento(p, p_ini, pose_obj)
            if d > desvio_max_mm:
                fallo.append(f'el TCP se desvió {d:.1f} mm de la línea recta (máx {desvio_max_mm} mm)')
                self.detener(fallo[0])

        self.resultados.clear()
        self.vigilante_pose = vigilar_pose
        if q_esperada is not None:
            self.vigilante_q = self._vigilar_q(q_ini, q_esperada, margen_deg, fallo)
        self.moviendo = True
        self.pub_cart.publish(Float64MultiArray(data=[float(v) for v in pose_obj] + [float(vel_pct)]))
        try:
            self._esperar_fin(time.monotonic(), fallo, timeout_s)
            p_fin = self.pose_controlador()
        finally:
            self.vigilante_pose = None
            self.vigilante_q = None
            self.moviendo = False
        ep = math.dist(p_fin[:3], pose_obj[:3])
        er = cinematica.angulo_entre_deg(p_fin[3:6], pose_obj[3:6])
        if ep > tol_mm or er > tol_deg:
            raise Abortar(f'Llegó con error {ep:.2f} mm / {er:.2f}° (tolerancia {tol_mm} mm / {tol_deg}°)')
        return p_fin


class Registro:
    """CSV de lo que pasó en cada punto (para la evaluación de la guía)."""

    def __init__(self, ruta, encabezado):
        self.ruta = ruta
        if ruta:
            os.makedirs(os.path.dirname(os.path.abspath(ruta)), exist_ok=True)
            nuevo = not os.path.exists(ruta)
            self.fh = open(ruta, 'a', newline='')
            self.w = csv.writer(self.fh)
            if nuevo:
                self.w.writerow(['fecha'] + encabezado)

    def fila(self, valores):
        if self.ruta:
            self.w.writerow([datetime.datetime.now().isoformat(timespec='seconds')] +
                            [round(v, 4) if isinstance(v, float) else v for v in valores])
            self.fh.flush()


def esperar_enter(texto):
    input(texto)


def correr(clase, logica):
    """Crea el nodo, gira rclpy en un hilo y ejecuta logica(nodo) en el hilo principal.
    Códigos de salida: 0 bien, 1 abortado por seguridad, 130 Ctrl+C."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = clase()
    ex = SingleThreadedExecutor()
    ex.add_node(nodo)

    def girar():
        try:
            ex.spin()
        except Exception:           # el executor se cierra al salir
            pass

    hilo = threading.Thread(target=girar, daemon=True)
    hilo.start()
    codigo = 0
    try:
        logica(nodo)
    except Abortar as e:
        nodo.get_logger().error(str(e))
        codigo = 1
    except (KeyboardInterrupt, EOFError):
        nodo.get_logger().warn('Ctrl+C: enviando StopMotion al robot.')
        nodo.detener()
        time.sleep(0.3)
        codigo = 130
    finally:
        if nodo.moviendo:
            nodo.detener('salida inesperada')
            time.sleep(0.3)
        ex.shutdown(timeout_sec=1.0)
        hilo.join(timeout=2.0)
        nodo.destroy_node()
        rclpy.try_shutdown()
    return codigo
