#!/usr/bin/env python3
"""Puente AN5 SIMULADO, para practicar la guía sin robot.

  python3 sim/puente_falso.py [--tool 2] [--falla ...] [--q q1 .. q6]
                                                     [--herramienta_mm 167]

Publica lo mismo que an5_puente: /joint_states, /an5/pose_tcp, /an5/en_movimiento,
/an5/resultado y nonrt_state_data. Atiende /an5/cmd/articular (MoveJ), /an5/cmd/cartesiano
(MoveL, en línea recta) y /an5/cmd/detener (StopMotion). Arranca en home.

Fallas que se pueden inyectar (--falla) para ver actuar la seguridad:
  desvio    en cada MoveJ, J1 se pasa 4° de su rango a mitad de camino
  linea     en cada MoveL, el TCP se sale 8 mm de la línea recta a mitad de camino
  tcp       la pose reportada lleva +30 mm más en z de la herramienta (TCP mal configurado)

Como el AN5 real, el TCP reportado está --herramienta_mm (167 mm) más allá de la brida, en z.
  error     error_code = 1
  rechazo   responde RECHAZADO a todo comando

OJO: aquí la pose "real" sale de la FK del puente (casi igual a fr5). Que fr5 pase en el
simulador NO demuestra nada: la cinemática correcta solo se decide con el robot real.
Usa un ROS_DOMAIN_ID distinto al del robot:  export ROS_DOMAIN_ID=77
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from frhal_msgs.msg import FRState
from an5_bridge import cinematica
from an5_mover_path.cinematica_usuario import fr5_kinematics as fr5
from an5_mover_path.cinematicas import HERRAMIENTA_MM

Q_HOME = [-96.09, -109.57, 113.19, -122.9, -89.58, -129.61]
GRADOS_POR_S_AL_1PCT = 3.0     # velocidad articular simulada (más rápida que la real)
MM_POR_S_AL_1PCT = 4.0         # velocidad lineal simulada


class PuenteFalso(Node):
    def __init__(self, a):
        super().__init__('puente_falso')
        self.a = a
        self.q = list(a.q)
        self.P = fr5.ParamsFR5(d6=fr5.D6_BRIDA + a.herramienta_mm / 1000.0)   # TCP de la herramienta
        self.pose = self._pose_tcp(self.q)
        self.mov = False
        self.tray = None          # ('j', q0, q1, t0, dur) | ('l', p0, p1, t0, dur)
        self.n_art = self.n_cart = 0
        self.pp = self.create_publisher(PoseStamped, '/an5/pose_tcp', 10)
        self.pm = self.create_publisher(Bool, '/an5/en_movimiento', 10)
        self.pr = self.create_publisher(String, '/an5/resultado', 10)
        self.pj = self.create_publisher(JointState, '/joint_states', 10)
        self.pf = self.create_publisher(FRState, 'nonrt_state_data', 10)
        self.create_subscription(Float64MultiArray, '/an5/cmd/articular', self.articular, 10)
        self.create_subscription(Float64MultiArray, '/an5/cmd/cartesiano', self.cartesiano, 10)
        self.create_subscription(Empty, '/an5/cmd/detener', self.detener, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Puente SIMULADO listo (tool={a.tool}, herramienta={a.herramienta_mm} mm, '
                               f'falla={a.falla or "ninguna"}).')

    def _pose_tcp(self, q):
        """Pose del TCP de la herramienta: brida (FK del puente) + herramienta_mm en su eje z."""
        p = list(cinematica.fk_pose_mm_deg(q))
        R = cinematica.rpy_deg_a_matriz(*p[3:])
        return [p[i] + self.a.herramienta_mm * R[i][2] for i in range(3)] + p[3:]

    def _rechazar(self):
        if self.a.falla == 'rechazo':
            self.pr.publish(String(data='RECHAZADO: comando (simulado)'))
            return True
        if self.mov:
            self.pr.publish(String(data='RECHAZADO: el robot todavía está ejecutando el comando anterior'))
            return True
        return False

    def articular(self, m):
        if self._rechazar():
            return
        q1 = list(m.data[:6])
        vel = m.data[6] if len(m.data) > 6 else 5.0
        d = max(abs(a - b) for a, b in zip(self.q, q1))
        self.tray = ('j', list(self.q), q1, time.monotonic(),
                     max(0.4, d / (GRADOS_POR_S_AL_1PCT * max(1.0, vel))))
        self.mov = True
        self.n_art += 1
        self.pr.publish(String(data=f'ACEPTADO: MoveJ a {[round(v, 3) for v in q1]}'))

    def cartesiano(self, m):
        if self._rechazar():
            return
        p1 = list(m.data[:6])
        vel = m.data[6] if len(m.data) > 6 else 5.0
        if fr5.ik_fairino(*p1, q_actual_grados=self.q, params=self.P, salto_max_grados=None) is None:
            self.pr.publish(String(data='RECHAZADO: pose inalcanzable (simulado)'))
            return
        d = math.dist(self.pose[:3], p1[:3])
        self.tray = ('l', list(self.pose), p1, time.monotonic(),
                     max(0.4, d / (MM_POR_S_AL_1PCT * max(1.0, vel))))
        self.mov = True
        self.n_cart += 1
        self.pr.publish(String(data=f'ACEPTADO: MoveL a {[round(v, 3) for v in p1]}'))

    def detener(self, _m):
        self.get_logger().info(f'STOP recibido q={[round(v, 2) for v in self.q]}')
        self.tray = None
        self.mov = False

    def tick(self):
        if self.tray:
            tipo, a, b, t0, dur = self.tray
            u = min(1.0, (time.monotonic() - t0) / dur)
            if tipo == 'j':
                self.q = [x + (y - x) * u for x, y in zip(a, b)]
                if self.a.falla == 'desvio' and 0.4 < u < 0.9:
                    self.q[0] = max(a[0], b[0]) + 4.0
            else:
                bb = list(b)
                for j in range(3, 6):
                    bb[j] = a[j] + ((b[j] - a[j] + 180) % 360 - 180)
                p = [x + (y - x) * u for x, y in zip(a, bb)]
                if self.a.falla == 'linea' and 0.4 < u < 0.9:
                    p[2] += 8.0
                qn = fr5.ik_fairino(*p, q_actual_grados=self.q, params=self.P, salto_max_grados=None)
                if qn is not None:
                    self.q = [float(v) for v in qn]
            if u >= 1.0:
                self.tray = None
                self.mov = False
                if tipo == 'l':
                    qn = fr5.ik_fairino(*b, q_actual_grados=self.q, params=self.P, salto_max_grados=None)
                    self.q = [float(v) for v in qn]
        self.pose = self._pose_tcp(self.q)
        p = list(self.pose)
        if self.a.falla == 'tcp':
            R = cinematica.rpy_deg_a_matriz(*p[3:])
            p = [p[i] + 30.0 * R[i][2] for i in range(3)] + p[3:]
        m = PoseStamped()
        m.header.frame_id = 'base_link'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0] / 1000, p[1] / 1000, p[2] / 1000
        o = m.pose.orientation
        o.x, o.y, o.z, o.w = cinematica.rpy_deg_a_cuaternion(*p[3:])
        self.pp.publish(m)
        self.pm.publish(Bool(data=self.mov))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [f'j{k}' for k in range(1, 7)]
        js.position = [math.radians(v) for v in self.q]
        self.pj.publish(js)
        f = FRState()
        f.tool_num = self.a.tool
        f.error_code = 1 if self.a.falla == 'error' else 0
        f.j1_cur_pos, f.j2_cur_pos, f.j3_cur_pos, f.j4_cur_pos, f.j5_cur_pos, f.j6_cur_pos = self.q
        (f.cart_x_cur_pos, f.cart_y_cur_pos, f.cart_z_cur_pos,
         f.cart_a_cur_pos, f.cart_b_cur_pos, f.cart_c_cur_pos) = p
        f.robot_motion_done = 0 if self.mov else 1
        self.pf.publish(f)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tool', type=int, default=2, help='tool_num reportado (el driver mueve con 2)')
    ap.add_argument('--falla', default='', choices=['', 'desvio', 'linea', 'tcp', 'error', 'rechazo'])
    ap.add_argument('--herramienta_mm', type=float, default=HERRAMIENTA_MM,
                    help='largo de la herramienta: TCP = brida + esto en z (0 = brida)')
    ap.add_argument('--q', nargs=6, type=float, default=Q_HOME, help='posición inicial (grados)')
    a = ap.parse_args()
    rclpy.init()
    n = PuenteFalso(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.get_logger().info(f'MoveJ={n.n_art} MoveL={n.n_cart} q_final={[round(v, 3) for v in n.q]}')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
