"""Nodo puente AN5: interfaz de topics sencilla y segura sobre el driver fr_ros2.

  Estudiante  --topics-->  an5_puente  --servicio /FR_ROS_API_service-->  fr_ros2  --TCP-->  FR5

Publica
  /joint_states          sensor_msgs/JointState   posiciones en rad (j1..j6)
  /an5/pose_tcp          geometry_msgs/PoseStamped pose de la herramienta (m, cuaternión)
  /an5/en_movimiento     std_msgs/Bool            True mientras el robot ejecuta un comando
  /an5/estado            std_msgs/String          resumen legible (modo, errores, paro)
  /an5/resultado         std_msgs/String          "ACEPTADO: ..." / "RECHAZADO: ..." por comando
  /an5/caja_seguridad    visualization_msgs/Marker caja de trabajo para RViz

Escucha
  /an5/cmd/articular     std_msgs/Float64MultiArray [j1..j6] en grados (+ velocidad % opcional)
  /an5/cmd/cartesiano    std_msgs/Float64MultiArray [x,y,z mm, rx,ry,rz grados] (+ velocidad)
  /an5/cmd/pose          geometry_msgs/PoseStamped  pose en base_link (m + cuaternión), MoveL
  /an5/cmd/detener       std_msgs/Empty             StopMotion()
  /an5/cmd/reset_errores std_msgs/Empty             ResetAllError()

Todas las reglas de seguridad están en an5_bridge/seguridad.py y se configuran
en an5_bringup/config/an5_seguridad.yaml.
"""
from collections import deque
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from frhal_msgs.msg import FRState
from frhal_msgs.srv import ROSCmdInterface
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from visualization_msgs.msg import Marker

from . import cinematica
from .seguridad import (LimitesSeguridad, limitar_velocidad, validar_articular,
                        validar_cartesiano)

NOMBRES_ARTICULACIONES = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']


class PuenteAN5(Node):

    def __init__(self):
        super().__init__('an5_puente')

        # ---------------- parámetros ----------------
        p = self.declare_parameter
        p('servicio_driver', '/FR_ROS_API_service')
        p('topic_estado_driver', 'nonrt_state_data')
        p('frame_base', 'base_link')
        p('velocidad_max_pct', 20.0)
        p('velocidad_defecto_pct', 10.0)
        p('max_salto_articular_deg', 90.0)
        p('herramienta_z_mm', 0.0)
        p('timeout_estado_s', 1.0)
        p('rechazar_si_en_movimiento', True)
        p('caja_x_mm', [-600.0, 600.0])
        p('caja_y_mm', [-600.0, 600.0])
        p('caja_z_mm', [100.0, 900.0])
        p('limite_min_deg', [-170.0, -260.0, -155.0, -260.0, -170.0, -170.0])
        p('limite_max_deg', [170.0, 80.0, 155.0, 80.0, 170.0, 170.0])
        p('detener_al_salir', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        mins, maxs = list(g('limite_min_deg')), list(g('limite_max_deg'))
        self.lim = LimitesSeguridad(
            articulares_deg=list(zip(mins, maxs)),
            caja_x_mm=tuple(g('caja_x_mm')),
            caja_y_mm=tuple(g('caja_y_mm')),
            caja_z_mm=tuple(g('caja_z_mm')),
            max_salto_articular_deg=float(g('max_salto_articular_deg')),
            velocidad_max_pct=float(g('velocidad_max_pct')),
            herramienta_z_mm=float(g('herramienta_z_mm')),
        )
        self.vel_defecto = limitar_velocidad(float(g('velocidad_defecto_pct')), self.lim)
        self.frame_base = g('frame_base')
        self.timeout_estado = float(g('timeout_estado_s'))
        self.rechazar_en_mov = bool(g('rechazar_si_en_movimiento'))
        self.detener_al_salir = bool(g('detener_al_salir'))

        # ---------------- estado interno ----------------
        self.joints_deg = None
        self.t_ultimo_estado = 0.0
        self.motion_done = 1
        self.en_movimiento = False
        self.t_envio = 0.0
        self.vio_movimiento = False
        self.estado_texto = ''
        self.cola = deque()          # comandos de texto pendientes para el driver
        self.esperando_respuesta = False

        # ---------------- comunicación ----------------
        self.cliente = self.create_client(ROSCmdInterface, g('servicio_driver'))

        self.pub_joints = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/an5/pose_tcp', 10)
        self.pub_mov = self.create_publisher(Bool, '/an5/en_movimiento', 10)
        self.pub_estado = self.create_publisher(String, '/an5/estado', 10)
        self.pub_resultado = self.create_publisher(String, '/an5/resultado', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_caja = self.create_publisher(Marker, '/an5/caja_seguridad', latched)

        self.create_subscription(FRState, g('topic_estado_driver'), self._on_estado, 10)
        self.create_subscription(Float64MultiArray, '/an5/cmd/articular', self._on_articular, 10)
        self.create_subscription(Float64MultiArray, '/an5/cmd/cartesiano', self._on_cartesiano, 10)
        self.create_subscription(PoseStamped, '/an5/cmd/pose', self._on_pose, 10)
        self.create_subscription(Empty, '/an5/cmd/detener', self._on_detener, 10)
        self.create_subscription(Empty, '/an5/cmd/reset_errores', self._on_reset, 10)

        self.create_timer(0.02, self._procesar_cola)
        self.create_timer(0.1, self._vigilar)
        self._publicar_caja()

        self.get_logger().info(
            f'Puente AN5 listo. Velocidad máx {self.lim.velocidad_max_pct:.0f} %, '
            f'caja X{self.lim.caja_x_mm} Y{self.lim.caja_y_mm} Z{self.lim.caja_z_mm} mm.')

    # ================= estado del robot =================
    def _on_estado(self, m: FRState):
        self.t_ultimo_estado = time.monotonic()
        self.joints_deg = [m.j1_cur_pos, m.j2_cur_pos, m.j3_cur_pos,
                           m.j4_cur_pos, m.j5_cur_pos, m.j6_cur_pos]
        self.motion_done = m.robot_motion_done

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = NOMBRES_ARTICULACIONES
        js.position = [math.radians(v) for v in self.joints_deg]
        self.pub_joints.publish(js)

        ps = PoseStamped()
        ps.header.stamp = js.header.stamp
        ps.header.frame_id = self.frame_base
        ps.pose.position.x = m.cart_x_cur_pos / 1000.0
        ps.pose.position.y = m.cart_y_cur_pos / 1000.0
        ps.pose.position.z = m.cart_z_cur_pos / 1000.0
        qx, qy, qz, qw = cinematica.rpy_deg_a_cuaternion(
            m.cart_a_cur_pos, m.cart_b_cur_pos, m.cart_c_cur_pos)
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        self.pub_pose.publish(ps)

        texto = (f'modo={"auto" if m.robot_mode == 0 else "manual"} '
                 f'error={m.error_code} paro_emergencia={m.emg} '
                 f'movimiento_terminado={m.robot_motion_done}')
        if texto != self.estado_texto:
            self.estado_texto = texto
            self.pub_estado.publish(String(data=texto))
            if m.error_code != 0 or m.emg != 0:
                self.get_logger().warn('Estado del robot: ' + texto)

    def _estado_fresco(self):
        return (self.joints_deg is not None and
                time.monotonic() - self.t_ultimo_estado <= self.timeout_estado)

    def _vigilar(self):
        # Fin de movimiento: el controlador tarda unos ciclos en marcar
        # robot_motion_done=0 tras recibir un MoveJ, así que no se da por
        # terminado hasta verlo moverse (o 1 s sin que arranque).
        if self.en_movimiento:
            if self.motion_done == 0:
                self.vio_movimiento = True
            elif self.vio_movimiento or time.monotonic() - self.t_envio > 1.0:
                if not self.cola and not self.esperando_respuesta:
                    self.en_movimiento = False
        self.pub_mov.publish(Bool(data=self.en_movimiento))

    # ================= comandos del estudiante =================
    def _resultado(self, ok, texto):
        msg = ('ACEPTADO: ' if ok else 'RECHAZADO: ') + texto
        self.pub_resultado.publish(String(data=msg))
        (self.get_logger().info if ok else self.get_logger().warn)(msg)

    def _precondiciones(self):
        if not self.cliente.service_is_ready():
            return False, 'el driver fr_ros2 no está disponible (¿está corriendo?)'
        if not self._estado_fresco():
            return False, 'no llega el estado del robot (nonrt_state_data); revisa la conexión'
        if self.rechazar_en_mov and self.en_movimiento:
            return False, 'el robot todavía está ejecutando el comando anterior'
        return True, ''

    @staticmethod
    def _separar_vel(datos, n):
        datos = list(datos)
        vel = datos[n] if len(datos) > n else None
        return datos[:n], vel

    def _on_articular(self, msg: Float64MultiArray):
        q, vel = self._separar_vel(msg.data, 6)
        ok, motivo = self._precondiciones()
        if ok:
            ok, motivo = validar_articular(q, self.joints_deg, self.lim)
        if not ok:
            self._resultado(False, 'articular ' + motivo)
            return
        v = limitar_velocidad(vel if vel is not None else self.vel_defecto, self.lim)
        csv = ','.join(f'{a:.3f}' for a in q)
        self._encolar([f'JNTPoint(1,{csv})', f'MoveJ(JNT1,{v:.0f})'])
        self._resultado(True, f'MoveJ a [{csv}] grados, velocidad {v:.0f} %')

    def _mover_cartesiano(self, pose, vel, origen):
        ok, motivo = self._precondiciones()
        if ok:
            ok, motivo = validar_cartesiano(pose, self.lim)
        if not ok:
            self._resultado(False, f'{origen} {motivo}')
            return
        v = limitar_velocidad(vel if vel is not None else self.vel_defecto, self.lim)
        csv = ','.join(f'{a:.3f}' for a in pose)
        self._encolar([f'CARTPoint(1,{csv})', f'MoveL(CART1,{v:.0f})'])
        self._resultado(True, f'MoveL a [{csv}] (mm, grados), velocidad {v:.0f} %')

    def _on_cartesiano(self, msg: Float64MultiArray):
        pose, vel = self._separar_vel(msg.data, 6)
        self._mover_cartesiano(pose, vel, 'cartesiano')

    def _on_pose(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != self.frame_base:
            self._resultado(False, f'pose en el marco "{msg.header.frame_id}"; '
                                   f'transfórmala a "{self.frame_base}" con TF2 antes de enviarla')
            return
        o = msg.pose.orientation
        rx, ry, rz = cinematica.cuaternion_a_rpy_deg(o.x, o.y, o.z, o.w)
        p = msg.pose.position
        self._mover_cartesiano([p.x * 1000.0, p.y * 1000.0, p.z * 1000.0, rx, ry, rz],
                               None, 'pose')

    def _on_detener(self, _msg):
        self.cola.clear()
        self.cola.appendleft('StopMotion()')
        self.en_movimiento = False
        self._resultado(True, 'StopMotion enviado')

    def _on_reset(self, _msg):
        self._encolar(['ResetAllError()'], es_movimiento=False)
        self._resultado(True, 'ResetAllError enviado')

    # ================= envío ordenado al driver =================
    def _encolar(self, comandos, es_movimiento=True):
        self.cola.extend(comandos)
        if es_movimiento:
            self.en_movimiento = True
            self.vio_movimiento = False
            self.t_envio = time.monotonic()

    def _procesar_cola(self):
        # Un comando a la vez: JNTPoint debe llegar antes que su MoveJ.
        if self.esperando_respuesta or not self.cola or not self.cliente.service_is_ready():
            return
        cmd = self.cola.popleft()
        req = ROSCmdInterface.Request()
        req.cmd_str = cmd
        self.esperando_respuesta = True
        futuro = self.cliente.call_async(req)
        futuro.add_done_callback(lambda f, c=cmd: self._respuesta(f, c))

    def _respuesta(self, futuro, cmd):
        self.esperando_respuesta = False
        try:
            res = futuro.result().cmd_res
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Fallo llamando al driver con {cmd}: {e}')
            self.cola.clear()
            return
        if res.strip() != '1':
            self.get_logger().warn(f'El driver respondió "{res}" a {cmd} (se esperaba "1")')
            if cmd.startswith(('JNTPoint', 'CARTPoint')):
                self.cola.clear()  # no mandar el MoveJ/MoveL de un punto mal definido
                self.en_movimiento = False
                self._resultado(False, f'el driver no aceptó {cmd}')

    # ================= RViz =================
    def _publicar_caja(self):
        m = Marker()
        m.header.frame_id = self.frame_base
        m.ns, m.id, m.type, m.action = 'an5', 0, Marker.CUBE, Marker.ADD
        (x0, x1), (y0, y1), (z0, z1) = self.lim.caja_x_mm, self.lim.caja_y_mm, self.lim.caja_z_mm
        m.pose.position.x = (x0 + x1) / 2000.0
        m.pose.position.y = (y0 + y1) / 2000.0
        m.pose.position.z = (z0 + z1) / 2000.0
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (x1 - x0) / 1000.0, (y1 - y0) / 1000.0, (z1 - z0) / 1000.0
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.2, 0.15
        self.pub_caja.publish(m)

    def detener_si_corresponde(self):
        if not self.detener_al_salir or not self.cliente.service_is_ready():
            return
        req = ROSCmdInterface.Request()
        req.cmd_str = 'StopMotion()'
        futuro = self.cliente.call_async(req)
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    nodo = PuenteAN5()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            nodo.detener_si_corresponde()
        except Exception:  # noqa: BLE001
            pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
