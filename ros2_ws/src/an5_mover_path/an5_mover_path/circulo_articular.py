"""Círculo en ESPACIO ARTICULAR (MoveJ) desde la POSE ACTUAL del robot.

Mismo método que cuadrado_articular (IK del usuario, MoveJ al 1 %, Enter por punto, micro-prueba,
comparación de la pose medida con la pedida). Diferencias:
  - figura: círculo de radio_mm (30) en el plano vertical XZ; la pose actual es el punto más bajo;
  - no exige estar en home (verificar_home:=false); en su lugar, ANTES de mover revisa todo el
    recorrido con las mismas reglas del puente (límites articulares y caja de trabajo).

  ros2 run an5_mover_path circulo_articular --ros-args -p solo_verificar:=true   # no mueve
  ros2 run an5_mover_path circulo_articular                                      # escala 0.1: radio 3 mm
  ros2 run an5_mover_path circulo_articular --ros-args -p escala:=1.0 -p velocidad_pct:=5.0
"""
from rclpy.parameter import Parameter

from an5_bridge import seguridad as reglas_puente
from an5_mover_path.cuadrado_articular import CuadradoArticular, logica
from an5_mover_path.seguro import Abortar, correr
from an5_mover_path.trayectoria import puntos_circulo


class CirculoArticular(CuadradoArticular):
    FIGURA = 'circulo'

    def __init__(self):
        super().__init__('circulo_articular')
        self.declare_parameter('radio_mm', 30.0)
        self.declare_parameter('n_puntos', 24)
        self.declare_parameter('sentido', 1)
        self.declare_parameter('verificar_home', False)
        # El plano por defecto del círculo es el vertical XZ, salvo que se pida otro con -p plano:=
        if 'plano' not in self._parameter_overrides:
            self.set_parameters([Parameter('plano', value='xz')])

    def validar_parametros(self):
        super().validar_parametros()
        if not 0 < self.p('radio_mm') <= 50.0:
            raise Abortar('radio_mm debe estar en (0, 50] mm.')
        if not 8 <= self.p('n_puntos') <= 72:
            raise Abortar('n_puntos debe estar entre 8 y 72.')
        if self.p('sentido') not in (1, -1):
            raise Abortar('sentido debe ser 1 o -1.')

    def comprobar_partida(self):
        if self.p('verificar_home'):
            super().comprobar_partida()
        else:
            self.get_logger().info('El círculo parte de la POSE ACTUAL (no se exige home).')

    def puntos(self, inicio):
        return puntos_circulo(inicio, self.p('radio_mm') * self.p('escala'), self.p('plano'),
                              self.p('n_puntos'), self.p('amplitud_deg'),
                              self.p('amplitud_rz_deg'), self.p('sentido'))

    def descripcion(self):
        return f'Círculo de radio {self.p("radio_mm") * self.p("escala"):.1f} mm'

    def sugerencia_dq(self):
        return 'Sube n_puntos, baja amplitud_deg o cambia la pose de partida.'

    def planear(self, inicio, q0, k):
        plan = super().planear(inicio, q0, k)
        lim = reglas_puente.LimitesSeguridad(herramienta_z_mm=self.p('herramienta_mm'))
        q = list(q0)
        for i, (_, _, qn, _, _) in enumerate(plan, 1):
            ok, motivo = reglas_puente.validar_articular(qn, q, lim)
            if not ok:
                raise Abortar(f'Punto {i}: el puente lo rechazaría ({motivo}). Cambia la pose de partida.')
            q = qn
        self.get_logger().info('Todos los puntos cumplen los límites y la caja por defecto del puente.')
        return plan


def main():
    raise SystemExit(correr(CirculoArticular, logica))
