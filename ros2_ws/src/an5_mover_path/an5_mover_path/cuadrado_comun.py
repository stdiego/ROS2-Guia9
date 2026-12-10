"""Parámetros, plan y tabla comunes a cuadrado_articular y cuadrado_cartesiano."""
from an5_mover_path import cinematicas as C
from an5_mover_path.seguro import Abortar, Enlace, Q_HOME, fmt
from an5_mover_path.trayectoria import PLANOS, inclinacion_deg, puntos_cuadrado


class NodoCuadrado(Enlace):
    FIGURA = 'cuadrado'

    def puntos(self, inicio):
        """[(s, pose), ...] de la figura, sin el inicio."""
        return puntos_cuadrado(inicio, self.p('lado_mm') * self.p('escala'), self.p('plano'),
                               int(self.p('puntos_por_lado')), self.p('amplitud_deg'),
                               self.p('amplitud_rz_deg'))

    def descripcion(self):
        return f'Cuadrado {self.p("lado_mm") * self.p("escala"):.1f} mm'

    def sugerencia_dq(self):
        return 'Sube puntos_por_lado o baja amplitud_deg.'

    def __init__(self, nombre):
        super().__init__(nombre)
        d = self.declare_parameter
        d('lado_mm', 60.0)
        d('escala', 0.1)              # 0.1 -> cuadrado de 6 mm (primera prueba); luego 0.5 y 1.0
        d('plano', 'xy')
        d('puntos_por_lado', 6)
        d('amplitud_deg', 5.0)        # variación de rx / ry
        d('amplitud_rz_deg', 0.0)     # giro sobre el eje de la herramienta
        d('amplitud_max_deg', 10.0)
        d('velocidad_pct', 1.0)
        d('modo', 'paso')             # paso (Enter antes de cada punto) | continuo
        d('cinematica', 'fr5')        # fr5 | ur5 (la que pasó verificar_cinematica)
        d('herramienta_mm', C.HERRAMIENTA_MM)  # fr5: TCP = brida + esto en z (el mismo de verificar)
        d('dq_max_deg', 5.0)          # salto articular máximo permitido entre puntos
        d('q_home', Q_HOME)
        d('tol_home_deg', 5.0)
        d('tol_pos_mm', 2.0)
        d('tol_rot_deg', 0.5)
        d('tol_q_deg', 0.5)
        d('csv', '')

    def validar_parametros(self):
        if self.p('plano') not in PLANOS:
            raise Abortar(f'plano debe ser uno de {list(PLANOS)}')
        if not 0 < self.p('escala') <= 1.0:
            raise Abortar('escala debe estar en (0, 1].')
        if not 0 < self.p('lado_mm') <= 100.0:
            raise Abortar('lado_mm debe estar en (0, 100] mm.')
        if not 1 <= int(self.p('puntos_por_lado')) <= 20:
            raise Abortar('puntos_por_lado debe estar entre 1 y 20.')
        amax = self.p('amplitud_max_deg')
        if max(abs(self.p('amplitud_deg')), abs(self.p('amplitud_rz_deg'))) > amax:
            raise Abortar(f'Amplitud mayor que amplitud_max_deg = {amax}°.')
        if not 1.0 <= self.p('velocidad_pct') <= 10.0:
            raise Abortar('velocidad_pct debe estar entre 1 y 10 % en esta guía.')
        if self.p('modo') not in ('paso', 'continuo'):
            raise Abortar('modo debe ser "paso" o "continuo".')

    def cargar_y_comprobar_cinematica(self, q, pose):
        """Carga la cinemática elegida y la comprueba en la pose actual (falla -> aborta)."""
        try:
            k = C.cargar(self.p('cinematica'), self.p('herramienta_mm'))
        except Exception as e:
            raise Abortar(f'No se pudo cargar la cinemática "{self.p("cinematica")}": {e}')
        if not k.tiene_ik:
            raise Abortar(f'La cinemática "{k.nombre}" no tiene IK.')
        ev = C.evaluar(k, q, pose)
        self.get_logger().info(
            f'Cinemática {k.nombre} en la pose actual: FK {ev["err_mm"]:.2f} mm / {ev["err_deg"]:.2f}°, '
            'IK ' + ('sin solución' if ev['err_ik_deg'] is None else f'{ev["err_ik_deg"]:.3f}°'))
        if not C.pasa(ev, k, self.p('tol_pos_mm'), self.p('tol_rot_deg'), self.p('tol_q_deg')):
            raise Abortar(f'La cinemática "{k.nombre}" NO coincide con el robot en esta pose '
                          f'(tolerancias {self.p("tol_pos_mm")} mm, {self.p("tol_rot_deg")}°, '
                          f'IK {self.p("tol_q_deg")}°). Ejecuta verificar_cinematica y usa la que pase.')
        return k

    def planear(self, inicio, q0, k):
        """Puntos de la figura + IK encadenada. Devuelve [(s, pose, q, dq, incl)] SIN el inicio."""
        pts = self.puntos(inicio)
        plan, q = [], list(q0)
        for i, (s, pose) in enumerate(pts, 1):
            qn = k.ik(pose, q)
            if qn is None:
                raise Abortar(f'Punto {i}: la IK ({k.nombre}) no encuentra solución para {fmt(pose)}.')
            dq = max(abs(a - b) for a, b in zip(qn, q))
            plan.append((s, pose, qn, dq, inclinacion_deg(inicio, pose)))
            q = qn
        return plan

    def mostrar_plan(self, inicio, q0, plan):
        log = self.get_logger()
        log.info(f'\n{self.descripcion()} en {self.p("plano")} (escala {self.p("escala")}), '
                 f'{len(plan)} puntos, orientación ±{self.p("amplitud_deg")}° (rz ±{self.p("amplitud_rz_deg")}°)\n'
                 f'  inicio pose {fmt(inicio)}\n  inicio q    {fmt(q0)}\n'
                 '   #     s       x        y        z     incl°   Δq máx°   q1..q6 [°]')
        for i, (s, pose, q, dq, inc) in enumerate(plan, 1):
            log.info(f'  {i:2d} {s:6.3f} {pose[0]:8.2f} {pose[1]:8.2f} {pose[2]:8.2f} {inc:6.2f} '
                     f'{dq:8.2f}   {fmt(q)}')
        dq_max = max(p[3] for p in plan)
        log.info(f'  Δq máximo entre puntos: {dq_max:.2f}° (límite dq_max_deg = {self.p("dq_max_deg")}°)')
        if dq_max > self.p('dq_max_deg'):
            raise Abortar(f'Algún punto exige mover una articulación {dq_max:.2f}° de una vez '
                          f'(> {self.p("dq_max_deg")}°). {self.sugerencia_dq()}')
        q_fin = plan[-1][2]
        if max(abs(a - b) for a, b in zip(q_fin, q0)) > self.p('tol_q_deg'):
            raise Abortar('La IK del último punto no vuelve a la q inicial: posible cambio de rama.')
