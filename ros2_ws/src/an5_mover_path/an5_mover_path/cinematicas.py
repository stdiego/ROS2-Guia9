"""Adaptador de las cinemáticas del usuario (copias en cinematica_usuario/, sin modificar).

Interfaz común en mm y grados (convención Fairino R = Rz·Ry·Rx):
    fk(q_deg)               -> [x, y, z, rx, ry, rz]
    ik(pose, q_semilla_deg) -> [q1..q6] en grados (rama más cercana a la semilla) o None

  'fr5'    cinematica_usuario/fr5_kinematics.py      DH del FR5 v6, IK analítica. TCP = brida + herramienta_mm
                                                     en z de la brida (d6 = 0,100 m + herramienta_mm)
  'ur5'    cinematica_usuario/psm_ur5_kinematics.py  UR5 (roboticstoolbox), IK numérica LM
  'puente' an5_bridge/cinematica.py                  solo FK (la que usa el puente para la caja)
"""
import warnings

from an5_bridge import cinematica as cin_puente

DISPONIBLES = ('fr5', 'ur5', 'puente')

# Largo de la herramienta montada en el AN5: distancia en z de la brida al TCP de la herramienta
# activa (tool 2). Con 0 se usa la brida.
HERRAMIENTA_MM = 100.0


class Cinematica:
    nombre = ''
    origen = ''
    tiene_ik = True

    def fk(self, q_deg):
        raise NotImplementedError

    def ik(self, pose, q_semilla_deg):
        raise NotImplementedError


class CinematicaFR5(Cinematica):
    nombre = 'fr5'

    def __init__(self, herramienta_mm=0.0):
        from an5_mover_path.cinematica_usuario import fr5_kinematics as m
        self.m = m
        self.herramienta_mm = float(herramienta_mm)
        self.params = m.ParamsFR5(d6=m.D6_BRIDA + self.herramienta_mm / 1000.0)
        self.origen = f'{m.__file__} (d6 = {self.params.d6 * 1000:.1f} mm = brida + {self.herramienta_mm:.1f} mm)'

    def fk(self, q_deg):
        return list(self.m.fk_fairino(q_deg, self.params))

    def ik(self, pose, q_semilla_deg):
        q = self.m.ik_fairino(*pose, q_actual_grados=q_semilla_deg, params=self.params,
                              salto_max_grados=None)
        return None if q is None else [float(v) for v in q]


class CinematicaUR5(Cinematica):
    nombre = 'ur5'

    def __init__(self):
        import numpy as np
        self.np = np
        try:
            with warnings.catch_warnings():
                warnings.simplefilter('ignore')
                from an5_mover_path.cinematica_usuario import psm_ur5_kinematics as m
        except ImportError as e:
            raise ImportError(f'{e}. Instala: pip install roboticstoolbox-python '
                              "spatialmath-python 'numpy<2'") from e
        self.m = m
        self.robot = m.load_ur5()
        self.origen = m.__file__

    def fk(self, q_deg):
        T = self.m.ur5_fk(self.robot, self.np.radians(q_deg))
        rpy = cin_puente.matriz_a_rpy_deg(T[:3, :3].tolist())
        return [float(v) for v in T[:3, 3] * 1000.0] + list(rpy)

    def ik(self, pose, q_semilla_deg):
        np = self.np
        T = np.eye(4)
        T[:3, :3] = np.array(cin_puente.rpy_deg_a_matriz(*pose[3:6]))
        T[:3, 3] = np.array(pose[:3]) / 1000.0
        q, ok, _ = self.m.ur5_ik(self.robot, T, np.radians(q_semilla_deg))
        return [float(v) for v in np.degrees(q)] if ok else None


class CinematicaPuente(Cinematica):
    nombre = 'puente'
    origen = cin_puente.__file__
    tiene_ik = False

    def fk(self, q_deg):
        return list(cin_puente.fk_pose_mm_deg(q_deg))

    def ik(self, pose, q_semilla_deg):
        return None


def cargar(nombre, herramienta_mm=HERRAMIENTA_MM):
    """herramienta_mm solo se aplica a fr5 (ur5 y puente usan su propio TCP)."""
    clases = {'fr5': CinematicaFR5, 'ur5': CinematicaUR5, 'puente': CinematicaPuente}
    if nombre not in clases:
        raise ValueError(f'cinemática "{nombre}" desconocida; opciones: {DISPONIBLES}')
    return CinematicaFR5(herramienta_mm) if nombre == 'fr5' else clases[nombre]()


def error_pose(a, b):
    """(error de posición en mm, error de orientación en grados) entre dos poses."""
    dp = sum((a[i] - b[i]) ** 2 for i in range(3)) ** 0.5
    return dp, cin_puente.angulo_entre_deg(a[3:6], b[3:6])


def error_en_herramienta(medida, modelo):
    """Error de posición (modelo - medida) en los ejes de la herramienta medida.
    Si casi todo cae en z y la orientación coincide, difiere el TCP (d6 / herramienta activa)."""
    R = cin_puente.rpy_deg_a_matriz(*medida[3:6])
    d = [modelo[i] - medida[i] for i in range(3)]
    return [sum(R[k][j] * d[k] for k in range(3)) for j in range(3)]


def evaluar(k, q, pose):
    """Evalúa una cinemática en una lectura (q real, pose real).
    Devuelve dict con fk, err_mm, err_deg, err_herr, q_ik, err_ik_deg."""
    p_fk = k.fk(q)
    ep, er = error_pose(p_fk, pose)
    q_ik = k.ik(pose, q) if k.tiene_ik else None
    eq = None if q_ik is None else max(abs(a - b) for a, b in zip(q_ik, q))
    return {'fk': p_fk, 'err_mm': ep, 'err_deg': er, 'err_herr': error_en_herramienta(pose, p_fk),
            'q_ik': q_ik, 'err_ik_deg': eq}


def pasa(ev, k, tol_mm, tol_deg, tol_q):
    ok = ev['err_mm'] <= tol_mm and ev['err_deg'] <= tol_deg
    if k.tiene_ik:
        ok = ok and ev['err_ik_deg'] is not None and ev['err_ik_deg'] <= tol_q
    return ok
