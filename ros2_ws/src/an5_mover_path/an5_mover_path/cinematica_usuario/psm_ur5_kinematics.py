"""
psm_ur5_kinematics.py
======================

Cinemática del brazo industrial UR5 que sostiene el trocar laparoscópico,
con utilidades para acoplar la base del PSM al efector del UR5.

Cadena cinemática conjunta:

    Mundo (origen)
     └─ Base UR5 (origen, con corrección FLIP)
          └─ 6 articulaciones UR5
               └─ TCP UR5 (tool0) ── sostiene rígidamente ──► trocar
                                                                │
                                       shaft del PSM            ▼
                                       (atraviesa el trocar)  fulcro/RCM
                                                                │
                                                  EndoWrist ────▼
                                                                │
                                                              TCP PSM

Convenciones:
    - Frame UR5: corregido con FLIP = diag(-1,-1,1) (compatibilidad MATLAB,
      replicado del script original del usuario).
    - El eje Z del TCP del UR5 apunta a lo largo del trocar, desde el
      mango hacia el fulcro (es decir, "hacia adelante" del trocar).
    - El fulcro está a `dist_trocar` metros en +Z del TCP del UR5.
    - El frame base del PSM se ubica EN el fulcro, con su eje Z apuntando
      en la misma dirección que el shaft sale del trocar (es decir, +Z
      del UR5_TCP coincide en dirección con +Z del PSM_base, pero
      desplazado `dist_trocar` metros).

Se proveen dos modos de configuración inicial:

    init_from_ur5_home(q_home)       -> calcula fulcro a partir del HOME UR5
    init_from_fulcrum(p_fulcrum, n)  -> resuelve IK UR5 para llegar a un
                                          fulcro deseado y orientación dada
"""

from __future__ import annotations

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3


# =============================================================================
# Constantes de corrección de base UR5 (replicadas del script del usuario)
# =============================================================================

FLIP = np.diag([-1.0, -1.0, 1.0])
M_EF = np.array([
    [0,  0, 1],
    [-1, 0, 0],
    [0, -1, 0],
], dtype=float)
M_EF_INV = M_EF.T   # ortonormal => inversa = transpuesta

# Distancias por defecto (configurables)
DEFAULT_DIST_TROCAR = 0.15   # m, TCP UR5 -> fulcro
DEFAULT_DIST_TOTAL  = 0.30   # m, TCP UR5 -> punta del shaft
DIST_TROCAR_RANGE   = (0.05, 0.50)  # m, rango configurable


# =============================================================================
# Carga del robot
# =============================================================================

def load_ur5() -> rtb.Robot:
    """Carga el modelo UR5 del Robotics Toolbox."""
    return rtb.models.UR5()


def ur5_home_default() -> np.ndarray:
    """Configuración HOME por defecto (replicada del script del usuario)."""
    return np.deg2rad([-90, -90, -94.83, -32.23, 90, 0])
#    return np.deg2rad([0, -90, -94.83, -32.23, 90, 0])


# =============================================================================
# Cinemática directa e inversa del UR5 (con corrección FLIP)
# =============================================================================

def ur5_fk(robot: rtb.Robot, q: np.ndarray) -> np.ndarray:
    """FK del UR5 corregida con FLIP, devuelve pose 4x4 del TCP."""
    T_py = robot.fkine(q).A
    T = np.eye(4)
    T[:3, 3]  = FLIP @ T_py[:3, 3]
    T[:3, :3] = FLIP @ T_py[:3, :3] @ M_EF
    return T


def _T_a_SE3(T: np.ndarray) -> SE3:
    """Convierte ndarray 4x4 a SE3 reortonormalizando con SVD."""
    T2 = T.copy().astype(float)
    U, _, Vt = np.linalg.svd(T2[:3, :3])
    T2[:3, :3] = U @ Vt
    return SE3(T2, check=False)


def ur5_ik(
    robot: rtb.Robot,
    T_target_corrected: np.ndarray,
    q0: np.ndarray,
    ilimit: int = 100,
    tol: float = 1e-6,
) -> tuple[np.ndarray, bool, float]:
    """IK del UR5 para una pose en frame corregido.

    Parameters
    ----------
    robot : rtb.Robot
        Modelo UR5.
    T_target_corrected : np.ndarray, 4x4
        Pose objetivo en frame corregido (FLIP aplicado).
    q0 : np.ndarray, (6,)
        Semilla articular.
    ilimit : int
        Iteraciones máximas del solver LM.
    tol : float
        Tolerancia de convergencia.

    Returns
    -------
    q_sol : np.ndarray, (6,)
        Solución articular (== q0 si fracasa).
    success : bool
        True si convergió.
    err_mm : float
        Error de posición en mm.
    """
    # Deshacer corrección de base para pasar al frame nativo de Robotics Toolbox
    T_py = np.eye(4)
    T_py[:3, 3]  = FLIP @ T_target_corrected[:3, 3]
    T_py[:3, :3] = FLIP @ T_target_corrected[:3, :3] @ M_EF_INV

    sol = robot.ikine_LM(_T_a_SE3(T_py), q0=q0, ilimit=ilimit, tol=tol)
    q   = sol.q if sol.success else q0.copy()
    err = np.linalg.norm(
        T_target_corrected[:3, 3] - ur5_fk(robot, q)[:3, 3]
    ) * 1000.0
    return q, sol.success, err


# =============================================================================
# Geometría del trocar
# =============================================================================

def fulcrum_from_ur5_pose(
    T_ur5_tcp: np.ndarray,
    dist_trocar: float = DEFAULT_DIST_TROCAR,
) -> np.ndarray:
    """Posición del fulcro dada la pose del TCP del UR5.

    El fulcro está a `dist_trocar` metros en +Z del TCP del UR5.
    """
    return T_ur5_tcp[:3, 3] + dist_trocar * T_ur5_tcp[:3, 2]


def shaft_axis_from_ur5_pose(T_ur5_tcp: np.ndarray) -> np.ndarray:
    """Dirección unitaria del shaft (eje Z del TCP del UR5)."""
    return T_ur5_tcp[:3, 2].copy()


def ur5_pose_from_fulcrum_axis(
    p_fulcrum: np.ndarray,
    shaft_axis: np.ndarray,
    dist_trocar: float = DEFAULT_DIST_TROCAR,
) -> np.ndarray:
    """Construye la pose del TCP del UR5 dada la del fulcro y la dir. del shaft.

    Estrategia:
        - El TCP del UR5 está a `dist_trocar` ANTES del fulcro a lo largo
          del shaft (es decir, en dirección -shaft_axis).
        - El eje Z del TCP coincide con shaft_axis.
        - Los ejes X, Y del TCP se completan con una base ortonormal arbitraria
          que respete det(R) = +1.

    Parameters
    ----------
    p_fulcrum : np.ndarray, (3,)
        Posición deseada del fulcro [m].
    shaft_axis : np.ndarray, (3,)
        Dirección del shaft (apunta del fulcro hacia el TCP del PSM); se
        normaliza internamente.
    dist_trocar : float
        Distancia TCP UR5 -> fulcro [m].

    Returns
    -------
    T : np.ndarray, 4x4
        Pose del TCP del UR5 (en frame corregido).
    """
    z = shaft_axis / np.linalg.norm(shaft_axis)

    # TCP queda dist_trocar metros antes del fulcro a lo largo de -z
    p_tcp = p_fulcrum - dist_trocar * z

    # Construir base ortonormal: x_local = un vector perpendicular a z
    # arbitrario, luego y_local = z × x_local
    aux = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(z, aux); y /= np.linalg.norm(y)
    x = np.cross(y, z)

    R = np.column_stack([x, y, z])
    if np.linalg.det(R) < 0:
        R[:, 0] = -R[:, 0]

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3]  = p_tcp
    return T


# =============================================================================
# Acople UR5 -> PSM: transformación del frame base del PSM en el mundo
# =============================================================================

def psm_base_pose_from_fulcrum(
    p_fulcrum: np.ndarray,
    shaft_axis: np.ndarray,
    q_psm_home: np.ndarray | None = None,
) -> np.ndarray:
    """Pose del frame base del PSM (F0) en el mundo, alineada con el trocar.

    Esta función calcula la pose del frame base del PSM tal que, cuando el
    PSM está en su configuración HOME (`q_psm_home`), el shaft del PSM sale
    del fulcro alineado con `shaft_axis` (es decir, en la misma dirección
    en la que apunta el trocar sostenido por el UR5).

    Esto se logra:
        1. Calculando, en el frame base del PSM, la dirección del shaft en
           HOME (vector del RCM al TCP del PSM en HOME).
        2. Encontrando una rotación rígida que lleve esa dirección a
           `shaft_axis` en el mundo.
        3. Construyendo el frame base del PSM con origen en el fulcro y
           esa rotación.

    Si `q_psm_home` es None se asume el HOME laparoscópico estándar
    (q2 = π/6), que es el que produce trayectorias alcanzables sobre la
    mesa por defecto.

    Parameters
    ----------
    p_fulcrum : np.ndarray, (3,)
        Posición del fulcro en el mundo.
    shaft_axis : np.ndarray, (3,)
        Dirección unitaria del shaft (del fulcro al TCP del PSM) en el mundo.
    q_psm_home : np.ndarray, (7,), optional
        Configuración HOME del PSM. Si None usa Q_HOME_LAPARO.

    Returns
    -------
    T_psm_base : np.ndarray, 4x4
        Pose del frame base del PSM en el mundo.
    """
    from psm_kinematics import Q_HOME_LAPARO, forward_kinematics

    if q_psm_home is None:
        q_psm_home = Q_HOME_LAPARO

    # 1. Dirección del shaft en frame base del PSM en HOME
    T_tcp_local = forward_kinematics(q_psm_home)
    p_tcp_local = T_tcp_local[:3, 3]
    norm_local = np.linalg.norm(p_tcp_local)
    if norm_local < 1e-9:
        raise ValueError("TCP del PSM en HOME coincide con el RCM; q3 debe ser > 0.")
    n_local = p_tcp_local / norm_local  # vector unitario en frame PSM

    # 2. Dirección deseada en mundo
    n_world = shaft_axis / np.linalg.norm(shaft_axis)

    # 3. Construir rotación R tal que R @ n_local = n_world
    # Algoritmo de Rodrigues para rotación entre dos vectores
    v = np.cross(n_local, n_world)
    s = np.linalg.norm(v)
    c = np.dot(n_local, n_world)

    if s < 1e-9:
        # Ya están alineados (c ≈ 1) o opuestos (c ≈ -1)
        if c > 0:
            R_align = np.eye(3)
        else:
            # Vectores opuestos: rotar 180° en cualquier eje perpendicular a n_local
            # Buscar un eje perpendicular
            aux = np.array([1.0, 0.0, 0.0]) if abs(n_local[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
            axis = np.cross(n_local, aux); axis /= np.linalg.norm(axis)
            K = np.array([
                [0, -axis[2], axis[1]],
                [axis[2], 0, -axis[0]],
                [-axis[1], axis[0], 0],
            ])
            R_align = np.eye(3) + 2.0 * K @ K  # sin(π)=0, (1-cos(π))=2
    else:
        K = np.array([
            [0, -v[2], v[1]],
            [v[2], 0, -v[0]],
            [-v[1], v[0], 0],
        ])
        R_align = np.eye(3) + K + K @ K * ((1 - c) / (s * s))

    T = np.eye(4)
    T[:3, :3] = R_align
    T[:3, 3]  = p_fulcrum
    return T


def transform_psm_pose_to_world(
    T_psm: np.ndarray,
    T_psm_base_world: np.ndarray,
) -> np.ndarray:
    """Transforma una pose en frame PSM al frame mundo.

    Si una pose del PSM (TCP, frame intermedio, cilindro, etc.) está dada
    en el frame base del PSM, esta función la lleva al mundo aplicando la
    transformación rígida del frame base del PSM.
    """
    return T_psm_base_world @ T_psm


# =============================================================================
# Cálculo del UR5 que sostiene el trocar dada la configuración del PSM
# =============================================================================

def ur5_target_from_psm_state(
    psm_q: np.ndarray,
    p_fulcrum_world: np.ndarray,
    T_psm_base_world: np.ndarray,
    dist_trocar: float = DEFAULT_DIST_TROCAR,
) -> np.ndarray:
    """Pose del TCP UR5 coherente con la configuración del PSM.

    Dada una configuración articular del PSM y la pose del frame base del
    PSM en el mundo, calcula la pose que debe tener el TCP del UR5 para
    sostener el trocar alineado con el shaft del PSM en su configuración
    actual.

    El shaft del PSM siempre pasa por el frame base (RCM) del PSM por
    construcción. Su dirección está dada por el eje Z del frame F4 del PSM
    (la base del shaft después de q1, q2, q3, donde q3 es la inserción).

    Parameters
    ----------
    psm_q : np.ndarray, (7,)
        Configuración articular del PSM.
    p_fulcrum_world : np.ndarray, (3,)
        Posición del fulcro en el mundo (= origen del frame base del PSM).
    T_psm_base_world : np.ndarray, 4x4
        Pose del frame base del PSM en el mundo.
    dist_trocar : float
        Distancia TCP UR5 -> fulcro [m].

    Returns
    -------
    T_ur5_target : np.ndarray, 4x4
        Pose objetivo del TCP del UR5 en el frame mundo (corregido).
    """
    from psm_kinematics import forward_kinematics_full

    # Frames del PSM en su propio frame base
    _, frames_psm = forward_kinematics_full(psm_q)
    # El shaft del PSM va desde el RCM (frame F0) hacia el TCP (frame F7).
    # Para tomar la dirección del shaft DENTRO del trocar usamos la línea
    # que pasa por el RCM y va hacia el frame F4 (el final del shaft).
    p_tcp_psm_local = frames_psm[7][:3, 3]

    # Transformar al mundo
    p_tcp_psm_world = T_psm_base_world[:3, :3] @ p_tcp_psm_local + T_psm_base_world[:3, 3]

    # Dirección del shaft en el mundo: del fulcro hacia el TCP del PSM
    direction = p_tcp_psm_world - p_fulcrum_world
    norm = np.linalg.norm(direction)
    if norm < 1e-9:
        # Caso degenerado: TCP coincide con fulcro. Usar dirección por defecto
        # (eje Z del frame base del PSM en el mundo).
        shaft_axis = T_psm_base_world[:3, 2]
    else:
        shaft_axis = direction / norm

    # Construir pose del TCP del UR5
    T_ur5 = ur5_pose_from_fulcrum_axis(
        p_fulcrum_world, shaft_axis, dist_trocar=dist_trocar,
    )
    return T_ur5


# =============================================================================
# Modos de inicialización
# =============================================================================

def init_from_ur5_home(
    robot: rtb.Robot,
    q_home_ur5: np.ndarray | None = None,
    dist_trocar: float = DEFAULT_DIST_TROCAR,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Modo de inicialización 1: el HOME del UR5 define el fulcro.

    Returns
    -------
    q_home_ur5 : np.ndarray, (6,)
        Configuración HOME utilizada.
    T_ur5_tcp : np.ndarray, 4x4
        Pose del TCP del UR5 en HOME.
    p_fulcrum_world : np.ndarray, (3,)
        Posición del fulcro en el mundo.
    T_psm_base_world : np.ndarray, 4x4
        Pose del frame base del PSM en el mundo.
    """
    if q_home_ur5 is None:
        q_home_ur5 = ur5_home_default()
    T_ur5_tcp = ur5_fk(robot, q_home_ur5)
    p_fulcrum = fulcrum_from_ur5_pose(T_ur5_tcp, dist_trocar=dist_trocar)
    shaft_axis = shaft_axis_from_ur5_pose(T_ur5_tcp)
    T_psm_base = psm_base_pose_from_fulcrum(p_fulcrum, shaft_axis)
    return q_home_ur5, T_ur5_tcp, p_fulcrum, T_psm_base


def init_from_fulcrum(
    robot: rtb.Robot,
    p_fulcrum_world: np.ndarray,
    shaft_axis: np.ndarray,
    q_seed: np.ndarray | None = None,
    dist_trocar: float = DEFAULT_DIST_TROCAR,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, bool, float]:
    """Modo de inicialización 2: el usuario define dónde queda el fulcro.

    Resuelve IK del UR5 para llegar a la pose del trocar requerida por
    `(p_fulcrum_world, shaft_axis)`.

    Returns
    -------
    q_ur5 : np.ndarray, (6,)
        Configuración del UR5 obtenida.
    T_ur5_tcp : np.ndarray, 4x4
        Pose efectiva del TCP del UR5 (después de FK del q resuelto).
    p_fulcrum_world : np.ndarray, (3,)
        Posición del fulcro (= la solicitada).
    T_psm_base_world : np.ndarray, 4x4
        Pose del frame base del PSM en el mundo.
    success : bool
    err_mm : float
    """
    if q_seed is None:
        q_seed = ur5_home_default()
    T_target = ur5_pose_from_fulcrum_axis(
        p_fulcrum_world, shaft_axis, dist_trocar=dist_trocar,
    )
    q_sol, ok, err = ur5_ik(robot, T_target, q_seed)
    T_ur5_actual = ur5_fk(robot, q_sol)
    # Recalcular fulcro real con la pose efectiva
    p_fulc_actual = fulcrum_from_ur5_pose(T_ur5_actual, dist_trocar=dist_trocar)
    shaft_actual  = shaft_axis_from_ur5_pose(T_ur5_actual)
    T_psm_base = psm_base_pose_from_fulcrum(p_fulc_actual, shaft_actual)
    return q_sol, T_ur5_actual, p_fulc_actual, T_psm_base, ok, err


__all__ = [
    "FLIP", "M_EF", "M_EF_INV",
    "DEFAULT_DIST_TROCAR", "DEFAULT_DIST_TOTAL", "DIST_TROCAR_RANGE",
    "load_ur5", "ur5_home_default",
    "ur5_fk", "ur5_ik",
    "fulcrum_from_ur5_pose", "shaft_axis_from_ur5_pose",
    "ur5_pose_from_fulcrum_axis",
    "psm_base_pose_from_fulcrum", "transform_psm_pose_to_world",
    "ur5_target_from_psm_state",
    "init_from_ur5_home", "init_from_fulcrum",
]
