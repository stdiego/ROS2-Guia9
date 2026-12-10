# Origen de las cinemáticas copiadas (sin modificar)

Copiadas el 2026-11-12 de las cinemáticas entregadas por el docente, sin ningún cambio. El md5 permite
comprobar que siguen idénticas (`md5sum *.py`).

| Archivo | Contenido | md5 |
|---|---|---|
| fr5_kinematics.py | cinemática analítica del FR5 v6 | e23e68775fe5b86d2eacae87c805327a |
| psm_ur5_kinematics.py | cinemática UR5 (Robotics Toolbox) adaptada | 131b3a948fb37e63415b39676a06ed18 |

- **fr5**: DH del FR5 v6 (URDF fr5v6), TCP = brida (d6 = 0,100 m), IK analítica de 8 ramas. Solo numpy.
- **ur5**: modelo UR5 de roboticstoolbox con corrección FLIP, IK numérica Levenberg-Marquardt. Necesita
  `pip install roboticstoolbox-python spatialmath-python 'numpy<2'`. Es otro robot: hay que evaluarla antes de usarla.
