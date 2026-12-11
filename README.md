# Guía 9 — Control y Trayectorias del Robot AN5 (Fairino FR5) en ROS 2

Proyecto de laboratorio en **ROS 2 Humble** para el control seguro, verificación cinemática, generación de trayectorias circulares y captura/reproducción de rutas enseñadas a mano en el robot colaborativo **Fairino FR5 (AN5)** (Universidad del Cauca).

> Para el procedimiento detallado paso a paso en laboratorio, consulta [GUIA9_PASOS.md](GUIA9_PASOS.md).

---

## Características generales

- **Arquitectura segura en capas:** los nodos de trayectoria no hablan directo con el controlador, sino a través de un puente de seguridad (`an5_bridge`) que valida cada comando antes de enviarlo al driver oficial (`fr_ros2`):
  ```text
  an5_mover_path  ──(topics /an5/...)──▶  an5_puente  ──(/FR_ROS_API_service)──▶  fr_ros2  ──(TCP 192.168.58.2)──▶  FR5 / AN5
  ```
- **Supervisión y límites de seguridad:** control de velocidad máxima, salto articular máximo por comando, límites articulares, caja de trabajo 3D visualizable en RViz (`/an5/caja_seguridad`), verificación de estado reciente del robot y envío de `StopMotion()` al salir (`Ctrl+C`).
- **Cinemática analítica calibrada (`fr5`):** modelo DH del FR5 v6 con cinemática inversa analítica de 8 ramas, ajustado a una herramienta de **100.0 mm** sobre el eje Z de la brida.
- **Trayectorias predefinidas y enseñadas a mano:**
  - Retorno seguro a *home* (`ir_a_home`).
  - Círculo en espacio articular en el plano vertical XZ (`circulo_articular`) y utilidades de cuadrado (`cuadrado_articular`, `cuadrado_cartesiano`).
  - Flujo completo de enseñanza manual: **capturar** (`capturar_ruta`) → **limpiar/suavizar/proyectar** (`procesar_ruta`) → **verificar y reproducir** (`reproducir_ruta`).
- **Simulador local incluido (`sim/puente_falso.py`):** permite ensayar los nodos sin robot físico e inyectar fallas (`desvio`, `linea`, `tcp`, `error`, `rechazo`) para validar los mecanismos de seguridad.

---

## ¿Qué contiene el repositorio?

```text
guia9/
├── README.md                          # Documentación general del repositorio
├── GUIA9_PASOS.md                     # Instructivo paso a paso de laboratorio
├── entorno.sh                         # Script para cargar ROS 2 Humble y este workspace
├── scripts/
│   └── 02_configurar_red_robot.sh     # Configura red fija hacia 192.168.58.2 y desactiva EEE
├── sim/
│   └── puente_falso.py                # Simulador del puente AN5 para pruebas sin robot real
├── circulo_pequeno.csv                # Registro real del círculo escala 0.1 (radio 3 mm, 24 pts)
├── circulo.csv                        # Registro real del círculo escala 1.0 (radio 30 mm, 24 pts)
├── rutas/
│   ├── mano.csv                       # Ruta capturada manualmente (75 muestras)
│   ├── mano_procesada.csv             # Ruta suavizada/procesada (56 puntos)
│   └── mano_procesada.png             # Gráfica comparativa original vs. procesada
└── ros2_ws/src/                       # Workspace ROS 2 (6 paquetes)
    ├── frhal_msgs/                    # Mensajes (FRState) y servicio (ROSCmdInterface) del driver
    ├── fr_ros2/                       # Driver C++ Fairino (ros2_cmd_server)
    ├── an5_description/               # URDF (fr5v6.urdf), mallas 3D y configuración de RViz
    ├── an5_bridge/                    # Nodo puente seguro (puente_node), cinemática y reglas
    ├── an5_bringup/                   # Launch principal (an5_real.launch.py) y an5_seguridad.yaml
    └── an5_mover_path/                # Nodos de verificación, home, círculo y rutas
```

### Ejecutables principales de `an5_mover_path`

| Ejecutable | ¿Mueve el robot? | Descripción |
|---|---|---|
| `verificar_cinematica` | No | Compara FK/IK del modelo contra la pose real del controlador (una lectura o modo continuo). |
| `ir_a_home` | Opcional (`solo_mostrar:=true` no mueve) | Verifica y lleva el robot a la postura *home* en espacio articular con confirmación previa. |
| `circulo_articular` | Opcional (`solo_verificar:=true` no mueve) | Planifica y ejecuta un círculo en el plano XZ usando IK analítica, con opción de micro-prueba y registro en CSV. |
| `capturar_ruta` | No | Graba posiciones articulares y cartesianas mientras el robot se mueve manualmente (`continuo` o `puntos`). |
| `procesar_ruta` | No (sin ROS) | Limpia pausas, suaviza, proyecta a un plano o ajusta rectas/círculo; genera `*_procesada.csv` y `*_procesada.png`. |
| `reproducir_ruta` | No por defecto (`solo_verificar:=true`) | Valida toda la ruta procesada y la reproduce punto a punto en espacio articular (`solo_verificar:=false`). |
| `cuadrado_articular` / `cuadrado_cartesiano` | Opcional | Trayectorias de referencia en forma de cuadrado con orientación variable. |

---

## Requisitos e instalación

Probado en **Ubuntu 22.04** con **ROS 2 Humble**.

1. **Clonar el repositorio en `~/guia9`:**
   ```bash
   git clone https://github.com/stdiego/ROS2-Guia9.git ~/guia9
   ```
2. **Instalar dependencias del sistema y de ROS 2:**
   ```bash
   source /opt/ros/humble/setup.bash
   sudo apt update
   sudo apt install -y python3-numpy python3-matplotlib python3-rosdep python3-colcon-common-extensions ethtool

   [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
   rosdep update
   cd ~/guia9/ros2_ws
   rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
   ```
   *(Opcional: el modelo de comparación `ur5` requiere `pip install roboticstoolbox-python spatialmath-python 'numpy<2'`; el modelo `fr5` usado por el robot solo necesita `numpy`.)*
3. **Compilar el workspace:**
   ```bash
   source /opt/ros/humble/setup.bash
   cd ~/guia9/ros2_ws
   colcon build --symlink-install
   ```
4. **Cargar el entorno en cada terminal nueva:**
   ```bash
   source ~/guia9/entorno.sh
   ```

---

## Inicio rápido

### Con el robot real
1. **Configurar la red cableada** (IP del controlador: `192.168.58.2`):
   ```bash
   nmcli device
   bash ~/guia9/scripts/02_configurar_red_robot.sh <INTERFAZ_ETHERNET>
   ping -c 3 192.168.58.2
   ```
2. **Terminal 1 (driver + puente + RViz):**
   ```bash
   source ~/guia9/entorno.sh
   ros2 launch an5_bringup an5_real.launch.py
   ```
   Confirmar que aparece `State frame: 385 bytes` y que la postura en RViz coincide con el robot real.
3. **Terminal 2 (verificación y operación):**
   ```bash
   source ~/guia9/entorno.sh
   cd ~/guia9
   ros2 run an5_mover_path verificar_cinematica
   ```
   A partir de aquí, sigue los pasos de verificación y movimiento descritos en [GUIA9_PASOS.md](GUIA9_PASOS.md).

### En modo simulado (sin robot físico)
Usa un `ROS_DOMAIN_ID` distinto al del laboratorio en ambas terminales:
```bash
# Terminal 1
source ~/guia9/entorno.sh
export ROS_DOMAIN_ID=77
python3 ~/guia9/sim/puente_falso.py

# Terminal 2
source ~/guia9/entorno.sh
export ROS_DOMAIN_ID=77
ros2 run an5_mover_path ir_a_home --ros-args -p solo_mostrar:=true
```

### Pruebas unitarias (sin conexión al robot)
```bash
source ~/guia9/entorno.sh
python3 -m pytest -p no:anyio ~/guia9/ros2_ws/src/an5_bridge/test ~/guia9/ros2_ws/src/an5_mover_path/test
```

---

## Parámetros actuales de configuración y seguridad

Definidos en `ros2_ws/src/an5_bringup/config/an5_seguridad.yaml`, `ros2_ws/src/an5_bringup/launch/an5_real.launch.py` y `ros2_ws/src/an5_mover_path/an5_mover_path/cinematicas.py`:

| Parámetro | Valor actual | Archivo |
|---|---|---|
| Longitud de herramienta en Z (`herramienta_z_mm` / `HERRAMIENTA_MM`) | `100.0 mm` | `an5_seguridad.yaml` y `cinematicas.py` |
| Velocidad máxima / por defecto | `20 %` / `10 %` | `an5_seguridad.yaml` |
| Salto articular máximo por comando | `90.0°` | `an5_seguridad.yaml` |
| Caja de trabajo (X, Y, Z en `base_link`) | X/Y: `[-600, 600] mm`, Z: `[100, 900] mm` | `an5_seguridad.yaml` |
| Límites articulares (`j1..j6`) | `[-170,-260,-155,-260,-170,-170]` a `[170,80,155,80,170,170]` deg | `an5_seguridad.yaml` |
| Suavizado del driver (`MoveJ_blendT`, `MoveL_blendR`) | `-1.0` (desactivado para evitar que el último punto se quede corto) | `an5_real.launch.py` |
| Timeout de estado / detener al salir | `1.0 s` / `true` (`StopMotion()`) | `an5_seguridad.yaml` |

---

## Consideraciones importantes

- **Los programas no detectan obstáculos:** la caja de trabajo solo protege límites geométricos generales. Mantén siempre la zona libre, revisa cables/pinza y ten el **paro de emergencia** a la mano antes de enviar cualquier movimiento.
- **Verifica siempre antes de mover:** todos los scripts principales ofrecen un modo de simulación/verificación previa (`solo_mostrar:=true` en `ir_a_home`, `solo_verificar:=true` en `circulo_articular` y `reproducir_ruta`). Úsalo antes de ejecutar en el robot real.
- **Sincronización de la herramienta (`100.0 mm`):** si se cambia la herramienta física o el TCP activo en el controlador del robot, se deben actualizar **ambos** valores (`herramienta_z_mm` en `an5_seguridad.yaml` y `HERRAMIENTA_MM` en `cinematicas.py`) y validar con `verificar_cinematica` que el error de FK/IK vuelva a estar dentro de tolerancia.
- **No duplicar paquetes en `~/ros2_ws`:** este proyecto usa su propio workspace en `~/guia9/ros2_ws`. Tener copias antiguas de `an5_*`, `fr_ros2` o `frhal_msgs` en otro workspace activo puede provocar errores de paquetes duplicados o cargar una configuración antigua.
- **Adaptadores USB-Ethernet y ahorro de energía (EEE):** algunos adaptadores USB-Ethernet (como Realtek `r8152`) cortan el enlace periódicamente si EEE está activo. Como el ajuste no persiste al reiniciar o reconectar el adaptador, ejecuta nuevamente:
  ```bash
  bash ~/guia9/scripts/02_configurar_red_robot.sh --solo-eee <INTERFAZ_ETHERNET>
  ```
- **Consistencia de entorno entre terminales:** ejecuta `source ~/guia9/entorno.sh` en cada terminal nueva y asegúrate de compartir el mismo `ROS_DOMAIN_ID` entre la terminal del driver (`T1`) y la de trabajo (`T2`).
- **Nota sobre `GUIA9_PASOS.md`:** ese archivo se conserva como el instructivo original del laboratorio (donde aún se menciona la descompresión de `guia9.zip` y advertencias previas a los primeros ensayos). Este `README.md` refleja el estado actual del repositorio, incluyendo la configuración de herramienta a `100.0 mm` y los registros reales guardados en `circulo_pequeno.csv`, `circulo.csv` y `rutas/`.
