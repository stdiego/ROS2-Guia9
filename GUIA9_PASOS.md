# Guía 9 — El AN5 hace un círculo

Todo queda en **`~/guia9`**. No se copia nada en `~/ros2_ws`.

- Pegar en la terminal con **Ctrl+Shift+V**. Un bloque a la vez.
- Si un paso no da lo esperado, **no seguir** y copiar la salida completa.
- **T1** = terminal del driver (queda abierta). **T2** = terminal de trabajo.
- El círculo y las rutas **no se han probado en el robot real**: la primera vez los ejecuta el docente, con la mano en el **paro de emergencia**. Los programas **no ven obstáculos**.

> `ir_a_home` se probó en el simulador. La ejecución de las rutas (pasos 16 a 19) **todavía no se ha ensayado en el simulador**.

---

# Parte A — Borrar lo anterior (guia08)

Antes: copiar `guia9.zip` en la carpeta personal (`/home/pc`). Cerrar todas las terminales y abrir una nueva.

No se borran `gazebo_proyecto`, `ur5_camara_custom`, `ur_description`, `ur_simulation_gz`, `rqt_virtual_joystick` ni sus `.zip`.

## Paso 1. Buscar archivos propios antes de borrar

```bash
find ~/guia08_an5 ~/ros2_ws/src/guia08_an5 ~/an5_anterior -name "*.csv" 2>/dev/null
```

**Debe salir:** nada. Si aparece algún `.csv` que se quiera conservar, copiarlo a otra carpeta.

## Paso 2. Borrar carpetas y archivos de guia08 (permanente)

```bash
rm -rf ~/guia08_an5 ~/guia08_an5.zip ~/ros2_ws/src/guia08_an5 ~/ros2_ws/src/guia08_an5.zip
rm -rf ~/an5_anterior ~/an5_mover_path.anterior ~/an5_ws.sh
```

## Paso 3. Quitar de `~/ros2_ws` los 6 paquetes copiados

```bash
for p in fr_ros2 frhal_msgs an5_description an5_bridge an5_bringup an5_mover_path; do rm -rf ~/ros2_ws/src/$p ~/ros2_ws/build/$p ~/ros2_ws/install/$p; done
```

Comprobar:

```bash
ls ~/ros2_ws/src
```

**Debe salir:** solo los proyectos propios, sin `an5_...`, `fr_ros2`, `frhal_msgs` ni `guia08_an5`.

**Cerrar la terminal y abrir una nueva.**

---

# Parte B — Instalar

## Paso 4. Descomprimir

```bash
cd ~
unzip -o guia9.zip
ls ~/guia9
```

**Debe salir:** `entorno.sh`, `GUIA9_PASOS.md`, `ros2_ws`, `scripts`, `sim`.

## Paso 5. Dependencias (pide contraseña; necesita internet)

```bash
source /opt/ros/humble/setup.bash
sudo apt install -y python3-numpy python3-matplotlib python3-rosdep python3-colcon-common-extensions
```

```bash
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
```

```bash
cd ~/guia9/ros2_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

**Debe salir:** `All required rosdeps installed successfully`.

## Paso 6. Compilar

```bash
source /opt/ros/humble/setup.bash
cd ~/guia9/ros2_ws
colcon build --symlink-install
```

**Debe salir:** `Summary: 6 packages finished`. `fr_ros2` puede mostrar advertencias.

## Paso 7. Comprobar

```bash
source ~/guia9/entorno.sh
ros2 pkg prefix an5_bringup
ros2 pkg executables an5_mover_path
```

**Debe salir:** una ruta que empieza por `/home/pc/guia9/`, y en la lista `ir_a_home`, `circulo_articular`, `capturar_ruta`, `procesar_ruta` y `reproducir_ruta`.

---

# Parte C — Conectar el robot

## Paso 8. Red (controlador conectado por cable)

```bash
nmcli device
```

En el siguiente comando, **cambiar `NOMBRE_INTERFAZ`** por la interfaz cableada de la lista:

```bash
bash ~/guia9/scripts/02_configurar_red_robot.sh NOMBRE_INTERFAZ
```

```bash
ping -c 3 192.168.58.2
```

**Debe salir:** respuesta del robot. Tras reiniciar el PC o reconectar el adaptador:

```bash
bash ~/guia9/scripts/02_configurar_red_robot.sh --solo-eee NOMBRE_INTERFAZ
```

## Paso 9. Arrancar el driver (no envía movimientos)

Antes, preparar el robot (docente):

- Modo automático, herramienta 2 (pinza), usuario 0, sin errores.
- Zona despejada y paro de emergencia a la mano.

**T1** (terminal nueva, queda abierta):

```bash
source ~/guia9/entorno.sh
ros2 launch an5_bringup an5_real.launch.py
```

**Debe salir:** `State frame: 385 bytes` y el robot en RViz igual al real. Si no sale, **no mover el robot**.

---

# Parte D — Círculo

**Condición (docente):** confirmar que el **home del curso sirve con la pinza y sus cables**. Si no se confirma, no seguir.

## Paso 10. Ver el recorrido a home (no mueve)

**T2** (terminal nueva):

```bash
source ~/guia9/entorno.sh
cd ~/guia9
ros2 run an5_mover_path ir_a_home --ros-args -p solo_mostrar:=true
```

**Debe salir:** por dónde pasa la herramienta, su punto más bajo y `no se envía ningún movimiento`. Si ya está en home: `Ya está en home`.

## Paso 11. Ir a home (MUEVE, recorrido completo)

El programa lleva el robot a home desde donde esté, sin detenerse a preguntar entre partes. Pide una sola confirmación: escribir **si**.

```bash
ros2 run an5_mover_path ir_a_home
```

**Debe salir:** `En home … PASA` (o `Ya está en home`). Si el modelo y el controlador no coinciden, o el recorrido sale de los límites, no se mueve y dice por qué.

## Paso 12. Ver el círculo (no mueve)

Desde home la herramienta sube 6 cm y se mueve 3 cm a cada lado. Confirmar que hay espacio.

```bash
ros2 run an5_mover_path circulo_articular --ros-args -p verificar_home:=true -p solo_verificar:=true -p escala:=1.0
```

**Debe salir:** `plan válido`.

## Paso 13. Micro-prueba (MUEVE)

Enter: una articulación gira un poco y vuelve.

```bash
ros2 run an5_mover_path circulo_articular --ros-args -p verificar_home:=true -p solo_micro_prueba:=true
```

**Debe salir:** `micro-prueba OK`.

## Paso 14. Círculo pequeño, 3 mm de radio (MUEVE)

Enter en cada punto.

```bash
ros2 run an5_mover_path circulo_articular --ros-args -p verificar_home:=true -p escala:=0.1 -p csv:=circulo_pequeno.csv
```

**Debe salir:** `CIRCULO ARTICULAR TERMINADO. PASA`.

## Paso 15. Círculo completo, 30 mm de radio (MUEVE)

Solo si el paso 14 dio PASA. Enter en cada punto.

```bash
ros2 run an5_mover_path circulo_articular --ros-args -p verificar_home:=true -p escala:=1.0 -p velocidad_pct:=3.0 -p csv:=circulo.csv
```

**Debe salir:** `CIRCULO ARTICULAR TERMINADO. PASA`.

---

# Parte E — Rutas enseñadas a mano

## Paso 16. Capturar (el programa no mueve)

Enter para empezar, mover el robot a mano **despacio**, Ctrl+C para terminar. Guarda una muestra cada segundo. Para repetir, usar otro nombre de archivo.

```bash
ros2 run an5_mover_path capturar_ruta --ros-args -p archivo:=rutas/mano.csv
```

Para guardar solo puntos con Enter (f + Enter termina):

```bash
ros2 run an5_mover_path capturar_ruta --ros-args -p archivo:=rutas/puntos.csv -p modo:=puntos
```

## Paso 17. Limpiar y ver la figura

```bash
ros2 run an5_mover_path procesar_ruta rutas/mano.csv --suavizar 3
xdg-open rutas/mano_procesada.png
```

**Debe salir:** la figura y la desviación máxima. Si pasa de 10 mm, el docente debe revisar el camino nuevo.

Otras opciones en lugar de `--suavizar 3` (cada una reemplaza la ruta procesada):

| Opción | Efecto |
|---|---|
| `--rectas 4` | Tramos rectos |
| `--proyectar xy` (o `xz`, `yz`, `ajuste`) | Aplana en un plano |
| `--proyectar ajuste --circulo` | Convierte en círculo (dibujar al menos tres cuartos) |

## Paso 18. Verificar la ruta (no mueve)

El robot debe estar en el inicio de la ruta. Si no, el programa lo avisa: llevarlo a mano y repetir.

```bash
ros2 run an5_mover_path reproducir_ruta --ros-args -p archivo:=rutas/mano_procesada.csv
```

**Debe salir:** `plan válido`.

## Paso 19. Reproducir la ruta (MUEVE)

El docente revisa que el camino esté libre. Enter en cada punto.

```bash
ros2 run an5_mover_path reproducir_ruta --ros-args -p archivo:=rutas/mano_procesada.csv -p solo_verificar:=false
```

**Debe salir:** `RUTA TERMINADA. PASA`.

---

# Detener

**Paro de emergencia.** También Ctrl+C en T2.

---

# Anexo. Problemas

| Problema | Solución |
|---|---|
| `Package ... not found` | En esa terminal: `source ~/guia9/entorno.sh` |
| `No such file or directory: .../guia9/ros2_ws/install/setup.bash` | Falta compilar (paso 6) |
| `Duplicate package names` | Quedó otra copia dentro de `~/guia9/ros2_ws/src`: el mensaje muestra las carpetas |
| No aparece `State frame: 385 bytes` | No mover. Revisar la red (paso 8) y que no haya otro driver abierto |
| No llegan datos | T1 debe estar corriendo; las dos terminales con el mismo `ROS_DOMAIN_ID` |
| `La cinemática NO coincide` o `El modelo y el controlador no coinciden` | No mover. Revisar la herramienta activa: `ros2 run an5_mover_path verificar_cinematica` (no mueve) |
