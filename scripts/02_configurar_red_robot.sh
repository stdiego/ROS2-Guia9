#!/usr/bin/env bash
# =============================================================================
#  Curso ROS 2 + AN5 - Paso 2: red cableada PC <-> controlador del FR5
#
#  El controlador Fairino usa la IP fija 192.168.58.2. Este script crea una conexión
#  de NetworkManager con IP fija en el PC, una ruta /32 al robot por el cable (por si
#  el WiFi está en la misma subred) y desactiva el ahorro de energía EEE del adaptador.
#
#  Uso:  bash 02_configurar_red_robot.sh [interfaz] [ip_pc]
#        bash 02_configurar_red_robot.sh                    # pregunta la interfaz
#        bash 02_configurar_red_robot.sh enx00e04c680026 192.168.58.20
#        bash 02_configurar_red_robot.sh --solo-eee enx00e04c680026   # cada vez que conectes el adaptador
#        AN5_SIMULAR=1 bash 02_configurar_red_robot.sh ...  # muestra los comandos sin ejecutarlos
#
#  Probado con el AN5 (2026-11-12): adaptador USB-Ethernet Realtek RTL8153, PC 192.168.58.20.
#  No uses 192.168.58.10 si el WiFi del laboratorio tiene otro equipo con esa IP.
# =============================================================================
set -uo pipefail
IP_ROBOT=192.168.58.2
CON=AN5-robot
SOLO_EEE=0
if [ "${1:-}" = "--solo-eee" ]; then SOLO_EEE=1; shift; fi
IFACE=${1:-}
IP_PC=${2:-192.168.58.20}

ejecutar() {   # muestra el comando y lo ejecuta (o solo lo muestra con AN5_SIMULAR=1)
  echo "   \$ $*"
  [ "${AN5_SIMULAR:-0}" = "1" ] && return 0
  "$@"
}

if [ -z "$IFACE" ]; then
  echo "Interfaces cableadas disponibles:"
  nmcli -t -f DEVICE,TYPE,STATE device | awk -F: '$2=="ethernet"{print "   " $1 "  (" $3 ")"}'
  read -rp "Escribe la interfaz conectada al robot: " IFACE
fi
[ -n "$IFACE" ] || { echo "No se indicó la interfaz."; exit 2; }
if [ "${AN5_SIMULAR:-0}" != "1" ] && ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "La interfaz '$IFACE' no existe. Revisa con: ip link"; exit 2
fi

# ---------------------------------------------------------------- EEE
# Los adaptadores USB-Ethernet Realtek (r8152) con EEE cortan el enlace 7-11 s cada pocos
# minutos: /joint_states deja de llegar y el driver pierde la conexión ("carrier off" en
# journalctl -k). Desactivarlo NO persiste: hay que repetirlo al reconectar el adaptador o
# reiniciar (bash 02_configurar_red_robot.sh --solo-eee <interfaz>).
desactivar_eee() {
  echo ">> Ahorro de energía EEE en $IFACE"
  if ! command -v ethtool >/dev/null; then
    echo "   AVISO: falta ethtool. Instálalo y repite:  sudo apt install ethtool"
    echo "   Sin esto, un adaptador USB-Ethernet puede cortar la conexión con el robot."
    return 1
  fi
  local estado
  estado=$(ethtool --show-eee "$IFACE" 2>/dev/null | awk -F: '/EEE status/{gsub(/^ +/,"",$2); print $2}')
  if [ -z "$estado" ]; then
    echo "   El adaptador no informa EEE (no hace falta desactivarlo)."
    return 0
  fi
  echo "   Estado actual: $estado"
  if [ "$estado" = "disabled" ] && [ "${AN5_SIMULAR:-0}" != "1" ]; then
    echo "   OK: ya está desactivado."
    return 0
  fi
  echo "   Se necesita la contraseña de sudo:"
  if ejecutar sudo ethtool --set-eee "$IFACE" eee off; then
    [ "${AN5_SIMULAR:-0}" = "1" ] && return 0
    estado=$(ethtool --show-eee "$IFACE" 2>/dev/null | awk -F: '/EEE status/{gsub(/^ +/,"",$2); print $2}')
    echo "   Ahora: $estado"
    [ "$estado" = "disabled" ] && echo "   OK: EEE desactivado (repítelo si desconectas el adaptador o reinicias)."
  else
    echo "   FALLA al desactivar EEE. Hazlo a mano: sudo ethtool --set-eee $IFACE eee off"
    return 1
  fi
}

if [ "$SOLO_EEE" = "1" ]; then
  desactivar_eee
  exit $?
fi

# ---------------------------------------------------------------- conexión
echo ">> Creando la conexión '$CON' en $IFACE con IP $IP_PC/24 y ruta $IP_ROBOT/32"
if [ "${AN5_SIMULAR:-0}" != "1" ] && \
   ip -o -4 addr show | awk -v i="$IFACE" '$2!=i {print $4}' | grep -q "^${IP_PC}/"; then
  echo "   AVISO: otra interfaz ya usa $IP_PC. Elige otra IP (segundo argumento)."
fi
if nmcli -t -f NAME connection show 2>/dev/null | grep -qx "$CON"; then
  ejecutar nmcli connection delete "$CON" >/dev/null 2>&1 || true
fi
ejecutar nmcli connection add type ethernet ifname "$IFACE" con-name "$CON" \
  ipv4.method manual ipv4.addresses "$IP_PC/24" ipv4.never-default yes \
  ipv4.routes "$IP_ROBOT/32" ipv4.route-metric 50 \
  ipv6.method disabled connection.autoconnect yes || { echo "FALLA al crear la conexión."; exit 1; }
ejecutar nmcli connection up "$CON" || { echo "FALLA al activar la conexión (¿cable conectado?)."; exit 1; }

desactivar_eee || true

# ---------------------------------------------------------------- WiFi en la misma subred
# El WiFi del laboratorio puede estar en 192.168.58.0/24 sin llegar al robot. La ruta /32
# obliga a que el tráfico hacia 192.168.58.2 salga por el cable. No desconectes el WiFi
# si es tu salida a internet.
OTRAS=$(ip -o -4 addr show | awk -v i="$IFACE" '$2!=i && $4 ~ /^192\.168\.58\./ {print $2}' | sort -u | tr '\n' ' ')
if [ -n "$OTRAS" ]; then
  echo ">> AVISO: $OTRAS también está en 192.168.58.0/24 (normal con el WiFi del laboratorio)."
  echo "   La ruta $IP_ROBOT/32 por $IFACE hace que el robot se alcance por el cable."
fi
if [ "${AN5_SIMULAR:-0}" != "1" ]; then
  RUTA=$(ip route get "$IP_ROBOT" 2>/dev/null | head -1)
  echo ">> Ruta hacia el robot: $RUTA"
  case "$RUTA" in
    *"dev $IFACE "*) echo "   OK: sale por $IFACE." ;;
    *) echo "   FALLA: no sale por $IFACE. Revisa: nmcli connection show $CON | grep routes"; exit 1 ;;
  esac
fi

# ---------------------------------------------------------------- prueba
echo ">> Probando conexión con el controlador ($IP_ROBOT)"
[ "${AN5_SIMULAR:-0}" = "1" ] && { echo "   (simulado)"; exit 0; }
if ping -c 3 -W 1 -I "$IFACE" "$IP_ROBOT"; then
  echo "OK: el controlador responde."
  echo "Al arrancar el driver (an5_robot) debe aparecer: State frame: 385 bytes"
else
  echo "FALLA: revisa el cable, que el controlador esté encendido y la interfaz elegida."
  exit 1
fi
