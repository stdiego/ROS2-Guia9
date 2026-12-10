"""Limpia, proyecta y ajusta una ruta grabada con capturar_ruta. NO usa el robot.

  ros2 run an5_mover_path procesar_ruta rutas/mia.csv
  ros2 run an5_mover_path procesar_ruta rutas/mia.csv --suavizar 5 --rectas 4
  ros2 run an5_mover_path procesar_ruta rutas/mia.csv --proyectar xz
  ros2 run an5_mover_path procesar_ruta rutas/mia.csv --proyectar ajuste --circulo

Orden: quitar pausas -> suavizar -> proyectar -> ajustar (rectas o círculo) -> remuestrear.
Salida: <nombre>_procesada.csv y <nombre>_procesada.png (ruta original y procesada).
"""
import argparse
import os
import sys

from an5_mover_path import ruta as R


def figura(archivo, original, final, titulo):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(14, 11))
    densa = R.remuestrear(final, 3.0, 360.0)
    vistas = [(None, 'Vista 3D'), ((0, 1), 'XY (desde arriba)'), ((0, 2), 'XZ (frontal)'), ((1, 2), 'YZ (lateral)')]
    for n, (ejes, nombre) in enumerate(vistas, 1):
        ax = fig.add_subplot(2, 2, n, projection='3d' if ejes is None else None)
        dims = (0, 1, 2) if ejes is None else ejes
        ax.plot(*[[p[i] for p in original] for i in dims], 'o--', color='0.6', ms=3, lw=0.8, label='grabada')
        ax.plot(*[[p[i] for p in densa] for i in dims], color='#2a6fb0', lw=1.6, label='procesada')
        ax.plot(*[[p[i] for p in final] for i in dims], '.', color='#2a6fb0', ms=5)
        ax.plot(*[[final[0][i]] for i in dims], 's', color='#d03040', ms=8, label='inicio')
        ax.set_title(nombre)
        ax.set_xlabel('xyz'[dims[0]] + ' [mm]')
        ax.set_ylabel('xyz'[dims[1]] + ' [mm]')
        if ejes is None:
            ax.set_zlabel('z [mm]')
        else:
            ax.set_aspect('equal', adjustable='datalim')
            ax.grid(alpha=.3)
        if n == 1:
            ax.legend()
    fig.suptitle(titulo)
    fig.tight_layout()
    fig.savefig(archivo, dpi=90)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('entrada', help='CSV de capturar_ruta')
    ap.add_argument('--salida', help='CSV de salida (por defecto <entrada>_procesada.csv)')
    ap.add_argument('--min-mm', type=float, default=2.0, help='pausa: cambio mínimo de posición (2)')
    ap.add_argument('--min-deg', type=float, default=1.0, help='pausa: cambio mínimo de orientación (1)')
    ap.add_argument('--suavizar', type=int, default=0, help='ventana de media móvil: 3, 5... (0 = no)')
    ap.add_argument('--proyectar', default='ninguno', choices=['ninguno', 'xy', 'xz', 'yz', 'ajuste'])
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--rectas', type=float, metavar='TOL_MM', help='ajustar a tramos rectos con esta tolerancia')
    g.add_argument('--circulo', action='store_true', help='reemplazar por el círculo que mejor se ajusta')
    ap.add_argument('--puntos-circulo', type=int, default=24)
    ap.add_argument('--tol-deg', type=float, default=3.0, help='tolerancia de orientación para --rectas')
    ap.add_argument('--paso-mm', type=float, default=10.0, help='distancia máxima entre puntos de salida')
    a = ap.parse_args(argv)
    try:
        original, _ = R.leer(a.entrada)
        if a.paso_mm <= 0 or (a.rectas is not None and a.rectas <= 0) or a.tol_deg <= 0:
            raise ValueError('--paso-mm, --rectas y --tol-deg deben ser mayores que 0.')
        print(f'Grabada: {len(original)} puntos, {R.longitud_mm(original):.0f} mm')
        poses = R.quitar_repetidos(original, a.min_mm, a.min_deg)
        print(f'  sin pausas: {len(poses)} puntos')
        if len(poses) < 2:
            raise ValueError('Queda un solo punto: la ruta no tiene movimiento.')
        poses = R.suavizar(poses, a.suavizar)
        poses = R.proyectar(poses, a.proyectar)
        if a.circulo:
            poses, info = R.ajustar_circulo(poses, a.proyectar, a.puntos_circulo)
            print(f'  círculo: radio {info["radio_mm"]:.1f} mm, centro '
                  f'[{", ".join(f"{v:.1f}" for v in info["centro"])}], cubierto {info["cobertura_deg"]:.0f}°, '
                  f'error radial rms {info["error_radial_rms_mm"]:.1f} / máx {info["error_radial_max_mm"]:.1f} mm')
        elif a.rectas is not None:
            poses = R.simplificar(poses, a.rectas, a.tol_deg)
            print(f'  tramos rectos: {len(poses) - 1} (vértices {len(poses)}, tolerancia {a.rectas} mm)')
        final = R.remuestrear(poses, a.paso_mm, 5.0)
    except (OSError, ValueError, KeyError) as e:
        print(f'ERROR: {e}')
        return 1
    base = os.path.splitext(a.entrada)[0]
    salida = a.salida or base + '_procesada.csv'
    png = os.path.splitext(salida)[0] + '.png'
    R.escribir(salida, final)
    desv = R.desviacion_maxima_mm(original, final)
    print(f'Procesada: {len(final)} puntos, {R.longitud_mm(final):.0f} mm')
    print(f'DESVIACIÓN MÁXIMA respecto a lo enseñado: {desv:.1f} mm')
    if desv > 10.0:
        print('  AVISO: la ruta procesada se aleja más de 10 mm de lo que se enseñó a mano. Ese camino '
              'NO se recorrió: revisa que esté libre.')
    figura(png, original, final, f'{os.path.basename(salida)} — desviación máx. {desv:.1f} mm')
    print(f'Archivos: {salida}\n          {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
