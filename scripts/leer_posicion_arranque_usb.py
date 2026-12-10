"""Lectura de la posicion que da un GIM6010-8 justo despues de encenderlo, por USB.

SOLO LECTURA: no cambia el estado del motor (no lo pone en lazo cerrado), no
escribe parametros, no guarda en Flash y no lo reinicia.

Para que sirve
--------------
El encoder (MA732) es absoluto de una vuelta y esta en el rotor, antes de la
reductora 8:1. Queremos ver:
  1. Que posicion da el driver nada mas arrancar (pos_estimate). En el log CAN
     del 2026-12-04 las respuestas 0x009 valian 0 hasta el primer lazo cerrado.
  2. Si count_in_cpr (angulo del rotor dentro de su vuelta) es el mismo cada vez
     que se enciende el motor en la misma postura: eso diria que es absoluto.
  3. Con --vigilar, si esos valores cambian al mover la articulacion a mano
     estando el motor en reposo (IDLE): eso diria si el estimador funciona en IDLE.

Procedimiento
-------------
  - Cierra la aplicacion de la Tarantula: nadie debe mandar ordenes por CAN.
  - Conecta el USB del motor, enciende la alimentacion de 24 V y ejecuta el
    script enseguida, sin mover la articulacion.
  - Para repetir, apaga y enciende los 24 V (no basta con desconectar el USB).

Uso
---
  python scripts/leer_posicion_arranque_usb.py --etiqueta "m12 postura reposo"
  python scripts/leer_posicion_arranque_usb.py --etiqueta "m12" --vigilar 20

Cada ejecucion anade una fila a posicion_arranque.csv (en la carpeta desde la
que se ejecuta), con la etiqueta, para comparar encendidos.
"""
import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

try:
    import odrive
except ImportError:
    print("\n[AVISO] La libreria 'odrive' no esta instalada.")
    print("Ejecuta en tu terminal: pip install odrive\n")
    sys.exit(1)

ARCHIVO_CSV = "posicion_arranque.csv"
REDUCTORA = 8.0  # GEAR_RATIO de src/main.cpp

# Estados del eje (manual SteadyWin rev2.2, comando 0x007 / registro de estado)
ESTADOS = {0: "UNDEFINED", 1: "IDLE", 2: "STARTUP_SEQUENCE", 3: "FULL_CALIBRATION",
           4: "MOTOR_CALIBRATION", 6: "ENCODER_INDEX_SEARCH",
           7: "ENCODER_OFFSET_CALIBRATION", 8: "CLOSED_LOOP_CONTROL", 11: "HOMING"}

# (endpoint, descripcion). Nombres de ODrive 0.5.x, en el que se basa el firmware 0.5.13
# de SteadyWin. Si alguno no existe en este firmware, se muestra "no disponible".
PARAMETROS = [
    # Identificacion y estado
    ("axis0.config.can.node_id", "CAN Node ID"),
    ("axis0.current_state", "Estado del eje"),
    ("vbus_voltage", "Tension de bus [V]"),
    # Encoder: posicion
    ("axis0.encoder.pos_estimate", "pos_estimate: posicion multivuelta del rotor [vueltas]"),
    ("axis0.encoder.shadow_count", "shadow_count: cuenta multivuelta [cuentas]"),
    ("axis0.encoder.count_in_cpr", "count_in_cpr: cuenta dentro de la vuelta [cuentas]"),
    ("axis0.encoder.pos_circular", "pos_circular: posicion dentro de la vuelta [vueltas]"),
    ("axis0.encoder.vel_estimate", "vel_estimate [vueltas/s]"),
    # Encoder: configuracion y estado
    ("axis0.encoder.config.cpr", "cpr: cuentas por vuelta del rotor"),
    ("axis0.encoder.config.index_offset", "index_offset: cero de usuario"),
    ("axis0.encoder.config.pre_calibrated", "pre_calibrated"),
    ("axis0.encoder.config.mode", "mode: tipo de encoder"),
    ("axis0.encoder.is_ready", "is_ready: encoder listo"),
    ("axis0.encoder.index_found", "index_found"),
    # Errores
    ("axis0.error", "Error del eje"),
    ("axis0.encoder.error", "Error del encoder"),
]

# Lo que se vuelve a leer en el modo --vigilar
VIGILAR = ["axis0.current_state", "axis0.encoder.pos_estimate",
           "axis0.encoder.shadow_count", "axis0.encoder.count_in_cpr"]


def leer(odrv, endpoint):
    # Recorre la ruta con getattr; nunca asigna ni llama a funciones
    obj = odrv
    for parte in endpoint.split("."):
        obj = getattr(obj, parte)
    return obj


def leer_seguro(odrv, endpoint):
    try:
        return leer(odrv, endpoint)
    except Exception as e:
        return f"no disponible ({type(e).__name__})"


def formatear(endpoint, valor):
    if endpoint.endswith("error") and isinstance(valor, int) and not isinstance(valor, bool):
        return f"0x{valor:X}"
    if endpoint == "axis0.current_state" and isinstance(valor, int):
        return f"{valor} ({ESTADOS.get(valor, '?')})"
    if isinstance(valor, float):
        return f"{valor:.5f}"
    return str(valor)


def a_salida_grados(pos_rotor_vueltas):
    # Vueltas del rotor -> grados en el eje de salida (articulacion)
    return pos_rotor_vueltas / REDUCTORA * 360.0


def interpretar(v):
    pos = v.get("axis0.encoder.pos_estimate")
    cnt = v.get("axis0.encoder.count_in_cpr")
    cpr = v.get("axis0.encoder.config.cpr")
    print("\nInterpretacion:")
    if isinstance(pos, float):
        print(f" - pos_estimate en la articulacion: {a_salida_grados(pos):+.2f} grados "
              f"({pos / REDUCTORA * 2 * math.pi:+.4f} rad, lo que veria el MIT por CAN)")
        if pos == 0.0:
            print("   [!] Exactamente 0: el estimador aun no ha dado posicion (lo mismo")
            print("       que las respuestas 0x009 a cero del log CAN).")
    if isinstance(cnt, int) and isinstance(cpr, int) and cpr > 0:
        ang_rotor = cnt / cpr * 360.0
        print(f" - Angulo del rotor dentro de su vuelta: {ang_rotor:.2f} grados "
              f"(una vuelta del rotor = {360.0 / REDUCTORA:.1f} grados en la articulacion)")
        print("   Si al repetir el encendido en la misma postura sale el mismo valor,")
        print("   el encoder es absoluto dentro de esa vuelta.")


def guardar_csv(etiqueta, v):
    nuevo = not os.path.exists(ARCHIVO_CSV)
    with open(ARCHIVO_CSV, "a", newline="", encoding="utf-8") as f:
        escritor = csv.writer(f)
        if nuevo:
            escritor.writerow(["fecha_hora", "etiqueta"] + [e for e, _ in PARAMETROS])
        escritor.writerow([datetime.now().isoformat(timespec="seconds"), etiqueta]
                          + [formatear(e, v[e]) for e, _ in PARAMETROS])


def vigilar(odrv, segundos):
    print(f"\nVigilando {segundos} s (Ctrl+C para parar). Mueve la articulacion a mano.")
    print(f"{'t [s]':>6}  {'estado':<14} {'pos_estimate':>13} {'art. [grados]':>14} "
          f"{'shadow_count':>13} {'count_in_cpr':>13}")
    t0 = time.time()
    try:
        while time.time() - t0 < segundos:
            v = {e: leer_seguro(odrv, e) for e in VIGILAR}
            pos = v["axis0.encoder.pos_estimate"]
            art = f"{a_salida_grados(pos):+.2f}" if isinstance(pos, float) else "-"
            est = v["axis0.current_state"]
            est = ESTADOS.get(est, str(est)) if isinstance(est, int) else str(est)
            print(f"{time.time() - t0:6.1f}  {est:<14} {formatear('', pos):>13} {art:>14} "
                  f"{str(v['axis0.encoder.shadow_count']):>13} "
                  f"{str(v['axis0.encoder.count_in_cpr']):>13}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("Parado.")


def main():
    ap = argparse.ArgumentParser(description="Posicion de un GIM6010-8 al arrancar (solo lectura)")
    ap.add_argument("--etiqueta", default="", help="texto para el CSV: motor, postura...")
    ap.add_argument("--vigilar", type=float, default=0.0,
                    help="segundos de lectura continua despues de la primera lectura")
    args = ap.parse_args()

    print("=" * 65)
    print("POSICION AL ARRANCAR - GIM6010-8 POR USB")
    print("Solo lectura: no se modifica ni se guarda nada en el motor")
    print("=" * 65)
    print("Buscando motor conectado por USB Type-C...")

    try:
        odrv = odrive.find_any(timeout=10)
    except Exception as e:
        print(f"\n[ERROR] No se pudo encontrar el motor por USB: {e}")
        return

    t_conexion = time.time()
    valores = {e: leer_seguro(odrv, e) for e, _ in PARAMETROS}
    print(f"\n[OK] Motor detectado. Lectura en {time.time() - t_conexion:.2f} s tras conectar:")
    for endpoint, descripcion in PARAMETROS:
        print(f" - {descripcion:<55} {formatear(endpoint, valores[endpoint])}")

    estado = valores.get("axis0.current_state")
    if isinstance(estado, int) and estado != 1:
        print(f"\n[!] El eje no esta en IDLE (estado {estado}). Para esta prueba el motor")
        print("    tiene que estar recien encendido y sin haber entrado en lazo cerrado.")

    interpretar(valores)
    guardar_csv(args.etiqueta, valores)
    print(f"\nLectura anadida a {os.path.abspath(ARCHIVO_CSV)}")

    if args.vigilar > 0:
        vigilar(odrv, args.vigilar)
    print("=" * 65 + "\n")


if __name__ == '__main__':
    main()
