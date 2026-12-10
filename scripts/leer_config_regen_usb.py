"""Lectura de parametros de bus, regeneracion y CAN de un GIM6010-8 por USB.

SOLO LECTURA: no escribe ningun parametro, no guarda en Flash y no reinicia
el motor. Se ejecuta una vez por motor y cada lectura se anade a un CSV.

Uso: python scripts/leer_config_regen_usb.py
"""
import csv
import os
import sys

try:
    import odrive
except ImportError:
    print("\n[AVISO] La libreria 'odrive' no esta instalada.")
    print("Ejecuta en tu terminal: pip install odrive\n")
    sys.exit(1)

ARCHIVO_CSV = "config_regen_motores.csv"

# (endpoint, descripcion). Nombres verificados en endpoints_0.5.13.json (firmware SteadyWin)
PARAMETROS = [
    # Identificacion
    ("axis0.config.can.node_id", "CAN Node ID"),
    ("serial_number", "Numero de serie"),
    ("hw_version_major", "Version de hardware (mayor)"),
    ("hw_version_minor", "Version de hardware (menor)"),
    ("fw_version_major", "Version de firmware (mayor)"),
    ("fw_version_minor", "Version de firmware (menor)"),
    ("fw_version_revision", "Version de firmware (revision)"),
    # Estado del bus en el momento de la lectura
    ("vbus_voltage", "Tension de bus medida [V]"),
    ("ibus", "Corriente de bus medida [A]"),
    # Limites del bus
    ("config.dc_bus_undervoltage_trip_level", "Disparo por subtension [V]"),
    ("config.dc_bus_overvoltage_trip_level", "Disparo por sobretension [V]"),
    ("config.dc_max_positive_current", "Corriente de linea maxima consumida [A]"),
    ("config.dc_max_negative_current", "Corriente de linea maxima devuelta [A]"),
    # Regeneracion y resistencia de frenado (pines EMG-GND)
    ("config.max_regen_current", "Corriente regenerada antes de derivar a la R de frenado [A]"),
    ("config.enable_brake_resistor", "Resistencia de frenado habilitada"),
    ("config.brake_resistance", "Resistencia de frenado configurada [ohm]"),
    ("brake_resistor_armed", "Resistencia de frenado armada"),
    ("brake_resistor_saturated", "Resistencia de frenado saturada"),
    ("brake_resistor_current", "Corriente por la resistencia de frenado [A]"),
    ("config.enable_dc_bus_overvoltage_ramp", "Rampa de sobretension habilitada"),
    ("config.dc_bus_overvoltage_ramp_start", "Inicio de la rampa [V]"),
    ("config.dc_bus_overvoltage_ramp_end", "Fin de la rampa [V]"),
    # CAN
    ("can.config.enable_r120", "Terminacion CAN de 120 ohm activada"),
    ("can.config.baud_rate", "Baudrate CAN [bps]"),
    ("axis0.config.can.heartbeat_rate_ms", "Heartbeat [ms]"),
    ("axis0.config.can.encoder_rate_ms", "Encoder rate [ms]"),
    # Errores activos
    ("error", "Error del sistema"),
    ("axis0.error", "Error del eje"),
    ("axis0.motor.error", "Error del motor"),
    ("can.error", "Error CAN"),
]


def leer(odrv, endpoint):
    # Recorre la ruta con getattr; nunca asigna ni llama a funciones
    obj = odrv
    for parte in endpoint.split("."):
        obj = getattr(obj, parte)
    return obj


def formatear(endpoint, valor):
    if endpoint == "serial_number" and isinstance(valor, int):
        return f"{valor:012X}"
    if endpoint.endswith("error") and isinstance(valor, int) and not isinstance(valor, bool):
        return f"0x{valor:X}"
    if isinstance(valor, float):
        return f"{valor:.3f}"
    return str(valor)


def avisos(v):
    # Interpretacion orientativa de los valores leidos
    if v.get("can.config.enable_r120") is True:
        print(" [!] La terminacion de 120 ohm esta ACTIVADA en este motor.")
        print("     Solo debe estarlo si el motor es un extremo del bus.")
    neg = v.get("config.dc_max_negative_current")
    if isinstance(neg, float) and neg > -0.5:
        print(f" [!] dc_max_negative_current = {neg:.3f} A: el driver apenas admite")
        print("     devolver corriente al bus; una frenada mayor dispara DC_BUS_OVER_REGEN_CURRENT.")
    ov = v.get("config.dc_bus_overvoltage_trip_level")
    if isinstance(ov, float):
        print(f" [i] El driver se desactiva si el bus supera {ov:.1f} V.")
    if v.get("config.enable_brake_resistor") is False:
        print(" [i] Resistencia de frenado deshabilitada: la energia de frenado va")
        print("     integra al bus (condensadores, TVS y resto de drivers).")


def guardar_csv(v):
    nuevo = not os.path.exists(ARCHIVO_CSV)
    with open(ARCHIVO_CSV, "a", newline="", encoding="utf-8") as f:
        escritor = csv.writer(f)
        if nuevo:
            escritor.writerow([endpoint for endpoint, _ in PARAMETROS])
        escritor.writerow([formatear(e, v[e]) for e, _ in PARAMETROS])


def main():
    print("=" * 65)
    print("LECTURA DE PARAMETROS DE BUS Y REGENERACION - GIM6010-8 POR USB")
    print("Solo lectura: no se modifica ni se guarda nada en el motor")
    print("=" * 65)
    print("Buscando motor conectado por USB Type-C...")
    print("(Asegurate de que el motor tiene alimentacion de 24V y el USB conectado)")

    try:
        odrv = odrive.find_any(timeout=10)
    except Exception as e:
        print(f"\n[ERROR] No se pudo encontrar el motor por USB: {e}")
        return

    print("\n[OK] Motor detectado. Valores leidos:")
    valores = {}
    for endpoint, descripcion in PARAMETROS:
        try:
            valores[endpoint] = leer(odrv, endpoint)
        except Exception as e:
            valores[endpoint] = f"no disponible ({type(e).__name__})"
        print(f" - {descripcion:<60} {formatear(endpoint, valores[endpoint])}")

    print()
    avisos(valores)
    guardar_csv(valores)
    print(f"\nLectura anadida a {os.path.abspath(ARCHIVO_CSV)}")
    print("Desconecta este motor y vuelve a ejecutar el script con el siguiente.")
    print("=" * 65 + "\n")


if __name__ == '__main__':
    main()
