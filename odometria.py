"""Escala de la odometría: avanza DIST metros según los encoders, tú mides con cinta, corrige R.

Manda "V v v" (reenviado cada PERIODO_V, si no el rover se para por falta de comandos), integra la
velocidad medida de cada rueda y manda S cuando el promedio llega a DIST. Sigue grabando el frenado
(la rueda que rueda al frenar también la cuenta la cinta). Luego pide la distancia real y calcula
R_nuevo = R · real / encoders.

Uso:  ..\\.venv\\Scripts\\python odometria.py [COM5] [distancia_m] [velocidad_m/s]
      ..\\.venv\\Scripts\\python odometria.py --test
"""
import csv
import math
import re
import sys
import time
from datetime import datetime

from serial.tools import list_ports

from calibrar_chi import AQUI, COLS, PERIODO_V, T_FRENADO, Paro, abrir, fila

RUEDAS = ["vDI", "vTI", "vDD", "vTD"]


def distancias(filas):
    """Distancia [m] por rueda, trapecios con el t real (aguanta paquetes perdidos)."""
    return {r: sum((b["t_ms"] - a["t_ms"]) / 1000 * (abs(a[r]) + abs(b[r])) / 2
                   for a, b in zip(filas, filas[1:])) for r in RUEDAS}


def avanzar(ser, dist, v):
    ser.write(b"R\nS\nF M\n")
    time.sleep(0.5)
    ser.reset_input_buffer()
    filas, t_env, t_stop = [], 0.0, None
    while t_stop is None or time.time() - t_stop < T_FRENADO:
        if t_stop is None and time.time() - t_env >= PERIODO_V:
            ser.write(f"V {v:.3f} {v:.3f}\n".encode())
            t_env = time.time()
        linea = ser.readline().decode(errors="replace")
        if "PARO" in linea:
            raise Paro(linea.strip())
        f = fila(linea)
        if f is None:
            continue
        filas.append(f)
        if f["sat"]:
            print("  ¡ojo! rueda saturada (no alcanza el setpoint): baja la velocidad")
        if t_stop is None and len(filas) % 20 == 0:
            print(f"  {sum(distancias(filas).values()) / 4:.2f} m")
        if t_stop is None and sum(distancias(filas).values()) / 4 >= dist:
            ser.write(b"S\n")
            t_stop = time.time()
    return filas


def main():
    args = [a for a in sys.argv[1:] if not a.upper().startswith("COM")]
    puerto = next((a for a in sys.argv[1:] if a.upper().startswith("COM")), None)
    puerto = puerto or next((p.device for p in list_ports.comports()), None)
    if not puerto:
        sys.exit("No hay puertos seriales. Conecta el maestro (o el rover por USB).")
    dist = float(args[0]) if args else 5.0
    v = float(args[1]) if len(args) > 1 else 0.4  # 0.4 satura en el piso (2026-11-30)
    R = float(re.search(r"\bR\s*=\s*([\d.]+)", (AQUI / "config.h").read_text(encoding="utf-8")).group(1))

    ser = abrir(puerto)
    print(f"{puerto}: avanzar {dist} m a {v} m/s (R = {R} m en config.h)")
    input("Marca en el piso el centro del eje trasero y deja la cinta tendida. Enter para arrancar... ")
    try:
        filas = avanzar(ser, dist, v)
    finally:
        ser.write(b"S\n")

    sello = datetime.now().strftime("%Y%m%d_%H%M%S")
    (AQUI / "datos").mkdir(exist_ok=True)
    ruta = AQUI / "datos" / f"odometria_{sello}.csv"
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows([fl[c] for c in COLS] for fl in filas)

    d = distancias(filas)
    enc = sum(d.values()) / 4
    print("Encoders: " + "  ".join(f"{r[1:]} {d[r]:.3f}" for r in RUEDAS) + f"  promedio {enc:.3f} m")
    giro = math.degrees(filas[-1]["theta"] - filas[0]["theta"])
    if abs(giro) > 5:
        print(f"¡OJO! giró {giro:.0f}° (IMU): se fue chueco, la cinta mide menos que lo recorrido y R saldrá chica")
    real = float(input("Distancia REAL con la cinta [m]: ").replace(",", "."))
    print(f"real/encoders = {real / enc:.4f}  ->  R = {R * real / enc:.4f} m  (ponlo en config.h)")
    print(f"Datos: {ruta}")


def test():
    filas = [dict(t_ms=t, vDI=0.2, vTI=0.2, vDD=-0.2, vTD=0.2) for t in range(0, 10001, 50)]
    filas.pop(50)  # paquete perdido: el trapecio con t real lo aguanta
    d = distancias(filas)
    assert all(abs(x - 2.0) < 1e-9 for x in d.values()), d
    print("ok")


if __name__ == "__main__":
    test() if "--test" in sys.argv else main()
