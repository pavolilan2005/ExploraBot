"""Comprueba la recepción EB1 desde la base USB durante una ventana de tiempo.

Uso: python tools/verificar_base.py COM4 --segundos 10
La base debe reenviar cada paquete de radio como una línea a 115200 baudios.
"""
import argparse
import math
import time


def comprobar(puerto, segundos):
    import serial

    recibidas = perdidas = poses = ecos = 0
    anterior = None
    with serial.Serial(puerto, 115200, timeout=0.1) as conexion:
        print("Esperando la primera trama EB1 de la base...", flush=True)
        inicio = None
        limite = time.monotonic() + 10
        while time.monotonic() < limite:
            linea = conexion.readline().decode("ascii", errors="replace").strip()
            recibido = time.monotonic()
            if recibido >= limite:
                break
            campos = linea.split(",")
            if len(campos) not in (17, 19, 20) or campos[0] != "EB1":
                continue
            try:
                seq = int(campos[1])
                pose = all(math.isfinite(float(v)) for v in campos[3:6])
                eco = int(campos[6]) > 0 and int(campos[15]) != 0
            except ValueError:
                continue
            if inicio is None:
                inicio = recibido
                limite = inicio + segundos
            if anterior is not None:
                salto = (seq - anterior) & 0xffffffff
                if salto == 0:
                    continue
                if salto >= 0x80000000:
                    raise SystemExit("Secuencia reiniciada o desordenada. Repite la prueba.")
                perdidas += salto - 1
            anterior = seq
            recibidas += 1
            poses += pose
            ecos += eco
    if inicio is None:
        raise SystemExit("Sin tramas EB1. Comprueba el puerto, el canal y el reenvío USB de la base.")
    hz = recibidas / segundos
    print(f"{hz:.1f} Hz recibidos en {segundos:g} s; {perdidas} tramas ausentes entre secuencias recibidas.")
    print(f"Poses válidas: {poses}/{recibidas}. Ecos frontales válidos: {ecos}/{recibidas}.")
    return hz >= 10


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("puerto")
    parser.add_argument("--segundos", type=int, default=10, choices=range(1, 121), metavar="1..120")
    args = parser.parse_args()
    raise SystemExit(0 if comprobar(args.puerto, args.segundos) else 1)
