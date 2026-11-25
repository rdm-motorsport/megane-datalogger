#!/usr/bin/env python3
"""Genera el visor de vueltas de una carpeta de registros y lo abre en el navegador.

Uso (desde Windows, con el Python que trae PlatformIO):
    visor.bat                                  -> la ultima carpeta de registros\\
    visor.bat registros\\20261128_101500        -> una carpeta concreta

Mete en un solo fichero (visor.html, dentro de la carpeta de registros) los
_gps.csv y _log.csv de todas las sesiones y los circuitos de circuitos\\*.json.
Funciona sin internet. Los _pul.csv no se usan.
"""
import argparse
import glob
import json
import os
import re
import sys
import webbrowser

AQUI = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(AQUI)
MARCA = "/*DATOS*/null/*FIN*/"

# Del log solo hace falta esto (el resto son diagnosticos y harian el fichero enorme).
COLS_LOG = ["ms", "presion_bar", "temp_c", "rpm", "margen_bar"]

PATRONES = [
    re.compile(r"^(\d{8}_\d{6})_(log|gps)\.csv$", re.I),   # con fecha del GPS
    re.compile(r"^(log|gps)_(\d+)\.csv$", re.I),            # sin fecha
]


def tipo_de(nombre):
    for p in PATRONES:
        m = p.match(nombre)
        if m:
            g = [x.lower() for x in m.groups()]
            return "log" if "log" in g else "gps"
    return None


def recortar_log(texto):
    lineas = texto.splitlines()
    if not lineas:
        return texto
    cab = lineas[0].strip().split(",")
    idx = [cab.index(c) for c in COLS_LOG if c in cab]
    out = [",".join(cab[i] for i in idx)]
    for l in lineas[1:]:
        v = l.strip().split(",")
        if len(v) != len(cab):
            continue                     # linea cortada (p. ej. al quitar la corriente)
        out.append(",".join(v[i] for i in idx))
    return "\n".join(out)


def ultima_carpeta():
    base = os.path.join(REPO, "registros")
    dirs = sorted(d for d in glob.glob(os.path.join(base, "*")) if os.path.isdir(d))
    return dirs[-1] if dirs else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("carpeta", nargs="?", help="carpeta con los .csv (por defecto la ultima de registros)")
    ap.add_argument("--no-abrir", action="store_true", help="solo generar visor.html")
    a = ap.parse_args()

    carpeta = a.carpeta or ultima_carpeta()
    if not carpeta or not os.path.isdir(carpeta):
        sys.exit("No encuentro la carpeta de registros. Uso: visor.bat registros\\AAAAMMDD_HHMMSS")

    ficheros = {}
    for ruta in sorted(glob.glob(os.path.join(carpeta, "*.csv"))):
        nombre = os.path.basename(ruta)
        t = tipo_de(nombre)
        if not t:
            continue
        with open(ruta, encoding="utf-8", errors="replace") as f:
            texto = f.read()
        ficheros[nombre] = recortar_log(texto) if t == "log" else texto
    if not ficheros:
        sys.exit(f"No hay ficheros log/gps en {carpeta}")

    circuitos = []
    for ruta in sorted(glob.glob(os.path.join(REPO, "circuitos", "*.json"))):
        try:
            with open(ruta, encoding="utf-8") as f:
                c = json.load(f)
            c["id"] = os.path.splitext(os.path.basename(ruta))[0]
            circuitos.append(c)
        except (OSError, ValueError) as e:
            print(f"AVISO: no se pudo leer {ruta}: {e}")

    with open(os.path.join(AQUI, "visor.html"), encoding="utf-8") as f:
        plantilla = f.read()
    datos = json.dumps({"ficheros": ficheros, "circuitos": circuitos, "carpeta": os.path.basename(os.path.abspath(carpeta))},
                       ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    salida = os.path.join(carpeta, "visor.html")
    with open(salida, "w", encoding="utf-8") as f:
        f.write(plantilla.replace(MARCA, datos, 1))

    print(f"{len(ficheros)} ficheros, {len(circuitos)} circuitos -> {os.path.abspath(salida)}")
    if not a.no_abrir:
        webbrowser.open("file:///" + os.path.abspath(salida).replace("\\", "/"))


if __name__ == "__main__":
    main()
