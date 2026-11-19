#!/usr/bin/env python3
"""Descarga por USB los registros del datalogger (microSD o flash interna).

Uso (desde Windows, con el Python que trae PlatformIO):
    descargar.bat                 -> COM5, guarda en registros\\AAAAMMDD_HHMMSS
    descargar.bat COM7 --borrar   -> otro puerto y borra los ficheros tras bajarlos bien

O directamente:
    %USERPROFILE%\\.platformio\\penv\\Scripts\\python.exe tools\\descargar.py COM5

Al recibir el primer comando el datalogger deja de grabar hasta reiniciarlo.
No hace falta quitar la corriente del coche: el ESP32 se alimenta por el USB.
"""
import argparse
import datetime
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("Falta pyserial. Usa el Python de PlatformIO (descargar.bat) o: pip install pyserial")


def abrir(puerto, baudios):
    s = serial.Serial()
    s.port = puerto
    s.baudrate = baudios
    s.timeout = 2
    # Sin tocar DTR/RTS: si no, el ESP32 se reinicia al abrir el puerto.
    s.dtr = False
    s.rts = False
    s.open()
    return s


def leer_linea(s, espera=5):
    fin = time.time() + espera
    buf = b""
    while time.time() < fin:
        c = s.read(1)
        if not c:
            continue
        if c == b"\n":
            return buf.decode("utf-8", "replace").strip()
        buf += c
    return None


def esperar(s, prefijos, espera=5):
    """Lee lineas hasta una que empiece por alguno de los prefijos (ignora el monitor normal)."""
    fin = time.time() + espera
    while time.time() < fin:
        l = leer_linea(s, max(0.1, fin - time.time()))
        if l is None:
            break
        if any(l.startswith(p) for p in prefijos):
            return l
    return None


def comando(s, texto):
    s.reset_input_buffer()
    s.write((texto + "\n").encode())
    s.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("puerto", nargs="?", default="COM5")
    ap.add_argument("--destino", default=None, help="carpeta donde guardar (por defecto registros/fecha)")
    ap.add_argument("--borrar", action="store_true", help="borrar cada fichero del datalogger tras bajarlo bien")
    ap.add_argument("--lento", action="store_true", help="no pasar a 921600 baudios")
    a = ap.parse_args()

    destino = a.destino or os.path.join("registros", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(destino, exist_ok=True)

    s = abrir(a.puerto, 115200)
    time.sleep(0.3)

    # Primer comando: el datalogger deja de grabar y cierra los ficheros.
    comando(s, "ls")
    if not esperar(s, ["#OK grabacion detenida", "FICHERO", "#FINLS"], espera=6):
        sys.exit("El datalogger no responde. ¿Puerto correcto? ¿Esta encendido?")

    if not a.lento:
        comando(s, "rapido")
        if esperar(s, ["#OK 921600"], espera=3):
            s.close()
            time.sleep(0.2)
            s = abrir(a.puerto, 921600)
            time.sleep(0.2)
        else:
            print("No se pudo pasar a 921600, sigo a 115200")

    comando(s, "ls")
    ficheros = []
    while True:
        l = esperar(s, ["FICHERO", "#FINLS", "#ERROR"], espera=6)
        if l is None or l.startswith("#ERROR"):
            sys.exit(f"Error al listar: {l}")
        if l.startswith("#FINLS"):
            print(l.replace("#FINLS", "Almacenamiento:"))
            break
        _, nombre, tam = l.split()
        ficheros.append((nombre, int(tam)))

    if not ficheros:
        print("No hay ficheros.")
        return

    for nombre, tam in ficheros:
        comando(s, f"get {nombre}")
        cab = esperar(s, ["#INICIO", "#ERROR"], espera=6)
        if not cab or cab.startswith("#ERROR"):
            print(f"  {nombre}: ERROR {cab}")
            continue
        n = int(cab.split()[2])
        datos = bytearray()
        t0 = time.time()
        s.timeout = 5
        while len(datos) < n:
            trozo = s.read(min(4096, n - len(datos)))
            if not trozo:
                break
            datos += trozo
        cola = esperar(s, ["#FIN"], espera=5)
        ok = len(datos) == n == tam and cola is not None
        with open(os.path.join(destino, nombre), "wb") as f:
            f.write(datos)
        v = len(datos) / 1024 / max(0.01, time.time() - t0)
        print(f"  {nombre}: {len(datos)} de {n} bytes  {'OK' if ok else 'INCOMPLETO'}  ({v:.0f} kB/s)")
        if ok and a.borrar:
            comando(s, f"rm {nombre}")
            esperar(s, ["#OK", "#ERROR"], espera=5)

    s.close()
    print(f"Guardado en {os.path.abspath(destino)}")
    print("Reinicia el datalogger (o quita y pon la llave) para que vuelva a grabar.")


if __name__ == "__main__":
    main()
