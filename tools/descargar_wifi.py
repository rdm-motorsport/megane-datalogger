#!/usr/bin/env python3
"""Descarga por WiFi los registros del datalogger, los convierte a .vbo y los
copia a la carpeta compartida de Google Drive.

Uso (con el ordenador conectado al punto de acceso del movil, el mismo que el ESP32):
    descargar_wifi.bat                -> busca el ESP32 solo
    descargar_wifi.bat 172.20.10.2    -> con su IP
    descargar_wifi.bat --sin-drive    -> no copia a Google Drive
    descargar_wifi.bat --todo         -> vuelve a procesar todo lo ya descargado

Que hace:
 1. Busca el ESP32: la IP que le digas, rdm-datalogger.local, la que publica en
    Firebase (/live/ip) o 172.20.10.2 (iPhone).
 2. Baja los ficheros que no tengas ya (mismo nombre y tamano) a registros/AAAAMMDD/
    (los log_NNNN sin fecha, a registros/sin_fecha/). El que se esta grabando
    en ese momento no se baja.
 3. Junta _gps.csv y _log.csv de cada sesion en un .vbo (formato de Racelogic,
    para Circuit Tools), uno por piloto si cambio de piloto. Lleva la meta y
    los parciales del circuito (circuitos/*.json) como puertas de cronometraje.
 4. Copia CSV y .vbo a <carpeta de Drive>/AAAA-MM-DD Circuito/. La carpeta de
    Drive se pregunta la primera vez y se guarda en tools/config_local.json.
El datalogger sigue grabando mientras tanto.
"""
import argparse
import bisect
import csv
import datetime
import glob
import json
import math
import os
import shutil
import socket
import sys
import urllib.request
import urllib.parse

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
REGISTROS = os.path.join(RAIZ, "registros")
CONFIG = os.path.join(AQUI, "config_local.json")
FIREBASE = "https://rdm-telemetria-default-rtdb.europe-west1.firebasedatabase.app"


# ---------------------------------------------------------------- buscar el ESP32
def responde(ip, espera=3):
    try:
        with urllib.request.urlopen(f"http://{ip}/lista", timeout=espera) as r:
            return json.loads(r.read().decode())
    except Exception:
        return None


def buscar_esp32(ip_dada):
    candidatos = []
    if ip_dada:
        candidatos.append(ip_dada)
    try:
        candidatos.append(socket.gethostbyname("rdm-datalogger.local"))
    except Exception:
        pass
    try:
        with urllib.request.urlopen(FIREBASE + "/live/ip.json", timeout=4) as r:
            ip = json.loads(r.read().decode())
            if ip and ip != "0.0.0.0":
                candidatos.append(ip)
    except Exception:
        pass
    candidatos.append("172.20.10.2")
    vistos = set()
    for ip in candidatos:
        if ip in vistos:
            continue
        vistos.add(ip)
        print(f"Probando {ip}...")
        lista = responde(ip)
        if lista is not None:
            return ip, lista
    return None, None


# ---------------------------------------------------------------- descarga
def carpeta_local(nombre):
    if len(nombre) >= 8 and nombre[:8].isdigit():
        return os.path.join(REGISTROS, nombre[:8])
    return os.path.join(REGISTROS, "sin_fecha")


def descargar(ip, lista):
    bajados = []
    for f in sorted(lista, key=lambda x: x["n"]):
        n, t = f["n"], f["t"]
        if not n.endswith(".csv") or t <= 200:      # solo cabecera: arranques sin datos
            continue
        if f.get("uso"):
            print(f"  {n}: se esta grabando, se deja para la proxima")
            continue
        dest = os.path.join(carpeta_local(n), n)
        if os.path.exists(dest) and os.path.getsize(dest) == t:
            continue
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        print(f"  {n} ({t / 1024:.0f} KB)...", end="", flush=True)
        tmp = dest + ".parcial"
        url = f"http://{ip}/f?" + urllib.parse.urlencode({"n": n})
        with urllib.request.urlopen(url, timeout=30) as r, open(tmp, "wb") as out:
            shutil.copyfileobj(r, out, 64 * 1024)
        if os.path.getsize(tmp) != t:
            print(f" INCOMPLETO ({os.path.getsize(tmp)} de {t} bytes), se reintentara")
            os.remove(tmp)
            continue
        os.replace(tmp, dest)
        print(" ok")
        bajados.append(dest)
    return bajados


# ---------------------------------------------------------------- circuitos
def cargar_circuitos():
    cs = []
    for ruta in glob.glob(os.path.join(RAIZ, "circuitos", "*.json")):
        try:
            with open(ruta, encoding="utf-8") as f:
                cs.append(json.load(f))
        except Exception:
            pass
    return cs


def distancia_m(lat1, lon1, lat2, lon2):
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    y = math.radians(lat2 - lat1)
    return 6371000 * math.hypot(x, y)


def circuito_de(puntos, circuitos):
    if not puntos:
        return None
    lat, lon = puntos[len(puntos) // 2]
    mejor, dmin = None, 1500
    for c in circuitos:
        a = c["meta"]["a"]
        d = distancia_m(lat, lon, a[0], a[1])
        if d < dmin:
            mejor, dmin = c, d
    return mejor


# ---------------------------------------------------------------- .vbo
def leer_csv(ruta):
    with open(ruta, encoding="utf-8", errors="replace", newline="") as f:
        return list(csv.DictReader(f))


def num(x, defecto=0.0):
    try:
        return float(x)
    except (TypeError, ValueError):
        return defecto


def lat_vbo(lat):           # minutos, norte positivo
    return lat * 60.0


def lon_vbo(lon):           # minutos, OESTE positivo (asi lo usa Racelogic)
    return -lon * 60.0


def hora_utc(filas):
    """Segundos del dia (UTC) para cada fila, a partir de iTOW y de la hora UTC que sale una vez por segundo."""
    desfase = None
    for f in filas:
        u = f.get("utc") or ""
        if len(u) >= 19:
            try:
                t = datetime.datetime.strptime(u[:19], "%Y-%m-%d %H:%M:%S")
                frac = float(u[19:]) if len(u) > 19 else 0.0
            except ValueError:
                continue
            s_dia = t.hour * 3600 + t.minute * 60 + t.second + frac
            desfase = (s_dia - num(f["itow_ms"]) / 1000.0) % 86400
            fecha = t
            break
    if desfase is None:
        return None, None
    return [((num(f["itow_ms"]) / 1000.0 + desfase) % 86400) for f in filas], fecha


def escribir_vbo(ruta, filas_gps, horas, log_ms, log_filas, circuito, piloto, sesion, fecha):
    canales = [  # (cabecera, nombre de columna, unidad, columna del log)
        ("RPM", "rpm", "rpm", "rpm"),
        ("Oil pressure", "oilpress", "bar", "presion_bar"),
        ("Oil temp", "oiltemp", "degC", "temp_c"),
        ("Oil margin", "oilmargin", "bar", "margen_bar"),
    ]
    out = []
    out.append(f"File created on {fecha:%d/%m/%Y} @ {fecha:%H:%M:%S}")
    out.append("")
    out.append("[header]")
    out += ["satellites", "time", "latitude", "longitude", "velocity kmh", "heading", "height"]
    out += [c[0] for c in canales] + ["Accel long", "Accel lat"]
    out.append("")
    out.append("[channel units]")
    out += [c[2] for c in canales] + ["g", "g"]
    out.append("")
    out.append("[comments]")
    out.append("RDM Motorsport - datalogger Megane")
    out.append(f"Sesion {sesion}")
    out.append(f"Piloto {piloto or '-'}")
    if circuito:
        out.append("")
        out.append("[laptiming]")
        g = lambda p: f"{lat_vbo(p[0]):+013.5f} {lon_vbo(p[1]):+013.5f}"
        m = circuito["meta"]
        out.append(f"Start   {g(m['a'])} {g(m['b'])} \u00ac Meta")
        for s in circuito.get("parciales", []):
            out.append(f"Split   {g(s['a'])} {g(s['b'])} \u00ac {s.get('nombre', '')}")
        out.append("")
        out.append("[circuit details]")
        out.append(f"circuit {circuito.get('nombre', '')}")
    out.append("")
    out.append("[column names]")
    out.append("sats time lat long velocity heading height " + " ".join(c[1] for c in canales) + " accellong accellat")
    out.append("")
    out.append("[data]")
    for f, h in zip(filas_gps, horas):
        ms = num(f["ms"])
        i = bisect.bisect_left(log_ms, ms)
        if i >= len(log_ms) or (i > 0 and ms - log_ms[i - 1] < log_ms[i] - ms):
            i -= 1
        lf = log_filas[i] if log_ms and 0 <= i < len(log_filas) else {}
        if lf and abs(log_ms[i] - ms) > 2000:    # el log se corto: mejor 0 que el ultimo valor congelado
            lf = {}
        hh = int(h // 3600); mm = int(h % 3600 // 60); ss = h % 60
        vals = [f"{int(num(f['sats'])):03d}", f"{hh:02d}{mm:02d}{ss:05.2f}",
                f"{lat_vbo(num(f['lat'])):012.5f}", f"{lon_vbo(num(f['lon'])):012.5f}",
                f"{num(f['vel_kmh']):07.3f}", f"{num(f['rumbo_deg']) % 360:06.2f}",
                f"{num(f.get('altura_m')):+09.2f}"]   # Circuit Tools exige height; sin dato, 0
        vals += [f"{num(lf.get(c[3])):+.5E}" for c in canales]
        vals += [f"{num(f.get('g_long')):+.5E}", f"{num(f.get('g_lat')):+.5E}"]
        out.append(" ".join(vals))
    with open(ruta, "w", encoding="cp1252", newline="\r\n") as fo:
        fo.write("\n".join(out) + "\n")


def convertir(base, circuitos):
    """base: ruta sin _gps.csv/_log.csv. Devuelve (circuito, [vbo creados])."""
    rg, rl = base + "_gps.csv", base + "_log.csv"
    if not (os.path.exists(rg) and os.path.exists(rl)):
        return None, []
    gps = [f for f in leer_csv(rg) if num(f.get("fix")) >= 3 and num(f.get("lat")) != 0]
    log = leer_csv(rl)
    if len(gps) < 50:
        return None, []
    horas, fecha = hora_utc(gps)
    if horas is None:
        return None, []
    log_ms = [num(f["ms"]) for f in log]
    circuito = circuito_de([(num(f["lat"]), num(f["lon"])) for f in gps], circuitos)
    # tramos por piloto (columna "piloto" del log; en logs antiguos no existe)
    def piloto_en(ms):
        i = min(max(bisect.bisect_left(log_ms, ms), 0), len(log) - 1) if log else 0
        return (log[i].get("piloto") or "").strip() if log else ""
    tramos, ini = [], 0
    for k in range(1, len(gps) + 1):
        if k == len(gps) or piloto_en(num(gps[k]["ms"])) != piloto_en(num(gps[ini]["ms"])):
            tramos.append((ini, k))
            ini = k
    sesion = os.path.basename(base)
    creados = []
    for a, b in tramos:
        if b - a < 300:                         # menos de 30 s: no merece un fichero
            continue
        pil = piloto_en(num(gps[a]["ms"]))
        nombre = sesion + (f"_{pil}" if pil else "") + (f"_{a}" if len(tramos) > 1 and not pil else "") + ".vbo"
        ruta = os.path.join(os.path.dirname(base), nombre)
        escribir_vbo(ruta, gps[a:b], horas[a:b], log_ms, log, circuito, pil, sesion, fecha)
        creados.append(ruta)
    return circuito, creados


# ---------------------------------------------------------------- Google Drive
def carpeta_drive(a):
    if a.sin_drive:
        return None
    cfg = {}
    if os.path.exists(CONFIG):
        with open(CONFIG, encoding="utf-8") as f:
            cfg = json.load(f)
    if not cfg.get("drive"):
        print("\nCarpeta de Google Drive donde guardar los datos (la de Google Drive para escritorio,")
        print("por ejemplo  G:\\Mi unidad\\RDM datos ). Deja vacio para no copiar a Drive.")
        cfg["drive"] = input("Carpeta: ").strip().strip('"')
        with open(CONFIG, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
    d = cfg.get("drive")
    if d and not os.path.isdir(d):
        try:
            os.makedirs(d, exist_ok=True)
        except OSError:
            print(f"No puedo crear la carpeta de Drive {d}: no se copia nada")
            return None
    return d or None


def copiar_a_drive(drive, base, circuito, vbos):
    sesion = os.path.basename(base)
    m = sesion[:8]
    dia = f"{m[:4]}-{m[4:6]}-{m[6:8]}" if m.isdigit() else "sin fecha"
    destino = os.path.join(drive, dia + (f" {circuito['nombre']}" if circuito else ""))
    os.makedirs(os.path.join(destino, "csv"), exist_ok=True)
    for suf in ("_log.csv", "_gps.csv", "_pul.csv"):
        if os.path.exists(base + suf):
            shutil.copy2(base + suf, os.path.join(destino, "csv", sesion + suf))
    for v in vbos:
        shutil.copy2(v, os.path.join(destino, os.path.basename(v)))
    return destino


# ---------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", nargs="?", help="IP del ESP32 (si no, se busca)")
    ap.add_argument("--sin-drive", action="store_true", help="no copiar a Google Drive")
    ap.add_argument("--todo", action="store_true", help="convertir y copiar tambien lo ya descargado antes")
    a = ap.parse_args()

    ip, lista = buscar_esp32(a.ip)
    if not ip:
        sys.exit("No encuentro el ESP32. Comprueba que el ordenador esta en la WiFi del movil y "
                 "que el datalogger esta encendido (o pasale la IP que sale en el monitor serie).")
    print(f"ESP32 en {ip}: {len(lista)} ficheros en la microSD")
    bajados = descargar(ip, lista)
    print(f"{len(bajados)} ficheros nuevos")

    if a.todo:
        bajados = glob.glob(os.path.join(REGISTROS, "*", "*.csv"))
    # con fecha: AAAAMMDD_HHMMSS_log/gps/pul.csv -> una sesion; sin fecha (log_NNNN): solo se copian
    bases = {p.rsplit("_", 1)[0] for p in bajados if os.path.basename(p)[:8].isdigit()}
    sueltos = [p for p in bajados if not os.path.basename(p)[:8].isdigit()]
    circuitos = cargar_circuitos()
    drive = carpeta_drive(a)
    if drive and sueltos:
        d = os.path.join(drive, "sin fecha", "csv")
        os.makedirs(d, exist_ok=True)
        for p in sueltos:
            shutil.copy2(p, os.path.join(d, os.path.basename(p)))
        print(f"{len(sueltos)} ficheros sin fecha (sin hora del GPS) -> {d}")
    for base in sorted(bases):
        circuito, vbos = convertir(base, circuitos)
        txt = f"{os.path.basename(base)}: " + (f"{len(vbos)} .vbo" if vbos else "sin GPS, solo CSV") + \
              (f" ({circuito['nombre']})" if circuito else "")
        if drive:
            txt += " -> " + copiar_a_drive(drive, base, circuito, vbos)
        print(txt)
    print("Listo.")


if __name__ == "__main__":
    main()
