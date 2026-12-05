# Telemetría al box

El datalogger manda una vez por segundo su estado a **Firebase Realtime Database** (plan gratuito Spark) por la WiFi del móvil de RealDash. En el box se abre una página web (ordenador o móvil) que se actualiza sola.

```
ESP32 --WiFi--> móvil (punto de acceso) --4G--> Firebase <-- página del box (navegador)
```

**Proyecto:** `rdm-telemetria` (cuenta personal de Ray).
- Página: **https://rdm-telemetria.web.app**
- Base de datos: `https://rdm-telemetria-default-rtdb.europe-west1.firebasedatabase.app` (Bélgica)

## Qué se ve en el box (`web/index.html`)

- Vuelta en curso, diferencia con la mejor, última y mejor vuelta, velocidad.
- Presión y temperatura de aceite, rpm. **Alarma** (banner rojo) si el margen de presión es negativo con el motor en marcha, y aviso de la última vez que pasó.
- Mapa con foto aérea: el coche, la vuelta en curso y las anteriores.
- Tabla de vueltas de la sesión.
- Estado del datalogger: GPS, SD, señal WiFi, memoria libre.

## Mensajes al piloto

En la página del box, botones **BOX, AZUL, AMARILLA, VAMOS!** y texto libre (máx. 30 caracteres). Se muestran **10 s** en RealDash y se borran.

- La página escribe `/mensaje` = `{txt, id, ts, pin}`. Las reglas solo dejan escribir si `pin` coincide con `/config/pin`, que no se puede leer desde fuera y **no está en el repo**. La página pide el PIN la primera vez y lo recuerda en ese navegador; si es incorrecto, lo olvida y lo vuelve a pedir.
- El ESP32 lee `/mensaje` en cada envío (cada segundo, misma conexión HTTPS) y lo manda a RealDash en la trama de texto 3209 («MEGANE: Mensaje box»). Si llega con más de 30 s de retraso (según la hora del GPS), no se muestra.
- Confirmación: el ESP32 pone en `/live/msg` `{id, est}` con `est` = `mostrado`, `sin_realdash` o `caducado`, y la página lo enseña.
- Además del texto, va un **código numérico** en la trama 3210 («MEGANE: Mensaje box codigo»): 0 nada, 1 BOX, 2 AZUL, 3 AMARILLA, 4 VAMOS!, 5 texto libre. Sirve para colores o avisos en RealDash. Vuelve a 0 a los 10 s.
- En RealDash: volver a importar `megane.xml` y añadir al dashboard un indicador de **texto** con la entrada «MEGANE: Mensaje box». Sin mensaje recibe un espacio (recuadro vacío).
- Cambiar el PIN: `firebase database:set /config/pin` con un fichero que contenga `"nuevo_pin"` (entre comillas, como texto).

## Datos de las sesiones (`web/datos.html`)

https://rdm-telemetria.web.app/datos.html (`?ses=<id>`): selector de sesiones guardadas, resumen (vueltas, mejor, pilotos, duración, temperatura máxima, presión y margen mínimos), tabla por vuelta (tiempo, piloto, temperatura máxima, presión mínima por encima de 1500 rpm, margen mínimo, rpm y km/h máximos) y gráficas de toda la sesión. En la página del box, al pinchar en un valor (presión, temperatura, rpm, velocidad) se abre el histórico de la sesión en curso.

**Temperatura del aceite:** aviso desde 125 °C (ámbar) y crítico desde 135 °C (rojo y banner en el box). El aviso de presión del box necesita 2 segundos seguidos de margen negativo.

## Piloto en pista

La lista sale de `/pilotos.json` de la microSD (`{"pilotos": ["Samu", "Chamorro", "Ray"]}`, ejemplo en `pilotos.ejemplo.json`); se cambia sin recompilar. El ESP32 la publica en `/live/pils`. En la web del box se elige el piloto (con el PIN) y se guarda en `/piloto`; el ESP32 lo lee cada 3 s y lo apunta en `/live/pil`, en `/sesiones/<id>/pilotos/<seg>` (cada cambio) y en la columna `piloto` del `_log.csv`.

## Salud del datalogger (`web/estado.html`)

Página aparte, para diagnosticar sin llenar la del box: https://rdm-telemetria.web.app/estado.html (`?ses=<id>` para una sesión concreta). Muestra el estado ahora con marcas *bien / vigilar / mal* (umbrales provisionales, en `UMBRALES`), los eventos de la sesión (desconexiones de RealDash, caídas de WiFi, envíos fallidos, picos lentos) y gráficas por segundo.

Demostración sin Firebase, con la sesión simulada de Kotarr: `index.html?demo=1` (`&x=5` para ir 5 veces más rápido). Hay que abrirla desde un servidor (Firebase Hosting o `python -m http.server` en `web/`), no con doble clic.

## Qué se guarda en Firebase

| Ruta | Contenido |
|---|---|
| `/live` | último estado (se sobrescribe cada segundo) |
| `/sesiones/<AAAAMMDD_HHMMSS>/info` | circuito, línea de meta, hora de inicio |
| `/sesiones/<…>/p/<segundo>` | un punto por segundo: lat, lon, km/h, rpm, bar, °C, margen, vuelta en curso (ms), nº de vuelta |
| `/sesiones/<…>/vueltas/<n>` | tiempo de cada vuelta (ms) |
| `/sesiones/<…>/dg/<segundo>` | diagnóstico (ver abajo); el último también va en `/live/dg` |

Campos del diagnóstico (valores del último segundo completo salvo los acumulados):

| Campo | Qué es |
|---|---|
| `heap`, `hmin`, `hblq` | memoria libre ahora, mínimo desde el arranque, bloque contiguo mayor (bytes) |
| `pila` | pila libre de la tarea de envío (bytes; nunca usada) |
| `lps`, `lmax` | vueltas del loop por segundo (50 desde el 05/12; antes ~17); la más lenta sin contar la espera hasta completar los 20 ms (ms) |
| `sd` | volcado a la microSD más lento (ms) |
| `sdperd` | líneas que no cupieron en los buffers de la SD (acum.) |
| `sderr`, `sdcod` | escrituras fallidas en la SD (acum.; se reintentan reabriendo el fichero) y `errno` de la última (−1 no se pudo abrir, −2 escritura corta sin `errno`) |
| `btw`, `btf`, `bt`, `btd` | `SerialBT.write` más lento (ms; si la cola está llena espera hasta 1 s), escrituras rechazadas (acum.), RealDash conectado, desconexiones (acum.) |
| `gps`, `gerr` | posiciones recibidas por segundo, tramas con checksum mal (acum.) |
| `rssi`, `wcaida` | señal WiFi (dBm), caídas de WiFi (acum.) |
| `http`, `cod`, `ok`, `fal` | duración y código del último envío, envíos bien y fallidos (acum.) |
| `arr` | motivo del último arranque: `encendido`, `brownout`, `panico`, `wdt_tarea`… |

`info` lleva además `arranque` (motivo) y `fw` (fecha de compilación del firmware).

Unos 5 MB por cada 3 horas con el diagnóstico. El plan gratuito da 1 GB de almacenamiento y 10 GB/mes de descarga.

La sesión se llama como los ficheros de la SD (hora de arranque, del GPS). Sin hora del GPS, el histórico empieza a los 2 minutos con el nombre `log_NNNN`.

## Puesta en marcha

### 1. Crear el proyecto de Firebase (una vez)

1. https://console.firebase.google.com con la cuenta de Google personal → **Añadir proyecto** (sin Google Analytics).
2. **Compilación → Realtime Database → Crear base de datos**, ubicación **Bélgica (europe-west1)**, en **modo bloqueado**.
3. Copiar la URL de la base de datos (`https://…europe-west1.firebasedatabase.app`).
4. **Configuración del proyecto → Cuentas de servicio → Secretos de la base de datos → Mostrar**: ese es el `secreto` del ESP32. Solo va en la microSD; no se sube al repo ni se pega en ningún sitio.

### 2. Publicar la página y las reglas

Desde WSL, en esta carpeta (`telemetria/`):

```
npm install -g firebase-tools
firebase login
firebase use --add            # elegir el proyecto
firebase deploy               # reglas de la base de datos + página
```

Poner la URL de la base de datos en `DB_DEFECTO` de `web/index.html` antes del `deploy` (o abrir la página con `?db=URL`).

Reglas (`database.rules.json`): todo el mundo puede **leer** `/live` y `/sesiones` (cualquiera con el enlace); **nadie puede escribir** salvo con el secreto (el ESP32).

### 3. Configurar el ESP32

Copiar `telemetria.ejemplo.json` a la raíz de la microSD como **`/telemetria.json`** y rellenarlo:

- `wifi` / `clave_wifi`: el punto de acceso del móvil de RealDash (2,4 GHz; el ESP32 no ve 5 GHz).
- `firebase`: la URL de la base de datos.
- `secreto`: el secreto de la base de datos.

Sin ese fichero la WiFi ni se enciende y el datalogger funciona como siempre.

## Comprobaciones (monitor serie, una vez por segundo)

```
Telemetria: enviando (-61 dBm), 342 envios, 0 fallos, ultimo 180 ms (HTTP 200)
Memoria: libre 61234, minimo 48012, bloque mayor 30708 bytes; pila envio libre 4100; caidas WiFi 0
Diag: loop 22/s, mas lento 27 ms, SD max 14 ms, BT max 0 ms, BT rechazos 0, BT desconexiones 0, GPS 10/s
```

El log de la SD lleva además, en cada línea, `trabajo_ms`, `sd_ms` y `bt_ms` del loop anterior (sin WiFi también queda registro).

- **Memoria**: es lo que más preocupa con Bluetooth + WiFi + HTTPS a la vez. El log de la SD lleva una columna `heap` con la memoria libre en cada línea. Si el mínimo baja de ~20 KB o el bloque mayor de ~16 KB, el HTTPS empezará a fallar.
- **Bluetooth**: comprobar en RealDash que todo sigue fluido.
- En RealDash, **MEGANE: Telemetria** (trama 3208): 0 apagada, 1 sin WiFi, 2 falla el envío, 3 enviando.

Si el Bluetooth o la memoria van justos, el plan B es un segundo ESP32 (ESP32-C3) solo para la telemetría, conectado al principal por un cable serie (GPIO25). La página y Firebase sirven igual.
