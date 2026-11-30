# megane-datalogger

Un **ESP32** mide la **presión y la temperatura del aceite** (sensores en un sándwich del filtro) y las **rpm** (señal del cuentavueltas). Con eso calcula si la presión es la que corresponde a ese régimen. Los datos se muestran en **RealDash** (móvil o PC, por Bluetooth) y se graban en una **microSD** para analizarlos después de la carrera.

## Conexiones

```mermaid
flowchart LR
  subgraph COCHE[Coche]
    BAT["12 V del coche"]
    TACO["Señal del cuentavueltas<br/>(ECU → cuadro)"]
    PRES["Sensor de presión<br/>0–100 psi · 0,5–4,5 V"]
    NTC["Sensor de temperatura<br/>NTC · 2 hilos aislados"]
  end

  subgraph PLACA[Placa]
    FUS["Fusible 5 A<br/>(caja de fusibles)"]
    TVS["TVS 1.5KE39A<br/>entre IN+ e IN− (banda al +)"]
    BUCK["Buck 8–50 V → 5 V 3 A"]
    R5(["Rail 5 V"])
    R33(["Rail 3V3 del ESP32"])
    OPTO["PC817<br/>optoacoplador"]
    ADS["ADS1115<br/>ADC 16 bits · I2C 0x48"]
    ESP["ESP32 DevKit V1<br/>WROOM-32D"]
    SD["Módulo microSD"]
  end

  APP["RealDash<br/>(móvil / PC)"]

  BAT -- "+" --> FUS --> BUCK
  TVS -. "recorta picos > 39 V<br/>(load dump)" .- BUCK
  BUCK --> R5
  R5 -- alimenta --> ESP

  TACO -- "señal: 2,2k → pin 1<br/>negativo del cuadro → pin 2<br/>1N5408 en antiparalelo (banda al pin 1)" --> OPTO
  OPTO -- "pin 4 → GPIO23 · pull-up 10k a 3V3<br/>pin 3 → masa de la placa" --> ESP

  R5 -- "rojo: 5 V · negro: masa" --> PRES
  PRES -- "verde: señal → 989 Ω → A3<br/>de A3 a masa: 2,2k ∥ 1 µF" --> ADS
  R33 -- alimenta --> NTC
  NTC -- "→ A2 · de A2 a masa:<br/>2,2k ∥ 1 µF" --> ADS
  R5 -- "divisor 2,2k / 2,2k → A0<br/>100 nF a masa" --> ADS
  R33 -- "divisor 2,2k / 2,2k → A1<br/>100 nF a masa" --> ADS
  R33 -- alimenta --> ADS

  ADS -- "I2C: SDA GPIO14 · SCL GPIO13" --> ESP
  R5 -- alimenta --> SD
  ESP -- "SPI: SCK 18 · MISO 19 · MOSI 21 · CS 22" --> SD
  ESP -. "Bluetooth SPP · RealDash CAN" .-> APP
```

### Montaje en placa perforada (70 × 90)

![Distribución de la placa perforada](docs/placa-perforada.png)

| ESP32 | Conectado a |
|---|---|
| GPIO14 / GPIO13 | ADS1115 SDA / SCL |
| GPIO23 | Colector del PC817 (pull-up de 10k a 3V3) |
| GPIO18 / 19 / 21 / 22 | microSD SCK / MISO / MOSI / CS |

Del ESP32 solo se usan VIN, GND, 3V3, GPIO13, GPIO14 y GPIO23 (más los cuatro de la microSD).

| ADS1115 | Señal |
|---|---|
| A0 | Rail de 5 V ÷ 2, con 100 nF a masa (referencia real del rail para la presión) |
| A1 | Rail de 3V3 ÷ 2, con 100 nF a masa (referencia real del rail para la NTC) |
| A2 | Punto medio entre la NTC (desde 3V3) y 2,2k a masa, con 1 µF en paralelo como filtro |
| A3 | Sensor de presión: 989 Ω en serie, y 2,2k y 1 µF a masa (divisor medido: 0,688) |

El ADS1115 tiene ADDR a masa (dirección 0x48) y ALRT sin conectar. Se alimenta a **3V3** desde el ESP32, así que ninguna entrada puede pasar de ~3,3 V. Con los divisores, el máximo es 3,1 V en A3 (sensor a 4,5 V) y 2,5 V en A0.

> **Alimentación:** el positivo sale de un 12 V bajo llave de la caja de fusibles y el negativo de una masa de carrocería. El positivo pasa por un fusible de 5 A en la caja de fusibles y entra en un buck de 5 V / 3 A. Entre IN+ e IN− hay un TVS 1.5KE39A que recorta los picos del alternador (load dump). Del rail de 5 V se alimentan el ESP32, el sensor de presión y la microSD; los 5 V entran al ESP32 por **VIN**; el 3V3 lo da el regulador del ESP32 y alimenta el ADS1115, la NTC y la pull-up del PC817. Entre el 5 V y masa, en la conexión del sensor de presión, hay 200 µF + 100 nF de desacoplo.
>
> **Masas:** los sensores van a la masa de la placa (GND del ESP32), no a la del motor. La señal de rpm entra aislada por el PC817: su lado del LED usa la masa del coche (el negativo que viene del cuadro) y su lado del transistor, la de la placa.
>
### Módulo microSD

| Módulo SD | Va a | Placa perforada |
|---|---|---|
| VCC | Rail de 5 V (el mismo que VIN) | **5 V, no 3V3** |
| GND | GND | |
| SCK | GPIO18 | fila L, D18 |
| MISO | GPIO19 | fila L, D19 |
| MOSI | GPIO21 | fila L, D21 |
| CS | GPIO22 | fila L, D22 |
| — | Electrolítico de 47–100 µF entre VCC y GND, pegado al módulo | banda al negativo |

- El orden de los pines cambia según el fabricante del módulo: **guíate por la serigrafía**, no por la posición.
- El módulo (regulador AMS1117 + 74LVC125) está pensado para 5 V. A 3V3 la tarjeta queda baja de tensión y da errores intermitentes.
- Cables cortos, idealmente de menos de 15–20 cm, porque el SPI va a 10 MHz.
- No se usa el SPI por defecto porque su MOSI es el GPIO23, que es el de las rpm.
- Tarjeta de 8–32 GB en **FAT32**, mejor de tipo *High Endurance*. Sujétala con cinta kapton por las vibraciones.

## Cómo funciona

Todo está en `src/main.cpp`. El `loop()` da una vuelta cada ~50 ms (~20 Hz):

1. **rpm** (`actualizarRpm`)
   - La señal del cuentavueltas da **2 pulsos por vuelta** y entra por el PC817, que la invierte, así que la interrupción salta en el flanco de bajada.
   - La interrupción solo apunta la hora de cada pulso en un buffer circular. Antes comprueba que la línea esté realmente baja: el ESP32 no tiene histéresis y con flancos lentos da disparos falsos.
   - En el loop, la rpm es la **mediana de los últimos 5 periodos** entre pulsos. Así, un pulso falso aislado no produce saltos. Después pasa por un filtro exponencial ligero.
   - Si pasa 0,5 s sin pulsos, la rpm se pone a cero (motor parado).
2. **Presión**
   - El ADS1115 lee el sensor (A3) y el rail de 5 V (A0).
   - El cálculo es **ratiométrico**: la tensión del sensor se divide por la del rail real, así que las variaciones de los 5 V no afectan a la medida.
3. **Temperatura**
   - La NTC forma un divisor con 2,2k sobre 3V3. Con la tensión de A2 y el rail real (A1) se calcula su resistencia.
   - La temperatura sale de **interpolar en una tabla** de resistencia y temperatura (de 20 a 150 °C).
4. **Presión esperada y margen**
   - Modelo simple del K4M: `min(3,9 bar; 0,25 + 0,0009·rpm)`.
   - El **margen** es la presión medida menos la esperada. Si es negativo, hay menos presión de la que debería a ese régimen.
   - Solo es válido con el motor por encima de 400 rpm.
5. **Envío a RealDash**: por Bluetooth SPP (`RDM-Motorsport`) con el protocolo RealDash CAN. Cada trama lleva un ID y 8 bytes (4 valores int16). La definición está en `dashboard/megane.xml`. El dashboard está en `dashboard/dash.v1.0.rd` (barra de rpm arriba, temperatura de aceite a la izquierda, presión a la derecha, y vuelta en curso con diferencia con la mejor en el centro). Se hizo con RealDash para Windows y vale también en Android; hay que importar antes el XML.
6. **Registro** (`src/registro.*`, `src/almacen.*`)
   - Si hay **microSD**, cada arranque crea `log_NNNN.csv`, con una línea por vuelta del loop, y `pul_NNNN.csv`, con la marca de tiempo de cada pulso de rpm, que sirve para depurar.
   - **Sin microSD no se graba nada.** La flash interna se deja entera para el firmware.
   - **Nombres con fecha:** en cuanto el GPS da la hora, los ficheros se renombran a `AAAAMMDD_HHMMSS_log.csv` (y `_gps`, `_pul`), con la hora peninsular a la que se encendió el datalogger, y el ESP32 se pone en hora para que la tarjeta guarde fechas reales. Sin GPS se quedan como `log_NNNN.csv`.
   - Las líneas se acumulan en RAM y se escriben **una vez por segundo**, así que un corte de corriente pierde como mucho un segundo.
   - Sin tarjeta, todo lo demás funciona igual.
7. **GPS e IMU externos** (`src/gnss.*`), opcional
   - Un u-blox por UART en **GPIO16** (entra del GPS) y **GPIO17** (sale hacia el GPS). Con el C102-F9R: pin 3 (TxD) → GPIO16, pin 2 (RxD) → GPIO17 y pin 13 (GND) → GND del conector frontal de 14 pines, a 3,3 V. **No usar su D-SUB**, que es RS-232. Pensado para el **ZED-F9R** (kit C102-F9R), que fusiona GPS e IMU y da los G y la guiñada ya en los ejes del coche.
   - **Búsqueda continua:** prueba velocidades sin bloquear (1,2 s cada una) hasta oír UBX o NMEA, sin límite de tiempo. Si deja de llegar nada durante 3 s, vuelve a buscar. Da igual que el módulo arranque tarde o se reinicie.
   - **Configuración en RAM desde la microSD** (`/gps.json`, ejemplo en `gps.ejemplo.json`). Con `"configurar": true` (y, provisionalmente, si no hay fichero), cada vez que lo encuentra le manda en RAM, sin tocar su flash: UBX sin NMEA por el UART1, NAV-PVT, ESF-INS y ESF-STATUS, `medida_ms` (100 = 10 Hz), `nav_prio_hz` (0 = apagado), modelo automotive y 115200 baudios. Opcionales: `"alineacion_auto": true/false` y `"brazo_antena_cm": [x, y, z]` (ejes del vehículo: x adelante, y derecha, z abajo); si no vienen, se queda lo de la flash. Con `"configurar": false` es solo lectura.
   - Tiene que sacar por su UART1, en UBX: NAV-PVT, ESF-INS y ESF-STATUS. Si falta alguno, el monitor serie muestra un `AVISO GPS`.
   - Graba `gps_NNNN.csv`, con una línea por posición (10 Hz): posición, velocidad, rumbo, G longitudinal y lateral, guiñada y estado de la fusión. Los G solo valen cuando `ins_valido` = 1.
   - Si no hay GPS conectado, todo lo demás funciona igual y lo sigue buscando.

### Tramas RealDash

| ID | Frecuencia | Contenido |
|---|---|---|
| 3200 | ~20 Hz | presión, temperatura, rail 5 V, contador |
| 3203 | ~20 Hz | rpm, margen de presión, presión esperada, margen válido |
| 3204 | 1 Hz | flancos descartados, rpm sin filtrar, periodo, estado del registro: 0 nada, 1 SD, 2 error (diagnóstico) |
| 3205 | 5 Hz | GPS: velocidad, G lateral, G longitudinal, guiñada |
| 3206 | 1 Hz | GPS: fix (−1 = no llegan datos), satélites, fusión de la IMU, precisión (diagnóstico) |
| 3207 | 10 Hz | cronómetro: vuelta en curso, diferencia con la mejor (s), diferencia válida, estado (0 sin circuito, 1 esperando meta, 2 cronometrando) |
| 3208 | 1 Hz | cronómetro: última vuelta, mejor vuelta, número de vuelta; estado de la telemetría (0 apagada, 1 sin WiFi, 2 falla el envío, 3 enviando) |

Las tensiones crudas y el diagnóstico de la NTC (antes 3201 y 3202) ya no se mandan: están en el log de la microSD. Las tramas de diagnóstico van a 1 Hz porque enviarlo todo a 20 Hz satura el Bluetooth. Las tramas de cada ciclo se mandan juntas en una sola escritura.

### Cronómetro en directo (`src/cronometro.*`)

- Copia la carpeta `circuitos/` del repo a la raíz de la microSD (`/circuitos/kotarr.json`, …). Sin ella, no hay cronómetro.
- Con el primer fix elige el circuito con la meta más cercana (menos de 1,5 km). El sentido se fija con la primera pasada por meta, así que vale para el circuito normal y el inverso.
- Calcula la vuelta igual que el visor: cruce de la trayectoria con la meta, con la hora interpolada del GPS. La **diferencia con la mejor** compara, en cada posición, el tiempo con el de la mejor vuelta en el mismo punto de la pista.
- Solo cuenta como mejor una vuelta con las dos pasadas por meta precisas (menos de 400 ms entre posiciones). La mejor se pierde al apagar.
- Probado con la sesión simulada de Kotarr: error ≤ 0,03 s en el tiempo por vuelta.

### Telemetría al box

Opcional: con `/telemetria.json` en la microSD, el ESP32 se conecta por WiFi al móvil y manda el estado una vez por segundo a Firebase; en el box se ve en una página web. Todo en [`telemetria/README.md`](telemetria/README.md).

## Calibración

Están al principio de `main.cpp` y se midieron en banco:

- **Divisores:** medidos con el multímetro (`DIV_PRESION`, `DIV_REF`).
- **Offset de la presión** (`OFFSET_PSI`): la lectura en reposo.
- **Offset de la temperatura** (`OFFSET_TEMP`): calibrado en agua hirviendo.
- **Pulsos por vuelta** (`PULSOS_POR_VUELTA = 2`): verificado contra el cuadro.

## Compilar y flashear

Es un proyecto de **PlatformIO** (`esp32dev`, framework Arduino):

- Ábrelo en VS Code con la extensión PlatformIO y usa *Build* / *Upload*. El puerto está en `platformio.ini` (`COM5`).
- Las librerías externas son `Adafruit ADS1X15` y `SparkFun u-blox GNSS v3`; PlatformIO las descarga solas.
- La tabla de particiones es propia (`particiones.csv`): ~3,9 MB para el firmware. No se reserva flash para registros (van a la microSD).

## Descargar los registros por USB

1. Conecta el portátil al USB del ESP32. No hace falta la llave puesta: el USB alimenta el ESP32.
2. Cierra el monitor serie de PlatformIO si está abierto.
3. Doble clic en `tools/descargar.bat` (usa el puerto `COM5`; para otro: `descargar.bat COM7`).
4. Los ficheros quedan en `registros/AAAAMMDD_HHMMSS/`. Con `--borrar` se borran del datalogger después de bajarlos bien.

Mientras se descarga el datalogger deja de grabar; vuelve a hacerlo al reiniciarlo. Los mismos comandos (`ls`, `get`, `rm`, `rmall`) se pueden escribir a mano en el monitor serie.


## Descarga por WiFi y Google Drive

Sin sacar la microSD: con el ordenador conectado al punto de acceso del móvil (la misma WiFi que el ESP32), `tools\descargar_wifi.bat`:

1. Busca el ESP32 (IP dada, `rdm-datalogger.local`, la IP que publica en Firebase o 172.20.10.2).
2. Baja los ficheros nuevos a `registros\AAAAMMDD\`. El que se está grabando se deja para la próxima vez.
3. Junta `_gps.csv` y `_log.csv` de cada sesión en un **`.vbo`** (formato de Racelogic) para **Circuit Tools** (gratis, Windows y Mac): uno por piloto, con rpm, presión, temperatura y margen del aceite, G, y la meta y los parciales del circuito como puertas de cronometraje.
4. Copia CSV y `.vbo` a `<carpeta de Google Drive>\AAAA-MM-DD Circuito\`. La carpeta se pregunta la primera vez y se guarda en `tools\config_local.json` (no va al repo).

En el ESP32 (`src/servidor.*`, tarea aparte en el núcleo 0): `http://<ip>/` (lista con enlaces, sirve también desde el móvil), `/lista` (JSON) y `/f?n=<fichero>`.

## Visor de vueltas

Tiempos por vuelta y comparativa de vueltas a partir de los `_gps.csv` (y `_log.csv`), sin internet.

1. Si la tarjeta está en el lector del portátil, copia los `.csv` a una carpeta dentro de `registros/`; si no, bájalos por USB con `tools/descargar.bat`.
2. Doble clic en `tools/visor.bat`: abre la última carpeta de `registros/` en el navegador. Para otra: `visor.bat registros\20261128_101500`.
3. Elige la sesión. El circuito se elige solo: el de `circuitos/` cuya meta pasa cerca del recorrido y, si hay varios con la misma meta (Kotarr y Rratok, el inverso), el del mismo sentido de giro.

Qué muestra:
- **Tabla de vueltas:** tiempo, diferencia con la mejor, parciales, vuelta ideal (suma de los mejores parciales), velocidad máxima, rpm máximas, presión de aceite mínima, margen mínimo y temperatura máxima. Marca las vueltas lentas (¿boxes?) y las que tienen huecos de datos.
- **Mapa** de la trazada, coloreado por velocidad o por frenada, sobre la foto aérea de Esri (World Imagery). La foto necesita internet; sin conexión se ve la trazada sin fondo.
- **Gráficas por distancia** de las vueltas elegidas (clic en las filas de la tabla, hasta 6): velocidad, diferencia de tiempo con la referencia (★, por defecto la mejor), G longitudinal y lateral, rpm y presión de aceite. Arrastrar amplía y doble clic vuelve.

Cómo se calcula:
- La meta y cada parcial son una línea definida por dos puntos GPS, uno a cada lado de la pista. Se alarga sola `margen_m` metros por cada lado.
- El instante del cruce se interpola entre las dos posiciones GPS de alrededor, con un error de ~1–2 centésimas a 10 Hz.
- Se cuentan los cruces en el sentido en que más se cruza la línea: el mismo fichero vale para correr en cualquiera de los dos sentidos. Los parciales se numeran en el orden en que se pasan.
- `vuelta_min_s` evita contar dos veces el mismo paso por meta.
- Si la IMU del GPS aún no está calibrada (`ins_valido` = 0), las G se calculan con la velocidad y el rumbo del GPS.

### Circuitos (`circuitos/*.json`)

```json
{
  "nombre": "Kotarr",
  "sentido": "horario",
  "vuelta_min_s": 30,
  "margen_m": 5,
  "meta": { "a": [41.7913052, -3.5835600], "b": [41.7912982, -3.5834420] },
  "parciales": [ { "nombre": "P1", "a": [lat, lon], "b": [lat, lon] } ]
}
```

`sentido` (`horario` o `antihorario`, visto desde arriba) es opcional y solo sirve para elegir el fichero; si no coincide con el de las vueltas, el visor avisa. Los parciales van en el orden en que se pasan.

Circuitos: `kotarr.json` (horario) y `rratok.json` (Kotarr inverso, antihorario, con la misma meta y las mismas líneas de sector, en orden inverso).

Las coordenadas se sacan de Google Maps (clic derecho en cada borde de la pista) o se ponen en el propio visor. Para eso, activa **Editar líneas**, usa **Poner meta** o **Añadir parcial** (dos clics, uno a cada lado de la pista) o arrastra los extremos de las líneas; la rueda del ratón acerca el mapa. Luego pulsa **Guardar circuito** y copia el `.json` descargado a `circuitos/`.
