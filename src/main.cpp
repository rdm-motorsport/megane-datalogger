#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include "servidor.h"         // descarga de la microSD por WiFi
#include "enlace.h"           // RealDash por WiFi (rama realdash-wifi)
#include "esp_rom_sys.h"     // esp_rom_delay_us (seguro dentro de la ISR)
#include "soc/gpio_reg.h"    // GPIO_IN_REG: lectura directa del pin en la ISR
#include <SPI.h>
#include "registro.h"
#include "almacen.h"
#include "gnss.h"
#include "cronometro.h"
#include "telemetria.h"
#include <ArduinoJson.h>
#include <sys/time.h>
#include <time.h>

// ==========================================================
//  Megane endurance - Presion, temperatura de aceite y rpm
//  ESP32 + ADS1115 + PC817 -> RealDash CAN por Bluetooth
// ==========================================================

EnlaceRealDash realdash;          // sin Bluetooth: RealDash va por WiFi
const uint16_t PUERTO_REALDASH = 35000;
Adafruit_ADS1115 ads;

// ---------- Pines ----------
const int PIN_SDA = 14;
const int PIN_SCL = 13;
const int PIN_RPM = 23;   // colector del PC817 (pull-up externa de 10k a 3V3)

// Tarjeta microSD por SPI. No se usan los pines SPI por defecto porque el
// MOSI por defecto es el GPIO23, que es el de rpm.
// El modulo azul (regulador AMS1117 + 74LVC125) se alimenta a 5 V, no a 3V3.
const int PIN_SD_SCK  = 18;
const int PIN_SD_MISO = 19;
const int PIN_SD_MOSI = 21;
const int PIN_SD_CS   = 22;
const uint32_t SD_FRECUENCIA = 10000000;   // 10 MHz: margen con cables largos

// GPS/IMU externo por UART (pensado para el u-blox ZED-F9R / C102-F9R).
// En la placa actual GPIO16 y GPIO17 estan libres. Solo hacen falta 3 hilos:
// TxD del GPS -> GPIO16, RxD del GPS <- GPIO17 y GND comun.
// OJO: el ESP32 admite 3,3 V como maximo en GPIO16.
const int PIN_GNSS_RX = 16;   // entra lo que envia el GPS
const int PIN_GNSS_TX = 17;   // sale hacia el GPS

// ---------- Reparto de canales del ADS1115 ----------
const int CH_REF5    = 0;  // A0 - referencia del rail de 5 V
const int CH_REF3V3  = 1;  // A1 - referencia del rail de 3,3 V
const int CH_NTC     = 2;  // A2 - sensor de temperatura
const int CH_PRESION = 3;  // A3 - sensor de presion

// ---------- Divisores (valores medidos con multimetro) ----------
const float DIV_PRESION = 0.68792;   // 2180 / (989 + 2180)
const float DIV_REF     = 0.5;       // 2,2k + 2,2k

// ---------- Sensor de presion ----------
const float PSI_FONDO   = 100.0;     // sensor de 100 psi
const float OFFSET_PSI  = 0.9;       // medido en banco: leia -0,9 psi en reposo

// ---------- NTC ----------
const float R_FIJA = 2200.0;
const float OFFSET_TEMP = 4.5;       // calibrado en agua hirviendo (Valdemoro, 98,0 C)
const int   NUM_PUNTOS = 14;
const float tablaR[NUM_PUNTOS] = {62320, 40340, 26650, 17950, 12320, 8610,
                                  6140, 4430, 3320, 2550, 1970, 1510, 1170, 900};
const float tablaT[NUM_PUNTOS] = {20, 30, 40, 50, 60, 70,
                                  80, 90, 100, 110, 120, 130, 140, 150};

// ==========================================================
//  RPM
// ==========================================================
// VERIFICADO EN EL COCHE: con este valor las rpm coinciden con el cuadro.
// Es la senal de tacometro que la ECU manda al cuadro (2 pulsos por vuelta
// de cigueñal -> 1 Hz = 30 rpm). No tocarlo salvo que el cuadro y RealDash
// dejen de coincidir: si RealDash marca alto, sube; si marca bajo, baja.
const float PULSOS_POR_VUELTA = 2.0;

// Regimen maximo creible. De aqui sale el antirrebote: cualquier pulso que
// llegue antes de lo que tardaria el motor a este regimen es ruido.
// OJO: si el antirrebote se come pulsos buenos, las rpm salen BAJAS.
// Para descartarlo, sube temporalmente este valor a 20000 y compara.
const float RPM_MAX = 8000.0;
const uint32_t RPM_ANTIRREBOTE_US =
    (uint32_t)(60000000.0 / (RPM_MAX * PULSOS_POR_VUELTA));
const uint32_t RPM_TIMEOUT_US = 500000;      // 0,5 s sin pulsos -> motor parado

// Por que se descartaron la media por ventanas y el rechazo de atipicos:
//  - Un pulso falso entre dos buenos parte un periodo en dos y la media de
//    la ventana sube ~14 % al ralenti (~+120 rpm). Esos eran los saltos.
//  - El rechazo de atipicos (>40 %) no veia esos saltos, y al cortar gas
//    tiraba una de cada dos ventanas: de ahi la "inercia".
// Ahora: cada periodo entre pulsos se guarda y las rpm salen de la MEDIANA
// de los ultimos N. Un pulso falso aislado produce dos periodos cortos que
// la mediana ignora, sin anadir retardo a los cambios reales.
const int RPM_N_MEDIANA = 5;

// Tiempo que se espera tras el flanco antes de comprobar que la linea esta
// realmente baja. El ESP32 no tiene histeresis y con flancos lentos (PC817 +
// pull-up de 10k) la interrupcion FALLING puede saltar tambien en la SUBIDA.
// Si tras este tiempo la linea esta alta, no era un flanco de bajada real.
const uint32_t RPM_CONFIRMAR_US = 10;

// Buffer circular de marcas de tiempo: la interrupcion solo apunta cuando
// llego cada pulso y todo el calculo se hace en el loop.
const uint32_t RPM_BUF_N = 256;             // potencia de 2. Holgado: una
                                            // escritura lenta en la SD puede
                                            // parar el loop ~200 ms
volatile uint32_t bufPulsos[RPM_BUF_N];
volatile uint32_t bufCabeza = 0;            // total de pulsos escritos (ISR)
uint32_t bufCola = 0;                       // total de pulsos leidos (loop)
volatile uint32_t ultimoFlanco = 0;
volatile uint32_t flancosDescartados = 0;   // diagnostico (trama 3204)

void IRAM_ATTR contarPulso() {
  uint32_t ahora = micros();
  esp_rom_delay_us(RPM_CONFIRMAR_US);
  if (REG_READ(GPIO_IN_REG) & (1UL << PIN_RPM)) {   // linea alta: falso
    flancosDescartados++;
    return;
  }
  if (ahora - ultimoFlanco < RPM_ANTIRREBOTE_US) {
    flancosDescartados++;
    return;
  }
  ultimoFlanco = ahora;
  bufPulsos[bufCabeza % RPM_BUF_N] = ahora;
  bufCabeza++;
}

float rpm = 0;                // sin filtro (mediana)
uint32_t periodoMediana = 0;  // us, diagnostico

// ---------- Registro en microSD (sin tarjeta no se graba nada) ----------
// log_NNNN.csv: medidas del motor, una linea por vuelta del loop (50 Hz,
//               PERIODO_LOOP_MS; hasta el 05/12 eran ~17 Hz).
// pul_NNNN.csv: marca de tiempo (us) de cada pulso de rpm aceptado. Sirve para
//               depurar el calculo de rpm.
// gps_NNNN.csv: una linea por posicion del GPS, con los G y giros de su IMU.
// Todos llevan la columna ms (millis desde el arranque) para cruzarlos.
const bool LOG_PULSOS = true;
SPIClass spiSD(HSPI);
Registro regDatos(12288);    // ~6 KB/s a 50 Hz: cada buffer aguanta ~2 s de tarjeta lenta
Registro regPulsos(6144);    // hasta ~2,5 KB/s a 6500 rpm
Registro regGps(4096);       // ~1,5 KB/s
const unsigned long VOLCADO_MS = 1000;
const unsigned long CONGELAR_VUELTA_MS = 10000;   // RealDash: tiempo que se queda la vuelta recien terminada
bool grabacionDetenida = false;   // al recibir un comando por el puerto serie

// Al recibir la hora del GPS, los ficheros pasan de log_NNNN.csv a
// AAAAMMDD_HHMMSS_log.csv (y _gps, _pul), con la hora peninsular a la que se
// encendio el datalogger. Si no hay GPS, se quedan con el numero de sesion.
const char* ZONA_HORARIA = "CET-1CEST,M3.5.0,M10.5.0/3";   // Madrid, con cambio de hora
bool nombresConFecha = false;

// ---------- Presion minima admisible segun regimen (K4M) ----------
// En el codigo se llama "esperada", pero es el MINIMO: margen = presion - esto,
// y la alarma salta si es negativo. Regla de 10 psi (0,69 bar) por cada
// 1000 rpm con tope de 3,0 bar. Con los datos de la tanda del 28/11 (aceite
// hasta 125 C) no salta nunca; el minimo medido quedo 0,3-0,5 bar por encima.
// (Antes: min(3,9; 0,25 + 0,0009*rpm), que daba margen negativo el 58 % del
// tiempo con el aceite caliente.)
const float P_MESETA   = 3.0;      // bar, tope
const float P_ORDENADA = 0.0;      // bar a 0 rpm
const float P_PENDIENTE = 0.00069; // bar por rpm (10 psi por 1000 rpm)

// ---------- Ritmo del loop ----------
// El loop va a ritmo fijo: cada vuelta lee el ADS, calcula y escribe una linea
// en el log. Para leer mas rapido (freno, mariposa) se baja PERIODO_LOOP_MS;
// a 10 ms (100 Hz) habria que subir el I2C a 400 kHz y el buffer del log.
const uint32_t PERIODO_LOOP_MS = 20;       // 50 Hz
const uint32_t PERIODO_REALDASH_MS = 40;   // todo cada 2 vueltas: 25 Hz (Ray: ~22 Hz). La trama
                                           // de rpm va en todas las vueltas (50/s)

// ---------- Filtrado exponencial ----------
// Por constante de tiempo, para que no cambie al cambiar el ritmo del loop:
// alfa = 1 - exp(-dt / tau). Son las mismas que habia con el loop a ~17 Hz
// (alfas 0,25 / 0,03 y 0,5 con las rpm calculadas ~35 veces por segundo).
const float TAU_PRESION_MS = 200;   // rapido: la presion importa al instante
const float TAU_TEMP_MS    = 1900;  // lento: la temperatura no salta
// rpm: suaviza el ultimo escalon sin dar inercia. La mediana ya quita el
// ruido; si se quiere aguja mas tranquila, mejor amortiguar en RealDash.
const float TAU_RPM_MS     = 40;

static inline float alfa(float dtMs, float tauMs) {
  return dtMs <= 0 ? 0.0f : 1.0f - expf(-dtMs / tauMs);
}

// Ultima lectura de cada canal del ADS1115 (voltios)
float vA0 = 0, vA1 = 0, vA2 = 0, vA3 = 0;
float leerVoltios(int canal) { return ads.computeVolts(ads.readADC_SingleEnded(canal)); }

float presionFilt = 0;
float tempFilt    = 20;
float rpmFilt     = 0;
bool  primeraVuelta = true;
uint16_t contador = 0;

// ==========================================================
//  Conversion resistencia -> temperatura (interpolacion lineal)
// ==========================================================
float rATemperatura(float r) {
  if (r >= tablaR[0]) return tablaT[0];
  if (r <= tablaR[NUM_PUNTOS - 1]) return tablaT[NUM_PUNTOS - 1];

  for (int i = 0; i < NUM_PUNTOS - 1; i++) {
    if (r <= tablaR[i] && r >= tablaR[i + 1]) {
      return tablaT[i] + (tablaT[i + 1] - tablaT[i]) *
                         (r - tablaR[i]) / (tablaR[i + 1] - tablaR[i]);
    }
  }
  return -99;
}

// ==========================================================
//  Protocolo RealDash CAN (trama '44', 16 bytes)
// ==========================================================
void ponerInt16(byte* buf, int idx, int16_t v) {
  buf[idx]     = v & 0xFF;
  buf[idx + 1] = (v >> 8) & 0xFF;
}

// Las tramas de cada vuelta del loop se juntan y se mandan en UNA sola
// escritura (enviarTramas). Muchas escrituras pequenas saturan el SPP
// ("Write Congested") aunque el volumen sea minimo (~1 KB/s).
byte bufTx[16 * 10 + 256];   // tramas de 16 bytes + las de texto
size_t nTx = 0;

void enviarFrame(unsigned long id, const byte* datos) {
  if (nTx + 16 > sizeof(bufTx)) return;
  const byte tag[4] = {0x44, 0x33, 0x22, 0x11};
  memcpy(bufTx + nTx, tag, 4);
  memcpy(bufTx + nTx + 4, &id, 4);
  memcpy(bufTx + nTx + 8, datos, 8);
  nTx += 16;
}

// Trama de texto de RealDash ('55'): etiqueta, id y texto UTF-8 terminado en 0.
void enviarTexto(unsigned long id, const char* txt) {
  size_t l = strlen(txt) + 1;
  if (nTx + 8 + l > sizeof(bufTx)) return;
  const byte tag[4] = {0x55, 0x33, 0x22, 0x11};
  memcpy(bufTx + nTx, tag, 4);
  memcpy(bufTx + nTx + 4, &id, 4);
  memcpy(bufTx + nTx + 8, txt, l);
  nTx += 8 + l;
}

// Diagnostico: se acumula durante un segundo y se publica en diagUltimo.
struct Diag {
  uint16_t loops = 0, trabajoMaxMs = 0, sdMaxMs = 0, btMaxMs = 0, gps = 0;
};
Diag diagAcum, diagUltimo;
uint32_t btFallos = 0;
uint16_t btDesconexiones = 0;
uint16_t msBtUltimo = 0, msSdUltimo = 0, msTrabajoUltimo = 0;   // del loop anterior, para el log

void enviarTramas() {
  if (nTx) {
    uint32_t t0 = millis();
    size_t n = realdash.write(bufTx, nTx);   // no bloquea: si no cabe, se pierde este ciclo
    msBtUltimo = millis() - t0;
    if (n != nTx) btFallos++;
    if (msBtUltimo > diagAcum.btMaxMs) diagAcum.btMaxMs = msBtUltimo;
  }
  nTx = 0;
}

// true si el fichero (nombre sin '/') es uno de los que se estan grabando
bool ficheroGrabandose(const char* nombre) {
  Registro* regs[] = {&regDatos, &regPulsos, &regGps};
  for (Registro* r : regs) {
    if (!r->activo()) continue;
    const char* n = strrchr(r->ruta(), '/');
    if (strcmp(n ? n + 1 : r->ruta(), nombre) == 0) return true;
  }
  return false;
}

// ==========================================================
void setup() {
  // ~900 caracteres por segundo al monitor: con el buffer de serie normal el
  // loop se quedaba ~80 ms esperando a que salieran (a 115200 baudios).
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(500);

  Wire.begin(PIN_SDA, PIN_SCL);

  if (!ads.begin(0x48)) {
    Serial.println("ERROR: ADS1115 no responde en 0x48");
    while (1) delay(100);
  }

  ads.setGain(GAIN_ONE);                    // +-4,096 V  ->  0,125 mV/bit
  // 860 SPS (antes 250): ~2 ms por lectura con el I2C a 100 kHz. El ruido
  // sube algo, pero sigue muy por debajo del de los sensores.
  ads.setDataRate(RATE_ADS1115_860SPS);
  vA0 = leerVoltios(CH_REF5); vA1 = leerVoltios(CH_REF3V3);    // todos los canales
  vA2 = leerVoltios(CH_NTC);  vA3 = leerVoltios(CH_PRESION);   // antes del primer loop

  // El PC817 invierte: senal alta en el cuadro -> GPIO a masa -> flanco de bajada
  pinMode(PIN_RPM, INPUT);                  // la pull-up es la 10k externa
  ultimoFlanco = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_RPM), contarPulso, FALLING);

  // ---------- Almacenamiento: microSD ----------
  spiSD.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  Medio medio = iniciarAlmacen(spiSD, PIN_SD_CS, SD_FRECUENCIA);

  fs::FS* fs = fsActivo();

  // ---------- GPS/IMU: se busca sin bloquear (atenderGnss) ----------
  {
    ConfigGps c;                               // sin /gps.json: configurar (provisional)
    if (fs) {
      File f = fs->open("/gps.json");
      if (f) {
        JsonDocument doc;
        if (deserializeJson(doc, f)) Serial.println("GPS: /gps.json mal escrito, se usan los valores por defecto");
        else {
          c.configurar = doc["configurar"] | c.configurar;
          c.medidaMs = doc["medida_ms"] | c.medidaMs;
          c.navPrioHz = doc["nav_prio_hz"] | c.navPrioHz;
          if (doc["alineacion_auto"].is<bool>()) c.alineacionAuto = doc["alineacion_auto"].as<bool>() ? 1 : 0;
          JsonArray b = doc["brazo_antena_cm"];
          if (b.size() == 3) {
            c.hayBrazo = true;
            for (int i = 0; i < 3; i++) c.brazoCm[i] = b[i] | 0;
          }
        }
        f.close();
      }
    }
    configGnss(c);
    Serial.printf("GPS: configurar %s (cada %u ms, NAV_PRIO %u Hz%s%s). Buscando el modulo...\n",
                  c.configurar ? "SI, en RAM" : "NO", c.medidaMs, c.navPrioHz,
                  c.alineacionAuto >= 0 ? (c.alineacionAuto ? ", alineacion auto" : ", alineacion manual") : "",
                  c.hayBrazo ? ", brazo de antena" : "");
    iniciarGnss(Serial2, PIN_GNSS_RX, PIN_GNSS_TX);
  }
  if (fs) {
    int sesion = siguienteSesion(*fs);
    char ruta[40];
    snprintf(ruta, sizeof(ruta), "/log_%04d.csv", sesion);
    regDatos.abrir(*fs, ruta,
        "ms,presion_bar,temp_c,rpm,rpm_cruda,periodo_us,descartados,"
        "p_esperada_bar,margen_bar,rail5_v,rail3v3_v,a0_v,a1_v,a2_v,a3_v,"
        "psi_crudo,r_ntc_ohm,temp_cruda_c,bt,heap,trabajo_ms,sd_ms,bt_ms,piloto,sd_err");
    if (LOG_PULSOS) {
      snprintf(ruta, sizeof(ruta), "/pul_%04d.csv", sesion);
      regPulsos.abrir(*fs, ruta, "t_us");
    }
    {                                          // aunque el GPS aparezca mas tarde
      snprintf(ruta, sizeof(ruta), "/gps_%04d.csv", sesion);
      regGps.abrir(*fs, ruta, cabeceraGnss());
      registrarGnssEn(&regGps);
    }
    Serial.printf("Registro en microSD: %s\n",
                  regDatos.activo() ? regDatos.ruta() : "ERROR al crear el fichero");
    int nc = cargarCircuitos(*fs);
    Serial.printf("Cronometro: %d circuitos en /circuitos de la microSD\n", nc);
    snprintf(ruta, sizeof(ruta), "log_%04d", sesion);
    telemetriaIdSesion(ruta, false);           // hasta que el GPS de la hora
  } else {
    Serial.println("Sin microSD: se sigue sin registro");
  }

  alRecibirPosicion(cronoNuevaPosicion);

  // Sin Bluetooth: RealDash va por WiFi (TCP). La WiFi la arranca la
  // telemetria con /telemetria.json; sin ese fichero no hay RealDash.
  Serial.printf("Memoria: %lu libre, bloque mayor %lu (antes de la WiFi)\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  realdash.begin(PUERTO_REALDASH);
  if (!fs) Serial.println("ERROR: sin microSD no hay /telemetria.json: sin WiFi no hay RealDash");
  if (fs) {
    iniciarTelemetria(*fs);
    iniciarServidorArchivos(*fs, ficheroGrabandose);
    Serial.printf("Memoria: %lu libre, bloque mayor %lu (tras arrancar la telemetria)\n",
                  (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  }
  Serial.println("ADS1115 OK");
  Serial.print("Entrada de rpm en GPIO"); Serial.print(PIN_RPM);
  Serial.print(" - "); Serial.print(PULSOS_POR_VUELTA);
  Serial.println(" pulsos/vuelta");
  Serial.printf("RealDash por WiFi en el puerto %u (la IP sale al conectar a la WiFi)\n", PUERTO_REALDASH);
  Serial.printf("Arranque por: %s\n", motivoArranque());
}

// ==========================================================
//  Calculo de rpm: mediana de los ultimos periodos entre pulsos.
//  Se llama en cada vuelta del loop.
// ==========================================================
void actualizarRpm() {
  static uint32_t periodos[RPM_N_MEDIANA];
  static int nPeriodos = 0;
  static int idxPeriodo = 0;
  static uint32_t tUltimo = 0;
  static bool hayUltimo = false;

  // 1) Pasar los pulsos nuevos del buffer a la lista de periodos
  uint32_t cabeza = bufCabeza;
  if (cabeza - bufCola > RPM_BUF_N) {      // desbordado (no deberia pasar):
    bufCola = cabeza - RPM_BUF_N;          // quedarse con los mas recientes
    hayUltimo = false;
    nPeriodos = 0;
    idxPeriodo = 0;
  }
  while (bufCola != cabeza) {
    uint32_t t = bufPulsos[bufCola % RPM_BUF_N];
    bufCola++;
    regPulsos.printf("%lu\n", (unsigned long)t);
    if (hayUltimo) {
      uint32_t p = t - tUltimo;
      if (p < RPM_TIMEOUT_US) {
        periodos[idxPeriodo] = p;
        idxPeriodo = (idxPeriodo + 1) % RPM_N_MEDIANA;
        if (nPeriodos < RPM_N_MEDIANA) nPeriodos++;
      } else {
        nPeriodos = 0;                     // venia de parado: empezar de cero
        idxPeriodo = 0;
      }
    }
    tUltimo = t;
    hayUltimo = true;
  }

  // 2) Motor parado: a cero de golpe
  uint32_t desdeUltimo = micros() - tUltimo;
  if (!hayUltimo || desdeUltimo > RPM_TIMEOUT_US) {
    rpm = 0;
    rpmFilt = 0;
    periodoMediana = 0;
    nPeriodos = 0;
    idxPeriodo = 0;
    return;
  }
  if (nPeriodos < 3) return;               // arrancando: aun pocos datos

  // 3) Mediana de los periodos guardados
  uint32_t orden[RPM_N_MEDIANA];
  for (int i = 0; i < nPeriodos; i++) orden[i] = periodos[i];
  for (int i = 1; i < nPeriodos; i++) {    // insercion: son 5 elementos
    uint32_t v = orden[i];
    int j = i - 1;
    while (j >= 0 && orden[j] > v) { orden[j + 1] = orden[j]; j--; }
    orden[j + 1] = v;
  }
  periodoMediana = orden[nPeriodos / 2];

  // Si el siguiente pulso ya llega claramente tarde, el motor va mas lento
  // de lo que dice la mediana: no esperar a que llegue para bajar.
  float periodo = (float)periodoMediana;
  float retraso = desdeUltimo * 0.8f;
  if (retraso > periodo) periodo = retraso;

  rpm = 60000000.0f / (periodo * PULSOS_POR_VUELTA);
  if (rpm > RPM_MAX) rpm = RPM_MAX;

  // 4) Filtro ligero (enganche directo al arrancar)
  static uint32_t tAnt = 0;
  uint32_t ahora = millis();
  if (rpmFilt == 0) rpmFilt = rpm;
  else              rpmFilt += alfa(ahora - tAnt, TAU_RPM_MS) * (rpm - rpmFilt);
  tAnt = ahora;
}

// 0 = sin registro, 1 = grabando en SD, 2 = la ultima escritura de algun
// fichero fallo (se reintenta en la siguiente; tarjeta llena, extraida...)
int16_t estadoSD() {
  if (!regDatos.activo()) return 0;
  if (regDatos.fallo() || regPulsos.fallo() || regGps.fallo()) return 2;
  return 1;
}

// Pone en hora el ESP32 con el GPS (asi la tarjeta guarda fechas reales) y
// renombra los ficheros de la sesion con la fecha y hora del arranque.
void ponerFechaConGps() {
  if (nombresConFecha || !gnss.epochUtc) return;
  nombresConFecha = true;                   // una sola vez por sesion, salga como salga

  uint32_t ahora = gnss.epochUtc + (millis() - gnss.msEpoch) / 1000;
  struct timeval tv = { (time_t)ahora, 0 };
  settimeofday(&tv, nullptr);
  setenv("TZ", ZONA_HORARIA, 1);
  tzset();

  fs::FS* fs = fsActivo();
  if (!fs || grabacionDetenida) return;
  time_t arranque = (time_t)(ahora - millis() / 1000);
  struct tm local;
  localtime_r(&arranque, &local);
  char base[20];
  strftime(base, sizeof(base), "/%Y%m%d_%H%M%S", &local);
  telemetriaIdSesion(base + 1, true);

  char ruta[40];
  Registro* regs[] = {&regDatos, &regPulsos, &regGps};
  const char* sufijos[] = {"_log.csv", "_pul.csv", "_gps.csv"};
  for (int i = 0; i < 3; i++) {
    if (!regs[i]->activo()) continue;
    snprintf(ruta, sizeof(ruta), "%s%s", base, sufijos[i]);
    if (regs[i]->renombrar(*fs, ruta)) Serial.printf("Renombrado a %s\n", ruta);
    else Serial.printf("No se pudo renombrar a %s\n", ruta);
  }
}

// Cierra todos los ficheros (antes de descargarlos por el puerto serie).
void detenerGrabacion() {
  grabacionDetenida = true;
  registrarGnssEn(nullptr);
  regDatos.cerrar();
  regPulsos.cerrar();
  regGps.cerrar();
}

// ==========================================================
void loop() {
  uint32_t tLoop = millis();
  realdash.atender();
  actualizarRpm();

  // ---------- Lectura del ADS1115 ----------
  // La presion, en cada vuelta. Las referencias de los railes y la NTC, una
  // por vuelta y por turnos: cada una a ~17 Hz, como antes (cambian despacio).
  // Dos lecturas por vuelta: ~4-5 ms.
  static const int LENTOS[3] = {CH_REF5, CH_REF3V3, CH_NTC};
  static int turno = 0;
  vA3 = leerVoltios(CH_PRESION);
  int chLento = LENTOS[turno];
  turno = (turno + 1) % 3;
  float vLento = leerVoltios(chLento);
  if (chLento == CH_REF5) vA0 = vLento;
  else if (chLento == CH_REF3V3) vA1 = vLento;
  else vA2 = vLento;

  // ---------- Reconstruccion de los railes ----------
  float v5   = vA0 / DIV_REF;
  float v3v3 = vA1 / DIV_REF;

  // ---------- Presion (ratiometrica sobre el rail de 5V) ----------
  float vSensor = vA3 / DIV_PRESION;
  float psi = 0;
  if (v5 > 1.0) {
    psi = ((vSensor / v5) - 0.1) / 0.8 * PSI_FONDO + OFFSET_PSI;
  }
  float bar = psi / 14.504;

  // ---------- Temperatura (ratiometrica sobre el rail de 3V3) ----------
  float rNTC = -1;
  float temp = -99;
  if (vA2 > 0.005 && v3v3 > 1.0) {
    rNTC = R_FIJA * (v3v3 / vA2 - 1.0);
    temp = rATemperatura(rNTC) + OFFSET_TEMP;
  }

  // ---------- Filtrado ----------
  // La temperatura solo avanza cuando hay lectura nueva de la NTC.
  static uint32_t tPresAnt = 0, tTempAnt = 0;
  uint32_t ahoraF = millis();
  float dtPres = ahoraF - tPresAnt;
  if (primeraVuelta) {
    presionFilt = bar;
    if (temp > -90) tempFilt = temp;
    primeraVuelta = false;
    tTempAnt = ahoraF;
    dtPres = 0;
  } else {
    presionFilt += alfa(dtPres, TAU_PRESION_MS) * (bar - presionFilt);
    if (chLento == CH_NTC && temp > -90) {
      tempFilt += alfa(ahoraF - tTempAnt, TAU_TEMP_MS) * (temp - tempFilt);
      tTempAnt = ahoraF;
    }
  }
  tPresAnt = ahoraF;

  // ---------- Margen de presion respecto a lo esperado ----------
  // Negativo = por debajo de lo que deberia dar a ese regimen.
  // Las rpm de la curva van con el mismo filtro que la presion: si no, al
  // subir de vueltas la minima sube antes que la presion filtrada y el margen
  // da picos negativos de un segundo (15 de los 25 negativos del 28/11).
  static float rpmMargen = 0;
  rpmMargen += alfa(dtPres, TAU_PRESION_MS) * (rpmFilt - rpmMargen);
  // Tampoco cuenta los primeros 5 s con el motor en marcha (al arrancar la
  // presion aun esta subiendo).
  static unsigned long motorDesde = 0;
  if (rpmFilt <= 400) motorDesde = 0;
  else if (!motorDesde) motorDesde = millis();
  float pEsperada = fminf(P_MESETA, P_ORDENADA + rpmMargen * P_PENDIENTE);
  float margen = presionFilt - pEsperada;
  bool margenValido = motorDesde && millis() - motorDesde > 5000;   // sin motor girando no significa nada
  if (!margenValido) margen = 0;

  // ---------- Registro ----------
  static char pilotoLog[20] = "";
  static unsigned long ultimoPiloto = 0;
  if (millis() - ultimoPiloto > 1000) { ultimoPiloto = millis(); pilotoActual(pilotoLog, sizeof(pilotoLog)); }
  regDatos.printf("%lu,%.3f,%.2f,%.0f,%.0f,%lu,%lu,%.3f,%.3f,%.4f,%.4f,"
                  "%.5f,%.5f,%.5f,%.5f,%.2f,%.0f,%.2f,%d,%lu,%u,%u,%u,%s,%lu\n",
                  millis(), presionFilt, tempFilt, rpmFilt, rpm,
                  (unsigned long)periodoMediana, (unsigned long)flancosDescartados,
                  pEsperada, margen, v5, v3v3, vA0, vA1, vA2, vA3,
                  psi, rNTC, temp, realdash.hasClient() ? 1 : 0,
                  (unsigned long)ESP.getFreeHeap(),
                  msTrabajoUltimo, msSdUltimo, msBtUltimo,     // tiempos del loop anterior
                  pilotoLog, (unsigned long)Registro::erroresEscritura());
  msSdUltimo = 0;

  ponerFechaConGps();

  // ---------- Telemetria (la envia otra tarea, una vez por segundo) ----------
  {
    FotoTelemetria f;
    f.ms = millis();
    f.fix = gnss.fix; f.sats = gnss.sats; f.lat = gnss.lat; f.lon = gnss.lon;
    f.velKmh = gnss.velKmh; f.rumbo = gnss.rumbo;
    f.rpm = rpmFilt; f.presion = presionFilt; f.temp = tempFilt; f.margen = margen;
    f.margenValido = margenValido;
    f.cronoEstado = crono.estado; f.vueltaCursoMs = cronoVueltaEnCursoMs();
    f.ultimaMs = crono.ultimaMs; f.mejorMs = crono.mejorMs; f.vuelta = crono.vuelta;
    f.deltaMs = crono.deltaMs; f.deltaValida = crono.deltaValida;
    f.estadoSD = estadoSD();
    f.loopsS = diagUltimo.loops; f.trabajoMaxMs = diagUltimo.trabajoMaxMs;
    f.sdMaxMs = diagUltimo.sdMaxMs; f.btMaxMs = diagUltimo.btMaxMs; f.gpsS = diagUltimo.gps;
    f.btFallos = btFallos; f.btDesconexiones = btDesconexiones;
    f.gpsErrores = gnss.nErrores; f.bt = realdash.hasClient();
    f.epochUtc = gnss.epochUtc ? gnss.epochUtc + (millis() - gnss.msEpoch) / 1000 : 0;
    f.sdPerdidas = Registro::lineasPerdidas();
    f.sdErrores = Registro::erroresEscritura(); f.sdErrno = Registro::ultimoError();
    actualizarTelemetria(f);
  }

  static unsigned long ultimoVolcado = 0;
  if (millis() - ultimoVolcado > VOLCADO_MS) {
    ultimoVolcado = millis();
    regDatos.volcar();
    regPulsos.volcar();
    regGps.volcar();                         // no espera: escribe la tarea "sd" (nucleo 0)
    msSdUltimo = Registro::msUltimaEscritura();
  }

  // ---------- Envio a RealDash ----------
  static bool btAntes = false;
  bool btAhora = realdash.hasClient();
  if (btAntes && !btAhora) btDesconexiones++;
  btAntes = btAhora;
  static unsigned long ultimoRD = 0;
  // (con 5 ms de holgura: si no, con vueltas de 20 ms saldria cada 60 ms)
  if (btAhora && millis() - ultimoRD >= PERIODO_REALDASH_MS - 5) {
    ultimoRD = millis();
    byte datos[8];

    // 3200 - valores calculados y filtrados
    ponerInt16(datos, 0, (int16_t)(presionFilt * 100));
    ponerInt16(datos, 2, (int16_t)(tempFilt * 10));
    ponerInt16(datos, 4, (int16_t)(v5 * 1000));
    ponerInt16(datos, 6, (int16_t)(contador++));
    enviarFrame(3200, datos);

    // Diagnostico a 1 Hz: no hace falta mas rapido.
    // (3201 y 3202, tensiones crudas y diagnostico de la NTC, se quitaron el
    // 26/11/2026: esos valores van en el log de la microSD.)
    static unsigned long ultimoDiag = 0;
    if (millis() - ultimoDiag > 1000) {
      ultimoDiag = millis();

      // 3204 - diagnostico de rpm
      uint32_t desc = flancosDescartados;
      ponerInt16(datos, 0, (int16_t)(desc & 0x7FFF));            // flancos descartados (acumulado)
      ponerInt16(datos, 2, (int16_t)rpm);                        // rpm sin filtro (mediana)
      ponerInt16(datos, 4, (int16_t)min(periodoMediana / 10, (uint32_t)32767)); // periodo, x10 us
      ponerInt16(datos, 6, estadoSD());                          // 0 sin SD, 1 grabando, 2 error
      enviarFrame(3204, datos);
    }

    // 3205 - GPS/IMU a 5 Hz (velocidad y G en ejes del coche)
    static unsigned long ultimoGps = 0;
    if (gnss.conectado && millis() - ultimoGps > 200) {
      ultimoGps = millis();
      bool fresco = millis() - gnss.msPvt < 1000;
      ponerInt16(datos, 0, (int16_t)(fresco ? gnss.velKmh * 10 : 0));
      ponerInt16(datos, 2, (int16_t)(gnss.insValido ? gnss.gLat * 100 : 0));
      ponerInt16(datos, 4, (int16_t)(gnss.insValido ? gnss.gLong * 100 : 0));
      ponerInt16(datos, 6, (int16_t)(gnss.insValido ? gnss.giroZ * 10 : 0));
      enviarFrame(3205, datos);
    }

    // 3206 - estado del GPS a 1 Hz (diagnostico)
    static unsigned long ultimoGpsDiag = 0;
    if (gnss.conectado && millis() - ultimoGpsDiag > 1000) {
      ultimoGpsDiag = millis();
      bool fresco = millis() - gnss.msPvt < 1000;
      ponerInt16(datos, 0, fresco ? gnss.fix : -1);           // -1 = no llegan datos
      ponerInt16(datos, 2, gnss.sats);
      ponerInt16(datos, 4, gnss.fusion == 255 ? -1 : gnss.fusion);
      ponerInt16(datos, 6, (int16_t)min(gnss.precisionM * 10, 32000.0f));
      enviarFrame(3206, datos);
    }

    // 3207 - cronometro a 10 Hz: vuelta en curso y diferencia con la mejor.
    // Al pasar por meta, durante CONGELAR_VUELTA_MS se manda la vuelta recien
    // terminada y su diferencia final con la mejor que habia antes, para que
    // de tiempo a leerlas. Luego vuelve a la vuelta en marcha.
    static unsigned long ultimoCrono = 0;
    if (millis() - ultimoCrono >= 100) {
      ultimoCrono = millis();
      bool congelada = crono.estado == 2 && crono.ultimaMs > 0 &&
                       millis() - crono.msFinVuelta < CONGELAR_VUELTA_MS;
      uint32_t curso = (congelada ? crono.ultimaMs : cronoVueltaEnCursoMs()) / 10;
      bool dv = congelada ? crono.difFinalValida : crono.deltaValida;
      int32_t d = constrain((congelada ? crono.difFinalMs : crono.deltaMs) / 10, (int32_t)-32000, (int32_t)32000);
      ponerInt16(datos, 0, (int16_t)(uint16_t)min(curso, (uint32_t)65535));   // centesimas (sin signo)
      ponerInt16(datos, 2, (int16_t)(dv ? d : 0));                              // centesimas
      ponerInt16(datos, 4, dv ? 1 : 0);
      ponerInt16(datos, 6, crono.estado);       // 0 sin circuito, 1 esperando meta, 2 cronometrando
      enviarFrame(3207, datos);
      // 3211 - la misma vuelta como texto "1:23.56": con units="time" RealDash
      // se queda sin los decimales (en meta salia .000).
      char txt[16];
      if (crono.estado == 2) formatoVuelta(curso * 10, txt, sizeof(txt));
      else strcpy(txt, "-:--.--");
      enviarTexto(3211, txt);
    }

    // 3208 - cronometro a 1 Hz: ultima y mejor vuelta, numero de vuelta
    static unsigned long ultimoCrono2 = 0;
    if (millis() - ultimoCrono2 > 1000) {
      ultimoCrono2 = millis();
      ponerInt16(datos, 0, (int16_t)(uint16_t)min(crono.ultimaMs / 10, (uint32_t)65535));
      ponerInt16(datos, 2, (int16_t)(uint16_t)min(crono.mejorMs / 10, (uint32_t)65535));
      ponerInt16(datos, 4, crono.vuelta);
      ponerInt16(datos, 6, estadoTelemetria());   // 0 apagada, 1 sin WiFi, 2 falla envio, 3 OK
      enviarFrame(3208, datos);
      // 3212 / 3213 - ultima y mejor como texto "1:23.56"
      char txt[16];
      if (crono.ultimaMs) formatoVuelta(crono.ultimaMs, txt, sizeof(txt)); else strcpy(txt, "-:--.--");
      enviarTexto(3212, txt);
      if (crono.mejorMs) formatoVuelta(crono.mejorMs, txt, sizeof(txt)); else strcpy(txt, "-:--.--");
      enviarTexto(3213, txt);
    }

    // 3209 - mensaje del box (texto) y 3210 - su codigo numerico
    // (0 nada, 1 BOX, 2 AZUL, 3 AMARILLA, 4 VAMOS!, 5 texto libre).
    // Al cambiar y, ademas, una vez por segundo. Sin mensaje: un espacio y 0.
    {
      static char txtAnt[96] = "";
      static uint8_t codAnt = 255;
      static unsigned long ultimoTxt = 0;
      char txt[96];
      uint8_t cod = 0;
      if (!mensajeBox(txt, sizeof(txt), &cod) || !txt[0]) strcpy(txt, " ");
      if (strcmp(txt, txtAnt) != 0 || cod != codAnt || millis() - ultimoTxt > 1000) {
        ultimoTxt = millis();
        strlcpy(txtAnt, txt, sizeof(txtAnt));
        codAnt = cod;
        enviarTexto(3209, txt);
        ponerInt16(datos, 0, cod);
        ponerInt16(datos, 2, 0);
        ponerInt16(datos, 4, 0);
        ponerInt16(datos, 6, 0);
        enviarFrame(3210, datos);
      }
    }

    // 3203 - rpm y margen de presion
    ponerInt16(datos, 0, (int16_t)rpmFilt);
    ponerInt16(datos, 2, (int16_t)(margen * 100));
    ponerInt16(datos, 4, (int16_t)(pEsperada * 100));
    ponerInt16(datos, 6, (int16_t)(margenValido ? 1 : 0));
    enviarFrame(3203, datos);
    enviarTramas();
  } else if (btAhora) {
    // Entre dos envios completos, solo la trama de rpm con el valor recien
    // calculado: la barra va menos a saltos al subir o cortar de golpe.
    byte datos[8];
    ponerInt16(datos, 0, (int16_t)rpmFilt);
    ponerInt16(datos, 2, (int16_t)(margen * 100));
    ponerInt16(datos, 4, (int16_t)(pEsperada * 100));
    ponerInt16(datos, 6, (int16_t)(margenValido ? 1 : 0));
    enviarFrame(3203, datos);
    enviarTramas();
  }

  // ---------- Monitor serie (1 vez por segundo) ----------
  static unsigned long ultimoPrint = 0;
  if (millis() - ultimoPrint > 1000) {
    ultimoPrint = millis();

    Serial.print(realdash.hasClient() ? "[RealDash OK]  " : "[sin RealDash]  ");
    Serial.print("A0 ref5 "); Serial.print(vA0, 4);
    Serial.print(" | A1 ref3v3 "); Serial.print(vA1, 4);
    Serial.print(" | A2 ntc "); Serial.print(vA2, 4);
    Serial.print(" | A3 presion "); Serial.println(vA3, 4);

    Serial.print("         Rail 5V: "); Serial.print(v5, 3);
    Serial.print(" V   Rail 3V3: "); Serial.print(v3v3, 3); Serial.println(" V");

    Serial.print("         Presion: "); Serial.print(presionFilt, 2);
    Serial.print(" bar ("); Serial.print(psi, 1); Serial.println(" psi)");

    Serial.print("         R_NTC: "); Serial.print(rNTC, 0);
    Serial.print(" ohm   Temp: "); Serial.print(tempFilt, 1);
    Serial.print(" C  (sin filtro "); Serial.print(temp, 1); Serial.println(" C)");

    Serial.print("         RPM: "); Serial.print(rpmFilt, 0);
    Serial.print(" (cruda "); Serial.print(rpm, 0);
    Serial.print(", periodo "); Serial.print(periodoMediana);
    Serial.print(" us, descartados "); Serial.print(flancosDescartados);
    Serial.print(")");
    Serial.print("   Esperada: "); Serial.print(pEsperada, 2);
    Serial.print(" bar   Margen: ");
    if (margenValido) { Serial.print(margen, 2); Serial.println(" bar"); }
    else              { Serial.println("(motor parado)"); }

    Serial.print("         Registro: ");
    switch (estadoSD()) {
      case 1:  Serial.print("SD "); Serial.println(regDatos.ruta()); break;
      case 2:  Serial.println("ERROR de escritura (llena?), registro parado"); break;
      default: Serial.println(grabacionDetenida ? "detenido (modo descarga)" : "sin microSD"); break;
    }

    if (gnss.conectado) {
      Serial.printf("         GPS: fix %u, %u sat, %.1f km/h, precision %.1f m, "
                    "fusion %d, PVT %lu, INS %lu\n",
                    gnss.fix, gnss.sats, gnss.velKmh, gnss.precisionM,
                    gnss.fusion == 255 ? -1 : gnss.fusion,
                    (unsigned long)gnss.nPvt, (unsigned long)gnss.nIns);
      Serial.printf("         IMU: g long %.2f  g lat %.2f  guinada %.1f deg/s  %s\n",
                    gnss.gLong, gnss.gLat, gnss.giroZ,
                    gnss.insValido ? "" : "(sin calibrar)");
      const char* aviso = avisoGnss();
      if (aviso[0]) Serial.printf("         AVISO GPS: %s\n", aviso);
      if (gnss.nErrores) Serial.printf("         GPS: %lu tramas con checksum mal\n",
                                       (unsigned long)gnss.nErrores);
    } else {
      Serial.printf("         GPS: buscando el modulo (encontrado %lu veces, perdido %lu)\n",
                    (unsigned long)gnss.nDetecciones, (unsigned long)gnss.nPerdidas);
    }
    Serial.printf("         Diag: loop %u/s, mas lento %u ms, SD max %u ms, BT max %u ms, "
                  "BT rechazos %lu, BT desconexiones %u, GPS %u/s, SD lineas perdidas %lu, "
                  "SD fallos de escritura %lu (errno %d)\n",
                  diagUltimo.loops, diagUltimo.trabajoMaxMs, diagUltimo.sdMaxMs,
                  diagUltimo.btMaxMs, (unsigned long)btFallos, btDesconexiones, diagUltimo.gps, (unsigned long)Registro::lineasPerdidas(),
                  (unsigned long)Registro::erroresEscritura(), Registro::ultimoError());
    realdash.imprimir();
    imprimirTelemetria();
    if (crono.estado == 0) {
      Serial.println("         Cronometro: sin circuito (falta /circuitos en la SD o no hay meta cerca)");
    } else {
      char t1[16], t2[16], t3[16];
      formatoVuelta(cronoVueltaEnCursoMs(), t1, sizeof(t1));
      formatoVuelta(crono.ultimaMs, t2, sizeof(t2));
      formatoVuelta(crono.mejorMs, t3, sizeof(t3));
      Serial.printf("         Cronometro: %s, %s, vuelta %u %s, ultima %s, mejor %s, dif %+.2f%s\n",
                    crono.circuito, crono.estado == 1 ? "esperando meta" : "en marcha",
                    crono.vuelta, t1, t2, t3, crono.deltaMs / 1000.0f, crono.deltaValida ? "" : " (no valida)");
    }

    Serial.println("-----------------------------------------------");
  }

  // ---------- Diagnostico: cerrar la ventana de 1 s ----------
  msTrabajoUltimo = millis() - tLoop;
  diagAcum.loops++;
  if (msTrabajoUltimo > diagAcum.trabajoMaxMs) diagAcum.trabajoMaxMs = msTrabajoUltimo;
  static uint32_t inicioVentana = 0, pvtAntes = 0;
  if (millis() - inicioVentana >= 1000) {
    inicioVentana = millis();
    diagAcum.gps = gnss.nPvt - pvtAntes;
    diagAcum.sdMaxMs = Registro::leerMsEscrituraMax();   // escritura a la tarjeta mas lenta (tarea aparte)
    pvtAntes = gnss.nPvt;
    diagUltimo = diagAcum;
    diagAcum = Diag();
  }

  // Hasta completar el periodo, atendiendo el GPS y los comandos. Si la vuelta
  // se ha pasado del periodo, se atienden una vez y se sigue.
  do {
    atenderGnss();
    atenderComandosSerie(detenerGrabacion);
    if (millis() - tLoop >= PERIODO_LOOP_MS) break;
    delay(1);
  } while (millis() - tLoop < PERIODO_LOOP_MS);
}