#include "gnss.h"
#include <SparkFun_u-blox_GNSS_v3.h>

DatosGnss gnss;

// Frecuencia de la salida rapida ("priority navigation" del F9R). La
// navegacion completa del F9R va a 1-2 Hz; las posiciones a esta frecuencia
// salen de la fusion con la IMU. 10 Hz cabe de sobra en 38400 baudios.
// Para subir a 20-30 Hz hace falta mas velocidad en el puerto (ver BAUDIOS_OBJETIVO).
static const uint8_t PRIO_HZ = 10;

// Si se encuentra el modulo a otra velocidad, se pasa a esta (en RAM).
// El manual del C102-F9R pide 115200 en el UART1 para el modo priority navigation.
// 0 = no cambiar la velocidad del puerto.
static const uint32_t BAUDIOS_OBJETIVO = 115200;

static SFE_UBLOX_GNSS_SERIAL modulo;
static HardwareSerial* puertoGnss = nullptr;
static Registro* regGnss = nullptr;
static bool regCompleto = true;

const char* cabeceraGnss(bool completo) {
  return completo
    ? "ms,itow_ms,fix,sats,lat,lon,vel_kmh,rumbo_deg,precision_m,"
      "g_long,g_lat,g_vert,giro_x_dps,giro_y_dps,giro_z_dps,ins_valido,fusion,utc"
    : "ms,itow_ms,fix,sats,lat,lon,vel_kmh,rumbo_deg,precision_m,"
      "g_long,g_lat,giro_z_dps,ins_valido,fusion,utc";
}

void registrarGnssEn(Registro* r, bool completo) { regGnss = r; regCompleto = completo; }

// Dias desde 1970-01-01 (algoritmo de Howard Hinnant, sin depender de la zona horaria)
static int32_t diasDesde1970(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int32_t)doe - 719468;
}

// ---------------------------------------------------------------- callbacks
static void alRecibirPVT(UBX_NAV_PVT_data_t* d) {
  gnss.nPvt++;
  gnss.msPvt = millis();
  gnss.iTOW = d->iTOW;
  // fixType: 0 sin fix, 1 solo estima (IMU), 2 2D, 3 3D, 4 GNSS + IMU
  gnss.fix = d->fixType;
  gnss.sats = d->numSV;
  gnss.lat = d->lat * 1e-7;
  gnss.lon = d->lon * 1e-7;
  gnss.velKmh = d->gSpeed * 0.0036f;            // mm/s -> km/h
  gnss.rumbo = d->headMot * 1e-5f;
  gnss.precisionM = d->hAcc * 0.001f;
  if (d->valid.bits.validDate && d->valid.bits.validTime) {
    snprintf(gnss.hora, sizeof(gnss.hora), "%04u-%02u-%02u %02u:%02u:%02u.%01u",
             d->year, d->month, d->day, d->hour, d->min, d->sec,
             (unsigned)((d->nano > 0 ? d->nano : 0) / 100000000L));
    // Hora fiable (resuelta del todo): sirve para poner en hora el ESP32
    if (d->valid.bits.fullyResolved && d->year >= 2024) {
      gnss.epochUtc = (uint32_t)diasDesde1970(d->year, d->month, d->day) * 86400UL +
                      d->hour * 3600UL + d->min * 60UL + d->sec;
      gnss.msEpoch = gnss.msPvt;
    }
  } else {
    gnss.hora[0] = 0;
  }

  // Una linea por posicion, con los ultimos datos de la IMU. La hora UTC
  // solo una vez por segundo (con iTOW se reconstruye la de cada linea).
  if (regGnss) {
    static uint8_t ultimoSeg = 255;
    const char* utc = "";
    if (gnss.hora[0] && d->sec != ultimoSeg) { utc = gnss.hora; ultimoSeg = d->sec; }
    if (regCompleto) {
      regGnss->printf("%lu,%lu,%u,%u,%.7f,%.7f,%.2f,%.1f,%.2f,"
                      "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%u,%s\n",
                      (unsigned long)gnss.msPvt, (unsigned long)gnss.iTOW,
                      gnss.fix, gnss.sats, gnss.lat, gnss.lon,
                      gnss.velKmh, gnss.rumbo, gnss.precisionM,
                      gnss.gLong, gnss.gLat, gnss.gVert,
                      gnss.giroX, gnss.giroY, gnss.giroZ,
                      gnss.insValido ? 1 : 0, gnss.fusion, utc);
    } else {
      regGnss->printf("%lu,%lu,%u,%u,%.7f,%.7f,%.1f,%.0f,%.1f,%.2f,%.2f,%.1f,%d,%u,%s\n",
                      (unsigned long)gnss.msPvt, (unsigned long)gnss.iTOW,
                      gnss.fix, gnss.sats, gnss.lat, gnss.lon,
                      gnss.velKmh, gnss.rumbo, gnss.precisionM,
                      gnss.gLong, gnss.gLat, gnss.giroZ,
                      gnss.insValido ? 1 : 0, gnss.fusion, utc);
    }
  }
}

static void alRecibirINS(UBX_ESF_INS_data_t* d) {
  const float G = 9.80665f;
  gnss.nIns++;
  auto& b = d->bitfield0.bits;
  gnss.insValido = b.xAccelValid && b.yAccelValid && b.zAngRateValid;
  gnss.gLong = d->xAccel * 0.01f / G;
  gnss.gLat  = d->yAccel * 0.01f / G;
  gnss.gVert = d->zAccel * 0.01f / G;
  gnss.giroX = d->xAngRate * 0.001f;
  gnss.giroY = d->yAngRate * 0.001f;
  gnss.giroZ = d->zAngRate * 0.001f;
}

static void alRecibirEstado(UBX_ESF_STATUS_data_t* d) {
  gnss.fusion = d->fusionMode;
}

// ---------------------------------------------------------------- arranque
static bool buscar(HardwareSerial& p, int rx, int tx, uint32_t baudios) {
  p.end();
  p.begin(baudios, SERIAL_8N1, rx, tx);
  delay(50);
  while (p.available()) p.read();
  // begin() vale si ve cualquier mensaje UBX o cabecera NMEA valida
  return modulo.begin(p, 700);
}

bool iniciarGnss(HardwareSerial& p, int rx, int tx) {
  puertoGnss = &p;
  p.setRxBufferSize(4096);      // margen para las escrituras lentas en la SD/flash

  const uint32_t candidatos[] = {38400, 115200, 9600, 230400, 460800};
  uint32_t encontrado = 0;
  for (uint32_t b : candidatos) {
    if (buscar(p, rx, tx, b)) { encontrado = b; break; }
  }
  if (!encontrado) {
    p.end();
    return false;
  }

  const uint8_t RAM = VAL_LAYER_RAM;    // nada en BBR ni en flash del modulo

  if (BAUDIOS_OBJETIVO && BAUDIOS_OBJETIVO != encontrado) {
    // C102-F9R: los pines TxD/RxD del conector frontal van al UART1 del ZED-F9R
    // (con NEO_UART_SEL y MCU_UART_SEL al aire). El UART2 va al NEO-D9S: no tocarlo.
    modulo.setSerialRate(BAUDIOS_OBJETIVO, COM_PORT_UART1, RAM);
    delay(100);
    if (buscar(p, rx, tx, BAUDIOS_OBJETIVO)) encontrado = BAUDIOS_OBJETIVO;
    else buscar(p, rx, tx, encontrado);           // vuelta atras
  }
  gnss.baudios = encontrado;

  // Solo UBX por el UART1 (sin NMEA: ahorra ancho de banda).
  modulo.setUART1Output(COM_TYPE_UBX, RAM);

  // Configuracion que recomienda el manual del C102-F9R: sin salida por I2C,
  // que es donde esta conectado el microcontrolador interno de la placa.
  modulo.setVal8(UBLOX_CFG_I2COUTPROT_UBX, 0, RAM);
  modulo.setVal8(UBLOX_CFG_I2COUTPROT_NMEA, 0, RAM);

  // Mensajes que queremos (las funciones *callbackPtr los activan en el UART1).
  modulo.setAutoPVTcallbackPtr(&alRecibirPVT, RAM);
  modulo.setAutoESFINScallbackPtr(&alRecibirINS, RAM);
  modulo.setAutoESFSTATUScallbackPtr(&alRecibirEstado, RAM);

  // Modelo dinamico de coche (es el de fabrica del F9R; se fuerza por si acaso).
  modulo.setVal8(UBLOX_CFG_NAVSPG_DYNMODEL, DYN_MODEL_AUTOMOTIVE, RAM);

  // Salida rapida y alineacion automatica de la IMU con el coche.
  modulo.setVal8(UBLOX_CFG_RATE_NAV_PRIO, PRIO_HZ, RAM);
  modulo.setVal8(UBLOX_CFG_SFIMU_AUTO_MNTALG_ENA, 1, RAM);

  gnss.conectado = true;
  return true;
}

void atenderGnss() {
  if (!gnss.conectado) return;
  modulo.checkUblox();
  modulo.checkCallbacks();
}
