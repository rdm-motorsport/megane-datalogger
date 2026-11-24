#include "gnss.h"
#include <SparkFun_u-blox_GNSS_v3.h>

DatosGnss gnss;

// ==========================================================
//  Configuracion: la del GPS manda.
//  Por defecto el datalogger NO envia nada al modulo: solo busca a que
//  velocidad esta el puerto y decodifica lo que llega. La configuracion
//  buena es la que Adri guarda en la flash del C102-F9R.
//
//  CONFIGURAR_GPS = true activa la red de seguridad de antes: al arrancar
//  aplica en RAM (sin tocar la flash del modulo) lo minimo para que salgan
//  los mensajes que usamos. Solo para salir del paso si el modulo llega
//  sin configurar.
// ==========================================================
static const bool CONFIGURAR_GPS = false;
static const uint8_t PRIO_HZ = 10;                  // solo con CONFIGURAR_GPS
static const uint32_t BAUDIOS_OBJETIVO = 115200;    // solo con CONFIGURAR_GPS

// Lo que necesitamos que mande el modulo por el UART1:
//   UBX-NAV-PVT (0x01 0x07)    posicion, velocidad y hora
//   UBX-ESF-INS (0x10 0x15)    G y giros en ejes del coche
//   UBX-ESF-STATUS (0x10 0x10) estado de la fusion de sensores
// Si falta alguno, se avisa por el monitor serie y en RealDash (3206).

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

// Lectura little-endian del payload
static inline uint16_t u2(const uint8_t* p) { return p[0] | (p[1] << 8); }
static inline uint32_t u4(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline int32_t  i4(const uint8_t* p) { return (int32_t)u4(p); }

// ---------------------------------------------------------------- mensajes
// UBX-NAV-PVT (92 bytes). Offsets segun la descripcion de interfaz de u-blox.
static void decodificarPVT(const uint8_t* p) {
  gnss.nPvt++;
  gnss.msPvt = millis();
  gnss.iTOW = u4(p + 0);
  uint16_t year = u2(p + 4);
  uint8_t month = p[6], day = p[7], hour = p[8], minute = p[9], sec = p[10];
  uint8_t valid = p[11];
  int32_t nano = i4(p + 16);
  // fixType: 0 sin fix, 1 solo estima (IMU), 2 2D, 3 3D, 4 GNSS + IMU
  gnss.fix = p[20];
  gnss.sats = p[23];
  gnss.lon = i4(p + 24) * 1e-7;
  gnss.lat = i4(p + 28) * 1e-7;
  gnss.precisionM = u4(p + 40) * 0.001f;
  gnss.velKmh = i4(p + 60) * 0.0036f;           // gSpeed mm/s -> km/h
  gnss.rumbo = i4(p + 64) * 1e-5f;              // headMot

  bool validDate = valid & 0x01, validTime = valid & 0x02, fullyResolved = valid & 0x04;
  if (validDate && validTime) {
    snprintf(gnss.hora, sizeof(gnss.hora), "%04u-%02u-%02u %02u:%02u:%02u.%01u",
             year, month, day, hour, minute, sec,
             (unsigned)((nano > 0 ? nano : 0) / 100000000L));
    // Hora fiable (resuelta del todo): sirve para poner en hora el ESP32
    if (fullyResolved && year >= 2024) {
      gnss.epochUtc = (uint32_t)diasDesde1970(year, month, day) * 86400UL +
                      hour * 3600UL + minute * 60UL + sec;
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
    if (gnss.hora[0] && sec != ultimoSeg) { utc = gnss.hora; ultimoSeg = sec; }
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

// UBX-ESF-INS (36 bytes): bitfield0, reservado[4], iTOW, giros x/y/z (1e-3 grados/s),
// aceleraciones x/y/z sin gravedad (1e-2 m/s2), en ejes del vehiculo.
static void decodificarINS(const uint8_t* p) {
  const float G = 9.80665f;
  gnss.nIns++;
  uint32_t b = u4(p + 0);
  bool xGiro = b & (1 << 8), yGiro = b & (1 << 9), zGiro = b & (1 << 10);
  bool xAcc = b & (1 << 11), yAcc = b & (1 << 12), zAcc = b & (1 << 13);
  (void)xGiro; (void)yGiro; (void)zAcc;
  gnss.insValido = xAcc && yAcc && zGiro;
  gnss.giroX = i4(p + 12) * 0.001f;
  gnss.giroY = i4(p + 16) * 0.001f;
  gnss.giroZ = i4(p + 20) * 0.001f;
  gnss.gLong = i4(p + 24) * 0.01f / G;
  gnss.gLat  = i4(p + 28) * 0.01f / G;
  gnss.gVert = i4(p + 32) * 0.01f / G;
}

// UBX-ESF-STATUS (16 + 4 por sensor): fusionMode en el byte 12.
static void decodificarEstado(const uint8_t* p, uint16_t len) {
  if (len < 16) return;
  gnss.nEstado++;
  gnss.fusion = p[12];
}

// ---------------------------------------------------------------- lectura de tramas
// UBX: B5 62 | clase | id | longitud (2, LE) | payload | CK_A CK_B
// Tambien se cuentan las lineas NMEA ($...) para detectar el modulo y avisar.
struct Lector {
  enum Estado : uint8_t { SYNC1, SYNC2, CLASE, ID, LEN1, LEN2, PAYLOAD, CKA, CKB } est = SYNC1;
  uint8_t clase = 0, id = 0, cka = 0, ckb = 0;
  uint16_t len = 0, n = 0;
  bool descartar = false;
  static const uint16_t MAX = 512;
  uint8_t buf[MAX];
  // NMEA
  bool enNmea = false;
  uint8_t largoNmea = 0;
};
static Lector lec;

static void sumar(uint8_t c) { lec.cka += c; lec.ckb += lec.cka; }

static void tramaCompleta() {
  gnss.nUbx++;
  if (lec.clase == 0x01 && lec.id == 0x07 && lec.len >= 92) decodificarPVT(lec.buf);
  else if (lec.clase == 0x10 && lec.id == 0x15 && lec.len >= 36) decodificarINS(lec.buf);
  else if (lec.clase == 0x10 && lec.id == 0x10) decodificarEstado(lec.buf, lec.len);
}

static void procesarByte(uint8_t c) {
  // NMEA: solo se cuenta (para saber que el modulo esta ahi aunque no mande UBX)
  if (lec.est == Lector::SYNC1) {
    if (c == '$') { lec.enNmea = true; lec.largoNmea = 0; }
    else if (lec.enNmea) {
      if (c == '\n') { if (lec.largoNmea > 8) gnss.nNmea++; lec.enNmea = false; }
      else if (++lec.largoNmea > 120 || c < 0x20) lec.enNmea = (c == '\r');
    }
  }

  switch (lec.est) {
    case Lector::SYNC1: if (c == 0xB5) lec.est = Lector::SYNC2; break;
    case Lector::SYNC2: lec.est = (c == 0x62) ? Lector::CLASE : Lector::SYNC1; break;
    case Lector::CLASE: lec.cka = lec.ckb = 0; sumar(c); lec.clase = c; lec.est = Lector::ID; break;
    case Lector::ID:    sumar(c); lec.id = c; lec.est = Lector::LEN1; break;
    case Lector::LEN1:  sumar(c); lec.len = c; lec.est = Lector::LEN2; break;
    case Lector::LEN2:
      sumar(c); lec.len |= (uint16_t)c << 8; lec.n = 0;
      lec.descartar = lec.len > Lector::MAX;      // demasiado largo para lo que nos interesa
      lec.est = lec.len ? Lector::PAYLOAD : Lector::CKA;
      break;
    case Lector::PAYLOAD:
      sumar(c);
      if (!lec.descartar) lec.buf[lec.n] = c;
      if (++lec.n >= lec.len) lec.est = Lector::CKA;
      break;
    case Lector::CKA:
      lec.est = (c == lec.cka) ? Lector::CKB : Lector::SYNC1;
      if (c != lec.cka) gnss.nErrores++;
      break;
    case Lector::CKB:
      if (c == lec.ckb) { if (!lec.descartar) tramaCompleta(); }
      else gnss.nErrores++;
      lec.est = Lector::SYNC1;
      break;
  }
}

// ---------------------------------------------------------------- arranque
// Escucha a una velocidad y dice si ha visto algo valido (UBX con checksum
// correcto o una linea NMEA). No envia nada al modulo.
static bool escuchar(HardwareSerial& p, int rx, int tx, uint32_t baudios, uint32_t ms) {
  p.end();
  p.begin(baudios, SERIAL_8N1, rx, tx);
  delay(20);
  while (p.available()) p.read();
  lec = Lector();
  uint32_t ubx0 = gnss.nUbx, nmea0 = gnss.nNmea;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    while (p.available()) procesarByte(p.read());
    if (gnss.nUbx > ubx0 || gnss.nNmea > nmea0 + 1) return true;
    delay(2);
  }
  return false;
}

// Red de seguridad: configuracion minima en RAM (solo con CONFIGURAR_GPS).
static uint32_t configurarEnRam(HardwareSerial& p, int rx, int tx, uint32_t baudios) {
  static SFE_UBLOX_GNSS_SERIAL modulo;
  if (!modulo.begin(p, 1000)) return baudios;
  const uint8_t RAM = VAL_LAYER_RAM;
  modulo.setUART1Output(COM_TYPE_UBX, RAM);
  modulo.setVal8(UBLOX_CFG_I2COUTPROT_UBX, 0, RAM);
  modulo.setVal8(UBLOX_CFG_I2COUTPROT_NMEA, 0, RAM);
  modulo.setVal8(UBLOX_CFG_MSGOUT_UBX_NAV_PVT_UART1, 1, RAM);
  modulo.setVal8(UBLOX_CFG_MSGOUT_UBX_ESF_INS_UART1, 1, RAM);
  modulo.setVal8(UBLOX_CFG_MSGOUT_UBX_ESF_STATUS_UART1, 1, RAM);
  modulo.setVal8(UBLOX_CFG_NAVSPG_DYNMODEL, DYN_MODEL_AUTOMOTIVE, RAM);
  modulo.setVal8(UBLOX_CFG_RATE_NAV_PRIO, PRIO_HZ, RAM);
  modulo.setVal8(UBLOX_CFG_SFIMU_AUTO_MNTALG_ENA, 1, RAM);
  if (BAUDIOS_OBJETIVO && BAUDIOS_OBJETIVO != baudios) {
    modulo.setSerialRate(BAUDIOS_OBJETIVO, COM_PORT_UART1, RAM);
    delay(100);
    if (escuchar(p, rx, tx, BAUDIOS_OBJETIVO, 1500)) return BAUDIOS_OBJETIVO;
    escuchar(p, rx, tx, baudios, 500);                 // vuelta atras
  }
  return baudios;
}

bool iniciarGnss(HardwareSerial& p, int rx, int tx) {
  puertoGnss = &p;
  p.setRxBufferSize(4096);      // margen para las escrituras lentas en la SD/flash

  // La velocidad mas probable primero (115200 es la que recomienda el manual).
  const uint32_t candidatos[] = {115200, 38400, 230400, 460800, 9600};
  uint32_t encontrado = 0;
  for (uint32_t b : candidatos) {
    if (escuchar(p, rx, tx, b, 1200)) { encontrado = b; break; }
  }
  if (!encontrado) {
    p.end();
    return false;
  }
  if (CONFIGURAR_GPS) encontrado = configurarEnRam(p, rx, tx, encontrado);

  gnss.baudios = encontrado;
  gnss.msInicio = millis();
  gnss.conectado = true;
  return true;
}

void atenderGnss() {
  if (!gnss.conectado) return;
  int n = puertoGnss->available();
  while (n-- > 0) procesarByte(puertoGnss->read());
}

const char* avisoGnss() {
  if (!gnss.conectado) return "";
  if (millis() - gnss.msInicio < 5000) return "";          // dar tiempo a que lleguen
  if (gnss.nPvt == 0 && gnss.nUbx == 0 && gnss.nNmea > 0)
    return "el GPS solo manda NMEA: activa UBX y NAV-PVT en su UART1";
  if (gnss.nPvt == 0)   return "no llega UBX-NAV-PVT (sin posicion)";
  if (gnss.nIns == 0)   return "no llega UBX-ESF-INS (sin G ni giros)";
  if (gnss.nEstado == 0) return "no llega UBX-ESF-STATUS (sin estado de la calibracion)";
  return "";
}
