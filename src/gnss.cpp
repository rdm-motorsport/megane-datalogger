#include "gnss.h"

DatosGnss gnss;

// ==========================================================
//  Configuracion
//  La buena es la que Adri guarda en la flash del C102-F9R. Si en la microSD
//  hay /gps.json con "configurar": true (o no hay fichero: provisionalmente
//  activado), al encontrar el modulo se le manda en RAM (sin tocar su flash)
//  lo que necesitamos: UBX sin NMEA por el UART1, NAV-PVT, ESF-INS y
//  ESF-STATUS, la frecuencia y el modelo automotive. Lo de la IMU (brazo de
//  la antena, alineacion) solo si viene en /gps.json; si no, se queda lo de
//  la flash. Si el modulo se reinicia, la RAM se pierde: por eso se vuelve
//  a mandar cada vez que se le encuentra.
// ==========================================================
static ConfigGps cfg;
static const uint32_t BAUDIOS_OBJETIVO = 115200;
void configGnss(const ConfigGps& c) { cfg = c; }

// Lo que necesitamos que mande el modulo por el UART1:
//   UBX-NAV-PVT (0x01 0x07)    posicion, velocidad y hora
//   UBX-ESF-INS (0x10 0x15)    G y giros en ejes del coche
//   UBX-ESF-STATUS (0x10 0x10) estado de la fusion de sensores
// Si falta alguno, se avisa por el monitor serie y en RealDash (3206).

static Registro* regGnss = nullptr;

const char* cabeceraGnss() {
  return "ms,itow_ms,fix,sats,lat,lon,vel_kmh,rumbo_deg,precision_m,"
         "g_long,g_lat,g_vert,giro_x_dps,giro_y_dps,giro_z_dps,ins_valido,fusion,utc";
}

void registrarGnssEn(Registro* r) { regGnss = r; }

static void (*cbPosicion)() = nullptr;
void alRecibirPosicion(void (*f)()) { cbPosicion = f; }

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
    regGnss->printf("%lu,%lu,%u,%u,%.7f,%.7f,%.2f,%.1f,%.2f,"
                    "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%u,%s\n",
                    (unsigned long)gnss.msPvt, (unsigned long)gnss.iTOW,
                    gnss.fix, gnss.sats, gnss.lat, gnss.lon,
                    gnss.velKmh, gnss.rumbo, gnss.precisionM,
                    gnss.gLong, gnss.gLat, gnss.gVert,
                    gnss.giroX, gnss.giroY, gnss.giroZ,
                    gnss.insValido ? 1 : 0, gnss.fusion, utc);
  }
  if (cbPosicion) cbPosicion();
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

static volatile int8_t ackValset = 0;   // 1 ACK, -1 NAK, 0 esperando

static void tramaCompleta() {
  gnss.nUbx++;
  gnss.msUltimaTrama = millis();
  if (lec.clase == 0x05 && lec.len >= 2 && lec.buf[0] == 0x06 && lec.buf[1] == 0x8A)
    ackValset = (lec.id == 0x01) ? 1 : -1;   // respuesta a CFG-VALSET
  if (lec.clase == 0x01 && lec.id == 0x07 && lec.len >= 92) decodificarPVT(lec.buf);
  else if (lec.clase == 0x10 && lec.id == 0x15 && lec.len >= 36) decodificarINS(lec.buf);
  else if (lec.clase == 0x10 && lec.id == 0x10) decodificarEstado(lec.buf, lec.len);
}

static void procesarByte(uint8_t c) {
  // NMEA: solo se cuenta (para saber que el modulo esta ahi aunque no mande UBX)
  if (lec.est == Lector::SYNC1) {
    if (c == '$') { lec.enNmea = true; lec.largoNmea = 0; }
    else if (lec.enNmea) {
      if (c == '\n') { if (lec.largoNmea > 8) { gnss.nNmea++; gnss.msUltimaTrama = millis(); } lec.enNmea = false; }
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

// ---------------------------------------------------------------- busqueda y configuracion
// No bloquea: atenderGnss() va probando velocidades (1,2 s cada una) hasta
// que oye algo valido (UBX con checksum correcto o NMEA), y vuelve a buscar
// si deja de llegar nada durante 3 s. Asi da igual que el modulo arranque
// mas tarde que el ESP32 o que se reinicie en marcha.
static HardwareSerial* pto = nullptr;
static int pinRx = -1, pinTx = -1;
static const uint32_t CANDIDATOS[] = {115200, 38400, 230400, 460800, 9600};
static const int N_CAND = sizeof(CANDIDATOS) / sizeof(CANDIDATOS[0]);
static const uint32_t ESCUCHA_MS = 1200, PERDIDO_MS = 3000;
enum class Fase : uint8_t { BUSCANDO, CONFIG, CAMBIO_BAUDIOS, CONECTADO };
static Fase fase = Fase::BUSCANDO;
static int idxBaud = -1;
static uint32_t tFase = 0, ubx0 = 0, nmea0 = 0;

static void abrirPuerto(uint32_t baudios) {
  pto->end();
  pto->setRxBufferSize(4096);       // margen para las escrituras lentas en la SD
  pto->begin(baudios, SERIAL_8N1, pinRx, pinTx);
  lec = Lector();
  ubx0 = gnss.nUbx; nmea0 = gnss.nNmea;
  tFase = millis();
}

static void enviarUbx(uint8_t clase, uint8_t id, const uint8_t* pl, uint16_t len) {
  uint8_t cab[6] = {0xB5, 0x62, clase, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a += cab[i]; b += a; }
  for (uint16_t i = 0; i < len; i++) { a += pl[i]; b += a; }
  pto->write(cab, 6);
  pto->write(pl, len);
  uint8_t ck[2] = {a, b};
  pto->write(ck, 2);
}

// UBX-CFG-VALSET en la capa RAM. El tamano del valor sale de la clave (bits 28-30).
struct Valset {
  uint8_t b[4 + 20 * 8];
  uint16_t n = 4;
  Valset() { b[0] = 0; b[1] = 0x01; b[2] = b[3] = 0; }     // version 0, capa RAM
  void add(uint32_t clave, int32_t v) {
    uint8_t tam = (clave >> 28) & 7;
    int bytes = tam <= 2 ? 1 : tam == 3 ? 2 : 4;
    if (n + 4 + bytes > sizeof(b)) return;
    for (int i = 0; i < 4; i++) b[n++] = clave >> (8 * i);
    for (int i = 0; i < bytes; i++) b[n++] = (uint32_t)v >> (8 * i);
  }
  void enviar() { ackValset = 0; enviarUbx(0x06, 0x8A, b, n); }
};

static void enviarConfig() {
  Valset v;
  v.add(0x10740001, 1);                  // CFG-UART1OUTPROT-UBX
  v.add(0x10740002, 0);                  // CFG-UART1OUTPROT-NMEA (fuera)
  v.add(0x20910007, 1);                  // CFG-MSGOUT-UBX_NAV_PVT_UART1
  v.add(0x20910115, 1);                  // CFG-MSGOUT-UBX_ESF_INS_UART1
  v.add(0x20910106, 1);                  // CFG-MSGOUT-UBX_ESF_STATUS_UART1
  v.add(0x30210001, cfg.medidaMs);       // CFG-RATE-MEAS (ms)
  v.add(0x30210002, 1);                  // CFG-RATE-NAV
  v.add(0x20210004, cfg.navPrioHz);      // CFG-RATE-NAV_PRIO (0 = apagado)
  v.add(0x20110021, 4);                  // CFG-NAVSPG-DYNMODEL = automotive
  if (cfg.alineacionAuto >= 0) v.add(0x10060027, cfg.alineacionAuto);   // CFG-SFIMU-AUTO_MNTALG_ENA
  if (cfg.hayBrazo) {                    // CFG-SFIMU-IMU2ANT_LA_X/Y/Z (cm)
    v.add(0x30060020, cfg.brazoCm[0]);
    v.add(0x30060021, cfg.brazoCm[1]);
    v.add(0x30060022, cfg.brazoCm[2]);
  }
  v.enviar();
}

bool iniciarGnss(HardwareSerial& p, int rx, int tx) {
  pto = &p; pinRx = rx; pinTx = tx;
  fase = Fase::BUSCANDO;
  idxBaud = -1;
  tFase = millis() - ESCUCHA_MS;          // empezar ya con la primera velocidad
  return false;                           // el resultado llega por atenderGnss()
}

void atenderGnss() {
  if (!pto) return;
  int n = pto->available();
  while (n-- > 0) procesarByte(pto->read());
  uint32_t ahora = millis();

  switch (fase) {
    case Fase::BUSCANDO:
      if (idxBaud >= 0 && (gnss.nUbx > ubx0 || gnss.nNmea > nmea0 + 1)) {
        gnss.baudios = CANDIDATOS[idxBaud];
        gnss.conectado = true;
        gnss.msInicio = ahora;
        gnss.nDetecciones++;
        Serial.printf("GPS encontrado a %lu baudios%s\n", (unsigned long)gnss.baudios,
                      cfg.configurar ? ", se le manda la configuracion (RAM)" : "");
        if (cfg.configurar) { enviarConfig(); fase = Fase::CONFIG; tFase = ahora; }
        else fase = Fase::CONECTADO;
      } else if (ahora - tFase >= ESCUCHA_MS) {
        idxBaud = (idxBaud + 1) % N_CAND;
        abrirPuerto(CANDIDATOS[idxBaud]);
      }
      break;

    case Fase::CONFIG:
      if (ackValset != 0 || ahora - tFase > 1000) {
        gnss.configOk = ackValset == 1;
        Serial.printf("GPS: configuracion %s\n", ackValset == 1 ? "aceptada (ACK)" :
                      ackValset == -1 ? "RECHAZADA (NAK)" : "sin respuesta");
        if (gnss.baudios != BAUDIOS_OBJETIVO) {
          Valset v;
          v.add(0x40520001, BAUDIOS_OBJETIVO);   // CFG-UART1-BAUDRATE
          v.enviar();
          pto->flush();
          delay(20);
          abrirPuerto(BAUDIOS_OBJETIVO);
          fase = Fase::CAMBIO_BAUDIOS;
        } else {
          fase = Fase::CONECTADO;
        }
      }
      break;

    case Fase::CAMBIO_BAUDIOS:
      if (gnss.nUbx > ubx0) {
        gnss.baudios = BAUDIOS_OBJETIVO;
        Serial.printf("GPS: ahora a %lu baudios\n", (unsigned long)BAUDIOS_OBJETIVO);
        fase = Fase::CONECTADO;
      } else if (ahora - tFase > 2000) {
        gnss.conectado = false;                 // no contesta a la nueva velocidad: buscar otra vez
        fase = Fase::BUSCANDO; idxBaud = -1; tFase = ahora - ESCUCHA_MS;
      }
      break;

    case Fase::CONECTADO:
      if (ahora - gnss.msUltimaTrama > PERDIDO_MS && ahora - gnss.msInicio > PERDIDO_MS) {
        Serial.println("GPS: no llega nada desde hace 3 s, se vuelve a buscar");
        gnss.conectado = false;
        gnss.nPerdidas++;
        fase = Fase::BUSCANDO;
        idxBaud = -1;                           // empezar por 115200 otra vez
        tFase = ahora - ESCUCHA_MS;
      }
      break;
  }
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
