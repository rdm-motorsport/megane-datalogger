#include "cronometro.h"
#include "gnss.h"
#include <ArduinoJson.h>
#include <math.h>

EstadoCrono crono;

// ---------------------------------------------------------------- circuitos
struct Circuito {
  char     nombre[40];
  double   aLat, aLon, bLat, bLon;
  float    margenM;
  uint32_t vueltaMinMs;
};
static const int MAX_CIRCUITOS = 16;
static Circuito circuitos[MAX_CIRCUITOS];
static int nCircuitos = 0;
static const double DIST_ELEGIR_M = 1500;
static int elegido = -1;

int cargarCircuitos(fs::FS& fs) {
  nCircuitos = 0;
  File dir = fs.open("/circuitos");
  if (!dir || !dir.isDirectory()) return 0;
  File f;
  while ((f = dir.openNextFile()) && nCircuitos < MAX_CIRCUITOS) {
    String nombre = f.name();
    if (f.isDirectory() || !nombre.endsWith(".json")) { f.close(); continue; }
    JsonDocument doc;
    DeserializationError e = deserializeJson(doc, f);
    f.close();
    if (e || !doc["meta"]["a"].is<JsonArray>() || !doc["meta"]["b"].is<JsonArray>()) {
      Serial.printf("Circuito %s: no se pudo leer (%s)\n", nombre.c_str(), e ? e.c_str() : "sin meta");
      continue;
    }
    Circuito& c = circuitos[nCircuitos];
    strlcpy(c.nombre, doc["nombre"] | nombre.c_str(), sizeof(c.nombre));
    c.aLat = doc["meta"]["a"][0]; c.aLon = doc["meta"]["a"][1];
    c.bLat = doc["meta"]["b"][0]; c.bLon = doc["meta"]["b"][1];
    c.margenM = doc["margen_m"] | 5.0f;
    c.vueltaMinMs = (uint32_t)((doc["vuelta_min_s"] | 30.0f) * 1000);
    nCircuitos++;
  }
  dir.close();
  return nCircuitos;
}

// ---------------------------------------------------------------- geometria
// Marco local en metros con origen en el centro de la meta.
static double lat0, lon0, kx, ky;
static float  ax, ay, bx, by;              // meta ya alargada
static uint32_t vueltaMinMs = 30000;

static const double M_POR_GRADO = 111194.93;   // 6371 km * pi / 180
static const uint32_t SEMANA_MS = 604800000UL;

static inline uint32_t difItow(uint32_t a, uint32_t b) { return (a + SEMANA_MS - b) % SEMANA_MS; }

static void aLocal(double lat, double lon, float& x, float& y) {
  x = (float)((lon - lon0) * kx);
  y = (float)((lat - lat0) * ky);
}

static bool elegirCircuito(double lat, double lon) {
  int mejor = -1;
  double dMejor = DIST_ELEGIR_M;
  for (int i = 0; i < nCircuitos; i++) {
    const Circuito& c = circuitos[i];
    double mLat = (c.aLat + c.bLat) / 2, mLon = (c.aLon + c.bLon) / 2;
    double dx = (lon - mLon) * M_POR_GRADO * cos(mLat * DEG_TO_RAD);
    double dy = (lat - mLat) * M_POR_GRADO;
    double d = sqrt(dx * dx + dy * dy);
    if (d < dMejor) { dMejor = d; mejor = i; }
  }
  if (mejor < 0) return false;
  elegido = mejor;
  const Circuito& c = circuitos[mejor];
  lat0 = (c.aLat + c.bLat) / 2; lon0 = (c.aLon + c.bLon) / 2;
  ky = M_POR_GRADO; kx = M_POR_GRADO * cos(lat0 * DEG_TO_RAD);
  aLocal(c.aLat, c.aLon, ax, ay);
  aLocal(c.bLat, c.bLon, bx, by);
  float ux = bx - ax, uy = by - ay, l = sqrtf(ux * ux + uy * uy);
  if (l > 0.1f) {
    ux /= l; uy /= l;
    ax -= ux * c.margenM; ay -= uy * c.margenM;
    bx += ux * c.margenM; by += uy * c.margenM;
  }
  vueltaMinMs = c.vueltaMinMs;
  strlcpy(crono.circuito, c.nombre, sizeof(crono.circuito));
  crono.estado = 1;
  Serial.printf("Cronometro: circuito %s (meta a %.0f m)\n", c.nombre, dMejor);
  return true;
}

// ---------------------------------------------------------------- trazadas
// Puntos de la vuelta cada >= 4 m: x, y en decimetros y tiempo desde la meta.
struct Punto { int16_t x, y; uint32_t t; };
// La primera pasada por meta (la que fija el sentido y empieza la vuelta 1)
// solo cuenta por encima de esta velocidad: al salir del pit despacio no se
// confunde (decision de Ray, 28/11/2026; antes 15 km/h).
static const float VEL_PRIMERA_PASADA = 50.0f;   // km/h
static const int MAX_PUNTOS = 1000;            // ~4 km de vuelta
static const float PASO_M = 4.0f;
static Punto actual[MAX_PUNTOS], mejor[MAX_PUNTOS];
static int nActual = 0, nMejor = 0;
static bool desbordada = false;
static int idxRef = 0;
static bool siguiendo = false;                 // idxRef es fiable: buscar solo cerca

static void anadirPunto(float x, float y, uint32_t t, bool forzar = false) {
  if (nActual > 0 && !forzar) {
    float dx = x - actual[nActual - 1].x / 10.0f, dy = y - actual[nActual - 1].y / 10.0f;
    if (dx * dx + dy * dy < PASO_M * PASO_M) return;
  }
  if (nActual >= MAX_PUNTOS) { desbordada = true; return; }
  actual[nActual++] = { (int16_t)constrain(x * 10, -32000.0f, 32000.0f),
                        (int16_t)constrain(y * 10, -32000.0f, 32000.0f), t };
}

// Diferencia con la mejor vuelta en la posicion (x, y), t ms desde la meta.
static void calcularDelta(float x, float y, uint32_t t) {
  if (nMejor < 2) { crono.deltaValida = false; return; }
  // Normalmente se busca cerca del ultimo punto encontrado. Si se perdio
  // (fuera de la trazada, boxes), en toda la vuelta, pero solo puntos con un
  // tiempo parecido: el principio y el final de la vuelta estan los dos en meta.
  int j0 = 0, j1 = nMejor - 2;
  if (siguiendo) {
    j0 = max(0, idxRef - 5);
    j1 = min(nMejor - 2, idxRef + 60);
  }
  float dMin = 1e9f, sMin = 0;
  int jMin = -1;
  for (int j = j0; j <= j1; j++) {
    if (!siguiendo && labs((long)mejor[j].t - (long)t) > 30000) continue;
    float px = mejor[j].x / 10.0f, py = mejor[j].y / 10.0f;
    float qx = mejor[j + 1].x / 10.0f - px, qy = mejor[j + 1].y / 10.0f - py;
    float l2 = qx * qx + qy * qy;
    float s = l2 > 0 ? ((x - px) * qx + (y - py) * qy) / l2 : 0;
    s = constrain(s, 0.0f, 1.0f);
    float ex = px + s * qx - x, ey = py + s * qy - y;
    float d = ex * ex + ey * ey;
    if (d < dMin) { dMin = d; sMin = s; jMin = j; }
  }
  if (jMin < 0 || dMin > 25.0f * 25.0f) { crono.deltaValida = false; siguiendo = false; return; }
  idxRef = jMin;
  siguiendo = true;
  float tRef = mejor[jMin].t + sMin * (float)(mejor[jMin + 1].t - mejor[jMin].t);
  crono.deltaMs = (int32_t)t - (int32_t)tRef;
  crono.deltaValida = true;
}

// ---------------------------------------------------------------- vueltas
static bool   hayAnterior = false;
static float  xAnt, yAnt;
static uint32_t itowAnt;
static int    sentido = 0;                     // signo del cruce valido (0 = aun no)
static uint32_t itowInicio = 0;
static bool   inicioPreciso = false;

// La trazada empieza y acaba en el punto exacto de la meta.
static void empezarVuelta(uint32_t itow, bool preciso, float xm, float ym) {
  itowInicio = itow;
  inicioPreciso = preciso;
  nActual = 0;
  desbordada = false;
  anadirPunto(xm, ym, 0, true);
  idxRef = 0;
  siguiendo = true;                            // la vuelta empieza en el punto 0 de la mejor
  crono.deltaValida = false;
}

bool cronoMeta(double m[4]) {
  if (elegido < 0) return false;
  const Circuito& c = circuitos[elegido];
  m[0] = c.aLat; m[1] = c.aLon; m[2] = c.bLat; m[3] = c.bLon;
  return true;
}

void formatoVuelta(uint32_t ms, char* out, size_t n) {
  snprintf(out, n, "%lu:%02lu.%02lu", (unsigned long)(ms / 60000),
           (unsigned long)(ms / 1000 % 60), (unsigned long)(ms / 10 % 100));
}

void cronoNuevaPosicion() {
  if (gnss.fix < 3 || gnss.fix > 4) { hayAnterior = false; return; }   // solo 3D o GNSS+IMU
  if (crono.estado == 0) {
    if (nCircuitos == 0 || !elegirCircuito(gnss.lat, gnss.lon)) return;
  }
  float x, y;
  aLocal(gnss.lat, gnss.lon, x, y);
  uint32_t itow = gnss.iTOW;

  if (hayAnterior) {
    uint32_t dt = difItow(itow, itowAnt);
    if (dt > 0 && dt <= 5000) {
      // Cruce del segmento anterior->actual con la meta
      float dx = x - xAnt, dy = y - yAnt, ex = bx - ax, ey = by - ay;
      float den = dx * ey - dy * ex;
      if (fabsf(den) > 1e-6f) {
        float wx = ax - xAnt, wy = ay - yAnt;
        float s = (wx * ey - wy * ex) / den;   // a lo largo del movimiento
        float u = (wx * dy - wy * dx) / den;   // a lo largo de la meta
        if (s >= 0 && s <= 1 && u >= 0 && u <= 1) {
          int signo = den > 0 ? 1 : -1;
          if (sentido == 0 && gnss.velKmh > VEL_PRIMERA_PASADA) sentido = signo;
          if (signo == sentido) {
            uint32_t tc = (itowAnt + (uint32_t)lroundf(s * dt)) % SEMANA_MS;
            float xm = xAnt + s * dx, ym = yAnt + s * dy;   // punto de cruce
            bool preciso = dt <= 400;
            if (crono.estado == 1) {
              crono.estado = 2;
              crono.vuelta = 1;
              empezarVuelta(tc, preciso, xm, ym);
              Serial.println("Cronometro: primera pasada por meta");
            } else {
              uint32_t ms = difItow(tc, itowInicio);
              if (ms >= vueltaMinMs) {
                crono.ultimaMs = ms;
                crono.msFinVuelta = millis();
                crono.difFinalValida = crono.mejorMs > 0;          // comparada con la mejor de antes
                crono.difFinalMs = (int32_t)ms - (int32_t)crono.mejorMs;
                anadirPunto(xm, ym, ms, true);
                bool valeComoMejor = preciso && inicioPreciso && !desbordada && nActual >= 2;
                if (valeComoMejor && (crono.mejorMs == 0 || ms < crono.mejorMs)) {
                  crono.mejorMs = ms;
                  memcpy(mejor, actual, nActual * sizeof(Punto));
                  nMejor = nActual;
                }
                char t1[16], t2[16];
                formatoVuelta(ms, t1, sizeof(t1));
                formatoVuelta(crono.mejorMs, t2, sizeof(t2));
                Serial.printf("Cronometro: vuelta %u %s%s (mejor %s)\n", crono.vuelta, t1,
                              valeComoMejor ? "" : " imprecisa", t2);
                crono.vuelta++;
                empezarVuelta(tc, preciso, xm, ym);
              }
            }
          }
        }
      }
    }
  }
  xAnt = x; yAnt = y; itowAnt = itow; hayAnterior = true;

  if (crono.estado == 2) {
    uint32_t t = difItow(itow, itowInicio);
    anadirPunto(x, y, t);
    calcularDelta(x, y, t);
  }
}

uint32_t cronoVueltaEnCursoMs() {
  if (crono.estado != 2) return 0;
  uint32_t extra = min((uint32_t)(millis() - gnss.msPvt), (uint32_t)1000);
  return difItow((gnss.iTOW + extra) % SEMANA_MS, itowInicio);
}
