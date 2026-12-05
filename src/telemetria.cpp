#include "telemetria.h"
#include "cronometro.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <esp_system.h>

static char cfgSsid[33], cfgClaveWifi[65], cfgUrl[128], cfgSecreto[96];
static bool activa = false;

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static FotoTelemetria foto;
static bool hayFoto = false;
static char idSesion[24] = "";
static bool idDefinitivo = false;

static volatile int16_t estado = 0;
static volatile uint32_t nOk = 0, nFallos = 0, msUltimoOk = 0, durUltimo = 0;
static volatile int ultimoCodigo = 0;
static volatile uint32_t nCaidasWifi = 0, pilaLibre = 0;
static volatile uint8_t motivoWifi = 0;   // ultimo motivo de desconexion de la WiFi (0 = ninguno)

static const char* textoMotivoWifi(uint8_t r) {
  switch (r) {
    case 0:   return "";
    case 201: return "no encuentra la red (nombre mal, apagada o solo en 5 GHz)";
    case 202: return "clave incorrecta";
    case 15:
    case 204: return "clave incorrecta (no completa el saludo)";
    case 203: return "la red rechaza la asociacion";
    case 200: return "pierde la senal de la red";
    case 8:   return "desconectado por el ESP32";
    default:  return "otro";
  }
}

// Pilotos: la lista sale de /pilotos.json de la microSD; el que esta en pista
// lo elige el box en la web (/piloto en Firebase) y lo lee la tarea.
static const int MAX_PILOTOS = 8;
static char pilotos[MAX_PILOTOS][20];
static int nPilotos = 0;
static char pilotoListaJson[200] = "[]";
static char pilotoAct[20] = "";

// Deja solo letras, numeros, espacios, guiones y puntos (va dentro de JSON y CSV).
static void limpiarNombre(const char* in, char* out, size_t n) {
  size_t j = 0;
  for (const unsigned char* p = (const unsigned char*)in; *p && j + 1 < n; p++)
    if (isalnum(*p) || *p == ' ' || *p == '-' || *p == '.' || *p >= 0x80) out[j++] = *p;
  out[j] = 0;
}

void pilotoActual(char* out, size_t n) {
  portENTER_CRITICAL(&mux);
  strlcpy(out, pilotoAct, n);
  portEXIT_CRITICAL(&mux);
}

// Mensaje del box (lo escribe la tarea, lo lee el loop)
static char msgTxt[96] = "";
static uint32_t msgDesde = 0;      // millis() al recibirlo (0 = ninguno)
static uint8_t msgCod = 0;         // codigo del mensaje (1-4 predefinidos, 5 texto libre)

static const uint32_t PERIODO_MS = 1000;
static const uint32_t MEMORIA_MIN_TELEMETRIA = 50000;   // tarea (10 KB) + HTTPS (~40 KB)
static const uint32_t BLOQUE_MIN_TELEMETRIA = 20000;    // el HTTPS pide un bloque de ~17 KB
static const uint32_t HISTORICO_SIN_HORA_MS = 120000;   // sin hora del GPS, empezar a los 2 min

// ---------------------------------------------------------------- API
void actualizarTelemetria(const FotoTelemetria& f) {
  if (!activa) return;
  portENTER_CRITICAL(&mux);
  foto = f;
  hayFoto = true;
  portEXIT_CRITICAL(&mux);
}

void telemetriaIdSesion(const char* id, bool definitivo) {
  portENTER_CRITICAL(&mux);
  strlcpy(idSesion, id, sizeof(idSesion));
  idDefinitivo = definitivo;
  portEXIT_CRITICAL(&mux);
}

int16_t estadoTelemetria() { return activa ? estado : 0; }

bool mensajeBox(char* out, size_t n, uint8_t* cod) {
  bool hay;
  portENTER_CRITICAL(&mux);
  hay = msgDesde && millis() - msgDesde < MENSAJE_MS;
  if (hay) strlcpy(out, msgTxt, n);
  if (cod) *cod = hay ? msgCod : 0;
  portEXIT_CRITICAL(&mux);
  return hay;
}

const char* motivoArranque() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "encendido";
    case ESP_RST_EXT:       return "externo";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panico";        // el programa se colgo (excepcion)
    case ESP_RST_INT_WDT:   return "wdt_int";       // una interrupcion tardo demasiado
    case ESP_RST_TASK_WDT:  return "wdt_tarea";     // una tarea no solto el procesador
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "sueno";
    case ESP_RST_BROWNOUT:  return "brownout";      // bajo la alimentacion
    case ESP_RST_SDIO:      return "sdio";
    default:                return "desconocido";
  }
}

void imprimirTelemetria() {
  if (!activa) { Serial.println("         Telemetria: apagada (sin /telemetria.json)"); return; }
  const char* txt[] = {"apagada", "sin WiFi", "WiFi OK, falla el envio", "enviando"};
  Serial.printf("         Piloto: %s\n", pilotoAct[0] ? pilotoAct : "(sin elegir)");
  Serial.printf("         Telemetria: %s", txt[estado]);
  if (estado == 1 && motivoWifi) Serial.printf(" (motivo %u: %s)", motivoWifi, textoMotivoWifi(motivoWifi));
  if (WiFi.status() == WL_CONNECTED) Serial.printf(" (%d dBm)", WiFi.RSSI());
  Serial.printf(", %lu envios, %lu fallos, ultimo %lu ms (HTTP %d)\n",
                (unsigned long)nOk, (unsigned long)nFallos, (unsigned long)durUltimo, ultimoCodigo);
  Serial.printf("         Memoria: libre %lu, minimo %lu, bloque mayor %lu bytes; pila envio libre %lu; caidas WiFi %lu\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
                (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)pilaLibre,
                (unsigned long)nCaidasWifi);
}

// ---------------------------------------------------------------- envio
// Anade texto al cuerpo sin pasarse del tamano.
struct Cuerpo {
  char buf[2000];
  size_t n = 0;
  void add(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    if (n >= sizeof(buf)) return;
    va_list a;
    va_start(a, fmt);
    int r = vsnprintf(buf + n, sizeof(buf) - n, fmt, a);
    va_end(a);
    if (r > 0) n = min(sizeof(buf), n + (size_t)r);
  }
  bool lleno() const { return n >= sizeof(buf) - 1; }
};

static void tarea(void*) {
  WiFiClientSecure cliente;
  cliente.setInsecure();               // sin comprobar el certificado: asi no caduca nunca
  HTTPClient http;
  http.setReuse(true);                 // mantener la conexion abierta entre envios
  http.setTimeout(4000);
  http.setConnectTimeout(4000);

  static char url[256], urlMsg[256], urlPil[256];
  snprintf(urlPil, sizeof(urlPil), "%s/piloto.json?auth=%s", cfgUrl, cfgSecreto);
  char pilotoEnviado[20] = "\x01";       // ultimo piloto apuntado en el historico de la sesion
  char pilotoEnviadoPara[24] = "";
  uint8_t cicloPil = 0;
  snprintf(url, sizeof(url), "%s/.json?auth=%s", cfgUrl, cfgSecreto);
  snprintf(urlMsg, sizeof(urlMsg), "%s/mensaje.json?auth=%s", cfgUrl, cfgSecreto);
  double msgVisto = -1;              // id del ultimo mensaje leido (-1 = aun no se ha leido)
  double msgId = 0;                  // id del ultimo mensaje procesado, para confirmarlo al box
  const char* msgEstado = "";

  static Cuerpo c;
  uint16_t vueltaEnviada = 0;
  char infoEnviadaPara[24] = "";
  uint8_t fallosSeguidos = 0;
  bool estabaConectada = false;
  TickType_t siguiente = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&siguiente, pdMS_TO_TICKS(PERIODO_MS));
    pilaLibre = uxTaskGetStackHighWaterMark(nullptr);   // bytes que nunca se han usado
    bool conectada = WiFi.status() == WL_CONNECTED;
    if (estabaConectada && !conectada) nCaidasWifi++;
    estabaConectada = conectada;
    if (!conectada) { estado = 1; continue; }

    FotoTelemetria f;
    char id[24];
    bool hay, definitivo;
    portENTER_CRITICAL(&mux);
    f = foto; hay = hayFoto;
    strlcpy(id, idSesion, sizeof(id)); definitivo = idDefinitivo;
    portEXIT_CRITICAL(&mux);
    if (!hay) continue;
    bool historico = id[0] && (definitivo || f.ms > HISTORICO_SIN_HORA_MS);

    // ---- Mensaje del box: {txt, id, ts (hora del servidor, ms)} en /mensaje
    if (http.begin(cliente, urlMsg)) {
      int cod = http.GET();
      if (cod == 200) {
        JsonDocument d;
        if (!deserializeJson(d, http.getString())) {
          double mid = d["id"] | 0.0;
          if (mid != 0 && mid != msgVisto) {
            bool primera = msgVisto < 0;
            msgVisto = mid;
            double ts = d["ts"] | 0.0;
            // Retraso con la hora del GPS. Sin hora, solo se aceptan los que llegan
            // con el ESP32 ya en marcha (no uno viejo que estuviera guardado).
            double retraso = f.epochUtc ? (f.epochUtc * 1000.0 - ts) / 1000.0 : (primera ? 1e9 : 0);
            msgId = mid;
            if (retraso > MENSAJE_CADUCA_S) {
              msgEstado = "caducado";
            } else {
              portENTER_CRITICAL(&mux);
              strlcpy(msgTxt, d["txt"] | "", sizeof(msgTxt));
              msgCod = d["cod"] | 5;             // sin codigo (web antigua): texto libre
              msgDesde = millis();
              if (!msgDesde) msgDesde = 1;
              portEXIT_CRITICAL(&mux);
              msgEstado = f.bt ? "mostrado" : "sin_realdash";
              Serial.printf("Mensaje del box: %s\n", (const char*)(d["txt"] | ""));
            }
          }
        } else if (msgVisto < 0) {
          msgVisto = 0;                          // /mensaje vacio
        }
      } else if (cod > 0) {
        http.getString();
      }
      http.end();
    }

    // ---- Piloto en pista: {nombre, id, ts} en /piloto (cada 3 s)
    if (++cicloPil >= 3 && http.begin(cliente, urlPil)) {
      cicloPil = 0;
      int cod = http.GET();
      if (cod == 200) {
        JsonDocument d;
        if (!deserializeJson(d, http.getString())) {
          char nom[20];
          limpiarNombre(d["nombre"] | "", nom, sizeof(nom));
          portENTER_CRITICAL(&mux);
          bool cambia = strcmp(nom, pilotoAct) != 0;
          strlcpy(pilotoAct, nom, sizeof(pilotoAct));
          portEXIT_CRITICAL(&mux);
          if (cambia) Serial.printf("Piloto en pista: %s\n", nom[0] ? nom : "(ninguno)");
        }
      } else if (cod > 0) {
        http.getString();
      }
      http.end();
    }
    char pil[20];
    pilotoActual(pil, sizeof(pil));

    // Un solo PATCH con varias rutas (multi-path update de Firebase)
    c.n = 0;
    c.add("{\"live\":{\"ses\":\"%s\",\"up\":%lu,\"ts\":{\".sv\":\"timestamp\"},"
          "\"fix\":%u,\"sats\":%u,\"lat\":%.6f,\"lon\":%.6f,\"v\":%.1f,\"rb\":%.0f,"
          "\"rpm\":%.0f,\"p\":%.2f,\"t\":%.1f,\"m\":%.2f,\"mv\":%d,"
          "\"ce\":%u,\"vc\":%lu,\"ult\":%lu,\"mej\":%lu,\"n\":%u,\"d\":%ld,\"dv\":%d,"
          "\"sd\":%d,\"heap\":%lu,\"rssi\":%d}",
          id, (unsigned long)f.ms, f.fix, f.sats, f.lat, f.lon, f.velKmh, f.rumbo,
          f.rpm, f.presion, f.temp, f.margen, f.margenValido ? 1 : 0,
          f.cronoEstado, (unsigned long)f.vueltaCursoMs, (unsigned long)f.ultimaMs,
          (unsigned long)f.mejorMs, f.vuelta, (long)f.deltaMs, f.deltaValida ? 1 : 0,
          f.estadoSD, (unsigned long)ESP.getFreeHeap(), WiFi.RSSI());
    // Diagnostico (ver telemetria/README.md): en /live/dg y, con historico, en /sesiones/<id>/dg/<seg>
    static char dg[460];
    snprintf(dg, sizeof(dg),
             "{\"heap\":%lu,\"hmin\":%lu,\"hblq\":%lu,\"pila\":%lu,"
             "\"lps\":%u,\"lmax\":%u,\"sd\":%u,\"btw\":%u,\"btf\":%lu,\"bt\":%d,\"btd\":%u,"
             "\"gps\":%u,\"gerr\":%lu,\"rssi\":%d,\"wcaida\":%lu,\"http\":%lu,\"cod\":%d,"
             "\"ok\":%lu,\"fal\":%lu,\"arr\":\"%s\",\"wmot\":%u,\"sdperd\":%lu,\"sderr\":%lu,\"sdcod\":%d}",
             (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
             (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)pilaLibre,
             f.loopsS, f.trabajoMaxMs, f.sdMaxMs, f.btMaxMs, (unsigned long)f.btFallos,
             f.bt ? 1 : 0, f.btDesconexiones, f.gpsS, (unsigned long)f.gpsErrores, WiFi.RSSI(),
             (unsigned long)nCaidasWifi, (unsigned long)durUltimo, ultimoCodigo,
             (unsigned long)nOk, (unsigned long)nFallos, motivoArranque(), motivoWifi,
             (unsigned long)f.sdPerdidas, (unsigned long)f.sdErrores, f.sdErrno);
    c.n--;                                   // quitar la } de live para meter dg dentro
    c.add(",\"dg\":%s", dg);
    if (msgId) c.add(",\"msg\":{\"id\":%.0f,\"est\":\"%s\"}", msgId, msgEstado);
    c.add(",\"pil\":\"%s\",\"pils\":%s,\"ip\":\"%s\"", pil, pilotoListaJson, WiFi.localIP().toString().c_str());
    c.add("}");
    bool conInfo = false, conVuelta = false, conPiloto = false;
    if (historico) {
      // punto del historico: [lat, lon, km/h, rpm, bar, C, margen, vuelta en curso ms, n vuelta]
      c.add(",\"sesiones/%s/p/%lu\":[%.6f,%.6f,%.1f,%.0f,%.2f,%.1f,%.2f,%lu,%u]",
            id, (unsigned long)(f.ms / 1000), f.lat, f.lon, f.velKmh, f.rpm, f.presion,
            f.temp, f.margenValido ? f.margen : 0.0f, (unsigned long)f.vueltaCursoMs, f.vuelta);
      c.add(",\"sesiones/%s/dg/%lu\":%s", id, (unsigned long)(f.ms / 1000), dg);
      double m[4];
      if (strcmp(infoEnviadaPara, id) != 0 && cronoMeta(m)) {
        c.add(",\"sesiones/%s/info\":{\"circuito\":\"%s\",\"meta\":[%.7f,%.7f,%.7f,%.7f],"
              "\"inicio\":{\".sv\":\"timestamp\"},\"arranque\":\"%s\",\"fw\":\"%s %s\"}",
              id, crono.circuito, m[0], m[1], m[2], m[3], motivoArranque(), __DATE__, __TIME__);
        conInfo = true;
      }
      if (f.vuelta > 1 && f.ultimaMs > 0 && vueltaEnviada != f.vuelta) {
        c.add(",\"sesiones/%s/vueltas/%u\":%lu", id, f.vuelta - 1, (unsigned long)f.ultimaMs);
        conVuelta = true;
      }
      // Cambios de piloto: /sesiones/<id>/pilotos/<seg> = nombre
      if (strcmp(pilotoEnviado, pil) != 0 || strcmp(pilotoEnviadoPara, id) != 0) {
        c.add(",\"sesiones/%s/pilotos/%lu\":\"%s\"", id, (unsigned long)(f.ms / 1000), pil);
        conPiloto = true;
      }
    }
    c.add("}");
    if (c.lleno()) { nFallos++; continue; }   // no deberia pasar

    uint32_t t0 = millis();
    int codigo = -1;
    if (http.begin(cliente, url)) {
      http.addHeader("Content-Type", "application/json");
      codigo = http.sendRequest("PATCH", (uint8_t*)c.buf, c.n);
      if (codigo > 0) http.getString();       // vaciar la respuesta para reutilizar la conexion
      http.end();
    }
    durUltimo = millis() - t0;
    ultimoCodigo = codigo;
    if (codigo == 200) {
      nOk++;
      msUltimoOk = millis();
      estado = 3;
      fallosSeguidos = 0;
      if (conInfo) strlcpy(infoEnviadaPara, id, sizeof(infoEnviadaPara));
      if (conVuelta) vueltaEnviada = f.vuelta;
      if (conPiloto) { strlcpy(pilotoEnviado, pil, sizeof(pilotoEnviado)); strlcpy(pilotoEnviadoPara, id, sizeof(pilotoEnviadoPara)); }
    } else {
      nFallos++;
      estado = 2;
      if (++fallosSeguidos >= 3) { cliente.stop(); fallosSeguidos = 0; }   // empezar de cero
    }
  }
}

// ---------------------------------------------------------------- arranque
bool iniciarTelemetria(fs::FS& fs) {
  File f = fs.open("/telemetria.json");
  if (!f) { Serial.println("Telemetria: sin /telemetria.json en la SD, apagada"); return false; }
  JsonDocument doc;
  DeserializationError e = deserializeJson(doc, f);
  f.close();
  if (e) { Serial.printf("Telemetria: /telemetria.json mal escrito (%s), apagada\n", e.c_str()); return false; }
  strlcpy(cfgSsid, doc["wifi"] | "", sizeof(cfgSsid));
  strlcpy(cfgClaveWifi, doc["clave_wifi"] | "", sizeof(cfgClaveWifi));
  strlcpy(cfgUrl, doc["firebase"] | "", sizeof(cfgUrl));
  strlcpy(cfgSecreto, doc["secreto"] | "", sizeof(cfgSecreto));
  size_t l = strlen(cfgUrl);
  while (l && cfgUrl[l - 1] == '/') cfgUrl[--l] = 0;
  if (!cfgSsid[0]) {
    Serial.println("Telemetria: falta wifi en /telemetria.json: sin WiFi (ni RealDash)");
    return false;
  }
  bool conFirebase = cfgUrl[0] && cfgSecreto[0];

  // Lista de pilotos: /pilotos.json {"pilotos": ["Samu", "Chamorro", "Ray"]}
  File fp = fs.open("/pilotos.json");
  if (fp) {
    JsonDocument dp;
    if (!deserializeJson(dp, fp)) {
      size_t k = snprintf(pilotoListaJson, sizeof(pilotoListaJson), "[");
      for (JsonVariant v : dp["pilotos"].as<JsonArray>()) {
        if (nPilotos >= MAX_PILOTOS) break;
        limpiarNombre(v | "", pilotos[nPilotos], sizeof(pilotos[0]));
        if (!pilotos[nPilotos][0]) continue;
        k += snprintf(pilotoListaJson + k, sizeof(pilotoListaJson) - k, "%s\"%s\"", nPilotos ? "," : "", pilotos[nPilotos]);
        nPilotos++;
      }
      snprintf(pilotoListaJson + k, sizeof(pilotoListaJson) - k, "]");
    }
    fp.close();
  }
  Serial.printf("Pilotos (de /pilotos.json): %s\n", pilotoListaJson);
  if (!conFirebase) Serial.println("Telemetria: sin firebase o secreto: solo WiFi para RealDash");
  WiFi.mode(WIFI_STA);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    motivoWifi = info.wifi_sta_disconnected.reason;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) { motivoWifi = 0; }, ARDUINO_EVENT_WIFI_STA_GOT_IP);

  // Buscar las redes una vez al arrancar: dice si se ve la del movil y en que canal
  // (canales 1-13 = 2,4 GHz; el ESP32 no ve las de 5 GHz).
  int n = WiFi.scanNetworks();
  bool vista = false;
  Serial.printf("Telemetria: %d redes WiFi a la vista (clave configurada de %u caracteres)\n",
                n, (unsigned)strlen(cfgClaveWifi));
  for (int i = 0; i < n && i < 10; i++) {
    bool es = WiFi.SSID(i) == cfgSsid;
    vista |= es;
    Serial.printf("  %s \"%s\" %d dBm, canal %d%s\n", es ? "->" : "  ", WiFi.SSID(i).c_str(),
                  WiFi.RSSI(i), WiFi.channel(i), WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? ", abierta" : "");
  }
  if (!vista) Serial.printf("Telemetria: AVISO, no se ve la red \"%s\" (mayusculas, apagada o en 5 GHz)\n", cfgSsid);
  WiFi.scanDelete();
  WiFi.setSleep(false);                // sin Bluetooth: sin ahorro, menos retraso para RealDash
  WiFi.setAutoReconnect(true);
  WiFi.begin(cfgSsid, cfgClaveWifi);
  // La WiFi se queda encendida aunque no haya Firebase o memoria: la usa RealDash.
  if (!conFirebase) return false;
  delay(1500);                         // que la WiFi termine de reservar su memoria
  uint32_t libre = ESP.getFreeHeap(), bloque = ESP.getMaxAllocHeap();
  bool cabe = libre >= MEMORIA_MIN_TELEMETRIA && bloque >= BLOQUE_MIN_TELEMETRIA &&
              xTaskCreatePinnedToCore(tarea, "telemetria", 10240, nullptr, 1, nullptr, 0) == pdPASS;
  if (!cabe) {
    Serial.printf("Telemetria: SIN ENVIO a Firebase por falta de memoria (%lu libres, bloque mayor %lu; "
                  "hacen falta %lu y %lu). RealDash sigue por WiFi\n",
                  (unsigned long)libre, (unsigned long)bloque, (unsigned long)MEMORIA_MIN_TELEMETRIA,
                  (unsigned long)BLOQUE_MIN_TELEMETRIA);
    return false;
  }
  activa = true;
  estado = 1;
  Serial.printf("Telemetria: conectando a la WiFi \"%s\"\n", cfgSsid);
  return true;
}
