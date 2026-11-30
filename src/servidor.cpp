#include "servidor.h"
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

static WebServer* web = nullptr;
static fs::FS* sd = nullptr;
static bool (*ficheroEnUso)(const char*) = nullptr;

// Solo ficheros de la raiz, sin rutas raras.
static bool nombreValido(const String& n) {
  if (!n.length() || n.length() > 40) return false;
  for (char c : n) if (!(isalnum((unsigned char)c) || c == '_' || c == '-' || c == '.')) return false;
  return n[0] != '.';
}

static const char* nombreSolo(const char* ruta) {
  const char* b = strrchr(ruta, '/');
  return b ? b + 1 : ruta;
}

static void listaJson() {
  String s = "[";
  fs::File raiz = sd->open("/");
  fs::File e;
  bool primero = true;
  while (raiz && (e = raiz.openNextFile())) {
    if (!e.isDirectory()) {
      const char* n = nombreSolo(e.name());
      s += primero ? "" : ",";
      s += "{\"n\":\""; s += n; s += "\",\"t\":"; s += String((unsigned long)e.size());
      s += ",\"uso\":"; s += (ficheroEnUso && ficheroEnUso(n)) ? "true" : "false"; s += "}";
      primero = false;
    }
    e.close();
  }
  if (raiz) raiz.close();
  s += "]";
  web->send(200, "application/json", s);
}

static void paginaInicio() {
  String s = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
             "<title>RDM datalogger</title><body style='font-family:system-ui;margin:16px'>"
             "<h2>Registros de la microSD</h2><table cellpadding=4>";
  fs::File raiz = sd->open("/");
  fs::File e;
  while (raiz && (e = raiz.openNextFile())) {
    if (!e.isDirectory()) {
      const char* n = nombreSolo(e.name());
      s += "<tr><td><a href='/f?n="; s += n; s += "'>"; s += n; s += "</a></td><td align=right>";
      s += String((unsigned long)(e.size() / 1024)); s += " KB</td><td>";
      s += (ficheroEnUso && ficheroEnUso(n)) ? "grabando" : ""; s += "</td></tr>";
    }
    e.close();
  }
  if (raiz) raiz.close();
  s += "</table></body>";
  web->send(200, "text/html", s);
}

static void enviarFichero() {
  String n = web->arg("n");
  if (!nombreValido(n)) { web->send(400, "text/plain", "nombre no valido"); return; }
  fs::File f = sd->open("/" + n);
  if (!f || f.isDirectory()) { web->send(404, "text/plain", "no existe"); return; }
  web->streamFile(f, n.endsWith(".csv") ? "text/csv" : "application/octet-stream");
  f.close();
}

static void tareaServidor(void*) {
  while (WiFi.status() != WL_CONNECTED) vTaskDelay(pdMS_TO_TICKS(500));
  if (MDNS.begin("rdm-datalogger")) MDNS.addService("http", "tcp", 80);
  web = new WebServer(80);
  web->on("/", paginaInicio);
  web->on("/lista", listaJson);
  web->on("/f", enviarFichero);
  web->onNotFound([]() { web->send(404, "text/plain", "no existe"); });
  web->begin();
  Serial.printf("Descarga por WiFi: http://%s/ (o http://rdm-datalogger.local/)\n",
                WiFi.localIP().toString().c_str());
  for (;;) {
    web->handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void iniciarServidorArchivos(fs::FS& fs, bool (*enUso)(const char*)) {
  sd = &fs;
  ficheroEnUso = enUso;
  xTaskCreatePinnedToCore(tareaServidor, "web", 6144, nullptr, 1, nullptr, 0);
}
