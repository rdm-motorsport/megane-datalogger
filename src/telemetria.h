#pragma once
// ==========================================================
//  Telemetria al box por internet (Firebase Realtime Database)
//
//  - El ESP32 se conecta por WiFi al movil (punto de acceso) y una vez por
//    segundo manda un mensaje a Firebase con un PATCH por HTTPS:
//      /live                      ultimo estado (lo lee la pagina del box)
//      /sesiones/<id>/info        circuito, meta, hora de inicio
//      /sesiones/<id>/p/<seg>     un punto por segundo (historico)
//      /sesiones/<id>/vueltas/<n> tiempo de cada vuelta
//  - La configuracion (WiFi y clave de Firebase) va en la microSD, en
//    /telemetria.json, NO en el repo. Sin ese fichero no se enciende la WiFi
//    y todo funciona como siempre.
//  - El envio va en una tarea aparte (nucleo 0): un envio lento no para el
//    loop (sensores, Bluetooth, SD).
// ==========================================================
#include <Arduino.h>
#include <FS.h>

// Datos que el loop deja preparados para la tarea de envio.
struct FotoTelemetria {
  uint32_t ms;
  // GPS
  uint8_t  fix, sats;
  double   lat, lon;
  float    velKmh, rumbo;
  // motor
  float    rpm, presion, temp, margen;
  bool     margenValido;
  // cronometro
  uint8_t  cronoEstado;
  uint32_t vueltaCursoMs, ultimaMs, mejorMs;
  uint16_t vuelta;
  int32_t  deltaMs;
  bool     deltaValida;
  // varios
  int16_t  estadoSD;
};

// Lee /telemetria.json de la microSD y, si esta bien, arranca la WiFi y la
// tarea de envio. Devuelve false si no hay configuracion (telemetria apagada).
bool iniciarTelemetria(fs::FS& fs);

// El loop la llama en cada vuelta con los datos actuales (copia rapida).
void actualizarTelemetria(const FotoTelemetria& f);

// Identificador de la sesion (p. ej. "20261128_101500"). Se puede cambiar
// mientras no haya empezado el historico.
void telemetriaIdSesion(const char* id, bool definitivo);

// 0 apagada, 1 sin WiFi, 2 WiFi pero falla el envio, 3 enviando bien
int16_t estadoTelemetria();

// Linea para el monitor serie
void imprimirTelemetria();
