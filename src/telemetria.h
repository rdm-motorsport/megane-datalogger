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

const uint32_t MENSAJE_MS = 10000;        // tiempo que se ve el mensaje en RealDash
const uint32_t MENSAJE_CADUCA_S = 30;     // si llega mas tarde que esto, no se muestra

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
  // diagnostico del ultimo segundo completo (lo calcula el loop)
  uint16_t loopsS;          // vueltas del loop en ese segundo (50 normal desde el 05/12; antes ~17)
  uint16_t trabajoMaxMs;    // la vuelta mas lenta sin contar la espera hasta el periodo (20 ms)
  uint16_t sdMaxMs;         // volcado a la microSD mas lento
  uint16_t btMaxMs;         // SerialBT.write mas lento (si se atasca, espera hasta 1 s)
  uint16_t gpsS;            // posiciones del GPS recibidas (10 normal)
  uint32_t btFallos;        // escrituras al Bluetooth rechazadas (acumulado)
  uint16_t btDesconexiones; // veces que RealDash se ha desconectado (acumulado)
  uint32_t gpsErrores;      // tramas UBX con checksum mal (acumulado)
  bool     bt;              // RealDash conectado
  uint32_t epochUtc;        // hora UTC actual del GPS (s desde 1970), 0 = aun no hay
  uint32_t sdPerdidas;      // lineas que no cupieron en los buffers de la SD (acumulado)
  uint32_t sdErrores;       // escrituras fallidas en la SD (acumulado; se reintentan reabriendo)
  int      sdErrno;         // errno de la ultima escritura fallida (0 = ninguna)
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

// Mensaje del box para el piloto (se escribe desde la web en /mensaje).
// Devuelve true y copia el texto mientras se deba mostrar (MENSAJE_MS desde
// que llego). Los que llegan con mas de MENSAJE_CADUCA_S de retraso se ignoran.
// cod (si no es nullptr): 1 BOX, 2 AZUL, 3 AMARILLA, 4 VAMOS!, 5 texto libre; 0 sin mensaje.
bool mensajeBox(char* out, size_t n, uint8_t* cod = nullptr);

// Piloto en pista (lo elige el box en la web; "" si no se sabe).
void pilotoActual(char* out, size_t n);

// Motivo del ultimo arranque en texto corto ("encendido", "brownout", "panico"...)
const char* motivoArranque();
