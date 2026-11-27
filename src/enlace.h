#pragma once
// ==========================================================
//  Enlace con RealDash por WiFi (TCP), en vez de Bluetooth
//
//  - El ESP32 se conecta al punto de acceso del movil (la WiFi la arranca
//    iniciarTelemetria con /telemetria.json) y espera a RealDash en un
//    puerto TCP. En RealDash: RealDash CAN -> WIFI/LAN, con la IP que sale
//    en el monitor serie y ese puerto.
//  - Las tramas son las mismas que por Bluetooth.
//  - Las escrituras no bloquean: si el movil no las recoge a tiempo, ese
//    ciclo se pierde (se cuenta como rechazo) y el loop sigue.
// ==========================================================
#include <Arduino.h>
#include <WiFi.h>

class EnlaceRealDash {
public:
  void begin(uint16_t puerto) { puerto_ = puerto; }
  // Llamar en cada loop: arranca el servidor al tener IP, acepta a RealDash
  // y descarta lo que mande.
  void atender();
  bool hasClient() const { return conectado_; }
  // Devuelve los bytes enviados (0 si no hay cliente o no caben ahora).
  size_t write(const uint8_t* b, size_t n);
  void imprimir();              // linea para el monitor serie
private:
  WiFiServer* servidor_ = nullptr;
  WiFiClient cliente_;
  bool conectado_ = false;
  uint16_t puerto_ = 35000;
  uint32_t ipAnunciada_ = 0;
};
