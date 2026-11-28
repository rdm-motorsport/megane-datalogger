#pragma once
// ==========================================================
//  GPS + IMU por UART (u-blox, pensado para el ZED-F9R del C102-F9R)
//
//  - La configuracion buena es la de la flash del modulo (la gestiona Adri).
//    Con /gps.json "configurar": true (o sin fichero, provisionalmente) se
//    le manda en RAM lo minimo que necesitamos al encontrarlo (ver gnss.cpp).
//  - El modulo se busca sin bloquear y sin limite de tiempo, probando
//    velocidades, y se vuelve a buscar si deja de llegar nada.
//  - Posicion y velocidad: UBX-NAV-PVT.
//  - Aceleraciones y giros en ejes del coche, sin gravedad: UBX-ESF-INS
//    (solo validos cuando la fusion de sensores esta calibrada).
//  - Estado de la fusion: UBX-ESF-STATUS.
//  - Si falta algun mensaje se avisa (avisoGnss) sin tocar el modulo.
//  Si no hay modulo conectado, todo lo demas funciona igual.
// ==========================================================
#include <Arduino.h>
#include "registro.h"

struct DatosGnss {
  bool     conectado = false;   // el modulo respondio al arrancar
  uint32_t baudios = 0;

  // NAV-PVT
  uint32_t nPvt = 0;            // mensajes recibidos (contador)
  uint32_t msPvt = 0;           // millis() del ultimo
  uint8_t  fix = 0;             // 0 sin fix, 2 2D, 3 3D, 4 GNSS+DR, 1 solo DR
  uint8_t  sats = 0;
  double   lat = 0, lon = 0;    // grados
  float    velKmh = 0;
  float    rumbo = 0;           // grados, direccion del movimiento
  float    precisionM = 0;      // precision horizontal estimada
  uint32_t iTOW = 0;            // ms de la semana GPS (para cruzar con INS)
  char     hora[24] = "";       // UTC "AAAA-MM-DD hh:mm:ss.s" si es valida
  uint32_t epochUtc = 0;        // segundos desde 1970 (UTC) de la ultima hora fiable, 0 = aun no hay
  uint32_t msEpoch = 0;         // millis() en el que se recibio esa hora

  // ESF-INS (ejes del vehiculo: x hacia delante, y a la derecha, z hacia abajo)
  uint32_t nIns = 0;
  bool     insValido = false;
  float    gLong = 0, gLat = 0, gVert = 0;   // en g, sin gravedad
  float    giroX = 0, giroY = 0, giroZ = 0;  // grados/s (z = guinada)

  // ESF-STATUS
  uint8_t  fusion = 255;        // 0 iniciando, 1 fusionando, 2 suspendida, 3 desactivada, 255 sin dato
  uint32_t nEstado = 0;

  // Diagnostico de lo que llega por el puerto
  uint32_t nUbx = 0;            // tramas UBX validas (de cualquier tipo)
  uint32_t nNmea = 0;           // lineas NMEA (se ignoran)
  uint32_t nErrores = 0;        // tramas UBX con checksum mal
  uint32_t msInicio = 0;        // millis() al detectar el modulo
  uint32_t msUltimaTrama = 0;   // millis() de la ultima trama valida (UBX o NMEA)
  uint32_t nDetecciones = 0;    // veces que se ha encontrado el modulo
  uint32_t nPerdidas = 0;       // veces que se ha dejado de oir
  bool     configOk = false;    // el modulo acepto la configuracion (ACK)
};

// Lo que se le manda al modulo (en RAM). Se lee de /gps.json de la microSD.
struct ConfigGps {
  bool     configurar = true;   // provisional: activado si no hay /gps.json
  uint16_t medidaMs = 100;      // CFG-RATE-MEAS: 100 ms = 10 Hz
  uint8_t  navPrioHz = 0;       // CFG-RATE-NAV_PRIO: 0 = apagado
  int8_t   alineacionAuto = -1; // CFG-SFIMU-AUTO_MNTALG_ENA: -1 = no tocar
  bool     hayBrazo = false;    // CFG-SFIMU-IMU2ANT_LA_X/Y/Z: solo si viene en el fichero
  int16_t  brazoCm[3] = {0, 0, 0};
};

extern DatosGnss gnss;

// Antes de iniciarGnss: que configuracion mandar al encontrar el modulo.
void configGnss(const ConfigGps& c);

// Empieza a buscar el modulo. No bloquea: la busqueda sigue en atenderGnss()
// probando velocidades, sin limite de tiempo, y se repite si se pierde.
bool iniciarGnss(HardwareSerial& puerto, int pinRx, int pinTx);

// Llamar a menudo (cada pocos ms): busca el modulo, lo configura y procesa los mensajes.
void atenderGnss();

// Texto con lo que falta (por ejemplo "no llega UBX-ESF-INS"), o "" si todo llega.
const char* avisoGnss();

// Fichero donde se apunta una linea por cada NAV-PVT (nullptr = no apuntar).
void registrarGnssEn(Registro* r);

// Funcion a la que se llama con cada posicion nueva (NAV-PVT), ya decodificada.
void alRecibirPosicion(void (*f)());
const char* cabeceraGnss();
