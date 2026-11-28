#pragma once
// ==========================================================
//  Cronometro de vueltas con el GPS (en directo, para RealDash)
//
//  - Los circuitos se leen de la microSD: /circuitos/*.json, los mismos
//    ficheros del repo (circuitos/) que usa el visor.
//  - Con el primer fix se elige el circuito con la meta mas cercana
//    (a menos de 1,5 km). Sin SD o sin circuito cerca, no hace nada.
//  - Meta = linea de dos puntos, alargada margen_m por cada lado. Se cruza
//    el segmento entre dos posiciones seguidas con la linea y la hora exacta
//    se interpola con el iTOW del GPS.
//  - El sentido se fija con la primera pasada (a mas de 50 km/h): vale para
//    el circuito normal y el inverso. vuelta_min_s evita pasadas dobles.
//  - Diferencia con la mejor: se busca el punto de la mejor vuelta mas
//    cercano a la posicion actual y se comparan los tiempos en ese punto.
//    Solo cuentan como mejor las vueltas con las dos pasadas por meta
//    precisas (menos de 400 ms entre posiciones).
// ==========================================================
#include <Arduino.h>
#include <FS.h>

struct EstadoCrono {
  uint8_t  estado = 0;        // 0 sin circuito, 1 esperando la primera pasada, 2 cronometrando
  char     circuito[40] = "";
  uint16_t vuelta = 0;        // numero de la vuelta en curso (1 = la primera cronometrada)
  uint32_t ultimaMs = 0;      // 0 = aun no hay
  uint32_t mejorMs = 0;       // 0 = aun no hay
  bool     deltaValida = false;
  int32_t  deltaMs = 0;       // + = mas lento que la mejor
  // Al cerrar una vuelta (para congelarla un rato en RealDash)
  uint32_t msFinVuelta = 0;   // millis() al cerrar la ultima vuelta
  bool     difFinalValida = false;   // habia una mejor con la que comparar
  int32_t  difFinalMs = 0;    // ultima vuelta - mejor que habia antes (- = ha mejorado)
};

extern EstadoCrono crono;

// Lee /circuitos/*.json. Devuelve cuantos circuitos se han cargado.
int cargarCircuitos(fs::FS& fs);

// Llamar con cada posicion nueva del GPS (NAV-PVT).
void cronoNuevaPosicion();

// Tiempo de la vuelta en curso, extrapolado al instante actual (0 si no cronometra).
uint32_t cronoVueltaEnCursoMs();

// Meta del circuito elegido (sin alargar): aLat, aLon, bLat, bLon. false si no hay.
bool cronoMeta(double m[4]);

// "1:31.23"
void formatoVuelta(uint32_t ms, char* out, size_t n);
