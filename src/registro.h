#pragma once
// ==========================================================
//  Registro en tarjeta microSD
//  Cada fichero acumula en RAM y se vuelca a la tarjeta como
//  mucho una vez por segundo. Si se corta la corriente se
//  pierde, como mucho, el ultimo segundo.
// ==========================================================
#include <Arduino.h>
#include <FS.h>

class Registro {
public:
  // Crea el fichero y escribe la cabecera. Devuelve false si no se pudo.
  bool abrir(fs::FS& fs, const char* ruta, const char* cabecera);

  // Anade una linea (formato printf). Si el buffer se llena, vuelca.
  void printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

  // Escribe el buffer en la tarjeta y actualiza el tamano del fichero.
  void volcar();

  // Vuelca lo pendiente y cierra el fichero (deja de grabar).
  void cerrar();

  // Cambia el nombre del fichero sin dejar de grabar. Si falla, sigue con el antiguo.
  bool renombrar(fs::FS& fs, const char* nueva);

  bool activo() const { return ok; }
  bool fallo()  const { return error; }
  const char* ruta() const { return ruta_; }

private:
  static const size_t TAM_BUF = 4096;   // 8 KB x 3 no dejaba memoria para la telemetria
  fs::File f;
  char buf[TAM_BUF];
  size_t n = 0;
  bool ok = false;       // grabando
  bool error = false;    // dejo de grabar por un error de escritura
  char ruta_[40] = "";
  void escribirBuffer();
};

// Busca el primer numero de sesion libre (log_0001.csv, log_0002.csv...).
int siguienteSesion(fs::FS& fs);
