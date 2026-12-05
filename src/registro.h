#pragma once
// ==========================================================
//  Registro en tarjeta microSD
//  Cada fichero acumula en RAM y se vuelca como mucho una vez por segundo.
//  Si se corta la corriente se pierde, como mucho, lo ultimo sin volcar.
//
//  Doble buffer: el loop escribe en uno mientras una tarea aparte (nucleo 0)
//  pasa el otro a la tarjeta. Asi una escritura lenta de la tarjeta (en la
//  tanda del 28/11 hubo volcados de hasta 1,5 s) no para el loop. Si los dos
//  buffers estan llenos, la linea se pierde y se cuenta (lineasPerdidas).
//
//  Si una escritura falla (05/12: en las tandas de la tarde del 28/11 un fallo
//  suelto dejaba el fichero sin grabar el resto de la tanda), la tarea cierra el
//  fichero, lo reabre para anadir y reintenta lo que falto. Si no puede, ese
//  bloque se pierde y lo vuelve a intentar con el siguiente. Los fallos se
//  cuentan (erroresEscritura) y se guarda el errno del ultimo (ultimoError).
// ==========================================================
#include <Arduino.h>
#include <FS.h>

class Registro {
public:
  explicit Registro(size_t tamBuf = 8192) : tam(tamBuf) {}

  // Crea el fichero y escribe la cabecera. Devuelve false si no se pudo.
  bool abrir(fs::FS& fs, const char* ruta, const char* cabecera);

  // Anade una linea (formato printf). No bloquea.
  void printf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

  // Pasa lo acumulado a la tarea de escritura (no espera a la tarjeta).
  void volcar();

  // Espera a la tarea, escribe lo pendiente y cierra el fichero (deja de grabar).
  void cerrar();

  // Cambia el nombre del fichero sin dejar de grabar (espera a la tarea).
  bool renombrar(fs::FS& fs, const char* nueva);

  bool activo() const { return ok; }
  bool fallo()  const { return error; }      // la ultima escritura fallo y aun no se ha recuperado
  const char* ruta() const { return ruta_; }

  // Diagnostico (todas las instancias): escritura a la tarjeta mas lenta desde
  // la ultima lectura (se pone a 0 al leerla) y lineas perdidas (acumulado).
  static uint32_t leerMsEscrituraMax();
  static uint32_t lineasPerdidas();
  static uint32_t msUltimaEscritura();     // la ultima, sin poner a 0 (para el log)
  static uint32_t erroresEscritura();      // escrituras fallidas (acumulado, todas las instancias)
  static int      ultimoError();           // errno de la ultima escritura fallida (0 = ninguna)

  // Lo usa la tarea de escritura
  void escribirPendiente();

private:
  size_t tam;
  fs::FS* fs_ = nullptr;
  fs::File f;
  char* buf[2] = {nullptr, nullptr};
  volatile uint8_t act = 0;      // buffer en el que escribe el loop
  size_t n = 0;                  // bytes en el buffer activo
  volatile size_t nPend = 0;     // bytes del otro buffer que esperan a la tarea (0 = libre)
  bool ok = false;               // grabando
  volatile bool error = false;   // la ultima escritura fallo (se reintenta en la siguiente)
  char ruta_[40] = "";
  bool pasarATarea();            // false si la tarea aun no ha terminado con el otro
  void esperarTarea();
  bool escribirTodo(const uint8_t* p, size_t len);   // con un reintento reabriendo el fichero
};

// Busca el primer numero de sesion libre (log_0001.csv, log_0002.csv...).
int siguienteSesion(fs::FS& fs);
