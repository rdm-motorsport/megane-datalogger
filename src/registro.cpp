#include "registro.h"
#include <stdarg.h>
#include <errno.h>

// ---------------------------------------------------------------- tarea de escritura
static const int MAX_REGISTROS = 4;
static Registro* registros[MAX_REGISTROS];
static int nRegistros = 0;
static TaskHandle_t tareaSD = nullptr;
static volatile uint32_t msEscrituraMax = 0;
static volatile uint32_t perdidas = 0;
static volatile uint32_t msUltima = 0;
static volatile uint32_t nErrores = 0;
static volatile int errUltimo = 0;

uint32_t Registro::leerMsEscrituraMax() { uint32_t v = msEscrituraMax; msEscrituraMax = 0; return v; }
uint32_t Registro::lineasPerdidas() { return perdidas; }
uint32_t Registro::msUltimaEscritura() { return msUltima; }
uint32_t Registro::erroresEscritura() { return nErrores; }
int Registro::ultimoError() { return errUltimo; }

static void tareaEscritura(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
    for (int i = 0; i < nRegistros; i++) registros[i]->escribirPendiente();
  }
}

static void registrar(Registro* r) {
  for (int i = 0; i < nRegistros; i++) if (registros[i] == r) return;
  if (nRegistros < MAX_REGISTROS) registros[nRegistros++] = r;
  if (!tareaSD) xTaskCreatePinnedToCore(tareaEscritura, "sd", 6144, nullptr, 1, &tareaSD, 0);
}

// Escribe len bytes. Si falla, cuenta el error, cierra el fichero (FatFs lo deja
// en error hasta cerrarlo), lo reabre para anadir y reintenta lo que falto una vez.
// Devuelve false si no lo consigue: el bloque se pierde y el fichero queda cerrado
// hasta la siguiente llamada, que vuelve a intentar abrirlo.
bool Registro::escribirTodo(const uint8_t* p, size_t len) {
  for (int intento = 0; intento < 2; intento++) {
    if (!f) {
      errno = 0;
      f = fs_->open(ruta_, FILE_APPEND);
      if (!f) { nErrores++; errUltimo = errno ? errno : -1; return false; }
    }
    errno = 0;
    size_t escritos = f.write(p, len);
    if (escritos == len) { f.flush(); return true; }
    nErrores++;
    errUltimo = errno ? errno : -2;          // -2: escritura corta sin errno
    p += escritos; len -= escritos;
    f.close();                               // al reabrir, sigue al final de lo que si se escribio
  }
  return false;
}

// La tarea pasa a la tarjeta el buffer que le ha dejado el loop.
void Registro::escribirPendiente() {
  size_t len = nPend;
  if (!len) return;
  __sync_synchronize();                    // ver el act que dejo el loop antes de nPend
  if (ok) {
    uint32_t t0 = millis();
    error = !escribirTodo((const uint8_t*)buf[act ^ 1], len);
    uint32_t dt = millis() - t0;
    msUltima = dt;
    if (dt > msEscrituraMax) msEscrituraMax = dt;
  }
  nPend = 0;                               // el buffer vuelve a estar libre
}

// ---------------------------------------------------------------- loop
bool Registro::pasarATarea() {
  if (nPend) return false;                 // la tarea sigue con el otro buffer
  if (!n) return true;
  act ^= 1;                                // el lleno pasa a ser "el otro"
  __sync_synchronize();
  nPend = n;                               // (despues de cambiar act: la tarea lee buf[act ^ 1])
  n = 0;
  if (tareaSD) xTaskNotifyGive(tareaSD);
  return true;
}

void Registro::esperarTarea() {
  while (nPend) {
    if (tareaSD) xTaskNotifyGive(tareaSD);
    delay(1);
  }
}

bool Registro::abrir(fs::FS& fs, const char* ruta, const char* cabecera) {
  strlcpy(ruta_, ruta, sizeof(ruta_));
  fs_ = &fs;
  if (!buf[0]) { buf[0] = (char*)malloc(tam); buf[1] = (char*)malloc(tam); }
  if (!buf[0] || !buf[1]) return false;
  f = fs.open(ruta, FILE_WRITE);
  if (!f) return false;
  act = 0; n = 0; nPend = 0;
  error = false;
  ok = true;
  registrar(this);
  printf("%s\n", cabecera);
  volcar();
  return ok;
}

void Registro::printf(const char* fmt, ...) {
  if (!ok) return;
  for (int intento = 0; intento < 2; intento++) {
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf[act] + n, tam - n, fmt, args);
    va_end(args);
    if (len < 0) return;
    if ((size_t)len < tam - n) { n += len; return; }      // cabe
    // No cabe: lo escrito a medias se descarta (n no avanza) y se intenta
    // pasar el buffer a la tarea. Si la tarea sigue ocupada, la linea se pierde.
    if (!pasarATarea()) { perdidas++; return; }
  }
}

void Registro::volcar() {
  if (!ok) return;
  pasarATarea();                           // si la tarea esta ocupada, se reintenta en el siguiente
}

void Registro::cerrar() {
  if (!ok) return;
  esperarTarea();
  pasarATarea();
  esperarTarea();
  if (f) f.close();
  ok = false;
}

bool Registro::renombrar(fs::FS& fs, const char* nueva) {
  if (!ok) return false;
  esperarTarea();
  pasarATarea();
  esperarTarea();
  if (f) f.close();                        // (si fallo la ultima escritura, ya estaba cerrado)
  bool hecho = fs.rename(ruta_, nueva);
  if (hecho) strlcpy(ruta_, nueva, sizeof(ruta_));
  f = fs.open(ruta_, FILE_APPEND);         // si falla, la tarea lo reintenta al escribir
  return hecho;
}

int siguienteSesion(fs::FS& fs) {
  int maximo = 0;
  fs::File raiz = fs.open("/");
  if (!raiz) return 1;
  fs::File e;
  while ((e = raiz.openNextFile())) {
    const char* nombre = e.name();           // segun la version, con o sin '/'
    const char* p = strstr(nombre, "log_");
    if (p) {
      int num = atoi(p + 4);
      if (num > maximo) maximo = num;
    }
    e.close();
  }
  raiz.close();
  return maximo + 1;
}
